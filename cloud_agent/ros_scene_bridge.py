"""Forward observations from one sense_slam run to the loopback workbench."""

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from http.client import HTTPConnection, HTTPException
from io import BytesIO
import json
import math
import re
import threading
import time

from .scene_records import parse_semantic_map


PATHS = {"semantic": "/api/scene/semantic", "grid": "/api/map",
         "pose": "/api/map/pose", "frame": "/api/scene/frame"}


def ros_stamp(stamp):
    if not (0 <= stamp.sec <= 2**31 - 1 and 0 <= stamp.nanosec < 1_000_000_000 and (stamp.sec or stamp.nanosec)):
        raise ValueError("ROS 采集时间无效")
    utc = datetime.fromtimestamp(stamp.sec, timezone.utc)
    return utc.strftime("%Y-%m-%dT%H:%M:%S") + f".{stamp.nanosec:09d}Z"


def yaw(rotation, planar=False):
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if not 0.99 <= norm <= 1.01 or (planar and (abs(x) + abs(y) > 1e-5)):
        raise ValueError("无效的方向四元数或非水平栅格")
    return math.atan2(2 * (w*z + x*y), norm * norm - 2 * (y*y + z*z))


def grid_payload(msg, version):
    info = msg.info
    if (msg.header.frame_id != "map" or not (0 < info.width <= 4096 and 0 < info.height <= 4096)
            or info.width * info.height != len(msg.data) or len(msg.data) > 1_048_576
            or not math.isfinite(info.resolution) or info.resolution <= 0):
        raise ValueError("占据栅格的坐标系、尺寸或分辨率无效")
    return {"frame_id": "map", "map_version": version, "stamp": ros_stamp(msg.header.stamp),
            "width": info.width, "height": info.height, "resolution": info.resolution,
            "origin": {"x": info.origin.position.x, "y": info.origin.position.y,
                       "yaw": yaw(info.origin.orientation, planar=True)}, "data": list(msg.data)}


def pose_payload(tf, version, stamp):
    if (tf.header.frame_id != "map" or tf.child_frame_id != "base_link"
            or ros_stamp(tf.header.stamp) != ros_stamp(stamp)):
        raise ValueError("位姿需要与栅格同时刻的 map → base_link 变换")
    position = tf.transform.translation
    return {"map_version": version, "frame_id": "map", "stamp": ros_stamp(stamp),
            "x": position.x, "y": position.y, "yaw": yaw(tf.transform.rotation)}


def frame_payload(msg):
    from PIL import Image

    modes = {"rgb8": "RGB", "bgr8": "BGR"}
    if (msg.encoding not in modes or msg.width <= 0 or msg.height <= 0 or msg.width * msg.height > 24_000_000
            or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step):
        raise ValueError("需要尺寸和步长有效的 bgr8/rgb8 带框图")
    stamp = ros_stamp(msg.header.stamp)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]{0,127}", msg.header.frame_id):
        raise ValueError("无效的相机坐标系")
    picture = Image.frombytes("RGB", (msg.width, msg.height), bytes(msg.data),
                              "raw", modes[msg.encoding], msg.step, 1)
    picture.thumbnail((1280, 960))
    out = BytesIO()
    picture.save(out, "JPEG", quality=82)
    return {"image_name": f"semantic_{msg.header.stamp.sec}_{msg.header.stamp.nanosec:09d}.jpg",
            "image": "data:image/jpeg;base64," + base64.b64encode(out.getvalue()).decode("ascii"),
            "header": {"stamp": stamp, "frame_id": msg.header.frame_id}}


def send_local(port, workbench_port, path, data):
    """Keep both network endpoints loopback when SSH maps two different ports."""
    body = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    connection = HTTPConnection("127.0.0.1", port, timeout=2.5)
    try:
        connection.request("POST", path, body, {"Content-Type": "application/json",
                           "Host": f"127.0.0.1:{workbench_port}"})
        result = connection.getresponse()
        if result.status != 200:
            detail = result.read(512).decode("utf-8", "replace")
            raise OSError(f"HTTP {result.status} {detail}")
    finally:
        connection.close()


class RunBuffer:
    """ROS map and TF have no run ID. Subscribe only after matching a semantic producer."""

    def __init__(self, version):
        self.version = version
        self.active = False
        self.latest = {}
        self.publishers = {}
        self.stamps = {}
        self.stop = threading.Event()
        self.inferred_frames = None

    def abort(self, reason):
        self.stop.set()
        self.active = False
        self.latest.clear()
        raise RuntimeError(reason)

    def semantic(self, text):
        snapshot = json.loads(text)
        if not isinstance(snapshot, dict) or not isinstance(snapshot.get("map_version"), str):
            raise ValueError("语义消息须为 JSON 对象")
        if snapshot.get("map_version") != self.version:
            if self.active:
                self.abort("板端地图版本已变更，请使用对应版本重新启动转发")
            return
        parse_semantic_map(snapshot)
        # sense_slam resets tracks, IDs and counters on a rosbag clock rewind.
        # Continuing an earlier epoch under the same map_version would alias IDs.
        stats = snapshot.get("stats")
        count = stats.get("inferred_frames", 0) if isinstance(stats, dict) else None
        if count is not None:
            if type(count) is not int or count < 0:
                raise ValueError("inferred_frames 无效")
            if self.inferred_frames is not None and count < self.inferred_frames:
                self.abort("板端推理计数已回退，请为新的建图或回放轮次分配新版本")
            self.inferred_frames = count
        self.active = True
        self.latest["semantic"] = snapshot

    def observe(self, kind, msg):
        if not self.active:
            return False
        if kind in ("grid", "frame"):
            stamp = ros_stamp(msg.header.stamp)
            if stamp <= self.stamps.get(kind, ""):
                return False
            if kind == "grid":
                if msg.header.frame_id != "map":
                    return False
                self.latest.pop("pose", None)
            self.stamps[kind] = stamp
        if kind == "pose" and msg["stamp"] != self.stamps.get("grid"):
            return False
        self.latest[kind] = msg
        return True

    def check_publisher(self, topic, endpoints):
        """An unversioned grid may only come from the same mapping publisher."""
        if len(endpoints) > 1:
            self.abort(f"{topic} 出现多个发布者，无法确定运行来源")
        if not endpoints:
            return False
        gid = tuple(endpoints[0].endpoint_gid)
        if self.publishers.setdefault(topic, gid) != gid:
            self.abort(f"{topic} 的发布者已更换，请核对建图版本并重启转发")
        return True

    def acknowledge(self, sent):
        for kind, message in sent.items():
            if self.latest.get(kind) is message:
                del self.latest[kind]


def _run(args):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=[])
    node = rclpy.create_node("sense_workbench_observer")
    readings = RunBuffer(args.map_version)
    log = node.get_logger()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    buffer = Buffer() if args.with_pose else None
    # Keep the listener alive for the duration of the process.
    listener = TransformListener(buffer, node) if buffer is not None else None
    pending_stamp = None
    ready_streams = False
    last_warning = {}

    def warn(key, message):
        now = time.monotonic()
        if now - last_warning.get(key, -math.inf) >= 5:
            log.warning(message)
            last_warning[key] = now

    def on_image_or_grid(kind, msg):
        nonlocal pending_stamp
        try:
            if readings.observe(kind, msg) and kind == "grid" and buffer is not None:
                pending_stamp = msg.header.stamp
        except ValueError as exc:
            warn(kind, str(exc))

    def on_semantic(msg):
        nonlocal ready_streams
        try:
            readings.semantic(msg.data)
        except (ValueError, RecursionError) as exc:
            warn("semantic", f"跳过语义消息：{exc}")
            return
        if readings.active and not ready_streams:
            node.create_subscription(OccupancyGrid, "/map", lambda grid: on_image_or_grid("grid", grid), qos)
            node.create_subscription(Image, "/semantic_map/rgb_detections",
                                     lambda image: on_image_or_grid("frame", image), qos_profile_sensor_data)
            ready_streams = True
            log.info(f"已匹配地图版本 {args.map_version}，开始转发观测")
        elif not readings.active:
            warn("session", "正在等待与 --map-version 一致的语义发布者")

    node.create_subscription(String, "/semantic_map/objects", on_semantic, qos)

    def send_batch(batch):
        finished, errors = {}, {}
        for kind, msg in batch.items():
            if readings.stop.is_set():
                break
            if (kind in ("grid", "pose") and "semantic" in errors) or (kind == "pose" and "grid" in errors):
                continue
            try:
                if kind == "grid":
                    data = grid_payload(msg, args.map_version)
                elif kind == "frame":
                    data = frame_payload(msg)
                else:
                    data = msg
                if readings.stop.is_set():
                    break  # A publisher/epoch can change during JPEG or grid conversion.
                send_local(args.port, args.workbench_port, PATHS[kind], data)
            except (ValueError, OverflowError) as exc:
                errors[kind] = str(exc)
            except (OSError, HTTPException) as exc:
                errors[kind] = str(exc)
                continue  # Keep the last sample for the next attempt.
            finished[kind] = msg
        return finished, errors

    try:
        # The ROS executor receives messages while one worker encodes and sends.
        # Each stream has just one replaceable slot and is sent at most once per second.
        pool = ThreadPoolExecutor(max_workers=1)
        try:
            pending = None
            next_send = 0.0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                if pending is not None and pending.done():
                    completed, errors = pending.result()
                    readings.acknowledge(completed)
                    for kind, reason in errors.items():
                        warn(kind, f"{kind} 转发：{reason}")
                    pending = None
                if pending is not None or not readings.active or time.monotonic() < next_send:
                    continue
                next_send = time.monotonic() + 1
                if not readings.check_publisher("/semantic_map/objects", node.get_publishers_info_by_topic("/semantic_map/objects")):
                    continue
                if pending_stamp is not None:
                    try:
                        ros_stamp(pending_stamp)  # Zero would request the latest TF.
                        tf = buffer.lookup_transform("map", "base_link", Time.from_msg(pending_stamp))
                        readings.observe("pose", pose_payload(tf, args.map_version, pending_stamp))
                        pending_stamp = None
                    except (TransformException, ValueError) as exc:
                        warn("tf", f"暂缺栅格采集时刻的定位：{exc}")
                if readings.latest:
                    batch = {k: readings.latest[k] for k in PATHS if k in readings.latest}
                    if ("grid" in batch or "pose" in batch) and not readings.check_publisher("/map", node.get_publishers_info_by_topic("/map")):
                        batch.pop("grid", None)
                        batch.pop("pose", None)
                    if "frame" in batch and not readings.check_publisher("/semantic_map/rgb_detections", node.get_publishers_info_by_topic("/semantic_map/rgb_detections")):
                        batch.pop("frame")
                    pending = pool.submit(send_batch, batch)
        finally:
            readings.stop.set()
            pool.shutdown(wait=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description="将同次 ROS 2 语义建图的只读观测转发到 SENSE 工作台。")
    parser.add_argument("--map-version", required=True, help="本次 sense_slam 运行的 map_version")
    parser.add_argument("--port", type=int, default=18765, help="本机 SSH 隧道端口（默认 18765）")
    parser.add_argument("--workbench-port", type=int, default=8765, help="工作台实际监听端口（默认 8765）")
    parser.add_argument("--with-pose", action="store_true", help="有对应 TF 时转发栅格时刻的位姿")
    args = parser.parse_args(argv)
    if any(not 1 <= p <= 65535 for p in (args.port, args.workbench_port)):
        parser.error("端口须在 1–65535 范围内")
    if (not args.map_version or args.map_version.strip() != args.map_version
            or not args.map_version.isprintable() or len(args.map_version) > 128):
        parser.error("请指定有效的地图版本")
    try:
        _run(args)
    except ImportError as exc:
        parser.exit(1, f"需在已加载 ROS 2 Humble 环境、含 Pillow 的 Python 中运行：{exc}\n")
    except RuntimeError as exc:
        parser.exit(1, f"{exc}\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
