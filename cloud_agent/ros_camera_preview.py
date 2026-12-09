"""Observe a ROS 2 image topic and forward its latest sample through a loopback tunnel.

This file also runs as standalone Python source over SSH stdin.
"""

import argparse
import base64
from datetime import datetime, timezone
from http.client import HTTPConnection, HTTPException
from io import BytesIO
import json
import re
import time


RAW_TOPIC = "/camera/color/image_raw"
DETECTIONS_TOPIC = "/semantic_map/rgb_detections"
FRAME_PATH = "/api/scene/frame"


def ros_stamp(stamp):
    if not (0 <= stamp.sec <= 2**31 - 1 and 0 <= stamp.nanosec < 1_000_000_000 and (stamp.sec or stamp.nanosec)):
        raise ValueError("ROS 采集时间无效")
    utc = datetime.fromtimestamp(stamp.sec, timezone.utc)
    return utc.strftime("%Y-%m-%dT%H:%M:%S") + f".{stamp.nanosec:09d}Z"


def _jpeg(msg):
    try:
        from PIL import Image
    except ImportError:
        import cv2
        import numpy as np

        # Ignore row padding without changing the color channels.
        pixels = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8, buffer=msg.data,
                            strides=(msg.step, 3, 1))
        if msg.encoding == "rgb8":
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        scale = min(1280 / msg.width, 960 / msg.height)
        if scale < 1:
            size = max(1, round(msg.width * scale)), max(1, round(msg.height * scale))
            pixels = cv2.resize(pixels, size, interpolation=cv2.INTER_AREA)
        ok, result = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if not ok:
            raise ValueError("JPEG 编码失败")
        return result.tobytes()

    mode = "RGB" if msg.encoding == "rgb8" else "BGR"
    image = Image.frombytes("RGB", (msg.width, msg.height), bytes(msg.data), "raw", mode, msg.step, 1)
    image.thumbnail((1280, 960))
    out = BytesIO()
    image.save(out, "JPEG", quality=82)
    return out.getvalue()


def frame_payload(msg, topic=DETECTIONS_TOPIC):
    if (msg.encoding not in ("rgb8", "bgr8") or msg.width <= 0 or msg.height <= 0
            or msg.width * msg.height > 24_000_000 or msg.step < msg.width * 3
            or len(msg.data) != msg.height * msg.step or len(msg.data) > 96 * 1024 * 1024):
        raise ValueError("需要尺寸和步长有效的 bgr8/rgb8 图像")
    stamp = ros_stamp(msg.header.stamp)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]{0,127}", msg.header.frame_id):
        raise ValueError("无效的相机坐标系")
    prefix = "semantic" if topic == DETECTIONS_TOPIC else "camera"
    return {"image_name": f"{prefix}_{msg.header.stamp.sec}_{msg.header.stamp.nanosec:09d}.jpg",
            "image": "data:image/jpeg;base64," + base64.b64encode(_jpeg(msg)).decode("ascii"),
            "header": {"stamp": stamp, "frame_id": msg.header.frame_id}}


def send_local(port, workbench_port, path, data):
    """Keep the HTTP Host tied to the workbench when SSH maps different ports."""
    body = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    connection = HTTPConnection("127.0.0.1", port, timeout=2.5)
    headers = {"Content-Type": "application/json", "Host": f"127.0.0.1:{workbench_port}"}
    if path == FRAME_PATH:
        headers["Prefer"] = "return=minimal"
    try:
        connection.request("POST", path, body, headers)
        result = connection.getresponse()
        if result.status != 200 and not (path == FRAME_PATH and result.status == 204):
            detail = result.read(512).decode("utf-8", "replace")
            raise OSError(f"HTTP {result.status} {detail}")
    finally:
        connection.close()


class CameraPreview:
    def __init__(self, args):
        self.args = args
        self.latest = None
        self.last_received = None
        self.next_send = 0.0
        self.next_wait_report = 0.0
        self.next_error_report = 0.0
        self.sent = 0

    def receive(self, msg):
        self.latest = msg
        self.last_received = time.monotonic()

    def tick(self, count_publishers):
        now = time.monotonic()
        if self.latest is None:
            if now >= self.next_wait_report and (self.last_received is None or now - self.last_received >= 5):
                reason = "话题暂无发布者" if count_publishers(self.args.topic) == 0 else "有发布者，尚未收到新帧"
                print(f"{self.args.topic}：{reason}，正在等待。", flush=True)
                self.next_wait_report = now + 5
            return
        if now < self.next_send:
            return
        self.next_send = now + 1 / self.args.fps
        msg, self.latest = self.latest, None
        try:
            data = frame_payload(msg, self.args.topic)
            send_local(self.args.port, self.args.workbench_port, FRAME_PATH, data)
        except (OSError, ValueError, HTTPException) as exc:
            if now >= self.next_error_report:
                print(f"预览转发失败：{exc}；等待下一帧。", flush=True)
                self.next_error_report = now + 5
            return
        self.sent += 1
        if self.sent == 1:
            print(f"工作台已收到首帧：{data['header']['stamp']}（{self.args.topic}）", flush=True)


def _run(args):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    # Write progress to the SSH terminal and avoid creating a ROS log on disk.
    context = rclpy.get_default_context()
    context.init(args=[], initialize_logging=False)
    node = rclpy.create_node("sense_camera_preview", enable_rosout=False, start_parameter_services=False)
    try:
        preview = CameraPreview(args)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Image, args.topic, preview.receive, qos)
        print(f"正在订阅 {args.topic}，预览上限 {args.fps:g} 帧/秒。", flush=True)
        while context.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            preview.tick(node.count_publishers)
    finally:
        node.destroy_node()
        context.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description="把一个 ROS 2 彩色相机话题的抽样预览发送到 SENSE 工作台。")
    parser.add_argument("--topic", default=RAW_TOPIC, help=f"原始彩色图 {RAW_TOPIC} 或 YOLO 叠框图 {DETECTIONS_TOPIC}")
    parser.add_argument("--port", type=int, default=18765, help="板端 SSH 反向隧道端口")
    parser.add_argument("--workbench-port", type=int, default=8765, help="工作台 HTTP 监听端口")
    parser.add_argument("--fps", type=float, default=2.0, help="预览采样率，范围 1–3（默认 2）")
    args = parser.parse_args(argv)
    if not 1 <= args.fps <= 3 or any(not 1 <= p <= 65535 for p in (args.port, args.workbench_port)):
        parser.error("采样率须在 1–3 之间，端口须在 1–65535 之间")
    if not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", args.topic):
        parser.error("请使用以 / 开头的 ROS 图像话题名称")
    try:
        _run(args)
    except ImportError as exc:
        parser.exit(1, f"请使用已加载 ROS 2 Humble、含 Pillow 或 OpenCV+NumPy 的 Python：{exc}\n")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
