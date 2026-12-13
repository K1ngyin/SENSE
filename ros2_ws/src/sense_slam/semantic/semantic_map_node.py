#!/usr/bin/env python3
"""Build a live semantic layer from the Astra RGB-D topics and RTAB-Map."""

from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import signal
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import monotonic

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rtabmap_msgs.msg import MapData
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import torch
from visualization_msgs.msg import Marker, MarkerArray

from .semantic_geometry import DYNAMIC_LABELS, OPTICAL, object_point
from .semantic_overlay import save_overlay
from yolov8n_rknn import MODEL, Yolov8n, draw_detections, verify_installation


FRAME_HISTORY = 12
DISPATCH_PERIOD_S = 0.01
TF_WAIT_S = 0.18
TF_RETRY_S = 0.03


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass
class Rigid:
    rotation: Rotation
    position: np.ndarray

    @classmethod
    def from_parts(cls, translation, orientation):
        return cls(Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w]),
                   np.array([translation.x, translation.y, translation.z]))

    def apply(self, point):
        return self.rotation.apply(point) + self.position

    def unapply(self, point):
        return self.rotation.inv().apply(point - self.position)


@dataclass
class RgbFrame:
    image: Image
    info: CameraInfo

    @property
    def header(self):
        return self.image.header


@dataclass
class Observation:
    stamp: int
    category: str
    score: float
    odom_point: np.ndarray
    initial_map_point: np.ndarray
    anchor_id: int | None = None
    anchor_point: np.ndarray | None = None


@dataclass
class DetectionResult:
    epoch: int
    rgb_stamp: int
    detections: list[dict]
    preview: Image | None


@dataclass
class ProjectionResult:
    epoch: int
    depth_stamp: int
    samples: list[Observation]


class ObjectTrack:
    def __init__(self, track_id, sample):
        self.id = track_id
        self.category = sample.category
        self.first_stamp = sample.stamp
        self.count = 0
        self.samples = deque(maxlen=24)
        self.add(sample)

    def add(self, sample):
        self.count += 1
        self.samples.append(sample)


class SemanticMap(Node):
    def __init__(self):
        super().__init__("semantic_map")
        self.rate = self.declare_parameter("inference_hz", 8.0).value
        self.slop = self.declare_parameter("sync_ms", 20.0).value / 1000
        self.score = self.declare_parameter("min_score", 0.40).value
        self.radius = self.declare_parameter("merge_radius_m", 0.20).value
        self.confirmations = self.declare_parameter("min_observations", 3).value
        output = self.declare_parameter("output_path", "").value
        self.output = Path(output).expanduser() if output else None
        self.map_version = self.declare_parameter("map_version", "").value or str(
            self.get_clock().now().nanoseconds
        )
        self.slam_database = self.declare_parameter("slam_database", "").value
        if not (0 < self.rate <= 30 and 0 < self.slop <= 0.1 and 0 <= self.score <= 1
                and 0 < self.radius <= 2 and self.confirmations >= 2):
            raise ValueError("Invalid semantic map parameters")

        self.bridge = CvBridge()
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self, spin_thread=False)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "~/markers", latched)
        self.map_pub = self.create_publisher(String, "~/objects", latched)
        self.image_pub = self.create_publisher(Image, "~/rgb_detections", qos_profile_sensor_data)
        self.latest_grid = None
        self.grid_sub = (
            self.create_subscription(OccupancyGrid, "/map", self.on_grid, latched)
            if self.output is not None else None
        )
        self.graph_sub = self.create_subscription(MapData, "/mapData", self.on_graph, 1)
        self.rgb = message_filters.Subscriber(self, Image, "/camera/color/image_raw",
                                              qos_profile=qos_profile_sensor_data)
        self.rgb.registerCallback(self.on_rgb)
        self.info = message_filters.Subscriber(self, CameraInfo, "/camera/color/camera_info",
                                               qos_profile=qos_profile_sensor_data)
        self.depth = message_filters.Subscriber(self, Image, "/camera/depth/image_raw",
                                                qos_profile=qos_profile_sensor_data)
        self.rgb_info = message_filters.TimeSynchronizer([self.rgb, self.info], 12)
        self.rgb_bundle = message_filters.SimpleFilter()
        self.rgb_info.registerCallback(
            lambda image, info: self.rgb_bundle.signalMessage(RgbFrame(image, info))
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_bundle, self.depth], queue_size=12, slop=self.slop,
        )
        self.sync.registerCallback(self.on_frame)

        self.latest_rgb = self.latest_paired_rgb = None
        self.inference_future = self.projection_future = None
        self.rgbd_pairs = {}
        self.map_detections = {}
        self.pending_projection = self.waiting_projection = None
        self.next_tf_check = 0.0
        self.next_inference = 0.0
        self.last_source_stamp = self.last_inferred_stamp = self.last_projected_stamp = -1
        self.epoch = 0
        self.tracks = defaultdict(list)
        self.next_id = 1
        self.keyframes = {}
        self.optimized = {}
        self.counters = Counter()
        self.dirty = True
        self.last_publish = -1e9
        self.detector = Yolov8n()
        self.detector.__enter__()
        self.inference_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="rknn")
        self.projection_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="rgbd-projection")
        self.tick_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(DISPATCH_PERIOD_S, self.tick, clock=self.tick_clock)
        self.get_logger().info(f"Ready, RKNN {self.detector.runtime_version}; output={self.output}")

    def on_rgb(self, image):
        stamp = stamp_ns(image.header.stamp)
        if image.header.frame_id != OPTICAL or stamp <= 0:
            return
        if stamp < self.last_source_stamp - 1_000_000_000:
            self.epoch += 1
            self.tracks.clear()
            self.keyframes.clear()
            self.optimized.clear()
            self.rgbd_pairs.clear()
            self.map_detections.clear()
            self.latest_paired_rgb = self.pending_projection = self.waiting_projection = None
            self.latest_grid = None
            self.next_tf_check = 0.0
            self.last_inferred_stamp = self.last_projected_stamp = -1
            self.next_inference = 0.0
            self.counters.clear()
            self.next_id = 1
            self.dirty = True
        elif stamp <= self.last_source_stamp:
            return
        self.last_source_stamp = stamp
        self.latest_rgb = image

    @staticmethod
    def remember(cache, stamp, message):
        cache[stamp] = message
        if len(cache) > FRAME_HISTORY:
            cache.pop(next(iter(cache)))

    def on_frame(self, rgb, depth):
        stamp = stamp_ns(rgb.header.stamp)
        if (rgb.header.frame_id != OPTICAL or depth.header.frame_id != OPTICAL
                or rgb.info.header.frame_id != OPTICAL or depth.encoding != "16UC1"
                or (rgb.image.width, rgb.image.height) != (depth.width, depth.height)
                or (rgb.info.width, rgb.info.height) != (depth.width, depth.height)
                or rgb.info.distortion_model != "plumb_bob"
                or rgb.info.k[0] <= 0 or rgb.info.k[4] <= 0 or stamp_ns(depth.header.stamp) <= 0):
            self.counters["invalid_rgbd"] += 1
            return
        self.counters["paired_frames"] += 1
        if stamp <= self.last_projected_stamp:
            return
        if self.latest_paired_rgb is None or stamp > stamp_ns(self.latest_paired_rgb.header.stamp):
            self.latest_paired_rgb = rgb.image
        self.remember(self.rgbd_pairs, stamp, (rgb, depth))
        self.queue_projection(stamp)

    def queue_projection(self, stamp):
        if stamp not in self.rgbd_pairs or stamp not in self.map_detections:
            return
        rgb, depth = self.rgbd_pairs.pop(stamp)
        detections = self.map_detections.pop(stamp)
        if stamp > self.last_projected_stamp and (
            self.pending_projection is None or stamp > self.pending_projection[0]
        ):
            self.pending_projection = (stamp, self.epoch, rgb, depth, detections)

    def on_graph(self, data):
        if data.header.frame_id != "map" or len(data.graph.poses_id) != len(data.graph.poses):
            return
        for node in data.nodes:
            if node.id > 0 and node.stamp > 0:
                self.keyframes[node.id] = (
                    round(node.stamp * 1e9), Rigid.from_parts(node.pose.position, node.pose.orientation),
                )
        for node_id, pose in zip(data.graph.poses_id, data.graph.poses):
            if node_id > 0:
                self.optimized[node_id] = Rigid.from_parts(pose.position, pose.orientation)
        self.dirty = True

    def lookup(self, target, source, time):
        transform = self.tf.lookup_transform(target, source, time)
        return Rigid.from_parts(transform.transform.translation, transform.transform.rotation)

    def on_grid(self, grid):
        if (grid.header.frame_id == "map" and grid.info.resolution > 0
                and len(grid.data) == grid.info.width * grid.info.height and len(grid.data) > 0):
            self.latest_grid = grid

    def infer(self, epoch, rgb, preview):
        image = self.bridge.imgmsg_to_cv2(rgb, desired_encoding="bgr8")
        candidates, _ = self.detector.detect(image)
        detections = [candidate for candidate in candidates if candidate["confidence"] >= self.score]
        annotated = None
        if preview:
            canvas = image.copy()
            draw_detections(cv2, canvas, detections)
            annotated = self.bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
            annotated.header = rgb.header
        return DetectionResult(epoch, stamp_ns(rgb.header.stamp), detections, annotated)

    def project(self, epoch, rgb, depth, detections, odom_from_camera, map_from_odom):
        time = Time.from_msg(depth.header.stamp)
        depth_mm = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
        camera = np.asarray(rgb.info.k).reshape(3, 3), np.asarray(rgb.info.d)
        samples = []
        for detection in detections:
            projected = object_point(detection["bbox_xyxy"], depth_mm, camera)
            if projected is not None:
                point = odom_from_camera.apply(projected[0])
                samples.append(Observation(time.nanoseconds, detection["category"],
                                           detection["confidence"], point, map_from_odom.apply(point)))
        return ProjectionResult(epoch, time.nanoseconds, samples)

    def position(self, sample):
        if sample.anchor_id is None and self.keyframes:
            node_id = min(self.keyframes, key=lambda i: abs(self.keyframes[i][0] - sample.stamp))
            stamp, odom_pose = self.keyframes[node_id]
            if abs(stamp - sample.stamp) <= 1_500_000_000:
                sample.anchor_id = node_id
                sample.anchor_point = odom_pose.unapply(sample.odom_point)
        optimized = self.optimized.get(sample.anchor_id)
        return optimized.apply(sample.anchor_point) if optimized else sample.initial_map_point

    def estimate(self, track):
        return np.median([self.position(sample) for sample in track.samples], axis=0)

    def update_tracks(self, stamp, samples):
        self.counters["projected_frames"] += 1
        self.counters["valid_observations"] += len(samples)
        for category, tracks in self.tracks.items():
            self.tracks[category] = [track for track in tracks
                                     if track.count >= self.confirmations
                                     or stamp - track.samples[-1].stamp <= 10_000_000_000]
        grouped = defaultdict(list)
        for sample in samples:
            grouped[sample.category].append(sample)
        for category, group in grouped.items():
            tracks = self.tracks[category]
            assigned = set()
            if tracks:
                points = np.array([self.position(sample) for sample in group])
                centers = np.array([self.estimate(track) for track in tracks])
                distances = np.linalg.norm(points[:, None] - centers[None, :], axis=2)
                feasible = distances <= self.radius
                rows, cols = linear_sum_assignment(np.where(feasible, distances, self.radius * 1000))
                for row, col in zip(rows, cols):
                    if feasible[row, col]:
                        tracks[col].add(group[row])
                        assigned.add(row)
            for row, sample in enumerate(group):
                if row not in assigned:
                    tracks.append(ObjectTrack(self.next_id, sample))
                    self.next_id += 1
        self.dirty = True

    def finish_inference(self, publish_image=True):
        if self.inference_future is None or not self.inference_future.done():
            return
        future, self.inference_future = self.inference_future, None
        try:
            result = future.result()
        except (CvBridgeError, cv2.error, RuntimeError) as exc:
            self.counters["inference_errors"] += 1
            self.dirty = True
            self.get_logger().error(f"Semantic inference failed: {exc}", throttle_duration_sec=5.0)
            return
        if result.epoch != self.epoch:
            return

        self.counters["inferred_frames"] += 1
        if publish_image and result.preview is not None:
            self.image_pub.publish(result.preview)
            self.counters["preview_frames"] += 1
        self.dirty = True

        static = [detection for detection in result.detections
                  if detection["category"] not in DYNAMIC_LABELS]
        if static and result.rgb_stamp > self.last_projected_stamp:
            self.remember(self.map_detections, result.rgb_stamp, static)
            self.queue_projection(result.rgb_stamp)

    def finish_projection(self):
        if self.projection_future is None or not self.projection_future.done():
            return
        future, self.projection_future = self.projection_future, None
        try:
            result = future.result()
        except (CvBridgeError, cv2.error, RuntimeError) as exc:
            self.counters["projection_errors"] += 1
            self.dirty = True
            self.get_logger().error(f"Semantic projection failed: {exc}", throttle_duration_sec=5.0)
            return
        if result.epoch == self.epoch:
            self.update_tracks(result.depth_stamp, result.samples)

    def dispatch_projection(self, now):
        if self.projection_future is not None:
            return
        if self.waiting_projection is None:
            if self.pending_projection is None:
                return
            self.waiting_projection = (self.pending_projection, now + TF_WAIT_S)
            self.pending_projection = None
            self.next_tf_check = now
        if now < self.next_tf_check:
            return

        job, deadline = self.waiting_projection
        stamp, epoch, rgb, depth, detections = job
        time = Time.from_msg(depth.header.stamp)
        try:
            odom_from_camera = self.lookup("odom", OPTICAL, time)
            map_from_odom = self.lookup("map", "odom", time)
        except TransformException as exc:
            if now < deadline:
                self.next_tf_check = min(now + TF_RETRY_S, deadline)
                return
            self.counters["missing_tf"] += 1
            self.dirty = True
            self.get_logger().warning(f"Skipping map projection without TF: {exc}",
                                      throttle_duration_sec=5.0)
        else:
            self.projection_future = self.projection_worker.submit(
                self.project, epoch, rgb, depth, detections, odom_from_camera, map_from_odom,
            )
        self.last_projected_stamp = stamp
        self.waiting_projection = None

    def next_rgb(self, preview):
        raw = self.latest_rgb if preview else None
        paired = self.latest_paired_rgb
        # Prefer a recent complete RGB-D pair so the same inference also feeds the map.
        if paired is not None and stamp_ns(paired.header.stamp) > self.last_inferred_stamp:
            if raw is None or stamp_ns(raw.header.stamp) - stamp_ns(paired.header.stamp) <= 1e9 / self.rate:
                return paired
        if raw is not None and stamp_ns(raw.header.stamp) > self.last_inferred_stamp:
            return raw
        return None

    def tick(self):
        self.finish_inference()
        self.finish_projection()
        now = monotonic()
        if self.inference_future is None and now >= self.next_inference:
            preview = self.image_pub.get_subscription_count() > 0
            rgb = self.next_rgb(preview)
            if rgb is not None:
                self.inference_future = self.inference_worker.submit(self.infer, self.epoch, rgb, preview)
                self.last_inferred_stamp = stamp_ns(rgb.header.stamp)
                period = 1 / self.rate
                self.next_inference = max(self.next_inference + period, now + period - DISPATCH_PERIOD_S)
        self.dispatch_projection(now)
        if self.dirty and now - self.last_publish >= 0.8:
            self.publish_snapshot()
            self.last_publish = now
            self.dirty = False

    def snapshot(self):
        objects = []
        for tracks in self.tracks.values():
            for track in tracks:
                if track.count < self.confirmations:
                    continue
                position = self.estimate(track).round(4).tolist()
                objects.append({
                    "id": track.id, "category": track.category, "map_xyz_m": position,
                    "confidence": round(float(np.mean([sample.score for sample in track.samples])), 4),
                    "observations": track.count,
                    "first_stamp_ns": track.first_stamp, "last_stamp_ns": track.samples[-1].stamp,
                    "keyframe_ids": sorted({sample.anchor_id for sample in track.samples
                                            if sample.anchor_id in self.optimized}),
                })
        return {
            "frame_id": "map", "map_version": self.map_version, "slam_database": self.slam_database,
            "model": MODEL.name, "objects": sorted(objects, key=lambda obj: obj["id"]),
            "stats": dict(self.counters), "slam_keyframes": len(self.keyframes),
        }

    def publish_snapshot(self):
        snapshot = self.snapshot()
        clear = Marker()
        clear.header.frame_id = "map"
        clear.action = Marker.DELETEALL
        markers = [clear]
        for obj in snapshot["objects"]:
            x, y, z = obj["map_xyz_m"]
            for namespace, marker_type, height in (
                ("objects", Marker.SPHERE, z),
                ("labels", Marker.TEXT_VIEW_FACING, z + 0.24),
            ):
                marker = Marker()
                marker.header.frame_id = "map"
                marker.ns, marker.id = namespace, obj["id"]
                marker.type, marker.action = marker_type, Marker.ADD
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, height
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = 0.14
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.5, 0.12, 1.0
                if marker_type == Marker.TEXT_VIEW_FACING:
                    marker.text = f"{obj['category']} #{obj['id']}"
                markers.append(marker)
        self.marker_pub.publish(MarkerArray(markers=markers))
        self.map_pub.publish(String(data=json.dumps(snapshot, ensure_ascii=False)))
        self.save(snapshot)

    def save(self, snapshot):
        if self.output is None:
            return
        temporary = None
        try:
            self.output.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.output.parent, delete=False) as file:
                temporary = Path(file.name)
                json.dump(snapshot, file, ensure_ascii=False, indent=2)
                file.write("\n")
            temporary.replace(self.output)
        except OSError as exc:
            self.get_logger().error(f"Could not save semantic map: {exc}", throttle_duration_sec=5.0)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)

    def save_png(self, snapshot):
        if self.output is None:
            return
        grid = self.latest_grid
        if grid is None:
            self.get_logger().warning("No occupancy grid was received; semantic PNG unavailable.")
            return
        info = grid.info
        cells = np.asarray(grid.data).reshape(info.height, info.width)
        known = cells >= 0
        gray = np.full(cells.shape, 205, dtype=np.uint8)
        gray[known] = np.rint((100 - cells[known].astype(float)) * 2.54).astype(np.uint8)
        location, orientation = info.origin.position, info.origin.orientation
        try:
            yaw = Rotation.from_quat([orientation.x, orientation.y, orientation.z, orientation.w]).as_euler("xyz")[2]
            png = self.output.with_suffix(".png")
            trajectory = [pose.position[:2] for _, pose in sorted(self.optimized.items())]
            save_overlay(png, gray[::-1], info.resolution, (location.x, location.y, yaw),
                         snapshot["objects"], trajectory)
            self.get_logger().info(f"Saved semantic overlay to {png}")
        except (OSError, ValueError, cv2.error) as exc:
            self.get_logger().error(f"Could not save semantic overlay: {exc}")

    def close(self):
        self.timer.cancel()
        self.inference_worker.shutdown(wait=True)
        self.projection_worker.shutdown(wait=True)
        try:
            self.finish_inference(publish_image=False)
            self.finish_projection()
            snapshot = self.snapshot()
            self.save(snapshot)
            self.save_png(snapshot)
        finally:
            self.detector.__exit__(None, None, None)


def main():
    verify_installation()
    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)

    try:
        node = SemanticMap()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        try:
            if node is not None:
                try:
                    node.close()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
