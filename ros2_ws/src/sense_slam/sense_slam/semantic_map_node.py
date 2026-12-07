#!/usr/bin/env python3
"""Build a live semantic layer from the Astra RGB-D topics and RTAB-Map."""

from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import monotonic

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import MapData
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import torch
from visualization_msgs.msg import Marker, MarkerArray

from semantic_geometry import DYNAMIC_LABELS, OPTICAL, object_point
from yolov8n_rknn import MODEL, Yolov8n, verify_installation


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
        self.graph_sub = self.create_subscription(MapData, "/mapData", self.on_graph, 1)
        self.rgb = message_filters.Subscriber(self, Image, "/camera/color/image_raw",
                                              qos_profile=qos_profile_sensor_data)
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

        self.latest = self.future = None
        self.last_submit = -1e9
        self.last_source_stamp = -1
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
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="rknn")
        self.tick_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.tick, clock=self.tick_clock)
        self.get_logger().info(f"Ready, RKNN {self.detector.runtime_version}; output={self.output}")

    def on_frame(self, rgb, depth):
        if (rgb.header.frame_id != OPTICAL or depth.header.frame_id != OPTICAL
                or rgb.info.header.frame_id != OPTICAL or depth.encoding != "16UC1"
                or (rgb.image.width, rgb.image.height) != (depth.width, depth.height)
                or (rgb.info.width, rgb.info.height) != (depth.width, depth.height)
                or rgb.info.distortion_model != "plumb_bob"
                or rgb.info.k[0] <= 0 or rgb.info.k[4] <= 0 or stamp_ns(depth.header.stamp) <= 0):
            self.counters["invalid_rgbd"] += 1
            return
        stamp = stamp_ns(rgb.header.stamp)
        if stamp < self.last_source_stamp - 1_000_000_000:
            self.epoch += 1
            self.tracks.clear()
            self.keyframes.clear()
            self.optimized.clear()
            self.counters.clear()
            self.next_id = 1
            self.dirty = True
        self.last_source_stamp = stamp
        self.latest = (self.epoch, rgb, depth)
        self.counters["paired_frames"] += 1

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
        transform = self.tf.lookup_transform(target, source, time, timeout=Duration(seconds=0.18))
        return Rigid.from_parts(transform.transform.translation, transform.transform.rotation)

    def infer(self, epoch, rgb, depth):
        time = Time.from_msg(depth.header.stamp)
        odom_from_camera = self.lookup("odom", OPTICAL, time)
        map_from_odom = self.lookup("map", "odom", time)
        image = self.bridge.imgmsg_to_cv2(rgb.image, desired_encoding="bgr8")
        depth_mm = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
        camera = np.asarray(rgb.info.k).reshape(3, 3), np.asarray(rgb.info.d)
        detections, _ = self.detector.detect(image)
        samples = []
        for detection in detections:
            label = detection["category"]
            if label in DYNAMIC_LABELS or detection["confidence"] < self.score:
                continue
            projected = object_point(detection["bbox_xyxy"], depth_mm, camera)
            if projected is not None:
                point = odom_from_camera.apply(projected[0])
                samples.append(Observation(time.nanoseconds, label, detection["confidence"],
                                           point, map_from_odom.apply(point)))
        return epoch, time.nanoseconds, samples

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
        self.counters["inferred_frames"] += 1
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

    def tick(self):
        if self.future and self.future.done():
            try:
                epoch, stamp, samples = self.future.result()
                if epoch == self.epoch:
                    self.update_tracks(stamp, samples)
            except TransformException as exc:
                self.counters["missing_tf"] += 1
                self.get_logger().warning(f"Skipping frame without TF: {exc}", throttle_duration_sec=5.0)
            except (CvBridgeError, cv2.error, RuntimeError) as exc:
                self.counters["inference_errors"] += 1
                self.get_logger().error(f"Semantic inference failed: {exc}", throttle_duration_sec=5.0)
            self.future = None
        now = monotonic()
        if self.latest and self.future is None and now - self.last_submit >= 1 / self.rate:
            self.future = self.worker.submit(self.infer, *self.latest)
            self.latest = None
            self.last_submit = now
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

    def close(self):
        self.timer.cancel()
        self.worker.shutdown(wait=True, cancel_futures=True)
        self.save(self.snapshot())
        self.detector.__exit__(None, None, None)


def main():
    verify_installation()
    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    rclpy.init()
    node = None
    try:
        node = SemanticMap()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
