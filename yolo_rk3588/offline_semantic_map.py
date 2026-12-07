#!/usr/bin/env python3
"""Project detections from a ROS 2 SQLite bag into its original SLAM map."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from contextlib import closing
from dataclasses import dataclass
from hashlib import sha256
from itertools import groupby
import json
from pathlib import Path
import shutil
import sqlite3
import struct
import subprocess
from tempfile import TemporaryDirectory

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from ruamel.yaml import YAML
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
import torch

from yolov8n_rknn import MODEL, Yolov8n, verify_installation

COLOR = "/camera/color/image_raw"
DEPTH = "/camera/depth/image_raw"
INFO = "/camera/color/camera_info"
OPTICAL = "camera_color_optical_frame"
DYNAMIC_LABELS = {"person", "cat", "dog"}
MIN_DEPTH_M, MAX_DEPTH_M = 0.4, 4.0


def readonly(path):
    return sqlite3.connect(f"{path.resolve().as_uri()}?mode=ro", uri=True)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rasters(db, topic_id):
    # ROS 2 Image begins with a CDR encapsulation and the header's Time fields.
    # Index the image timestamps without retaining the RGB-D payloads in RAM.
    rows = db.execute("SELECT id, substr(data,1,12) FROM messages WHERE topic_id=?", (topic_id,))
    indexed = []
    for message_id, header in rows:
        if header[:2] not in (b"\x00\x00", b"\x00\x01"):
            raise ValueError("Expected CDR-encapsulated sensor_msgs/Image")
        sec, nsec = struct.unpack_from("<iI" if header[1] else ">iI", header, 4)
        indexed.append((sec * 1_000_000_000 + nsec, message_id))
    return sorted(indexed)


def pair_images(rgb_rows, depth_rows, slop_ns):
    depth_times = [item[0] for item in depth_rows]
    start = 0
    for rgb_stamp, rgb_id in rgb_rows:
        index = bisect_left(depth_times, rgb_stamp, lo=start)
        candidates = [i for i in (index - 1, index) if start <= i < len(depth_rows)]
        if not candidates:
            continue
        closest = min(candidates, key=lambda i: abs(depth_times[i] - rgb_stamp))
        if abs(depth_times[closest] - rgb_stamp) <= slop_ns:
            depth_stamp, depth_id = depth_rows[closest]
            yield rgb_stamp, rgb_id, depth_stamp, depth_id
            start = closest + 1


def recorded_tf(db, topics):
    start, end = db.execute("SELECT min(timestamp),max(timestamp) FROM messages").fetchone()
    buffer = Buffer(cache_time=Duration(seconds=(end - start) / 1e9 + 30))
    static = {}
    for name in ("/tf_static", "/tf"):
        for (payload,) in db.execute(
            "SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics[name],)
        ):
            for tf in deserialize_message(payload, TFMessage).transforms:
                if name == "/tf_static":
                    static[tf.child_frame_id] = tf
                    buffer.set_transform_static(tf, "recorded")
                else:
                    if tf.child_frame_id == "odom":
                        raise ValueError("This offline method requires the bag's original static map -> odom.")
                    buffer.set_transform(tf, "recorded")
    map_odom = static.get("odom")
    if map_odom is None or map_odom.header.frame_id != "map":
        raise ValueError("This bag has no recorded map -> odom transform on /tf_static.")
    rotation, translation = pose(map_odom)
    if not np.allclose(rotation.as_matrix(), np.eye(3)) or not np.allclose(translation, 0):
        raise ValueError("This baseline requires the recorded identity map -> odom.")
    return buffer


def pose(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return Rotation.from_quat([q.x, q.y, q.z, q.w]), np.array([t.x, t.y, t.z])


def check_slam_alignment(slam_db, transforms):
    position_errors, angle_errors = [], []
    with closing(readonly(slam_db)) as db:
        params, = db.execute("SELECT parameters FROM Info ORDER BY rowid DESC LIMIT 1").fetchone()
        if "Optimizer/Iterations:0" not in params.split(";"):
            raise ValueError("The RTAB-Map database must use its original unoptimized odometry poses.")
        for stamp, raw in db.execute("SELECT stamp, pose FROM Node WHERE pose IS NOT NULL"):
            if not stamp or len(raw) != 48:
                continue
            try:
                tf = transforms.lookup_transform("map", "base_link", Time(nanoseconds=round(stamp * 1e9)))
            except TransformException:
                continue
            rotation, position = pose(tf)
            saved = np.frombuffer(raw, dtype="<f4").reshape(3, 4)
            position_errors.append(float(np.linalg.norm(saved[:, 3] - position)))
            angle_errors.append(float((rotation.inv() * Rotation.from_matrix(saved[:, :3])).magnitude()))
    if len(position_errors) < 10 or np.percentile(position_errors, 95) > 0.10:
        raise ValueError("Saved SLAM poses do not match the recorded trajectory.")
    if np.percentile(angle_errors, 95) > np.deg2rad(5):
        raise ValueError("Saved SLAM headings do not match the recorded TF.")
    return {
        "matched_slam_poses": len(position_errors),
        "position_error_median_m": round(float(np.median(position_errors)), 5),
        "position_error_p95_m": round(float(np.percentile(position_errors, 95)), 5),
        "heading_error_p95_deg": round(float(np.rad2deg(np.percentile(angle_errors, 95))), 4),
    }


def object_point(box, depth, camera):
    x1, y1, x2, y2 = box
    # Sample the inner 70% of the box and give the middle more influence.
    if x2 - x1 < 6 or y2 - y1 < 6:
        return None
    u, v = np.meshgrid(
        np.rint(np.linspace(x1 + 0.15 * (x2 - x1), x2 - 0.15 * (x2 - x1), 25)).astype(int),
        np.rint(np.linspace(y1 + 0.15 * (y2 - y1), y2 - 0.15 * (y2 - y1), 25)).astype(int),
    )
    u = np.clip(u, 0, depth.shape[1] - 1)
    v = np.clip(v, 0, depth.shape[0] - 1)
    z = depth[v, u].astype(float) * 0.001
    center_x, center_y = (x1 + x2) / 2, (y1 + y2) / 2
    radius = ((u - center_x) / (x2 - x1)) ** 2 + ((v - center_y) / (y2 - y1)) ** 2
    valid = (MIN_DEPTH_M <= z) & (z <= MAX_DEPTH_M)
    if np.count_nonzero(valid) < 30:
        return None
    u, v, z, radius = u[valid], v[valid], z[valid], radius[valid]
    bins = np.floor(z / 0.06).astype(int)
    counts = np.bincount(bins, weights=np.exp(-20 * radius))
    support = np.convolve(counts, np.ones(3), mode="same")
    peaks = np.flatnonzero((support >= 0.55 * support.max()) &
                          (support >= np.r_[0, support[:-1]]) &
                          (support >= np.r_[support[1:], 0]))
    seed = (peaks[0] + 0.5) * 0.06
    keep = abs(z - seed) <= max(0.09, 0.04 * seed)
    if np.count_nonzero(keep) < 20:
        return None
    pixels = np.column_stack((u[keep], v[keep])).astype(np.float64)
    rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), camera[0], camera[1]).reshape(-1, 2)
    depths = z[keep]
    points = np.column_stack((rays * depths[:, None], depths))
    median = np.median(points, axis=0)
    return median, len(depths), float(np.median(abs(depths - median[2])))


def collect(db, topics, transforms, detector, args):
    bridge = CvBridge()
    rgb_rows = rasters(db, topics[COLOR])
    depth_rows = rasters(db, topics[DEPTH])
    camera_info = {}
    for (raw,) in db.execute("SELECT data FROM messages WHERE topic_id=?", (topics[INFO],)):
        info = deserialize_message(raw, CameraInfo)
        if info.k[0] > 0 and info.k[4] > 0 and info.distortion_model == "plumb_bob":
            camera_info[stamp_ns(info.header.stamp)] = info
    if not rgb_rows or not depth_rows or not camera_info:
        raise ValueError("The bag has no usable RGB, depth, or color calibration.")
    counts = Counter(rgb_images=len(rgb_rows), depth_images=len(depth_rows))
    pairs = list(pair_images(rgb_rows, depth_rows, round(args.sync_ms * 1e6)))
    counts["timestamp_pairs"] = len(pairs)
    skews, observations, camera_path = [], [], []
    for rgb_stamp, rgb_id, depth_stamp, depth_id in pairs:
        info = camera_info.get(rgb_stamp)
        if info is None:
            counts["camera_info_missing"] += 1
            continue
        try:
            transform = transforms.lookup_transform("map", OPTICAL, Time(nanoseconds=depth_stamp))
        except TransformException:
            counts["tf_missing"] += 1
            continue
        images = []
        for message_id in (rgb_id, depth_id):
            data, = db.execute("SELECT data FROM messages WHERE id=?", (message_id,)).fetchone()
            images.append(deserialize_message(data, Image))
        color, depth = images
        if (color.header.frame_id != OPTICAL or depth.header.frame_id != OPTICAL
                or info.header.frame_id != OPTICAL or depth.encoding != "16UC1"
                or (color.width, color.height) != (depth.width, depth.height)
                or (color.width, color.height) != (info.width, info.height)):
            counts["unaligned_images"] += 1
            continue
        rotation, translation = pose(transform)
        camera_path.append(translation[:2].tolist())
        image = bridge.imgmsg_to_cv2(color, desired_encoding="bgr8")
        depth_mm = bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
        calibration = np.asarray(info.k).reshape(3, 3), np.asarray(info.d)
        detections, _ = detector.detect(image)
        counts["processed_pairs"] += 1
        counts["raw_detections"] += len(detections)
        skew = abs(rgb_stamp - depth_stamp) / 1e6
        skews.append(skew)
        if counts["processed_pairs"] % 100 == 0:
            print(f"Processed {counts['processed_pairs']}/{len(pairs)} RGB-D pairs", flush=True)
        for detection in detections:
            if detection["confidence"] < args.min_score:
                counts["score_rejected"] += 1
                continue
            projected = object_point(detection["bbox_xyxy"], depth_mm, calibration)
            if projected is None:
                counts["depth_rejected"] += 1
                continue
            point, pixels, mad = projected
            xyz_map = rotation.apply(point) + translation
            observations.append({
                **detection,
                "rgb_stamp_ns": rgb_stamp,
                "depth_stamp_ns": depth_stamp,
                "sync_skew_ms": round(skew, 3),
                "optical_xyz_m": point.round(4).tolist(),
                "map_xyz_m": xyz_map.round(4).tolist(),
                "camera_map_xyz_m": translation.round(4).tolist(),
                "depth_samples": pixels,
                "depth_mad_m": round(mad, 4),
            })
    if not skews:
        raise ValueError("No aligned RGB-D pairs with both calibration and recorded TF.")
    counts["projected_detections"] = len(observations)
    sync = {"median_ms": round(float(np.median(skews)), 3), "max_ms": round(max(skews), 3)}
    return observations, camera_path, dict(counts), sync


@dataclass
class Track:
    samples: list
    xyz: np.ndarray

    def add(self, observation):
        self.samples.append(observation)
        self.xyz = np.median([item["map_xyz_m"] for item in self.samples], axis=0)


def merge(observations, args):
    tracks = defaultdict(list)
    for _, frame in groupby(observations, key=lambda observation: observation["rgb_stamp_ns"]):
        by_category = defaultdict(list)
        for observation in frame:
            if observation["category"] in DYNAMIC_LABELS:
                observation["status"] = "dynamic_class"
            else:
                by_category[observation["category"]].append(observation)

        for category, samples in by_category.items():
            group = tracks[category]
            matched = set()
            if group:
                points = np.asarray([item["map_xyz_m"] for item in samples])
                centers = np.asarray([track.xyz for track in group])
                distances = np.linalg.norm(points[:, None] - centers[None, :], axis=2)
                feasible = distances <= args.merge_radius
                costs = np.where(feasible, distances, 1000 * args.merge_radius)
                rows, cols = linear_sum_assignment(costs)
                for row, col in zip(rows, cols):
                    if feasible[row, col]:
                        group[col].add(samples[row])
                        matched.add(row)
            for row, sample in enumerate(samples):
                if row not in matched:
                    group.append(Track([sample], np.array(sample["map_xyz_m"])))
    objects, candidates = [], []
    for category, group in sorted(tracks.items()):
        for track in group:
            first, last = track.samples[0], track.samples[-1]
            span = (last["rgb_stamp_ns"] - first["rgb_stamp_ns"]) / 1e9
            moved = np.linalg.norm(np.ptp([o["camera_map_xyz_m"][:2] for o in track.samples], axis=0))
            stable = len(track.samples) >= args.min_observations and span >= args.min_span and moved >= 0.15
            entry = {
                "category": category,
                "class_id": first["class_id"],
                "map_xyz_m": track.xyz.round(4).tolist(),
                "score_mean": round(float(np.mean([o["confidence"] for o in track.samples])), 4),
                "observations": len(track.samples),
                "observed_span_s": round(span, 3),
                "camera_span_xy_m": round(float(moved), 3),
                "first_stamp_ns": first["rgb_stamp_ns"],
                "last_stamp_ns": last["rgb_stamp_ns"],
                "position_spread_p90_m": round(float(np.percentile(
                    np.linalg.norm(np.asarray([o["map_xyz_m"] for o in track.samples]) - track.xyz, axis=1),
                    90)), 3),
            }
            destination = objects if stable else candidates
            entry["id"] = f"{'object' if stable else 'candidate'}_{len(destination) + 1:03d}"
            destination.append(entry)
            for observation in track.samples:
                observation["object_id"] = entry["id"]
                observation["status"] = "aggregated" if stable else "candidate"
    return objects, candidates


def export_grid(slam_db, output):
    # RTAB-Map may write SQLite bookkeeping, so export from a temporary copy.
    with TemporaryDirectory() as temporary:
        copy = shutil.copyfile(slam_db, Path(temporary) / "slam.db")
        subprocess.run(
            ["rtabmap-export", "--map", "--opt", "3", "--output", "slam_grid",
             "--output_dir", str(output), str(copy)], check=True,
        )
    metadata = YAML(typ="safe").load((output / "slam_grid.yaml").read_text())
    if abs(float(metadata["origin"][2])) > 1e-9:
        raise ValueError("Expected an axis-aligned map exported by RTAB-Map.")
    return metadata


def make_overlay(output, grid, objects, path):
    image = cv2.imread(str(output / grid["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("Unable to read exported occupancy grid.")
    origin_x, origin_y = grid["origin"][:2]
    scale = max(1, 600 // max(image.shape))
    view = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
    map_h, map_w = view.shape[:2]

    def pixel(point):
        x = (point[0] - origin_x) / grid["resolution"]
        y = (point[1] - origin_y) / grid["resolution"]
        return int(np.floor(x * scale)), map_h - 1 - int(np.floor(y * scale))

    trail = np.array([pixel(xy) for xy in path], dtype=np.int32)
    cv2.polylines(view, [trail], False, (155, 105, 26), 2, cv2.LINE_AA)
    markers = []
    for obj in objects:
        at = pixel(obj["map_xyz_m"])
        obj["inside_grid"] = 0 <= at[0] < map_w and 0 <= at[1] < map_h
        if obj["inside_grid"]:
            markers.append((at, obj["id"][-3:]))

    # Place labels outside nearby markers and connect each label to its own dot.
    font = cv2.FONT_HERSHEY_SIMPLEX
    offsets = [(8, -8), (-28, -8), (8, 20), (-28, 20), (26, 1), (-46, 1),
               (20, -25), (-38, -25), (20, 36), (-38, 36), (6, -40), (5, 51)]
    boxes = [(x - 7, y - 7, x + 7, y + 7) for (x, y), _ in markers]
    labels = []
    for (x, y), label in markers:
        (w, h), _ = cv2.getTextSize(label, font, .40, 1)
        for dx, dy in offsets:
            tx, ty = x + dx, y + dy
            left, top, right, bottom = tx - 2, ty - h - 2, tx + w + 2, ty + 4
            if not (0 <= left < right < map_w and 0 <= top < bottom < map_h):
                continue
            if any(left < r and right > l and top < b and bottom > t for l, t, r, b in boxes):
                continue
            boxes.append((left, top, right, bottom))
            labels.append((label, (tx, ty)))
            tip = (max(left, min(right, x)), max(top, min(bottom, y)))
            cv2.line(view, (x, y), tip, (13, 104, 222), 1, cv2.LINE_AA)
            break

    for at, _ in markers:
        cv2.circle(view, at, 6, (255, 255, 255), -1)
        cv2.circle(view, at, 4, (13, 104, 222), -1)
    for label, anchor in labels:
        cv2.putText(view, label, anchor, font, .40, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(view, label, anchor, font, .40, (16, 42, 95), 1, cv2.LINE_AA)

    canvas = np.full((max(map_h + 60, 160 + 23 * len(objects)), map_w + 420, 3), 248, dtype=np.uint8)
    canvas[42:42 + map_h, 14:14 + map_w] = view

    def text(label, x, y, size=.49, color=(43, 45, 48)):
        cv2.putText(canvas, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)

    text("SENSE  |  Offline semantic map", 14, 27, .67)
    left = map_w + 33
    text(f"Frame: map    Resolution: {grid['resolution']:.2f} m/cell", left, 67)
    text(f"Grid origin: ({origin_x:.2f}, {origin_y:.2f}) m", left, 91)
    text("Blue: camera trajectory", left, 115, color=(155, 105, 26))
    text("Orange: multi-view object candidates", left, 139, color=(13,104,222))
    for i, obj in enumerate(objects):
        x, y = obj["map_xyz_m"][:2]
        status = "" if obj["inside_grid"] else " outside"
        text(f"{obj['id'][-3:]}  {obj['category']}  ({x:.2f}, {y:.2f}) m"
             f"  n={obj['observations']}{status}", left, 166 + i * 23, .44)
    if not cv2.imwrite(str(output / "semantic_map.png"), canvas):
        raise OSError("Could not save the semantic map image.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="ROS 2 rosbag DB3 file")
    parser.add_argument("--slam-db", required=True, type=Path, help="RTAB-Map database from the same run")
    parser.add_argument("--output", required=True, type=Path, help="new export directory")
    parser.add_argument("--sync-ms", type=float, default=20)
    parser.add_argument("--min-score", type=float, default=.40)
    parser.add_argument("--merge-radius", type=float, default=.20, help="radius in meters")
    parser.add_argument("--min-observations", type=int, default=3)
    parser.add_argument("--min-span", type=float, default=1.0, help="minimum observation span in seconds")
    args = parser.parse_args()
    if (not args.bag.is_file() or not args.slam_db.is_file() or args.output.exists()
            or not 0 < args.sync_ms <= 100 or not 0 <= args.min_score <= 1
            or not args.merge_radius > 0 or args.min_observations < 2 or not args.min_span >= 0):
        parser.error("Supply two existing databases, a new output directory and valid thresholds.")
    verify_installation()
    cv2.setNumThreads(1)
    torch.set_num_threads(1)
    output = args.output.resolve()

    with closing(readonly(args.bag)) as bag:
        topics = dict(bag.execute("SELECT name,id FROM topics"))
        required = {COLOR, DEPTH, INFO, "/tf", "/tf_static"}
        if required - topics.keys():
            raise ValueError(f"Required bag topics missing: {required - topics.keys()}")
        transforms = recorded_tf(bag, topics)
        alignment = check_slam_alignment(args.slam_db, transforms)
        print(f"SLAM alignment: {alignment}", flush=True)
        with Yolov8n() as detector:
            observations, trail, counts, sync = collect(bag, topics, transforms, detector, args)
    objects, candidates = merge(observations, args)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".semantic-build-", dir=output.parent) as temporary:
        staging = Path(temporary)
        grid = export_grid(args.slam_db, staging)
        make_overlay(staging, grid, objects, trail)
        with (staging / "observations.jsonl").open("w", encoding="utf-8") as report:
            for observation in observations:
                report.write(json.dumps(observation, ensure_ascii=False) + "\n")
        summary = {
            "frame_id": "map",
            "map_version": sha256(args.slam_db.read_bytes()).hexdigest()[:16],
            "bag": str(args.bag.resolve()),
            "slam_database": str(args.slam_db.resolve()),
            "model": MODEL.name,
            "grid": grid,
            "alignment": alignment,
            "pair_counts": counts,
            "sync": sync,
            "params": {
                "max_sync_skew_ms": args.sync_ms,
                "min_score": args.min_score,
                "merge_radius_m": args.merge_radius,
                "min_observations": args.min_observations,
                "min_span_s": args.min_span,
                "min_camera_span_xy_m": 0.15,
            },
            "dynamic_labels": sorted(DYNAMIC_LABELS),
            "semantic_labels": "YOLOv8n predictions",
            "objects": objects,
            "unconfirmed_candidates": candidates,
        }
        (staging / "semantic_map.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        staging.rename(output)
    print(f"Saved {len(objects)} multi-view objects, {len(candidates)} candidates and "
          f"{len(observations)} projected observations to {output}", flush=True)
    print(f"Detection counts: {counts} | sync: {sync}", flush=True)


if __name__ == "__main__":
    main()
