"""Render semantic object coordinates over a SLAM occupancy grid."""

import argparse
from contextlib import closing
import json
from math import cos, sin
from pathlib import Path
import shutil
import sqlite3
import subprocess
from tempfile import TemporaryDirectory

import cv2
import numpy as np


def save_overlay(path, image, resolution, origin, objects, trajectory=(), *, title="SENSE  |  Semantic map"):
    if image is None or not image.size or resolution <= 0:
        raise ValueError("Invalid occupancy grid")
    origin_x, origin_y, yaw = origin
    sine, cosine = sin(yaw), cos(yaw)
    scale = max(1, min(6, 680 // max(image.shape)))
    view = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
    map_h, map_w = view.shape[:2]

    def pixel(point):
        dx, dy = point[0] - origin_x, point[1] - origin_y
        x = (cosine * dx + sine * dy) / resolution
        y = (-sine * dx + cosine * dy) / resolution
        return int(np.floor(x * scale)), map_h - 1 - int(np.floor(y * scale))

    trail_color = (179, 98, 22)
    start_color = (69, 137, 17)
    if len(trajectory) > 1:
        trail = np.array([pixel(xy) for xy in trajectory], dtype=np.int32)
        cv2.polylines(view, [trail], False, trail_color, 2, cv2.LINE_AA)
    start = pixel(trajectory[0]) if len(trajectory) else None
    markers = []
    inside_grid = []
    for obj in objects:
        at = pixel(obj["map_xyz_m"])
        inside = 0 <= at[0] < map_w and 0 <= at[1] < map_h
        inside_grid.append(inside)
        if inside:
            markers.append((at, str(obj["id"]).removeprefix("object_")))

    # Place labels outside nearby markers and connect each label to its own dot.
    font = cv2.FONT_HERSHEY_SIMPLEX
    offsets = [(8, -8), (-28, -8), (8, 20), (-28, 20), (26, 1), (-46, 1),
               (20, -25), (-38, -25), (20, 36), (-38, 36), (6, -40), (5, 51)]
    boxes = [(x - 7, y - 7, x + 7, y + 7) for (x, y), _ in markers]
    if start is not None and 0 <= start[0] < map_w and 0 <= start[1] < map_h:
        x, y = start
        cv2.circle(view, start, 8, (255, 255, 255), -1)
        cv2.circle(view, start, 6, start_color, -1)
        sx, sy = min(x + 11, map_w - 51), max(y - 7, 14)
        boxes.append((sx - 2, sy - 12, sx + 51, sy + 4))
        cv2.putText(view, "START", (sx, sy), font, .44, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(view, "START", (sx, sy), font, .44, start_color, 1, cv2.LINE_AA)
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

    canvas = np.full((max(map_h + 60, 195 + 23 * len(objects)), map_w + 420, 3), 248, dtype=np.uint8)
    canvas[42:42 + map_h, 14:14 + map_w] = view

    def text(label, x, y, size=.49, color=(43, 45, 48)):
        cv2.putText(canvas, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)

    text(title, 14, 27, .67)
    left = map_w + 33
    text(f"Frame: map    Resolution: {resolution:.2f} m/cell", left, 67)
    text(f"Grid origin: ({origin_x:.2f}, {origin_y:.2f}) m", left, 91)
    if len(trajectory):
        x, y = (round(float(value), 2) + 0.0 for value in trajectory[0][:2])
        text(f"Green: start ({x:.2f}, {y:.2f}) m", left, 115, color=start_color)
    if len(trajectory) > 1:
        text("Blue: robot trajectory", left, 139, color=trail_color)
    text("Orange: semantic objects", left, 163, color=(13, 104, 222))
    for i, obj in enumerate(objects):
        x, y = obj["map_xyz_m"][:2]
        status = "" if inside_grid[i] else " outside"
        identifier = str(obj["id"]).removeprefix("object_")
        text(f"#{identifier}  {obj['category']}  ({x:.2f}, {y:.2f}) m"
             f"  n={obj['observations']}{status}", left, 190 + i * 23, .44)
    with TemporaryDirectory(prefix=".semantic-overlay-", dir=path.parent) as directory:
        temporary = Path(directory) / path.name
        if not cv2.imwrite(str(temporary), canvas):
            raise OSError("Could not save the semantic map image")
        temporary.replace(path)
    return inside_grid



def export_saved_run(folder):
    """Redraw a completed run from its saved RTAB-Map occupancy grid and semantic JSON."""
    from ruamel.yaml import YAML

    report = folder / "semantic_map.json"
    snapshot = json.loads(report.read_text(encoding="utf-8"))
    if snapshot["frame_id"] != "map":
        raise ValueError("Expected semantic coordinates in map")
    recorded_db = Path(snapshot["slam_database"])
    local_db = folder / recorded_db.name
    source = local_db if local_db.is_file() else recorded_db
    if not source.is_file():
        raise FileNotFoundError(f"Missing RTAB-Map database: {source}")
    with closing(sqlite3.connect(source.resolve().as_uri() + "?mode=ro", uri=True)) as db:
        if not db.execute("SELECT length(opt_map) FROM Admin").fetchone()[0]:
            raise ValueError("This RTAB-Map database does not contain a saved optimized grid")

    with TemporaryDirectory(prefix="sense-grid-") as directory:
        work = Path(directory)
        database = shutil.copyfile(source, work / "slam.db")
        subprocess.run(
            ["rtabmap-export", "--map", "--poses", "--poses_format", "11", "--opt", "2",
             "--output", "grid", "--output_dir", str(work), str(database)], check=True,
        )
        metadata = YAML(typ="safe").load((work / "grid.yaml").read_text(encoding="utf-8"))
        gray = cv2.imread(str(work / metadata["image"]), cv2.IMREAD_GRAYSCALE)
        poses = np.loadtxt(work / "grid_poses.txt", ndmin=2)
        robot_poses = sorted((row[0], int(row[8]), row[1:3]) for row in poses if row[8] > 0)
        if not robot_poses:
            raise ValueError("No robot poses were exported from the optimized graph")
        trajectory = [xy for _, _, xy in robot_poses]
        destination = folder / "semantic_map.png"
        contains = save_overlay(destination, gray, metadata["resolution"], metadata["origin"],
                                snapshot["objects"], trajectory)
        print(f"Saved {destination} ({sum(contains)}/{len(contains)} objects, "
              f"{len(trajectory)} robot poses, start={trajectory[0].tolist()})")
        return destination


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="completed SLAM run directory")
    export_saved_run(parser.parse_args().run_dir.resolve())
