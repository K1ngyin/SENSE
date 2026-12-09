"""Export the saved optimized grid of a closed, local RTAB-Map run."""

import argparse
from contextlib import closing
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import sqlite3
import struct
import tempfile
import zlib


# The workbench MapFeed accepts at most 1M cells and 4096 cells per axis.
MAX_CELLS = 1024 * 1024
MAX_SIDE = 4096
MAX_BLOB = MAX_CELLS + 4096  # includes compression overhead and the trailer
RUN_ID = re.compile(r"\d{8}_\d{6}_\d{6}")
STAMP = re.compile(r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d{1,9})?(?:Z|[+-](?:[01]\d|2[0-3]):[0-5]\d)")


def _grid_cells(blob):
    # RTAB-Map Compression.cpp::compressData2 appends rows/cols/cv::Mat type
    # to the zlib stream using native int32; the target RK3588 is little-endian.
    if not isinstance(blob, bytes) or not 12 < len(blob) <= MAX_BLOB:
        raise ValueError("数据库没有已保存的优化栅格，或其大小超出工作台限制。")
    height, width, cv_type = struct.unpack_from("<iii", blob, len(blob) - 12)
    cells = width * height
    if cv_type != 1:  # serialized CV_8SC1 (one channel, signed bytes)
        raise ValueError("不支持的栅格类型，需要有符号单通道 CV_8SC1。")
    if not (0 < height <= MAX_SIDE and 0 < width <= MAX_SIDE and cells <= MAX_CELLS):
        raise ValueError("栅格尺寸超出工作台范围。")
    inflater = zlib.decompressobj()
    try:
        raw = inflater.decompress(blob[:-12], cells + 1)
    except zlib.error as exc:
        raise ValueError("优化栅格解压失败。") from exc
    if len(raw) != cells or not inflater.eof or inflater.unused_data or inflater.unconsumed_tail:
        raise ValueError("栅格数据长度与矩阵尺寸不符，或包含多余数据。")
    data = list(memoryview(raw).cast("b"))
    if min(data) < -1 or max(data) > 100:
        raise ValueError("栅格包含超出 -1 至 100 的占据值。")
    return width, height, data


def _run_db(folder):
    source = folder / "semantic_map.json"
    if source.resolve().parent != folder or not source.is_file():
        raise ValueError("请提供含 semantic_map.json 的本地运行目录。")
    with source.open("rb") as stream:
        raw = stream.read(4 * 1024 * 1024 + 1)
    if len(raw) > 4 * 1024 * 1024:
        raise ValueError("语义快照过大。")
    record = json.loads(raw)
    if not isinstance(record, dict) or record.get("frame_id") != "map":
        raise ValueError("语义快照需使用 map 坐标系。")
    version, recorded_path = record.get("map_version"), record.get("slam_database")
    if (not isinstance(version, str) or not 1 <= len(version) <= 128
            or version != version.strip() or not version.isprintable()):
        raise ValueError("语义快照缺少有效地图版本。")
    if not isinstance(recorded_path, str) or not recorded_path or not recorded_path.isprintable():
        raise ValueError("语义快照没有记录 slam_database。")
    recorded = PurePosixPath(recorded_path.replace("\\", "/"))
    if recorded.suffix.lower() != ".db" or ".." in recorded.parts or ":" in recorded.name:
        raise ValueError("语义快照记录的数据库文件名无效。")
    # Only the recorded basename in the chosen local copy is used. Do not
    # follow an absolute board path or pick the first glob match.
    db = folder / recorded.name
    if not db.is_file() or db.resolve().parent != folder:
        raise ValueError(f"运行目录缺少对应的数据库文件 {recorded.name}。")
    for run_id in (folder.name, recorded.parent.name, recorded.stem.removeprefix("sense_slam_")):
        if RUN_ID.fullmatch(run_id) and run_id != version:
            raise ValueError("语义地图版本与运行目录或数据库编号不符。")
    return version, db


def _snapshot_state(db):
    if any(Path(str(db) + suffix).exists() for suffix in ("-wal", "-shm", "-journal")):
        raise ValueError("检测到数据库日志文件，请在建图正常结束后复制完整运行目录。")
    stat = db.stat()
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns


def _grid_stamp(db, stamp):
    if stamp is not None:
        if not isinstance(stamp, str) or not STAMP.fullmatch(stamp):
            raise ValueError("--stamp 需要带时区的 ROS 采集时间，例如 2026-12-09T13:55:00+08:00。")
        # Validate calendar fields but keep the caller's nanosecond precision.
        datetime.fromisoformat(re.sub(r"(\.\d{6})\d+", r"\1", stamp).replace("Z", "+00:00"))
        return stamp
    row = db.execute("SELECT stamp FROM Node WHERE id > 0 ORDER BY id DESC LIMIT 1").fetchone()
    if row and type(row[0]) in (float, int) and math.isfinite(row[0]) and row[0] > 0:
        try:
            return datetime.fromtimestamp(row[0], timezone.utc).isoformat()
        except (OSError, OverflowError, ValueError):
            pass
    raise ValueError("末个关键帧没有有效采集时间，请通过 --stamp 提供该次运行的 ROS 时间。")


def load_grid(run_folder, stamp=None):
    """Read a closed copy. The default timestamp is the last keyframe's stamp."""
    version, path = _run_db(Path(run_folder).resolve())
    before = _snapshot_state(path)
    # immutable is valid only for a closed copy; it prevents SQLite creating
    # journal or shared-memory files next to the archived run.
    with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
        db.execute("PRAGMA trusted_schema = OFF")
        readable = db.execute(
            "SELECT CASE WHEN typeof(opt_map) = 'blob' AND length(opt_map) BETWEEN 13 AND ? "
            "THEN opt_map END, opt_map_x_min, opt_map_y_min, opt_map_resolution FROM Admin LIMIT 2",
            (MAX_BLOB,),
        ).fetchall()
        if len(readable) != 1:
            raise ValueError("RTAB-Map 数据库需要一条明确的 Admin 记录。")
        blob, x_min, y_min, resolution = readable[0]
        if (not all(type(v) in (float, int) and math.isfinite(v) for v in (x_min, y_min, resolution))
                or resolution <= 0):
            raise ValueError("数据库缺少有效的地图原点或分辨率。")
        width, height, data = _grid_cells(blob)
        stamp = _grid_stamp(db, stamp)
    if _snapshot_state(path) != before:
        raise ValueError("读取期间数据库发生变化，请重新复制已结束的运行目录。")
    return {"map_version": version, "frame_id": "map", "width": width, "height": height,
            "origin": {"x": x_min, "y": y_min, "yaw": 0}, "resolution": resolution,
            "stamp": stamp, "data": data}


def export_grid(folder, output, stamp=None):
    destination = Path(output)
    grid = load_grid(folder, stamp)
    with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=destination.parent,
                                     delete=False) as stream:
        temp = Path(stream.name)
    try:
        with temp.open("w", encoding="utf-8") as stream:
            json.dump(grid, stream, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
        # Publish only a complete file, and never replace another export.
        if os.name == "nt":
            temp.rename(destination)
        else:
            os.link(temp, destination)
    finally:
        temp.unlink(missing_ok=True)
    return grid


def main():
    parser = argparse.ArgumentParser(description="导出已结束建图运行的本地数据库副本，供工作台回放。")
    parser.add_argument("folder", help="含 semantic_map.json 和同次 .db 的本地目录")
    parser.add_argument("output", help="新建的栅格 JSON 文件路径")
    parser.add_argument("--stamp", help="自定义该次 ROS 采集时间，默认使用最后一个关键帧的时间")
    args = parser.parse_args()
    try:
        grid = export_grid(args.folder, args.output, args.stamp)
    except (sqlite3.Error, OSError, ValueError, RecursionError) as exc:
        parser.exit(1, f"导出失败：{exc}\n")
    clock = "指定的采集时间" if args.stamp else "末个关键帧时间"
    print(f"归档栅格 {grid['map_version']}，{grid['width']} × {grid['height']}，"
          f"{clock} {grid['stamp']}，已写入 {args.output}")


if __name__ == "__main__":
    main()
