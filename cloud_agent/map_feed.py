"""Latest planar occupancy grid and pose for the local, read-only map viewer.

The PNG columns point along grid +x; its top is grid +y. To place a map-frame
point on the image, subtract the grid origin, rotate by -origin.yaw, divide by
resolution, then invert the vertical axis. Pose yaw is in radians in frame_id.
"""

from copy import deepcopy
from datetime import datetime, timezone
from io import BytesIO
import re
import sys
import threading
import time

from PIL import Image


MAX_CELLS = 1024 * 1024
MAX_SIDE = 4096
HEADER = {"map_version", "frame_id", "stamp"}
XY_YAW = {"x", "y", "yaw"}
STAMP = re.compile(
    r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2})(?:\.(\d{1,9}))?(Z|[+-]\d{2}:\d{2})",
    re.ASCII,
)

# 0–100 use a light-to-dark ramp. Palette index 101 represents unknown (-1).
FREE, OCCUPIED, UNKNOWN = (244, 246, 242), (41, 57, 49), (174, 184, 180)
PALETTE = bytes(round(start + (end - start) * probability / 100)
                for probability in range(101) for start, end in zip(FREE, OCCUPIED)) + bytes(UNKNOWN)


class MapConflict(ValueError):
    """A valid message conflicts with the grid or sample already displayed."""


def _header(payload, fields):
    if not isinstance(payload, dict) or set(payload) != HEADER | fields:
        raise ValueError("请按接口约定提供地图版本、坐标系、采集时间及数据字段。")
    header = {}
    for field in ("map_version", "frame_id"):
        value = payload[field]
        if not isinstance(value, str) or not 1 <= len(value) <= 128 or value != value.strip() or not value.isprintable():
            raise ValueError(f"{field} 须为非空短文本。")
        header[field] = value
    stamp = payload["stamp"]
    parts = STAMP.fullmatch(stamp) if isinstance(stamp, str) else None
    try:
        if not parts:
            raise ValueError
        second, fraction, offset = parts.groups()
        if offset != "Z" and (int(offset[1:3]) > 23 or int(offset[4:6]) > 59):
            raise ValueError
        utc = datetime.fromisoformat(second + offset.replace("Z", "+00:00")).astimezone(timezone.utc)
    except (ValueError, OverflowError):
        raise ValueError("stamp 需要带时区的 ISO 8601 采集时间，小数秒最多九位。") from None
    # Fixed-width UTC preserves nanosecond ordering across equivalent offsets.
    header["stamp"] = utc.replace(tzinfo=None).isoformat(timespec="seconds") + "." + (fraction or "").ljust(9, "0") + "Z"
    return header


def _number(value, field):
    if type(value) not in (int, float) or not -sys.float_info.max <= value <= sys.float_info.max:
        raise ValueError(f"{field} 须为有限数字。")
    return float(value)


def _render(data, width, height):
    if not isinstance(data, list) or len(data) != width * height:
        raise ValueError("data 的长度须等于 width × height。")
    if any(type(cell) is not int or not -1 <= cell <= 100 for cell in data):
        raise ValueError("每格应是 -1（未知）或 0 到 100 的整数。")
    indices = bytes(101 if cell == -1 else cell for cell in data)
    image = Image.frombytes("P", (width, height), indices).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    image.putpalette(PALETTE)
    out = BytesIO()
    image.save(out, format="PNG")
    return out.getvalue()


class MapFeed:
    def __init__(self):
        self._lock = threading.Lock()
        self._grid = None
        self._pose = None
        self._png = None
        self._revision = time.time_ns() // 1000

    def update_map(self, payload):
        return self._store_map(payload, archive=False)

    def import_archive(self, payload):
        return self._store_map(payload, archive=True)

    def _store_map(self, payload, *, archive):
        grid = _header(payload, {"width", "height", "origin", "resolution", "data"})
        width, height = payload["width"], payload["height"]
        if any(type(side) is not int or not 1 <= side <= MAX_SIDE for side in (width, height)) or width * height > MAX_CELLS:
            raise ValueError("地图宽高须在 1 到 4096 之间，格子总数最多为 1048576。")
        resolution = _number(payload["resolution"], "resolution")
        if resolution <= 0:
            raise ValueError("resolution 须大于零，单位为米/格。")
        origin = payload["origin"]
        if not isinstance(origin, dict) or set(origin) != XY_YAW:
            raise ValueError("origin 需要 x、y 和 yaw。")
        grid.update(width=width, height=height, resolution=resolution,
                    origin={key: _number(origin[key], key) for key in ("x", "y", "yaw")})
        png = _render(payload["data"], width, height)

        # Encoding can overlap concurrent publishers. Decide ordering at commit.
        with self._lock:
            current = self._grid
            if archive:
                grid["archived"] = True
            if not archive and current is not None and not current.get("archived") and grid["stamp"] <= current["stamp"]:
                if grid == current and png == self._png:
                    return {"accepted": True, "revision": self._revision}
                raise MapConflict("地图时间戳早于当前记录，或与同一时刻的记录冲突。")
            if archive or current is None or current.get("archived") or (grid["map_version"], grid["frame_id"]) != (current["map_version"], current["frame_id"]):
                self._pose = None
            self._grid, self._png = grid, png
            self._revision += 1
            return {"accepted": True, "revision": self._revision}

    def update_pose(self, payload):
        pose = _header(payload, XY_YAW)
        pose.update({key: _number(payload[key], key) for key in ("x", "y", "yaw")})
        with self._lock:
            if self._grid is None:
                raise MapConflict("请先接入位姿对应的地图。")
            if self._grid.get("archived"):
                raise MapConflict("当前显示历史栅格，请先接入实时地图再提交定位。")
            if any(pose[key] != self._grid[key] for key in ("map_version", "frame_id")):
                raise MapConflict("位姿的地图版本或坐标系与当前地图不一致。")
            if self._pose is not None and pose != self._pose and pose["stamp"] <= self._pose["stamp"]:
                raise MapConflict("位姿时间戳早于当前记录，或与同一时刻的记录冲突。")
            self._pose = pose
            return {"accepted": True, "revision": self._revision}

    def state(self):
        with self._lock:
            grid = None if self._grid is None else {**deepcopy(self._grid), "revision": self._revision}
            return {"grid": grid, "pose": deepcopy(self._pose)}

    def image(self, revision):
        with self._lock:
            return self._png if revision == self._revision else None
