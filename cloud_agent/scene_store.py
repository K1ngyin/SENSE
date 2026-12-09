"""One workbench session's imported map and camera evidence."""

import json
from pathlib import Path
import threading
import time

from . import frame_record, row_stops, scene_records
from .map_feed import MapConflict


SAMPLE = Path(__file__).with_name("samples") / "semantic_map.json"


class SceneStore:
    def __init__(self):
        self._lock = threading.Lock()
        self._semantic = None
        self._frame = None
        self._jpeg = None
        self._waypoints = None
        self._serial = time.time_ns() // 1000
        self._context_revision = self._serial

    def _state(self):
        # Published dictionaries are replaced, never edited in place.
        return {"revision": self._serial, "semantic": self._semantic, "frame": self._frame,
                "waypoints": self._waypoints}

    def state(self):
        with self._lock:
            return self._state()

    def version(self, after=None):
        with self._lock:
            result = {"revision": self._serial}
            if after is not None and self._context_revision <= after < self._serial:
                result["frame"] = self._frame
            return result

    def import_semantic(self, body):
        semantic = scene_records.parse_semantic_map(body)
        with self._lock:
            if self._waypoints and self._waypoints["map_version"] != semantic["map_version"]:
                self._waypoints = None
            self._semantic = semantic
            self._serial += 1
            self._context_revision = self._serial
            return self._state()

    def import_waypoints(self, body):
        points = row_stops.parse_waypoints(body)
        with self._lock:
            if not self._semantic or points["map_version"] != self._semantic["map_version"]:
                raise MapConflict("请先载入停靠点对应版本的语义地图。")
            self._waypoints = points
            self._serial += 1
            self._context_revision = self._serial
            return self._state()

    def import_sample(self, body):
        if body != {}:
            raise ValueError("载入内置地图使用空对象。")
        return self.import_semantic(json.loads(SAMPLE.read_text(encoding="utf-8")))

    def import_frame(self, body):
        frame, jpeg = frame_record.parse_frame(body)
        with self._lock:
            self._serial += 1
            self._frame = {**frame, "revision": self._serial}
            self._jpeg = jpeg
            return self._state()

    def frame_image(self, revision):
        with self._lock:
            return self._jpeg if self._frame and revision == self._frame["revision"] else None

    def query(self, body):
        if set(body) - {"mode", "instruction", "map_version", "frame_revision"}:
            raise ValueError("查询记录仅接受指令及对应记录的版本。")
        state = self.state()
        semantic, frame = state["semantic"], state["frame"]
        receipt = scene_records.query_scene(body.get("instruction"), semantic, frame)
        source = receipt["data"].get("source")
        if source == "map" and body.get("map_version") is not None and (
                semantic is None or body["map_version"] != semantic["map_version"]):
            raise MapConflict("地图已更换，请刷新后重新选择目标。")
        if source == "frame" and body.get("frame_revision") is not None and (
                frame is None or body["frame_revision"] != frame["revision"]):
            raise MapConflict("相机画面已更新，请重新查询。")
        return row_stops.preview(receipt, state["waypoints"]) if state["waypoints"] else receipt
