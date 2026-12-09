import unittest

from cloud_agent.scene_records import parse_semantic_map, query_scene


def chair(ident):
    return {"id": ident, "category": "chair", "map_xyz_m": [1.5, -1.2, 0.45],
            "confidence": 0.54, "observations": 3, "last_stamp_ns": 1796624645940301654}


def board_map(*objects, version="run-1"):
    return {"map_version": version, "frame_id": "map", "model": "model.rknn", "objects": list(objects)}


class SceneRecordTests(unittest.TestCase):
    def setUp(self):
        self.snapshot = parse_semantic_map(board_map(chair(1), chair(2), dict(chair(3), category="suitcase")))

    def test_board_id_is_scoped_to_run_and_nanosecond_observation_survives_browser(self):
        first = self.snapshot["objects"][0]
        self.assertEqual(first["object_id"], "run-1:1")
        self.assertEqual(first["label"], "椅子")
        self.assertEqual(first["last_stamp_ns"], "1796624645940301654")
        self.assertTrue(first["observed_at"].endswith(".940301654Z"))
        self.assertEqual(self.snapshot["counts"], {"chair": 2, "suitcase": 1})
        other = parse_semantic_map(board_map(chair(1), version="run-2"))
        self.assertNotEqual(first["object_id"], other["objects"][0]["object_id"])

    def test_bad_map_rejected(self):
        item = chair(1)
        for raw in (board_map(item, item), {"frame_id": "map", "map_version": "v"},
                    dict(board_map(item), frame_id="camera"), dict(board_map(), map_version=""),
                    board_map(dict(item, id=True)), board_map(dict(item, category=0)),
                    board_map(dict(item, map_xyz_m=[1, 2])),
                    board_map(dict(item, map_xyz_m=[1, None, 3])),
                    board_map(dict(item, map_xyz_m=[1, 2, float("nan")])),
                    board_map(dict(item, confidence=1.1)), board_map(dict(item, observations=False)),
                    board_map(dict(item, last_stamp_ns=0, first_stamp_ns=1))):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                parse_semantic_map(raw)

    def test_lookup_in_both_languages_returns_real_candidates(self):
        for phrase in ("这次地图里有几把椅子？", "地图上的椅子在哪里？", "find chairs", "找椅子"):
            with self.subTest(phrase=phrase):
                result = query_scene(phrase, self.snapshot)
                self.assertEqual((result["mode"], result["status"]), ("recorded", "SUCCESS"))
                self.assertEqual(result["data"]["source"], "map")
                self.assertEqual([o["object_id"] for o in result["data"]["objects"]], ["run-1:1", "run-1:2"])
        result = query_scene("地图上的 #2 在哪里", self.snapshot)
        self.assertEqual(result["data"]["objects"], self.snapshot["objects"][1:2])

    def test_inventory_and_missing_category_are_grounded(self):
        self.assertEqual(query_scene("这次地图有哪些物体？", self.snapshot)["data"]["total"], 3)
        missing = query_scene("黑板在哪里", self.snapshot)
        self.assertEqual((missing["status"], missing["data"]["total"]), ("NOT_FOUND", 0))
        for phrase in ("地图里有哪些袋鼠", "第三排有几把椅子", "天气怎么样", "机器人在哪里"):
            self.assertEqual(query_scene(phrase, self.snapshot)["status"], "NEEDS_CLARIFICATION")
        empty = query_scene("这次地图有哪些物体", parse_semantic_map(board_map()))
        self.assertEqual((empty["status"], empty["data"]["total"]), ("SUCCESS", 0))
        self.assertEqual(query_scene("椅子在哪里", None)["status"], "NO_DATA")

    def test_frame_query_cannot_use_cumulative_map_count(self):
        frame = {"image_name": "a.detected.jpg", "revision": 7, "captured_at": None,
                 "detections": [{"category": "chair", "bbox_xyxy": [0, 0, 120, 90], "confidence": 0.7}]}
        for phrase in ("相机画面里有几把椅子", "现在教室有几把椅子", "镜头里有什么"):
            with self.subTest(phrase=phrase):
                data = query_scene(phrase, self.snapshot, frame)["data"]
                self.assertEqual((data["source"], data["frame_revision"], data["total"]), ("frame", 7, 1))
                self.assertNotIn("map_version", data)
        self.assertEqual(query_scene("镜头里有什么", self.snapshot, {})["status"], "NO_DATA")
        result = query_scene("镜头里有什么", self.snapshot, dict(frame, detections=[]))
        self.assertEqual((result["status"], result["data"]["total"]), ("SUCCESS", 0))

    def test_navigation_can_preview_candidates_but_never_reports_dispatch(self):
        result = query_scene("请去椅子旁边", self.snapshot)
        self.assertEqual((result["status"], result["trace"], result["data"]["total"]),
                         ("NAVIGATION_UNAVAILABLE", [], 2))
        row = query_scene("去第三排靠左的椅子", self.snapshot)
        self.assertEqual(row["data"]["objects"], [])
        self.assertEqual(row["status"], "NAVIGATION_UNAVAILABLE")

    def test_bad_instructions(self):
        for instruction in (None, False, "   ", "x" * 301):
            with self.subTest(instruction=instruction), self.assertRaises(ValueError):
                query_scene(instruction, self.snapshot)
