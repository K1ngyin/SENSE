import base64
from concurrent.futures import ThreadPoolExecutor
import http.client
import hashlib
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import patch

from PIL import Image

from cloud_agent import vision


def png():
    out = BytesIO()
    Image.new("RGB", (48, 32), "navy").save(out, format="PNG")
    return out.getvalue()


def example():
    image = "data:image/png;base64," + base64.b64encode(png()).decode("ascii")
    return {"provider": "openai", "image": image, "question": "画面中有什么？"}


class VisionInputTests(unittest.TestCase):
    def test_saved_observation_belongs_to_the_supplied_photo(self):
        image = png()
        result = {"summary": "画面是蓝色。", "objects": [], "uncertainties": []}
        report = {"sample_sha256": hashlib.sha256(image).hexdigest(), "observed_at": "2026-12-02T06:00:00Z",
                  "provider": "codex", "model": "test", "result": result}
        with TemporaryDirectory() as folder:
            path = Path(folder) / "observation.json"
            path.write_text(json.dumps(report), encoding="utf-8")
            self.assertEqual(vision.load_sample_report(path, image)["result"], result)
            with self.assertRaisesRegex(ValueError, "不匹配"):
                vision.load_sample_report(path, b"a different frame")
            report["result"] = {"objects": "unfinished"}
            path.write_text(json.dumps(report), encoding="utf-8")
            with self.assertRaises(ValueError):
                vision.load_sample_report(path, image)

    def test_decode_and_orient_for_model(self):
        provider, raw, mime, question = vision.parse_input(example())
        self.assertEqual((provider, mime, question), ("openai", "image/jpeg", "画面中有什么？"))
        with Image.open(BytesIO(raw)) as decoded:
            self.assertEqual(decoded.size, (48, 32))
            self.assertFalse(decoded.getexif())

    def test_reject_bad_inputs(self):
        cases = [{"question": ""}, {"image": "data:image/png;base64,YWJj"},
                 {"image": "data:image/png;base64,?"}, {"provider": "unknown"},
                 {"image": example()["image"].replace("image/png", "image/jpeg")}]
        for change in cases:
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.parse_input({**example(), **change})


class VisionHTTPTests(unittest.TestCase):
    def setUp(self):
        self.server = vision.VisionServer(0)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05})
        self.thread.start()
        self.addCleanup(self.stop)

    def stop(self):
        self.server.shutdown()
        self.thread.join()
        self.server.server_close()

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection(*self.server.server_address, timeout=4)
        try:
            conn.request(method, path, body, headers or {})
            res = conn.getresponse()
            return res.status, res.read()
        finally:
            conn.close()

    def test_recorded_scene_end_to_end(self):
        def post(path, body):
            code, raw = self.request("POST", path, json.dumps(body).encode(), {"Content-Type": "application/json"})
            return code, json.loads(raw)

        code, state = post("/api/scene/sample", {})
        self.assertEqual(code, 200)
        snapshot = state["semantic"]
        self.assertEqual(snapshot["counts"], {"chair": 2, "suitcase": 3, "bottle": 1})
        version = snapshot["map_version"]

        def query(instruction, **extra):
            return post("/api/task", {"mode": "recorded", "instruction": instruction, **extra})

        code, simulated = post("/api/task", {"mode": "simulation", "instruction": "查询小车状态"})
        self.assertEqual((code, simulated["mode"]), (200, "simulation"))
        self.assertEqual(post("/api/task", {"mode": "other", "instruction": "查询小车状态"})[0], 400)
        code, receipt = query("椅子在哪里", map_version=version, frame_revision=0)
        self.assertEqual(code, 200)
        self.assertEqual([o["id"] for o in receipt["data"]["objects"]], [1, 2])
        self.assertEqual(query("椅子在哪里", map_version="another-run")[0], 409)
        self.assertEqual(query("镜头里有几把椅子")[1]["status"], "NO_DATA")
        self.assertEqual(query("前往第三排")[1]["status"], "NAVIGATION_UNAVAILABLE")
        stop = {"row": 3, "side": "left", "x": 1.0, "y": 1.5, "yaw": 0.0, "label": "第三排左侧", "stop_id": "L3"}
        points = {"map_version": version, "frame_id": "map", "stops": [stop]}
        self.assertEqual(post("/api/scene/waypoints", {**points, "map_version": "other"})[0], 409)
        self.assertEqual(post("/api/scene/waypoints", {**points, "stops": [stop, stop]})[0], 400)
        self.assertEqual(post("/api/scene/waypoints", points)[0], 200)
        code, receipt = query("去第三排左侧过道")
        self.assertEqual((code, receipt["status"], receipt["data"]["stops"]), (200, "PREVIEW_ONLY", [stop]))
        self.assertEqual(query("去第三排右侧")[1]["status"], "NOT_FOUND")
        self.assertEqual(query("取消去第三排")[1]["status"], "NAVIGATION_UNAVAILABLE")
        code, new = post("/api/scene/semantic", {"map_version": "new-run", "frame_id": "map", "objects": []})
        self.assertEqual(code, 200)
        self.assertIsNone(new["waypoints"])
        self.assertGreater(new["revision"], state["revision"])

    def test_camera_latest_revision_and_archive_grid(self):
        def post(path, body):
            code, raw = self.request("POST", path, json.dumps(body).encode(), {"Content-Type": "application/json"})
            return code, json.loads(raw)

        body = {"image": example()["image"], "image_name": "sample.png"}
        before = json.loads(self.request("GET", "/api/scene/version")[1])["revision"]
        code, state = post("/api/scene/frame", body)
        self.assertEqual(code, 200)
        revision = state["frame"]["revision"]
        delta_url = f"/api/scene/version?after={before}"
        self.assertEqual(json.loads(self.request("GET", delta_url)[1]), {"revision": revision, "frame": state["frame"]})
        self.assertEqual(json.loads(self.request("GET", f"/api/scene/version?after={revision}")[1]), {"revision": revision})
        self.assertEqual(self.request("GET", "/api/scene/version?after=bad")[0], 400)
        path = "/api/scene/frame/image?revision=" + str(revision)
        self.assertEqual(self.request("GET", path)[1][:2], b"\xff\xd8")
        self.assertEqual(post("/api/scene/frame", {**body, "report": "bad"})[0], 400)
        self.assertEqual(self.request("GET", path)[0], 200)
        minimal = {"Content-Type": "application/json", "Prefer": "return=minimal"}
        self.assertEqual(self.request("POST", "/api/scene/frame", json.dumps(body).encode(), minimal), (204, b""))
        self.assertEqual(self.request("GET", path)[0], 409)
        self.assertEqual(post("/api/task", {"mode": "recorded", "instruction": "镜头里有什么", "frame_revision": revision})[0], 409)
        self.assertEqual(post("/api/scene/sample", {})[0], 200)
        self.assertNotIn("frame", json.loads(self.request("GET", delta_url)[1]))

        grid = {"map_version": "run", "frame_id": "map", "stamp": "2026-12-09T12:00:00Z",
                "width": 2, "height": 2, "origin": {"x": 0, "y": 0, "yaw": 0}, "resolution": 0.05,
                "data": [-1, 0, 100, 0]}
        self.assertEqual(post("/api/map", grid)[0], 200)
        old = {**grid, "stamp": "2026-12-08T10:00:00Z"}
        self.assertEqual(post("/api/map", old)[0], 409)
        self.assertEqual(post("/api/map/archive", old)[0], 200)
        state = json.loads(self.request("GET", "/api/map")[1])
        self.assertTrue(state["grid"]["archived"])
        self.assertIsNone(state["pose"])

    def test_status_does_not_send_an_image(self):
        provider = {"id": "codex", "label": "Codex", "available": True, "detail": ""}
        with patch.object(vision.vision_providers, "provider_status", return_value=[provider]), \
                patch.object(vision.vision_providers, "analyze") as analyze:
            code, data = self.request("GET", "/api/status")
            analyze.assert_not_called()
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(data)["default_provider"], "codex")
        self.assertFalse(json.loads(data)["sample_available"])

    def test_map_updates_are_isolated_and_versioned(self):
        def post(path, obj, **extra_headers):
            return self.request("POST", path, json.dumps(obj).encode(), {"Content-Type": "application/json", **extra_headers})

        def state():
            return json.loads(self.request("GET", "/api/map")[1])

        self.assertEqual(state(), {"grid": None, "pose": None})
        grid = {"map_version": "test-floor", "frame_id": "map", "stamp": "2026-12-01T10:00:00Z",
                "width": 2, "height": 2, "resolution": 0.1, "origin": {"x": -1, "y": 0, "yaw": 0},
                "data": [-1, 0, 0, 100]}
        pose = {"map_version": "test-floor", "frame_id": "map", "stamp": grid["stamp"], "x": -0.9, "y": 0.1, "yaw": 0.5}
        with patch.object(vision.vision_providers, "analyze") as analyze, patch.object(vision.workbench, "run_demo_instruction") as run:
            self.assertEqual(post("/api/map", grid, Origin="https://example.org")[0], 403)
            self.assertEqual(post("/api/map", grid)[0], 200)
            first = state()["grid"]
            self.assertNotIn("data", first)
            code, png = self.request("GET", f"/api/map/image?revision={first['revision']}")
            self.assertEqual(code, 200)
            with Image.open(BytesIO(png)) as raster:
                self.assertEqual(raster.size, (2, 2))
            self.assertEqual(post("/api/map/pose", {**pose, "frame_id": "odom"})[0], 409)
            self.assertIsNone(state()["pose"])
            self.assertEqual(post("/api/map/pose", pose)[0], 200)
            self.assertEqual(state()["pose"]["x"], -0.9)
            info = json.loads(self.request("GET", "/api/workspace")[1])
            self.assertEqual({r["id"] for r in info["integrations"] if r["status"] == "received"}, {"map", "pose"})
            self.assertEqual(post("/api/map", {**grid, "data": []})[0], 400)
            self.assertEqual(state()["grid"]["revision"], first["revision"])
            self.assertEqual(post("/api/map", {**grid, "map_version": "second-floor", "stamp": "2026-12-01T10:01:00Z"})[0], 200)
            self.assertIsNone(state()["pose"])
            self.assertEqual(self.request("GET", f"/api/map/image?revision={first['revision']}")[0], 409)
            self.assertEqual(self.request("GET", "/api/map/image?revision=oops")[0], 400)
            analyze.assert_not_called()
            run.assert_not_called()

    def test_dashboard_starts_without_board_or_model(self):
        code, data = self.request("GET", "/api/workspace")
        self.assertEqual(code, 200)
        workspace = json.loads(data)
        self.assertIsNone(workspace["snapshot"])
        self.assertTrue(workspace["integrations"])
        example = workspace["presets"][0]["instruction"]
        body = json.dumps({"instruction": example}).encode()
        headers = {"Content-Type": "application/json"}
        with patch.object(vision.vision_providers, "analyze") as analyze:
            self.assertEqual(self.request("POST", "/api/task", body, {**headers, "Origin": "https://example.org"})[0], 403)
            code, data = self.request("POST", "/api/task", body, headers)
            analyze.assert_not_called()
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(data)["mode"], "simulation")
        self.assertTrue(json.loads(data)["trace"])
        self.assertEqual(self.request("POST", "/api/task", b'{}', headers)[0], 400)
        self.assertEqual(self.request("POST", "/api/task", b' ' * 32769, headers)[0], 413)

    def test_call_and_invalid_origin(self):
        fixture = {"provider": "openai", "model": "fixture", "result": {"summary": "测试结果"}}
        data = json.dumps(example()).encode()
        headers = {"Content-Type": "application/json"}
        with patch.object(vision.vision_providers, "analyze", return_value=fixture) as analyze:
            self.assertEqual(self.request("POST", "/api/analyze", data, {**headers, "Origin": "https://example.org"})[0], 403)
            self.assertEqual(self.request("POST", "/api/analyze", data, {**headers, "Host": "example.org"})[0], 403)
            self.assertEqual(self.request("GET", "/api/sample")[0], 404)
            self.assertEqual(self.request("POST", "/api/analyze", data, {})[0], 415)
            analyze.assert_not_called()
            code, reply = self.request("POST", "/api/analyze", data, headers)
            self.assertEqual((code, json.loads(reply)), (200, fixture))
            analyze.assert_called_once()

    def test_second_request_cannot_dispatch_until_first_finishes(self):
        started, release = threading.Event(), threading.Event()
        def wait_for_release(*args):
            started.set()
            release.wait(timeout=3)
            return {"provider": "fixture"}
        with patch.object(vision.vision_providers, "analyze", side_effect=wait_for_release), ThreadPoolExecutor(1) as worker:
            args = ("POST", "/api/analyze", json.dumps(example()).encode(), {"Content-Type": "application/json"})
            future = worker.submit(self.request, *args)
            try:
                self.assertTrue(started.wait(timeout=2))
                self.assertEqual(self.request(*args)[0], 429)
            finally:
                release.set()
            self.assertEqual(future.result()[0], 200)
