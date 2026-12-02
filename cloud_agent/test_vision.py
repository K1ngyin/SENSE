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

    def test_status_does_not_send_an_image(self):
        provider = {"id": "codex", "label": "Codex", "available": True, "detail": ""}
        with patch.object(vision.vision_providers, "provider_status", return_value=[provider]), \
                patch.object(vision.vision_providers, "analyze") as analyze:
            code, data = self.request("GET", "/api/status")
            analyze.assert_not_called()
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(data)["default_provider"], "codex")
        self.assertFalse(json.loads(data)["sample_available"])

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
