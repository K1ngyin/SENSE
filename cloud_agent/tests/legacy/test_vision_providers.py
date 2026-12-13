import base64
import io
import json
import os
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch
from urllib import error

from cloud_agent.legacy import vision_providers as vision


SCENE = {"summary": "画面里能看到桌子。", "objects": [
    {"name": "桌子", "count": 1, "evidence": "画面前景有平整桌面与桌腿。"},
], "uncertainties": ["画面外的区域不可见。"]}
IMAGE = b"image-fixture"
QUESTION = "前方有什么？"


class SceneProviderTests(unittest.TestCase):
    def test_api_uses_photo_and_user_question(self):
        reply = {"status": "completed", "model": "returned-test-model", "output": [
            {"type": "reasoning"}, {"type": "message", "content": [
                {"type": "output_text", "text": json.dumps(SCENE)}]}]}
        with patch.dict(os.environ, {"OPENAI_API_KEY": "test-key", "SENSE_VISION_MODEL": "test-model"}), \
                patch.object(vision.request, "build_opener") as client:
            client.return_value.open.return_value = io.BytesIO(json.dumps(reply).encode())
            result = vision.analyze("openai", IMAGE, "image/png", QUESTION)
            req = client.return_value.open.call_args.args[0]
        self.assertEqual(req.full_url, "https://api.openai.com/v1/responses")
        payload = json.loads(req.data)
        self.assertIs(payload["store"], False)
        self.assertEqual(payload["model"], "test-model")
        self.assertEqual(payload["input"][0]["content"], [
            {"type": "input_text", "text": QUESTION},
            {"type": "input_image", "image_url": "data:image/png;base64," + base64.b64encode(IMAGE).decode(),
             "detail": "auto"}])
        self.assertNotIn("tools", payload)
        self.assertIs(payload["text"]["format"]["strict"], True)
        self.assertEqual(result, {"provider": "openai", "model": "returned-test-model", "result": SCENE})

    def test_count_can_be_unknown_but_not_boolean(self):
        for count in (None, 5):
            scene = {**SCENE, "objects": [{**SCENE["objects"][0], "count": count}]}
            self.assertEqual(vision._read_result(json.dumps(scene)), scene)
        for count in (True, -1, 1.2, "3"):
            scene = {**SCENE, "objects": [{**SCENE["objects"][0], "count": count}]}
            with self.subTest(count=count), self.assertRaises(vision.VisionError):
                vision._read_result(json.dumps(scene))

    def test_missing_key_and_unusual_results(self):
        with patch.dict(os.environ, {"OPENAI_API_KEY": ""}), self.assertRaises(vision.VisionError):
            vision.analyze("openai", IMAGE, "image/png", QUESTION)
        with patch.dict(os.environ, {"OPENAI_API_KEY": "test"}), patch.object(vision.request, "build_opener") as op:
            refused = {"status": "completed", "output": [{"type": "message", "content": [{"type": "refusal"}]}]}
            for body in ({"status": "incomplete"}, refused, {}, [None], {"status": "completed", "output": []}):
                op.return_value.open.return_value = io.BytesIO(json.dumps(body).encode())
                with self.subTest(body=body), self.assertRaises(vision.VisionError):
                    vision.analyze("openai", IMAGE, "image/png", QUESTION)

    def test_api_error_does_not_reflect_credentials_or_upstream_body(self):
        with patch.dict(os.environ, {"OPENAI_API_KEY": "secret-fixture"}), \
                patch.object(vision.request, "build_opener") as op:
            op.return_value.open.side_effect = error.HTTPError("https://api.openai.com", 401, "secret-fixture", {}, None)
            with self.assertRaises(vision.VisionError) as fail:
                vision.analyze("openai", IMAGE, "image/png", QUESTION)
            self.assertNotIn("secret-fixture", str(fail.exception))

    def test_codex_isolated_call_and_cleanup(self):
        seen = []

        def fake_run(args, **opts):
            cwd = Path(opts["cwd"])
            seen.append(cwd)
            self.assertIn("--ignore-user-config", args)
            self.assertIn("--ignore-rules", args)
            self.assertEqual(args[args.index("--sandbox") + 1], "read-only")
            self.assertEqual(args[args.index("--ask-for-approval") + 1], "never")
            for feature in ("shell_tool", "unified_exec", "apps", "hooks", "plugins", "browser_use"):
                self.assertIn(("--disable", feature), list(zip(args, args[1:])))
            self.assertIn("mcp_servers={}", args)
            self.assertEqual(args[args.index("--model")+1], "chosen-vision")
            self.assertNotIn(QUESTION, args)
            self.assertIn(QUESTION.encode(), opts["input"])
            self.assertEqual(Path(args[args.index("--image")+1]).read_bytes(), IMAGE)
            schema = json.loads(Path(args[args.index("--output-schema")+1]).read_text(encoding="utf-8"))
            self.assertEqual(schema, vision.SCHEMA)
            Path(args[args.index("--output-last-message")+1]).write_text(json.dumps(SCENE), encoding="utf-8")
            return subprocess.CompletedProcess(args, 0, stderr=b"model: echoed-vision\n")

        with patch.object(vision, "_codex_path", return_value="codex"), \
                patch.dict(os.environ, {"SENSE_CODEX_MODEL": "chosen-vision"}), \
                patch.object(vision.subprocess, "run", side_effect=fake_run):
            out = vision.analyze("codex", IMAGE, "image/jpeg", QUESTION)
        self.assertEqual(out, {"provider": "codex", "model": "echoed-vision", "result": SCENE})
        self.assertFalse(seen[0].exists())

    def test_codex_failure_sanitized_and_timeout(self):
        with patch.object(vision, "_codex_path", return_value="codex"), patch.object(vision.subprocess, "run") as cli:
            cli.return_value = subprocess.CompletedProcess([], 1, stderr=b"401 secret-fixture")
            with self.assertRaises(vision.VisionError) as fail:
                vision.analyze("codex", IMAGE, "image/png", QUESTION)
            self.assertNotIn("secret-fixture", str(fail.exception))
            cli.side_effect = subprocess.TimeoutExpired("codex", 150)
            with self.assertRaisesRegex(vision.VisionError, "超时"):
                vision.analyze("codex", IMAGE, "image/png", QUESTION)

    def test_status_and_invalid_provider(self):
        with patch.object(vision, "_codex_path", return_value=None), patch.dict(os.environ, {"OPENAI_API_KEY": ""}):
            self.assertTrue(all(not p["available"] for p in vision.provider_status()))
        for args in [("other", IMAGE, "image/png", QUESTION), ("codex", b"", "image/png", QUESTION),
                     ("codex", IMAGE, "text/html", QUESTION), ("codex", IMAGE, "image/png", " ")]:
            with self.subTest(provider=args[0]), self.assertRaises(vision.VisionError):
                vision.analyze(*args)


if __name__ == "__main__":
    unittest.main()
