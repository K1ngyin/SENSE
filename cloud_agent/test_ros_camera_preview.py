from contextlib import redirect_stdout
from io import BytesIO, StringIO
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from PIL import Image

from cloud_agent import ros_camera_preview as preview
from cloud_agent.vision import VisionServer


def image(nanosec):
    stamp = NS(sec=1796624600, nanosec=nanosec)
    row = bytes([230, 15, 5]) * 8 + b"XX"
    return NS(header=NS(stamp=stamp, frame_id="camera_color_optical_frame"),
              encoding="rgb8", width=8, height=4, step=len(row), data=row * 4)


def options(port=18765):
    return NS(topic=preview.RAW_TOPIC, fps=2, port=port, workbench_port=port)


class CameraPreviewTests(unittest.TestCase):
    def test_raw_image_alone_reaches_the_workbench(self):
        with VisionServer(0) as server, redirect_stdout(StringIO()):
            server.timeout = 2
            thread = threading.Thread(target=server.handle_request)
            thread.start()
            try:
                camera = preview.CameraPreview(options(server.server_port))
                camera.receive(image(17))
                camera.tick(lambda topic: 1)
                self.assertEqual(camera.sent, 1)
                record = server.scene.state()
                self.assertIsNone(record["semantic"])
                frame = record["frame"]
                self.assertEqual(frame["captured_at"], "2026-12-07T06:23:20.000000017Z")
                self.assertEqual(frame["frame_id"], "camera_color_optical_frame")
                self.assertTrue(frame["image_name"].startswith("camera_"))
                self.assertIsNone(frame["detections"])
                with Image.open(BytesIO(server.scene.frame_image(frame["revision"]))) as photo:
                    self.assertEqual(photo.size, (8, 4))
                    red, _, blue = photo.getpixel((7, 3))
                    self.assertGreater(red, 200)
                    self.assertLess(blue, 30)
            finally:
                thread.join(timeout=3)

    def test_throttles_and_sends_only_latest_new_image(self):
        camera = preview.CameraPreview(options())
        with patch.object(preview.time, "monotonic", return_value=10.) as clock, \
                patch.object(preview, "send_local") as send, redirect_stdout(StringIO()):
            camera.receive(image(1))
            camera.tick(lambda topic: 1)
            clock.return_value = 10.2
            camera.receive(image(2))
            camera.tick(lambda topic: 1)
            camera.receive(image(3))
            clock.return_value = 10.5
            camera.tick(lambda topic: 1)
            clock.return_value = 18.
            camera.tick(lambda topic: 0)
        self.assertEqual(send.call_count, 2)
        self.assertTrue(send.call_args.args[-1]["header"]["stamp"].endswith("000000003Z"))

    def test_waiting_distinguishes_no_publisher_from_no_images(self):
        camera = preview.CameraPreview(options())
        output = StringIO()
        with patch.object(preview.time, "monotonic", return_value=0) as clock, redirect_stdout(output):
            camera.tick(lambda topic: 0)
            clock.return_value = 6
            camera.tick(lambda topic: 1)
        self.assertIn("暂无发布者", output.getvalue())
        self.assertIn("尚未收到新帧", output.getvalue())
        self.assertEqual(camera.sent, 0)
