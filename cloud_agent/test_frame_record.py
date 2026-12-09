import base64
from io import BytesIO
import unittest

from PIL import Image

from cloud_agent.frame_record import parse_frame


def example():
    picture = BytesIO()
    image = Image.new("RGB", (20, 10), "green")
    exif = image.getexif()
    exif[270] = "private source description"
    image.save(picture, "JPEG", exif=exif.tobytes())
    return {
        "image_name": "camera_001.detected.jpg",
        "report_name": "camera_001.detections.json",
        "image": "data:image/jpeg;base64," + base64.b64encode(picture.getvalue()).decode(),
        "report": {
            "source": "camera", "image": "/saved/camera_001.rgb.png",
            "image_width": 20, "image_height": 10,
            "captured_at": "2026-12-09T12:30:00.123456+08:00",
            "model": "/private/model.rknn", "driver_version": "0.9.6",
            "detections": [{"class_id": 56, "category": "chair", "confidence": 0.8,
                            "bbox_xyxy": [-2.5, 2.2, 11.6, 8]}],
        },
    }


class FrameRecordTest(unittest.TestCase):
    def test_board_report_preserves_pixel_alignment_and_strips_private_metadata(self):
        body = example()
        meta, jpeg = parse_frame(body)
        self.assertEqual(meta["captured_at"], body["report"]["captured_at"])
        self.assertEqual(meta["detections"][0]["bbox_xyxy"], [0, 2.2, 11.6, 8])
        self.assertEqual(meta["detections"][0]["category"], "chair")
        self.assertNotIn("model", meta)
        with Image.open(BytesIO(jpeg)) as display:
            self.assertEqual((display.format, display.size), ("JPEG", (20, 10)))
            self.assertNotIn(270, display.getexif())

    def test_image_only_and_confirmed_empty_are_distinct(self):
        body = example()
        meta, _ = parse_frame({"image": body["image"], "image_name": "frame.png"})
        self.assertIsNone(meta["detections"])
        self.assertIsNone(meta["captured_at"])
        body["report"].update(source="file", image="C:\\images\\camera_001.png", detections=[])
        del body["report"]["captured_at"]
        meta, _ = parse_frame(body)
        self.assertEqual(meta["detections"], [])
        self.assertIsNone(meta["captured_at"])

    def test_rejects_mismatched_files_and_report_dimensions(self):
        for scope, changes in [
                ("body", {"report_name": "other.detections.json"}),
                ("body", {"image_name": "../camera_001.detected.jpg"}),
                ("report", {"image_width": 19}), ("report", {"image_height": True}),
                ("report", {"image": "/a/different.rgb.png"}),
                ("report", {"captured_at": "2026-12-09T10:00:00"})]:
            with self.subTest(scope=scope, changes=changes):
                body = example()
                (body if scope == "body" else body["report"]).update(changes)
                with self.assertRaises(ValueError):
                    parse_frame(body)

    def test_detection_values_must_be_finite_and_complete(self):
        for update in ({"confidence": float("nan")}, {"confidence": True}, {"bbox_xyxy": [3, 0, 1, 9]},
                       {"bbox_xyxy": [0, 1, 2]}, {"bbox_xyxy": [0, 1, 2, float("inf")]},
                       {"category": None}):
            with self.subTest(update=update):
                body = example()
                body["report"]["detections"][0].update(update)
                with self.assertRaises(ValueError):
                    parse_frame(body)

    def test_bad_image_is_rejected(self):
        for url in ("", "data:image/png;base64,invalid", example()["image"].replace("image/jpeg", "image/png")):
            with self.subTest(url=url[:25]), self.assertRaises(ValueError):
                parse_frame({"image": url})

    def test_box_completely_in_padding_is_not_counted(self):
        body = example()
        body["report"]["detections"][0]["bbox_xyxy"] = [30, 30, 34, 36]
        meta, _ = parse_frame(body)
        self.assertEqual(meta["outside_count"], 1)
        self.assertEqual(meta["detections"], [])
