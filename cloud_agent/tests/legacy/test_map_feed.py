from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
import threading
import unittest
from unittest.mock import patch

from PIL import Image

from cloud_agent.legacy import map_feed
from cloud_agent.legacy.map_feed import MapConflict, MapFeed
from cloud_agent.shared.map_image import FREE, OCCUPIED, UNKNOWN


T0 = "2026-12-02T10:00:00Z"
T1 = "2026-12-02T10:00:01Z"
T2 = "2026-12-02T10:00:02Z"


def grid(**changes):
    return {
        "map_version": "classroom-1", "frame_id": "map", "stamp": T0,
        "width": 2, "height": 2, "resolution": 0.1,
        "origin": {"x": -2, "y": 1, "yaw": 0.5}, "data": [-1, 0, 100, 50],
        **changes,
    }


def pose(**changes):
    return {"map_version": "classroom-1", "frame_id": "map", "stamp": T0,
            "x": -1.8, "y": 1.25, "yaw": -0.2, **changes}


class MapFeedTests(unittest.TestCase):
    def setUp(self):
        self.feed = MapFeed()

    def test_grid_picture_and_metadata(self):
        self.assertEqual(self.feed.state(), {"grid": None, "pose": None})
        self.assertIsNone(self.feed.image(1))
        revision = self.feed.update_map(grid())["revision"]
        initial = self.feed.state()
        metadata = initial["grid"]
        self.assertNotIn("data", metadata)
        self.assertEqual(metadata["origin"], grid()["origin"])
        self.assertEqual(metadata["revision"], revision)
        metadata["origin"]["x"] = -400
        self.assertEqual(self.feed.state()["grid"]["origin"]["x"], -2)
        with Image.open(BytesIO(self.feed.image(revision))) as image:
            self.assertEqual(image.size, (2, 2))
            rgb = image.convert("RGB")
            self.assertEqual(rgb.getpixel((0, 0)), OCCUPIED)
            self.assertEqual(rgb.getpixel((0, 1)), UNKNOWN)
            self.assertEqual(rgb.getpixel((1, 1)), FREE)
            self.assertTrue(all(dark < mid < light for dark, mid, light in zip(
                OCCUPIED, rgb.getpixel((1, 0)), FREE)))

    def test_invalid_update_leaves_last_grid_and_pose(self):
        self.feed.update_map(grid())
        self.feed.update_pose(pose())
        original = self.feed.state()
        for change in (
            {"data": [1]}, {"data": [-2, 1, 2, 3]}, {"data": [-1, 0, 100, 101]},
            {"data": [True, 1, 2, 3]}, {"width": 0}, {"width": False}, {"height": 4097},
            {"width": 1025, "height": 1024}, {"resolution": 0}, {"resolution": float("nan")},
            {"origin": {"x": 0, "y": 0}}, {"origin": {"x": 0, "y": 0, "yaw": 10**400}},
            {"frame_id": ""}, {"map_version": "a\nb"}, {"stamp": "2026-12-01"},
            {"stamp": "2026-12-01T12:00:00"}, {"stamp": "2026-12-01T12:00:00+00:70"},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.feed.update_map(grid(**change))
        self.assertEqual(self.feed.state(), original)

    def test_retries_offsets_and_submicrosecond_order(self):
        first = self.feed.update_map(grid())
        again = self.feed.update_map(grid(stamp="2026-12-02T18:00:00+08:00"))
        self.assertEqual(again, first)
        with self.assertRaises(MapConflict):
            self.feed.update_map(grid(data=[1, 1, 1, 1]))
        later = self.feed.update_map(grid(stamp="2026-12-02T10:00:00.000000001Z"))
        self.assertGreater(later["revision"], first["revision"])
        self.assertIsNone(self.feed.image(first["revision"]))
        with self.assertRaises(MapConflict):
            self.feed.update_map(grid())

    def test_pose_updates_are_independent_of_grid_refresh(self):
        with self.assertRaises(MapConflict):
            self.feed.update_pose(pose())
        self.feed.update_map(grid())
        self.feed.update_map(grid(stamp=T2))
        self.feed.update_pose(pose(stamp=T1))
        self.feed.update_pose(pose(stamp="2026-12-02T18:00:01+08:00"))
        before = self.feed.state()
        for change in ({"stamp": T0}, {"stamp": T1, "x": 3}, {"map_version": "v2"}, {"frame_id": "odom"}):
            with self.subTest(change=change), self.assertRaises(MapConflict):
                self.feed.update_pose(pose(**change))
        self.assertEqual(before, self.feed.state())
        new_pose_revision = self.feed.update_pose(pose(stamp=T2, x=2))["revision"]
        self.assertEqual(new_pose_revision, before["grid"]["revision"])
        self.assertEqual(self.feed.state()["pose"]["x"], 2)
        for change in ({"yaw": float("inf")}, {"x": True}, {"y": "1.2"}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.feed.update_pose(pose(**change))

    def test_map_identity_change_removes_prior_pose(self):
        for changed in ({"map_version": "classroom-2"}, {"frame_id": "other_map"}):
            with self.subTest(changed=changed):
                feed = MapFeed()
                feed.update_map(grid())
                feed.update_pose(pose())
                feed.update_map(grid(stamp=T1))
                self.assertIsNotNone(feed.state()["pose"])
                feed.update_map(grid(stamp=T2, **changed))
                self.assertIsNone(feed.state()["pose"])
                with self.assertRaises(MapConflict):
                    feed.update_pose(pose(stamp=T2))

    def test_concurrent_late_encoder_cannot_overwrite_newer_grid(self):
        encoding, resume = threading.Event(), threading.Event()
        render = map_feed._render

        def delay_old_grid(data, width, height):
            if data[0] == 42:
                encoding.set()
                if not resume.wait(4):
                    raise AssertionError("new grid was not committed")
            return render(data, width, height)

        with patch.object(map_feed, "_render", side_effect=delay_old_grid), ThreadPoolExecutor(1) as pool:
            old = pool.submit(self.feed.update_map, grid(data=[42, 0, 0, 0]))
            try:
                self.assertTrue(encoding.wait(3))
                latest = self.feed.update_map(grid(stamp=T2))
            finally:
                resume.set()
            with self.assertRaises(MapConflict):
                old.result(timeout=3)
        self.assertEqual(self.feed.state()["grid"]["revision"], latest["revision"])


if __name__ == "__main__":
    unittest.main()
