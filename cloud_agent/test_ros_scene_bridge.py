import json
import math
from http.server import BaseHTTPRequestHandler, HTTPServer
import threading
from types import SimpleNamespace as NS
import unittest

from cloud_agent.frame_record import parse_frame
from cloud_agent.map_feed import MapFeed
from cloud_agent.ros_scene_bridge import RunBuffer, frame_payload, grid_payload, pose_payload, ros_stamp, send_local


def header(frame="map"):
    return NS(frame_id=frame, stamp=NS(sec=1796624600, nanosec=13))


def rotation(a=0):
    return NS(w=math.cos(a / 2), x=0.0, y=0.0, z=math.sin(a / 2))


class RosSceneBridgeTests(unittest.TestCase):
    def test_run_gate_drops_early_samples_and_aborts_on_version_change(self):
        run = RunBuffer("wanted")
        def report(version):
            return json.dumps({"map_version": version, "frame_id": "map", "objects": []})
        run.semantic(report("prior"))
        run.observe("grid", object())
        self.assertEqual(run.latest, {})
        run.semantic(report("wanted"))
        self.assertTrue(run.active)
        old, new = NS(header=header()), NS(header=header())
        new.header.stamp.nanosec += 1
        run.observe("grid", old)
        run.observe("grid", new)
        run.acknowledge({"grid": old})
        self.assertIs(run.latest["grid"], new)
        with self.assertRaises(RuntimeError):
            run.semantic(report("other"))
        self.assertFalse(run.active)
        self.assertTrue(run.stop.is_set())
        self.assertEqual(run.latest, {})

    def test_delayed_camera_grid_and_pose_do_not_replace_newer_observations(self):
        run = RunBuffer("run")
        run.semantic('{"map_version":"run","frame_id":"map","objects":[],"stats":{"inferred_frames":31}}')
        old, new = NS(header=header()), NS(header=header())
        new.header.stamp.nanosec += 1
        run.observe("grid", old)
        run.observe("pose", {"stamp": ros_stamp(old.header.stamp)})
        run.observe("grid", new)
        self.assertNotIn("pose", run.latest)
        self.assertFalse(run.observe("grid", old))
        self.assertFalse(run.observe("pose", {"stamp": ros_stamp(old.header.stamp)}))
        self.assertTrue(run.observe("pose", {"stamp": ros_stamp(new.header.stamp)}))
        run.observe("frame", new)
        self.assertFalse(run.observe("frame", old))
        self.assertIs(run.latest["frame"], new)
        with self.assertRaises(RuntimeError):
            run.semantic('{"map_version":"run","frame_id":"map","objects":[],"stats":{"inferred_frames":1}}')
        self.assertTrue(run.stop.is_set())
        self.assertFalse(run.active)

    def test_multiple_or_replaced_map_producers_are_rejected(self):
        run = RunBuffer("run")
        self.assertFalse(run.check_publisher("/map", []))
        first, second = NS(endpoint_gid=[12, 47]), NS(endpoint_gid=[30, 41])
        self.assertTrue(run.check_publisher("/map", [first]))
        with self.assertRaises(RuntimeError):
            run.check_publisher("/map", [first, second])
        with self.assertRaises(RuntimeError):
            run.check_publisher("/map", [second])

    def test_grid_and_matched_tf_work_through_workbench_validators(self):
        grid = NS(header=header(), data=[0, -1, 100, 0], info=NS(width=2, height=2, resolution=.1,
                  origin=NS(position=NS(x=4., y=8.), orientation=rotation(.31))))
        feed = MapFeed()
        feed.update_map(grid_payload(grid, "run"))
        tf = NS(header=header(), child_frame_id="base_link",
                transform=NS(translation=NS(x=4.1, y=8.1), rotation=rotation(.62)))
        feed.update_pose(pose_payload(tf, "run", grid.header.stamp))
        self.assertAlmostEqual(feed.state()["pose"]["yaw"], .62)
        self.assertAlmostEqual(feed.state()["grid"]["origin"]["yaw"], .31)
        self.assertTrue(feed.state()["pose"]["stamp"].endswith(".000000013Z"))
        tf.header.stamp.nanosec += 1
        with self.assertRaises(ValueError):
            pose_payload(tf, "run", grid.header.stamp)
        grid.header.frame_id = "odom"
        with self.assertRaises(ValueError):
            grid_payload(grid, "run")

    def test_annotated_bgr8_with_stride_produces_frame_with_original_time(self):
        row = bytes([30, 40, 50]) * 4 + b"XX"
        frame = NS(header=header("camera_color_optical_frame"), height=3, width=4,
                   step=len(row), encoding="bgr8", data=row * 3)
        request = frame_payload(frame)
        meta, jpeg = parse_frame(request)
        self.assertEqual((meta["width"], meta["height"], meta["source"]), (4, 3, "ros"))
        self.assertEqual(meta["frame_id"], frame.header.frame_id)
        self.assertEqual(meta["captured_at"], ros_stamp(frame.header.stamp))
        self.assertIsNone(meta["detections"])
        self.assertTrue(jpeg.startswith(b"\xff\xd8"))
        for invalid in ({"frame_id": "map", "stamp": "invalid"}, {"stamp": meta["captured_at"]},
                        {"stamp": meta["captured_at"], "frame_id": ""}):
            with self.subTest(header=invalid), self.assertRaises(ValueError):
                parse_frame(dict(request, header=invalid))
        frame.header.stamp = NS(sec=0, nanosec=0)
        with self.assertRaises(ValueError):
            frame_payload(frame)

    def test_loopback_tunnel_preserves_workbench_host(self):
        requests = []
        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                requests.append((self.path, self.headers["Host"], body))
                self.send_response(200)
                self.end_headers()

            def log_message(self, *args):
                pass

        with HTTPServer(("127.0.0.1", 0), Handler) as server:
            worker = threading.Thread(target=server.handle_request)
            worker.start()
            try:
                send_local(server.server_port, 8765, "/api/map", {"frame_id": "map"})
            finally:
                worker.join(timeout=4)
        self.assertEqual(requests, [("/api/map", "127.0.0.1:8765", {"frame_id": "map"})])
