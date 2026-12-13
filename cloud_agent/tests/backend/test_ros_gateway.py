"""Run with ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID on the board."""

import asyncio
import json
import os
from pathlib import Path
import tempfile
from threading import Event, Thread
from time import monotonic, sleep
import unittest

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sense_agent_interfaces.action import Explore
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from cloud_agent.backend.contracts import Intent, Waypoint, Waypoints
from cloud_agent.backend.ros.ros_bridge import Robot, RobotError, semantic_qos
from cloud_agent.backend.workflow import Tasks


class BoardFixture(Node):
    def __init__(self):
        super().__init__("agent_test_fixture")
        self.version = "test-map"
        self.safe = True
        self.hold = False
        self.in_action = Event()
        self.action_count = 0
        self.grid = self.create_publisher(OccupancyGrid, "/map", 1)
        self.wheel = self.create_publisher(Odometry, "/wheel/odom_raw", 1)
        self.safety = self.create_publisher(Bool, "/sense/safety_ready", 1)
        self.semantic = self.create_publisher(String, "/semantic_map/objects", semantic_qos())
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.05, self.publish_inputs)
        group = ReentrantCallbackGroup()
        self.actions = [
            ActionServer(self, ComputePathToPose, "/compute_path_to_pose", self.plan, callback_group=group),
            ActionServer(self, NavigateToPose, "/navigate_to_pose", self.navigate, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT),
            ActionServer(self, Explore, "/sense/explore", self.explore, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT),
        ]

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = stamp
        grid.info.width = grid.info.height = 10
        grid.info.resolution = 0.25
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 100
        self.grid.publish(grid)
        wheel = Odometry()
        wheel.header.stamp = stamp
        self.wheel.publish(wheel)
        self.safety.publish(Bool(data=self.safe))
        self.semantic.publish(String(data=json.dumps({
            "frame_id": "map", "map_version": self.version, "objects": []
        })))
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "map"
        tf.child_frame_id = "base_link"
        tf.transform.rotation.w = 1.0
        self.tf.sendTransform(tf)

    def plan(self, handle):
        result = ComputePathToPose.Result()
        result.path.header.frame_id = "map"
        result.path.poses = [handle.request.goal]
        handle.succeed()
        return result

    def navigate(self, handle):
        self.action_count += 1
        self.in_action.set()
        handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.2))
        deadline = monotonic() + 4
        while self.hold and monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                return NavigateToPose.Result()
            sleep(0.05)
        handle.succeed()
        return NavigateToPose.Result()

    def explore(self, handle):
        self.action_count += 1
        self.in_action.set()
        handle.publish_feedback(Explore.Feedback(phase="checking"))
        deadline = monotonic() + 4
        while self.hold and monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                return Explore.Result(reason="cancelled")
            sleep(0.05)
        handle.succeed()
        return Explore.Result(reason="finished")


@unittest.skipUnless(os.environ.get("ROS_LOCALHOST_ONLY") == "1" and os.environ.get("ROS_DOMAIN_ID") == "97",
                     "Use ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 for the isolated DDS tests")
class GatewayIntegration(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        rclpy.init(args=[])
        self.tmp = tempfile.TemporaryDirectory()
        self.board = BoardFixture()
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.board)
        self.thread = Thread(target=self.executor.spin)
        self.thread.start()
        self.lock = Path(self.tmp.name) / "motion.lock"
        self.robot = Robot(True, self.lock)
        self.point = Waypoint(id="desk", label="desk", x=1.0, y=1.0, yaw=0.0)

        async def ready():
            status = self.robot.status()
            return all(status[key] for key in ("pose", "live_grid", "safety_ready", "navigate_ready", "explore_ready"))

        await self.until(ready)

    async def asyncTearDown(self):
        self.robot.close()
        self.executor.shutdown()
        self.thread.join()
        self.board.destroy_node()
        rclpy.try_shutdown()
        self.tmp.cleanup()

    async def until(self, condition):
        deadline = monotonic() + 8
        while monotonic() < deadline:
            if await condition():
                return
            await asyncio.sleep(0.05)
        self.fail("DDS condition timed out")

    async def test_confirmation_then_navigation(self):
        class Classifier:
            async def classify(self, instruction):
                return Intent(task="navigate", category="desk")

        options = Waypoints(map_version="test-map", waypoints=[self.point])
        manager = Tasks(self.robot, Classifier(), options)
        try:
            task = manager.add("Navigate to desk")
            await task.runner
            self.assertEqual(task.status, "CONFIRM")
            self.assertEqual(task.data["options"][0]["id"], "desk")
            self.assertEqual(self.board.action_count, 0)
            with self.assertRaises(RobotError):
                manager.confirm(task, "unknown")
            manager.confirm(task, "desk")
            await task.runner
            self.assertEqual(task.status, "SUCCESS")
            self.assertEqual(self.board.action_count, 1)
            self.assertFalse(self.lock.exists())
            self.assertTrue(self.robot.map_png().startswith(b"\x89PNG"))
        finally:
            await manager.close()

    async def test_cancel_exploration(self):
        self.board.hold = True
        cancel = asyncio.Event()
        task = asyncio.create_task(self.robot.execute("test-map", None, cancel, lambda _: None))
        try:
            self.assertTrue(await asyncio.to_thread(self.board.in_action.wait, 6))
            cancel.set()
            with self.assertRaises(RobotError) as outcome:
                await task
            self.assertEqual(outcome.exception.status, "CANCELLED")
            self.assertFalse(self.lock.exists())
        finally:
            cancel.set()
            await asyncio.gather(task, return_exceptions=True)

    async def test_map_switch_cancels_navigation(self):
        self.board.hold = True
        cancel = asyncio.Event()
        task = asyncio.create_task(self.robot.execute("test-map", self.point, cancel, lambda _: None))
        try:
            self.assertTrue(await asyncio.to_thread(self.board.in_action.wait, 6))
            self.board.version = "changed-map"
            with self.assertRaises(RobotError) as outcome:
                await task
            self.assertEqual(outcome.exception.status, "STALE_MAP")
            self.assertFalse(self.lock.exists())
        finally:
            cancel.set()
            await asyncio.gather(task, return_exceptions=True)

    async def test_no_motion_without_safety_permit(self):
        self.board.safe = False

        async def revoked():
            return not self.robot.safety()

        await self.until(revoked)
        with self.assertRaises(RobotError) as outcome:
            await self.robot.execute("test-map", self.point, asyncio.Event(), lambda _: None)
        self.assertEqual(outcome.exception.status, "SAFETY_NOT_READY")
        self.assertEqual(self.board.action_count, 0)


if __name__ == "__main__":
    unittest.main()

