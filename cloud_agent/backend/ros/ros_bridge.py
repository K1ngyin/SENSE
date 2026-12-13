"""Local ROS read adapter and bounded, cancellable action client."""

import asyncio
import logging
import os
from math import atan2, cos, floor, hypot, isfinite, sin
from pathlib import Path
from threading import Thread
from time import monotonic

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from pydantic import ValidationError
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sense_agent_interfaces.action import Explore
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from ...shared.map_image import render_grid_png
from ..contracts import SemanticMap

LOG = logging.getLogger(__name__)
TERMINAL = {GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED}


class RobotError(Exception):
    def __init__(self, status, message, uncertain=False):
        self.status, self.message, self.uncertain = status, message, uncertain
        super().__init__(message)


def semantic_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw(q):
    return atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Robot(Node):
    def __init__(self, enabled, interlock, saved=None):
        super().__init__("sense_agent_gateway")
        self.enabled, self.interlock = enabled, Path(interlock)
        self.saved = SemanticMap.model_validate_json(Path(saved).read_bytes()) if saved else None
        self.semantic = self.grid = self.wheel = self.ready = None
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.create_subscription(String, "/semantic_map/objects", self.read_semantic, semantic_qos())
        self.create_subscription(OccupancyGrid, "/map", self.read_grid, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/wheel/odom_raw", self.read_wheel, qos_profile_sensor_data)
        self.create_subscription(Bool, "/sense/safety_ready", self.read_ready, 1)
        self.plan = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.explore = ActionClient(self, Explore, "/sense/explore")
        self.ros_executor = SingleThreadedExecutor()
        self.ros_executor.add_node(self)
        self.thread = Thread(target=self.ros_executor.spin, daemon=True, name="sense-ros")
        self.thread.start()

    def close(self):
        self.ros_executor.shutdown()
        self.thread.join()
        self.destroy_node()

    def read_semantic(self, msg):
        try:
            self.semantic = SemanticMap.model_validate_json(msg.data) if len(msg.data) <= 4_000_000 else None
        except ValidationError:
            self.semantic = None

    def read_grid(self, msg):
        info = msg.info
        if (msg.header.frame_id == "map" and 0 < info.width * info.height <= 1_048_576
                and len(msg.data) == info.width * info.height and 0 < info.resolution <= 1):
            self.grid = (msg, monotonic())
        else:
            self.grid = None

    def read_wheel(self, msg):
        twist = msg.twist.twist
        self.wheel = (msg.header.stamp, twist.linear.x, twist.angular.z, monotonic())

    def read_ready(self, msg):
        self.ready = monotonic() if msg.data else None

    def live_map(self):
        return self.semantic if self.count_publishers("/semantic_map/objects") == 1 else None

    def snapshot(self):
        live = self.live_map()
        return (live, "live") if live else (self.saved, "saved" if self.saved else None)

    def recent(self, stamp, received, max_age):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        return -0.15 <= age <= max_age and monotonic() - received <= max_age

    def localization(self):
        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
            p = tf.transform.translation
            a = yaw(tf.transform.rotation)
            if self.recent(tf.header.stamp, monotonic(), 0.5) and all(map(isfinite, (p.x, p.y, a))):
                return {"x": p.x, "y": p.y, "yaw": a}
        except TransformException:
            pass
        return None

    def safety(self):
        ready = self.ready
        return (ready is not None and monotonic() - ready < 1.0
                and self.count_publishers("/sense/safety_ready") == 1)

    def grid_snapshot(self):
        sample = self.grid
        if (sample is not None and self.count_publishers("/map") == 1
                and self.recent(sample[0].header.stamp, sample[1], 4.5)):
            return sample[0]
        return None

    def status(self):
        semantic, source = self.snapshot()
        grid = self.grid_snapshot()
        return {
            "motion_enabled": self.enabled, "motion_locked": self.interlock.exists(),
            "safety_ready": self.safety(), "pose": self.localization(),
            "map_version": semantic.map_version if semantic else None, "map_source": source,
            "objects": len(semantic.objects) if semantic else 0, "live_grid": grid is not None,
            "navigate_ready": self.nav.server_is_ready() and self.plan.server_is_ready(),
            "explore_ready": self.explore.server_is_ready(),
        }

    def map_png(self):
        grid = self.grid_snapshot()
        if grid is None:
            raise RobotError("NO_MAP", "当前没有实时占据地图。")
        return render_grid_png(list(grid.data), grid.info.width, grid.info.height)

    def wheel_still(self):
        sample = self.wheel
        return (sample is not None and self.count_publishers("/wheel/odom_raw") == 1
                and self.recent(sample[0], sample[3], 0.4)
                and abs(sample[1]) <= 0.015 and abs(sample[2]) <= 0.05)

    def guard(self, version, target):
        semantic = self.live_map()
        if semantic is None or semantic.map_version != version:
            raise RobotError("STALE_MAP", "实时语义地图版本不可用或已变化。")
        if not self.safety():
            raise RobotError("SAFETY_NOT_READY", "本地安全监督未发出有效的运动许可。")
        grid = self.grid_snapshot()
        if grid is None or self.localization() is None:
            raise RobotError("LOCALIZATION_LOST", "占据地图或 map→base_link 位姿已失效。")
        if target is not None:
            info = grid.info
            origin = info.origin
            dx, dy = target.x - origin.position.x, target.y - origin.position.y
            angle = yaw(origin.orientation)
            if not all(map(isfinite, (dx, dy, angle))):
                raise RobotError("NO_MAP", "占据地图原点无效。")
            x = floor((cos(angle)*dx + sin(angle)*dy) / info.resolution)
            y = floor((-sin(angle)*dx + cos(angle)*dy) / info.resolution)
            if not 0 <= x < info.width or not 0 <= y < info.height or grid.data[y*info.width+x] != 0:
                raise RobotError("UNREACHABLE", "标注停靠点不在已知空闲区域。")

    def position(self, target):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = target.x, target.y
        pose.pose.orientation.z = sin(target.yaw / 2)
        pose.pose.orientation.w = cos(target.yaw / 2)
        return pose

    @staticmethod
    async def wait(future, seconds):
        deadline = monotonic() + seconds
        while not future.done() and monotonic() < deadline:
            await asyncio.sleep(0.05)
        if future.done():
            return future.result()
        raise TimeoutError

    async def action(self, client, goal, watch, feedback, seconds, *, motion):
        def cancel_late(future):
            try:
                late = future.result()
                if late.accepted:
                    late.cancel_goal_async()
            except Exception:
                LOG.exception("Could not cancel a late ROS goal acknowledgement")

        pending = client.send_goal_async(goal, feedback_callback=feedback)
        try:
            handle = await self.wait(pending, 3)
        except (Exception, asyncio.CancelledError):
            pending.add_done_callback(cancel_late)
            raise RobotError("UNKNOWN", "ROS Action 接收状态不明。", uncertain=motion) from None
        if not handle.accepted:
            raise RobotError("REJECTED", "板端 ROS Action 拒绝接受任务。")

        result = None
        deadline = monotonic() + seconds
        try:
            result = handle.get_result_async()
            while not result.done():
                watch()
                if monotonic() >= deadline:
                    raise RobotError("TIMEOUT", "达到任务时限，已请求取消。")
                await asyncio.sleep(0.1)
            reply = result.result()
        except (Exception, asyncio.CancelledError) as error:
            try:
                handle.cancel_goal_async()
                reply = await self.wait(result if result is not None else handle.get_result_async(), 5)
                if reply.status not in TERMINAL:
                    raise TimeoutError
            except (Exception, asyncio.CancelledError):
                raise RobotError("STOP_UNCONFIRMED", "ROS Action 未确认终止。", uncertain=motion) from None
            if isinstance(error, RobotError):
                raise error
            if isinstance(error, asyncio.CancelledError):
                raise RobotError("CANCELLED", "服务关闭，动作已终止。") from None
            LOG.exception("ROS Action result processing failed")
            raise RobotError("FAILED", "无法处理 ROS Action 反馈，动作已终止。") from error
        if reply.status not in TERMINAL:
            raise RobotError("UNKNOWN", "ROS Action 返回未知终态。", uncertain=motion)
        if reply.status == GoalStatus.STATUS_CANCELED:
            raise RobotError("CANCELLED", "板端已取消 Action。")
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            reason = reply.result.reason if isinstance(goal, Explore.Goal) else "板端 Action 执行失败。"
            raise RobotError("FAILED", reason)
        watch()
        return reply.result

    async def stopped(self):
        deadline = monotonic() + 3
        stable_since = None
        while monotonic() < deadline:
            if self.wheel_still():
                stable_since = stable_since or monotonic()
                if monotonic() - stable_since >= 0.4:
                    return True
            else:
                stable_since = None
            await asyncio.sleep(0.1)
        return False

    async def execute(self, version, target, cancel, progress):
        if not self.enabled:
            raise RobotError("MOTION_DISABLED", "板端尚未启用运动。")
        if self.interlock.exists():
            raise RobotError("MOTION_LOCKED", "上次运动状态待现场核实，板端运动已锁定。")

        def watch():
            if cancel.is_set():
                raise RobotError("CANCELLED", "板端 Action 已应请求结束。")
            self.guard(version, target)

        watch()
        client = self.nav if target else self.explore
        if not client.server_is_ready() or target and not self.plan.server_is_ready():
            raise RobotError("ACTION_UNAVAILABLE", "板端 ROS Action 尚未就绪。")
        if not self.wheel_still():
            raise RobotError("ODOMETRY_NOT_READY", "未收到新鲜且静止的车轮里程计。")

        if target:
            progress({"phase": "planning"})
            plan = await self.action(self.plan, ComputePathToPose.Goal(goal=self.position(target)),
                                     watch, None, 8, motion=False)
            if plan.path.header.frame_id != "map" or not plan.path.poses:
                raise RobotError("UNREACHABLE", "Nav2 未返回地图坐标系中的有效路径。")
            end = plan.path.poses[-1].pose.position
            error = hypot(end.x - target.x, end.y - target.y)
            if not isfinite(error) or error > 0.20:
                raise RobotError("UNREACHABLE", "Nav2 路径终点与标注停靠点不一致。")
            goal = NavigateToPose.Goal(pose=self.position(target))
        else:
            goal = Explore.Goal(map_version=version, duration_seconds=30)

        def report(msg):
            feedback = msg.feedback
            if target:
                distance = feedback.distance_remaining
                progress({"phase": "navigating", "distance_remaining": round(distance, 2) if isfinite(distance) else None})
            else:
                progress({"phase": feedback.phase})

        watch()
        if not self.wheel_still():
            raise RobotError("ODOMETRY_NOT_READY", "下发前车轮静止状态已失效。")
        with self.interlock.open("x", encoding="utf-8") as lock:
            lock.write(version + "\n")
            lock.flush()
            os.fsync(lock.fileno())
        try:
            result = await self.action(client, goal, watch, report, 100 if target else 40, motion=True)
        except RobotError as exc:
            if exc.uncertain:
                raise
            if not await self.stopped():
                raise RobotError("STOP_UNCONFIRMED", "动作已终止，车轮静止状态尚未确认。", True) from exc
            self.interlock.unlink()
            raise
        if not await self.stopped():
            raise RobotError("STOP_UNCONFIRMED", "动作已结束，车轮静止状态尚未确认。", True)
        self.interlock.unlink()
        return result

