"""Opt-in ROS Action for the existing SENSE exploration controller."""

import json
import os
import signal
from time import monotonic

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from sense_agent_interfaces.action import Explore
from sense_explore.node import Explorer
from std_msgs.msg import Bool, String

from .ros_bridge import semantic_qos


class ExplorationAction(Explorer):
    def __init__(self):
        super().__init__()
        if not self.move or self.cmd.topic_name == "/cmd_vel":
            raise ValueError("启用探索 Action 需要 move:=true 并将 /cmd_vel 重映射到本地安全仲裁输入。")
        self.ready = self.version = None
        self.reserved = False
        self.goal_handle = self.finished = None
        self.deadline = self.last_feedback = 0.0
        self.moved = False
        self.create_subscription(Bool, "/sense/safety_ready", self.set_ready, 1)
        self.create_subscription(String, "/semantic_map/objects", self.set_version, semantic_qos())
        self.server = ActionServer(self, Explore, "/sense/explore", execute_callback=self.execute,
                                   goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def set_ready(self, msg):
        self.ready = monotonic() if msg.data else None

    def set_version(self, msg):
        try:
            data = json.loads(msg.data)
            self.version = data["map_version"] if data["frame_id"] == "map" else None
        except (KeyError, TypeError, ValueError, RecursionError):
            self.version = None

    def permits(self, version):
        return (self.ready is not None and monotonic() - self.ready < 1.0
                and self.count_publishers("/sense/safety_ready") == 1
                and self.count_publishers("/semantic_map/objects") == 1
                and version == self.version)

    def goal(self, goal):
        if self.reserved or not self.permits(goal.map_version) or not 1 <= goal.duration_seconds <= 45:
            return GoalResponse.REJECT
        self.reserved = True
        return GoalResponse.ACCEPT

    async def execute(self, handle):
        self.discard_plan()
        self.recovery.interrupt(self.get_clock().now().nanoseconds, False)
        self.anchor = self.pause = self.no_route = None
        self.moved = False
        self.deadline = monotonic() + handle.request.duration_seconds
        self.goal_handle, self.finished = handle, Future()
        try:
            status, reason = await self.finished
            {"success": handle.succeed, "cancel": handle.canceled, "fail": handle.abort}[status]()
            return Explore.Result(reason=reason)
        finally:
            self.finished = self.goal_handle = None
            self.reserved = False

    def tick(self):
        if self.goal_handle is None or self.finished.done():
            return
        now = monotonic()
        outcome = None
        if self.goal_handle.is_cancel_requested:
            outcome = ("cancel", "已结束探索控制。")
        elif not self.permits(self.goal_handle.request.map_version):
            outcome = ("fail", "地图版本变更或本地安全许可失效。")
        elif now >= self.deadline:
            outcome = (("success", "本轮探索已结束。") if self.moved
                       else ("fail", "本轮未找到可执行的探索路线。"))
        if outcome:
            self.output("exploration action ended")
            self.finished.set_result(outcome)
            return

        super().tick()
        if self.status in {"exploring", "recovering: verified reverse"}:
            self.moved = True
        if now - self.last_feedback > 0.5:
            self.goal_handle.publish_feedback(Explore.Feedback(phase=self.status or "waiting"))
            self.last_feedback = now


def main():
    if os.environ.get("SENSE_EXPLORE_ENABLED") != "1":
        raise SystemExit("请由板端操作员配置 SENSE_EXPLORE_ENABLED=1。")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        node = ExplorationAction()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if node is not None:
            try:
                if rclpy.ok() and node.goal_handle is not None:
                    node.output("exploration action shutdown")
            finally:
                node.worker.shutdown(wait=True, cancel_futures=True)
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

