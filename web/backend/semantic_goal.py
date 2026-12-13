"""Run one checked semantic goal in the navigation session's ROS domain."""

import json
from math import atan2, cos, floor, hypot, isfinite, pi, sin
import signal
import sys
from time import monotonic

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.srv import GetCostmap
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

GUARD_TOPIC = "/navigation/ready"
MARKER_TOPIC = "/navigation/semantic_goal"
INSCRIBED_OBSTACLE = 253


class Cancelled(Exception):
    pass


def report(phase, message="", **values):
    print(json.dumps({"phase": phase, "message": message, **values}, ensure_ascii=False), flush=True)


def approach_points(costmap, target, start):
    meta = costmap.metadata
    if costmap.header.frame_id != "map" or not 0 < meta.resolution or len(costmap.data) != meta.size_x * meta.size_y:
        raise ValueError("导航代价地图不可用。")
    origin = meta.origin.position
    rotation = meta.origin.orientation
    yaw = atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y**2 + rotation.z**2))
    c, s = cos(yaw), sin(yaw)

    def cost(x, y):
        dx, dy = x - origin.x, y - origin.y
        row = floor((-s * dx + c * dy) / meta.resolution)
        col = floor((c * dx + s * dy) / meta.resolution)
        if 0 <= col < meta.size_x and 0 <= row < meta.size_y:
            return costmap.data[row * meta.size_x + col]
        return 255

    x, y = target
    points = []
    for radius in (.65, .85, 1.05):
        for step in range(16):
            angle = step * pi / 8
            px, py = x + radius * cos(angle), y + radius * sin(angle)
            # Nav2 inflates the robot footprint in this map. Check a little
            # extra clearance around the proposed center, including unknown space.
            worst = max(cost(px + dx, py + dy) for dx, dy in (
                (0., 0.), (.12, 0.), (-.12, 0.), (0., .12), (0., -.12),
            ))
            if worst < INSCRIBED_OBSTACLE:
                score = hypot(px - start[0], py - start[1]) + worst / 100 + (radius - .65)
                points.append((score, px, py, atan2(y - py, x - px)))
    return [(px, py, angle) for _, px, py, angle in sorted(points)]


class SemanticGoal(Node):
    def __init__(self):
        super().__init__("sense_semantic_goal")
        self.ready = False
        self.interrupted = False
        self.request = None
        self.goal_handle = None
        self.last_feedback = 0.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, GUARD_TOPIC, self.on_ready, qos)
        self.marker = self.create_publisher(Marker, MARKER_TOPIC, qos)
        self.costmap = self.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def on_ready(self, message):
        self.ready = message.data

    def permitted(self):
        return self.ready and self.count_publishers(GUARD_TOPIC) == 1

    def spin_until(self, predicate, timeout, *, guard=False, interrupt=True):
        deadline = monotonic() + timeout
        while rclpy.ok():
            if interrupt and self.interrupted:
                raise Cancelled
            if guard and not self.permitted():
                raise ValueError("定位或导航条件失效，已结束自动导航。")
            if predicate():
                return True
            if monotonic() >= deadline:
                break
            rclpy.spin_once(self, timeout_sec=.1)
        return False

    def result(self, future, timeout, error, *, guard=True):
        if not self.spin_until(future.done, timeout, guard=guard):
            raise ValueError(error)
        return future.result()

    def initialized(self):
        if not (self.permitted() and self.costmap.service_is_ready()
                and self.planner.server_is_ready() and self.navigator.server_is_ready()):
            return False
        return self.tf.can_transform("map", "base_link", Time())

    def pose(self, point):
        x, y, yaw = point
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = sin(yaw / 2)
        pose.pose.orientation.w = cos(yaw / 2)
        return pose

    def plan(self, target, start):
        response = self.result(self.costmap.call_async(GetCostmap.Request()), 4, "导航代价地图读取超时。")
        points = approach_points(response.map, target, start)
        for point in points[:12]:
            pose = self.pose(point)
            sent = self.planner.send_goal_async(ComputePathToPose.Goal(goal=pose, use_start=False))
            handle = self.result(sent, 3, "Nav2 规划服务响应超时。")
            if not handle.accepted:
                continue
            result = self.result(handle.get_result_async(), 4, "Nav2 路径规划超时。")
            path = result.result.path.poses
            if result.status == GoalStatus.STATUS_SUCCEEDED and path:
                end = path[-1].pose.position
                if hypot(end.x - point[0], end.y - point[1]) <= .15:
                    return self.pose(point)
        raise ValueError("目标附近未找到可达停靠点，导航未启动。")

    def show_goal(self, pose):
        arrow = Marker(header=pose.header, ns="sense_goal", id=0, type=Marker.ARROW, action=Marker.ADD, pose=pose.pose)
        arrow.pose.position.z = .12
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .55, .14, .14
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = .10, .56, 1., 1.
        self.marker.publish(arrow)

    def feedback(self, message):
        distance = message.feedback.distance_remaining
        if isfinite(distance) and distance >= 0 and monotonic() - self.last_feedback >= 1:
            self.last_feedback = monotonic()
            report("navigating", distance=round(distance, 2))

    def navigate(self, target):
        if not self.spin_until(self.initialized, 55):
            raise ValueError("定位等待超时。请检查所选地图与现场，并在 RViz 确认定位。")
        pose = self.tf.lookup_transform("map", "base_link", Time()).transform.translation
        report("planning", "定位已就绪，正在查找目标附近的可达停靠点。")
        goal = self.plan(target, (pose.x, pose.y))
        if self.interrupted:
            raise Cancelled
        if not self.permitted():
            raise ValueError("定位条件失效，导航未启动。")
        self.show_goal(goal)
        self.request = self.navigator.send_goal_async(NavigateToPose.Goal(pose=goal), feedback_callback=self.feedback)
        self.goal_handle = self.result(self.request, 4, "等待 Nav2 接收目标超时。")
        if not self.goal_handle.accepted:
            raise ValueError("Nav2 拒绝了此目标。")
        report("navigating", "正在导航到所选目标附近。")
        outcome = self.result(self.goal_handle.get_result_async(), 180, "导航超时，已请求取消。")
        if outcome.status == GoalStatus.STATUS_SUCCEEDED:
            self.goal_handle = self.request = None
            report("succeeded", "已到达选定停靠点。")
        elif outcome.status == GoalStatus.STATUS_CANCELED:
            self.goal_handle = self.request = None
            report("cancelled", "导航已取消。")
        else:
            self.goal_handle = self.request = None
            raise ValueError("Nav2 未能到达目标，请查看 RViz 和板端日志。")

    def cancel_goal(self):
        if self.goal_handle is None and self.request is not None:
            if self.spin_until(self.request.done, .8, interrupt=False):
                self.goal_handle = self.request.result()
        if self.goal_handle is not None and self.goal_handle.accepted:
            request = self.goal_handle.cancel_goal_async()
            self.spin_until(request.done, 1.2, interrupt=False)


def main():
    x, y = json.load(sys.stdin)
    if not all(isfinite(value) for value in (x, y)):
        raise ValueError("invalid semantic point")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = SemanticGoal()

    def interrupt(*_):
        node.interrupted = True

    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, interrupt)
    try:
        node.navigate((x, y))
    except Cancelled:
        report("cancelled", "已取消导航。")
    except (ValueError, TransformException) as error:
        report("failed", str(error))
    finally:
        try:
            node.cancel_goal()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
