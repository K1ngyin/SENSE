"""Enable Nav2 after visual localization and gate its velocity on live feedback."""

import math

from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info, MapGraph
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker


class NavigationGuard(Node):
    def __init__(self):
        super().__init__("navigation_guard")
        self.limits = {
            key: self.declare_parameter(key + "_timeout", value).value
            for key, value in dict(info=4.0, cloud=0.8, wheel=0.5, match=20.0).items()
        }
        self.stamps = {}
        self.first_ref = None
        self.pending_graph = None
        self.heading = None
        self.reset_ns = -1
        self.match_detail = ""
        self.has_map = False
        self.starting = None
        self.active = False
        self.ready = None
        self.moving = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(Bool, "/navigation/ready", latched)
        self.arrow = self.create_publisher(Marker, "/navigation/heading", latched)
        self.views = self.create_publisher(PoseArray, "/navigation/map_views", latched)
        self.graph_sub = self.create_subscription(MapGraph, "/mapGraph", self.on_graph, latched)
        self.output = self.create_publisher(Twist, "cmd_vel", 1)
        self.manager = self.create_client(
            ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes"
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(
            PoseWithCovarianceStamped, "/initialpose", self.on_initial_pose, 1
        )
        self.create_subscription(Info, "/info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, "/navigation/depth_cloud", self.on_cloud, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/wheel/odom_raw", lambda msg: self.record("wheel", msg),
            qos_profile_sensor_data,
        )
        self.create_subscription(Twist, "/navigation/cmd_vel", self.command, 1)
        self.create_timer(0.1, self.check)
        # RViz may drop the first marker before map -> base_link is available.
        self.create_timer(1.0, self.publish_heading)

    def publish_heading(self):
        if self.heading is not None:
            self.arrow.publish(self.heading)

    def on_graph(self, msg):
        if msg.header.frame_id != "map" or self.graph_sub is None:
            return
        # The latched graph can arrive before the first frame of /info.
        if self.first_ref is None:
            self.pending_graph = msg
            return
        # The read-only map has fixed poses. Exclude live localization nodes.
        poses = [
            pose for key, pose in zip(msg.poses_id, msg.poses)
            if 0 < key < self.first_ref
        ]
        if poses:
            self.views.publish(PoseArray(header=msg.header, poses=poses))
            self.get_logger().info(f"已显示 {len(poses)} 个建图位姿，蓝色箭头表示当时车头朝向。")
            self.destroy_subscription(self.graph_sub)
            self.graph_sub = None

    def record(self, key, msg):
        self.stamps[key] = Time.from_msg(msg.header.stamp).nanoseconds

    def on_map(self, msg):
        self.has_map = msg.header.frame_id == "map" and len(msg.data) > 0

    def on_initial_pose(self, msg):
        if msg.header.frame_id.lstrip("/") != "map":
            return
        # A new pose is a search hint. Discard matches from before this reset,
        # including RGB-D frames still being processed by RTAB-Map.
        self.reset_ns = self.get_clock().now().nanoseconds
        self.stamps.pop("match", None)
        self.match_detail = ""
        self.check()
        self.get_logger().info("已收到初始位姿，等待新画面与地图匹配。")

    def on_info(self, msg):
        if self.first_ref is None and msg.ref_id > 0:
            self.first_ref = msg.ref_id
            if self.pending_graph is not None:
                self.on_graph(self.pending_graph)
                self.pending_graph = None
        self.record("info", msg)
        if self.stamps["info"] <= self.reset_ns:
            return
        # map -> odom alone can be the saved end pose of the mapping session.
        if msg.loop_closure_id > 0 or msg.proximity_detection_id > 0:
            self.record("match", msg)
            self.match_detail = ""
        else:
            stats = dict(zip(msg.stats_keys, msg.stats_values))
            candidate = stats.get("Loop/Highest_hypothesis_id/")
            self.match_detail = ""
            if candidate and stats.get("Loop/RejectedHypothesis/"):
                pairs = stats.get("Loop/Visual_matches/", 0)
                inliers = stats.get("Loop/Visual_inliers/", 0)
                self.match_detail = (
                    f"候选帧 {candidate:.0f} 未通过验证，候选匹配 {pairs:.0f} 对，"
                    f"内点 {inliers:.0f} 对。"
                )

    def on_cloud(self, msg):
        if msg.width * msg.height:
            self.record("cloud", msg)

    def missing(self, keys=None):
        now = self.get_clock().now().nanoseconds
        if not self.has_map:
            return "map"
        for key in keys or self.limits:
            limit = self.limits[key]
            if key not in self.stamps or not 0 <= now - self.stamps[key] <= limit * 1e9:
                return key
        return ""

    def check(self):
        missing = self.missing()
        if not missing and self.starting is None and self.manager.service_is_ready():
            self.get_logger().info("Visual localization confirmed. Starting Nav2.")
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
            self.starting = self.manager.call_async(request)
            self.starting.add_done_callback(self.started)

        ready = self.active and not missing
        if ready != self.ready:
            self.ready = ready
            self.status.publish(Bool(data=ready))
            marker = Marker()
            marker.header.frame_id = "base_link"
            marker.frame_locked = True
            marker.type = Marker.ARROW
            marker.pose.position.z = 0.32
            marker.pose.orientation.w = 1.0
            marker.scale.x, marker.scale.y, marker.scale.z = 0.45, 0.09, 0.09
            marker.color.a = 1.0
            marker.color.r, marker.color.g = (0.0, 1.0) if ready else (1.0, 0.2)
            self.heading = marker
            self.arrow.publish(marker)
            if ready:
                self.get_logger().info("Navigation ready. Verify pose before sending a Nav2 Goal.")
        if missing:
            reason = f"Navigation blocked. Waiting for {missing}."
            if missing == "match":
                reason += (
                    " 尚未确认地图位置，禁止导航。" + self.match_detail
                    + "请用 2D Pose Estimate 标出车的实际位置和朝向，并让相机对准建图时的景物。"
                )
            self.get_logger().warn(reason, throttle_duration_sec=5.0)
            if self.moving:
                self.output.publish(Twist())
                self.moving = False

    def started(self, future):
        self.active = future.result().success
        if self.active:
            # Humble's RViz panel queries these once, before RTAB-Map normally locks.
            self.create_service(Trigger, "/navigation/is_active", self.nav_status)
            self.create_service(Trigger, "/navigation/is_localized", self.loc_status)
        else:
            self.get_logger().error("Nav2 startup failed. Check lifecycle logs and restart.")

    def nav_status(self, request, response):
        response.success = self.active
        return response

    def loc_status(self, request, response):
        response.success = not self.missing(("info", "match"))
        return response

    def command(self, msg):
        out = Twist()
        v, w = msg.linear.x, msg.angular.z
        if self.ready and not self.missing() and math.isfinite(v) and math.isfinite(w):
            out.linear.x = max(0.0, min(0.15, v))
            out.angular.z = max(-0.45, min(0.45, w))
        self.moving = bool(out.linear.x or out.angular.z)
        self.output.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
