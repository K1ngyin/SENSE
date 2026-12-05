"""Forward RGB-D odometry to the EKF only while its tracking is credible."""

import math

from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo

BAD_COVARIANCE = 9999.0


class VisualOdomGate(Node):
    """Drop visual odometry paired with a lost or weak RTAB-Map estimate."""

    def __init__(self):
        super().__init__("visual_odom_gate")
        self.declare_parameter("odom_topic", "/visual/odom")
        self.declare_parameter("odom_info_topic", "/rgbd_odometry/odom_info")
        self.declare_parameter("output_topic", "/visual/odom_valid")
        self.declare_parameter("min_inliers", 20)

        odom_topic = self.get_parameter("odom_topic").value
        info_topic = self.get_parameter("odom_info_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.min_inliers = int(self.get_parameter("min_inliers").value)
        if self.min_inliers < 1:
            raise ValueError("min_inliers must be at least 1")

        self.publisher = self.create_publisher(
            Odometry, output_topic, qos_profile_sensor_data
        )
        self.odom_sub = Subscriber(
            self, Odometry, odom_topic, qos_profile=qos_profile_sensor_data
        )
        self.info_sub = Subscriber(
            self, OdomInfo, info_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = TimeSynchronizer(
            [self.odom_sub, self.info_sub], queue_size=20
        )
        self.sync.registerCallback(self._on_pair)
        self._last_drop_log_ns = 0
        self.get_logger().info(
            f"Gating {odom_topic} with {info_topic}; minimum inliers="
            f"{self.min_inliers}, output={output_topic}"
        )

    @staticmethod
    def _planar_covariance_is_valid(odom):
        # Covariance diagonal indices for x, y and yaw in a 6x6 ROS pose matrix.
        covariance = odom.pose.covariance
        for index in (0, 7, 35):
            variance = covariance[index]
            if (
                not math.isfinite(variance)
                or variance <= 0.0
                or variance >= BAD_COVARIANCE
            ):
                return False
        return True

    def _drop(self, reason):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_drop_log_ns >= 2_000_000_000:
            self.get_logger().warning(f"Dropping visual odometry: {reason}")
            self._last_drop_log_ns = now_ns

    def _on_pair(self, odom, info):
        if info.lost:
            self._drop("RTAB-Map reports tracking lost")
            return
        if info.inliers < self.min_inliers:
            self._drop(
                f"only {info.inliers} inliers (need {self.min_inliers})"
            )
            return
        if not self._planar_covariance_is_valid(odom):
            self._drop("x/y/yaw pose covariance is zero or invalid")
            return
        self.publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = VisualOdomGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
