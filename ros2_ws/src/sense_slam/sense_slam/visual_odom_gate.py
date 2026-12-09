"""Forward reliable RGB-D velocity measurements to the planar EKF."""

import math

from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import OdomInfo

BAD_COVARIANCE = 9999.0
NANOSECONDS_PER_SECOND = 1_000_000_000


class VisualOdomGate(Node):
    def __init__(self):
        super().__init__("visual_odom_gate")
        odom_topic = self.declare_parameter("odom_topic", "/visual/odom").value
        info_topic = self.declare_parameter(
            "odom_info_topic", "/rgbd_odometry/odom_info"
        ).value
        output_topic = self.declare_parameter("output_topic", "/visual/odom_valid").value
        self.min_inliers = self.declare_parameter("min_inliers", 20).value
        self.min_inlier_ratio = self._positive_parameter("min_inlier_ratio", 0.25)
        self.min_consecutive_good = self.declare_parameter(
            "min_consecutive_good", 2
        ).value
        self.max_age_sec = self._positive_parameter("max_age_sec", 0.4)
        self.max_interval_sec = self._positive_parameter("max_interval_sec", 0.6)
        self.max_linear_speed = self._positive_parameter("max_linear_speed", 0.45)
        self.max_yaw_rate = self._positive_parameter("max_yaw_rate", 1.1)
        self.min_vx_variance = self._positive_parameter("min_vx_variance", 0.02)
        self.min_wz_variance = self._positive_parameter("min_wz_variance", 0.04)
        if self.min_inliers < 1 or self.min_consecutive_good < 1:
            raise ValueError("min_inliers and min_consecutive_good must be at least 1")
        if self.min_inlier_ratio > 1.0:
            raise ValueError("min_inlier_ratio must be at most 1.0")

        self._last_stamp_ns = None
        self._consecutive_good = 0
        self.publisher = self.create_publisher(
            Odometry, output_topic, qos_profile_sensor_data
        )
        self.odom_sub = Subscriber(
            self, Odometry, odom_topic, qos_profile=qos_profile_sensor_data
        )
        self.info_sub = Subscriber(
            self, OdomInfo, info_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = TimeSynchronizer([self.odom_sub, self.info_sub], queue_size=20)
        self.sync.registerCallback(self._on_pair)
        self.get_logger().info(f"Checking {odom_topic} with {info_topic} -> {output_topic}")

    def _positive_parameter(self, name, default):
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def _check_measurement(self, odom, info, stamp, now):
        if info.lost:
            return "tracking lost"
        if info.inliers < self.min_inliers:
            return f"only {info.inliers} inliers"
        if (
            info.matches < info.inliers
            or info.inliers < self.min_inlier_ratio * info.matches
        ):
            return f"weak match ({info.inliers}/{info.matches} inliers)"
        if odom.child_frame_id != "base_link":
            return f"unexpected velocity frame {odom.child_frame_id!r}"
        age_sec = (now - stamp).nanoseconds / NANOSECONDS_PER_SECOND
        if not -0.1 <= age_sec <= self.max_age_sec:
            return f"measurement age {age_sec:.3f} s"
        if not 0.0 < info.interval <= self.max_interval_sec:
            return f"registration interval {info.interval:.3f} s"
        twist = odom.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        if not (
            speed <= self.max_linear_speed
            and abs(twist.angular.z) <= self.max_yaw_rate
        ):
            return f"implausible velocity ({speed:.3f} m/s, {twist.angular.z:.3f} rad/s)"
        covariance = odom.twist.covariance
        if not all(0.0 < covariance[index] < BAD_COVARIANCE for index in (0, 35)):
            return "invalid velocity covariance"
        return None

    def _on_pair(self, odom, info):
        stamp = Time.from_msg(odom.header.stamp)
        now = self.get_clock().now()
        if self._last_stamp_ns is not None:
            interval_sec = (stamp.nanoseconds - self._last_stamp_ns) / NANOSECONDS_PER_SECOND
            if interval_sec <= 0.0:
                return
            if interval_sec > self.max_interval_sec:
                self._consecutive_good = 0
        self._last_stamp_ns = stamp.nanoseconds

        reason = self._check_measurement(odom, info, stamp, now)
        if reason:
            self._consecutive_good = 0
            self.get_logger().warning(
                f"Dropping visual odometry: {reason}", throttle_duration_sec=2.0
            )
            return

        self._consecutive_good = min(self._consecutive_good + 1, self.min_consecutive_good)
        if self._consecutive_good < self.min_consecutive_good:
            return

        # RTAB-Map reports registration variance here. Scale it by dt² to
        # approximate velocity variance, then keep a conservative noise floor.
        covariance = odom.twist.covariance
        interval_squared = info.interval ** 2
        covariance[0] = max(covariance[0] / interval_squared, self.min_vx_variance)
        covariance[35] = max(covariance[35] / interval_squared, self.min_wz_variance)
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
