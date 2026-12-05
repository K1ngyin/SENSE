"""Send one timed motion sequence for comparing wheel and IMU odometry."""

from dataclasses import dataclass
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu


@dataclass(frozen=True)
class Step:
    name: str
    seconds: float
    linear_x: float = 0.0
    angular_z: float = 0.0


LINEAR_SPEED = 0.10
TURN_SPEED = 0.30
STRAIGHT_SECONDS = 0.30 / LINEAR_SPEED
TURN_SECONDS = (math.pi / 2.0) / TURN_SPEED
FEEDBACK_TIMEOUT = 0.5
MIN_LINEAR_FEEDBACK = 0.02
MIN_ANGULAR_FEEDBACK = 0.05

STEPS = (
    Step("starting in 8 seconds", 8.0),
    Step("forward", STRAIGHT_SECONDS, linear_x=LINEAR_SPEED),
    Step("pause", 2.0),
    Step("reverse", STRAIGHT_SECONDS, linear_x=-LINEAR_SPEED),
    Step("pause", 2.0),
    Step("turn left", TURN_SECONDS, angular_z=TURN_SPEED),
    Step("pause", 2.0),
    Step("forward after the left turn", STRAIGHT_SECONDS, linear_x=LINEAR_SPEED),
    Step("pause", 2.0),
    Step("reverse", STRAIGHT_SECONDS, linear_x=-LINEAR_SPEED),
    Step("pause", 2.0),
    Step("turn right", TURN_SECONDS, angular_z=-TURN_SPEED),
    Step("final stop", 2.0),
)


class ChassisMotionTest(Node):
    def __init__(self):
        super().__init__("chassis_motion_test")
        self._publisher = self.create_publisher(Twist, "/chassis_test/cmd_vel", 1)
        self._feedback_times = {"wheel": -math.inf, "imu": -math.inf, "estimate": -math.inf}
        feedback_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, "/wheel/odom", self._on_wheel, feedback_qos)
        self.create_subscription(Imu, "/imu/data_raw", self._on_imu, feedback_qos)
        self.create_subscription(
            Odometry, "/chassis_test/imu_odom", self._on_estimate, feedback_qos
        )
        self.create_subscription(BatteryState, "/battery_state", self._on_battery, feedback_qos)

        self._start_deadline = time.monotonic() + 20.0
        self._step_index = None
        self._step_end = 0.0
        self._command = Twist()
        self._peak_linear_speed = 0.0
        self._peak_angular_speed = 0.0
        self._battery_voltage = math.nan
        self._timer = self.create_timer(
            0.05, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.get_logger().info("Waiting up to 20 seconds for chassis and IMU odometry feedback.")

    def _on_wheel(self, message):
        self._feedback_times["wheel"] = time.monotonic()
        twist = message.twist.twist
        self._peak_linear_speed = max(self._peak_linear_speed, abs(twist.linear.x))
        self._peak_angular_speed = max(self._peak_angular_speed, abs(twist.angular.z))

    def _on_imu(self, message):
        self._feedback_times["imu"] = time.monotonic()
        self._peak_angular_speed = max(self._peak_angular_speed, abs(message.angular_velocity.z))

    def _on_estimate(self, _message):
        self._feedback_times["estimate"] = time.monotonic()

    def _on_battery(self, message):
        self._battery_voltage = message.voltage

    def _missing_feedback(self, now):
        missing = [
            source for source, stamp in self._feedback_times.items()
            if now - stamp > FEEDBACK_TIMEOUT
        ]
        if self._publisher.get_subscription_count() == 0:
            missing.append("chassis command subscriber")
        return missing

    def _begin_step(self, index, now):
        step = STEPS[index]
        self._step_index = index
        self._step_end = now + step.seconds
        self._peak_linear_speed = 0.0
        self._peak_angular_speed = 0.0
        self._command = Twist()
        self._command.linear.x = step.linear_x
        self._command.angular.z = step.angular_z
        self.get_logger().info(f"{step.name}: {step.seconds:.2f} s")

    def _check_step_feedback(self, step):
        if step.linear_x and self._peak_linear_speed < MIN_LINEAR_FEEDBACK:
            description = f"peak wheel speed {self._peak_linear_speed:.3f} m/s"
        elif step.angular_z and self._peak_angular_speed < MIN_ANGULAR_FEEDBACK:
            description = f"peak wheel/IMU yaw rate {self._peak_angular_speed:.3f} rad/s"
        else:
            return True

        self.get_logger().error(
            f"Test stopped after '{step.name}': no motion detected in feedback ({description}). "
            f"Reported battery voltage: {self._battery_voltage:.3f} V. "
            "Check motor power, the chassis display and /diagnostics before relaunching."
        )
        return False

    def stop(self):
        self._publisher.publish(Twist())
        self._timer.cancel()

    def _tick(self):
        now = time.monotonic()
        missing = self._missing_feedback(now)
        if self._step_index is None:
            if now >= self._start_deadline:
                self.stop()
                self.get_logger().error("Test canceled after waiting 20 seconds for feedback.")
                return
            if missing:
                return
            self._begin_step(0, now)
        elif missing:
            self.stop()
            self.get_logger().error(f"Test stopped. Lost: {', '.join(missing)}. Relaunch to retry.")
            return
        elif now >= self._step_end:
            if not self._check_step_feedback(STEPS[self._step_index]):
                self.stop()
                return
            next_step = self._step_index + 1
            if next_step == len(STEPS):
                self.stop()
                self.get_logger().info("Test complete. RViz remains available to inspect the motion.")
                return
            self._begin_step(next_step, now)

        self._publisher.publish(self._command)


def main(args=None):
    rclpy.init(args=args)
    node = ChassisMotionTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
