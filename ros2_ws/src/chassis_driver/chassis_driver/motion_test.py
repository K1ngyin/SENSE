"""Run a right-angle trajectory for comparing wheel and IMU odometry."""

from dataclasses import dataclass, replace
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
    distance: float = 0.0
    heading_change: float | None = None
    wait_for_stop: bool = False


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def displacement_to(self, other):
        return other.x - self.x, other.y - self.y


def angle_error(target, current):
    difference = target - current
    return math.atan2(math.sin(difference), math.cos(difference))


LINEAR_SPEED = 0.10
TURN_SPEED = 0.30
TURN_SECONDS = (math.pi / 2.0) / TURN_SPEED
FEEDBACK_TIMEOUT = 0.5
MIN_LINEAR_FEEDBACK = 0.02
MIN_ANGULAR_FEEDBACK = 0.05
STOP_LINEAR_SPEED = 0.015
STOP_ANGULAR_SPEED = 0.04
STOP_HOLD_TIME = 0.35
STOP_CONFIRM_TIMEOUT = 2.0
TURN_PULSE_SECONDS = 1.0

COUNTDOWN = Step("starting in 8 seconds", 8.0, wait_for_stop=True)
PAUSE = Step("pause", 2.0, wait_for_stop=True)
LEFT = Step("turn left", TURN_SECONDS, linear_x=LINEAR_SPEED, angular_z=TURN_SPEED)
RIGHT = Step("turn right", TURN_SECONDS, linear_x=LINEAR_SPEED, angular_z=-TURN_SPEED)
FINAL_STOP = Step("final stop", 2.0, wait_for_stop=True)

TURN_STEPS = (COUNTDOWN, RIGHT, PAUSE, LEFT, FINAL_STOP)

STRAIGHT_DISTANCE = 1.0
ARC_TURN_SPEED = 0.40
TIMED_TURN_SECONDS = 4.0
ARC_TURN_TIMEOUT = 90.0
TURN_STOP_MARGIN = math.radians(2)
TURN_HEADING_TOLERANCE = math.radians(4)
WRONG_TURN_TOLERANCE = math.radians(8)
PROGRESS_TIMEOUT = 6.0
SETTLE = Step("settle", 0.6, wait_for_stop=True)


def right_angle_steps(turn_in_place, first_straight_m=STRAIGHT_DISTANCE, *,
                      timed=False, turn_sign=1.0, turn_seconds=TIMED_TURN_SECONDS):
    if not math.isfinite(first_straight_m) or first_straight_m <= 0.0:
        raise ValueError("first_straight_m must be finite and positive")

    speed = 0.08 if turn_in_place else LINEAR_SPEED
    if timed:
        if not math.isfinite(turn_seconds) or turn_seconds <= 0.0:
            raise ValueError("right_turn_seconds must be finite and positive")
        return (
            replace(COUNTDOWN, wait_for_stop=False),
            Step("first straight", first_straight_m / speed, linear_x=speed),
            Step("right turn", turn_seconds, linear_x=0.0 if turn_in_place else speed,
                 angular_z=-turn_sign * ARC_TURN_SPEED),
            Step("second straight", STRAIGHT_DISTANCE / speed, linear_x=speed),
        )

    return (
        COUNTDOWN,
        Step("first straight", 10.0, speed, distance=first_straight_m, heading_change=0.0),
        SETTLE,
        Step("right turn", ARC_TURN_TIMEOUT, linear_x=0.0 if turn_in_place else speed,
             angular_z=-ARC_TURN_SPEED, heading_change=-math.pi / 2.0),
        Step("second straight", 10.0, speed, distance=STRAIGHT_DISTANCE, heading_change=0.0),
        FINAL_STOP,
    )


@dataclass
class YawFeedback:
    peak_rate: float = 0.0
    angle: float = 0.0
    previous_rate: float = 0.0
    previous_stamp_ns: int | None = None

    def update(self, rate, stamp):
        if not math.isfinite(rate):
            return
        self.peak_rate = max(self.peak_rate, abs(rate))
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if self.previous_stamp_ns is not None:
            dt = (stamp_ns - self.previous_stamp_ns) * 1e-9
            if 0.0 < dt <= FEEDBACK_TIMEOUT:
                self.angle += 0.5 * (self.previous_rate + rate) * dt
        self.previous_rate = rate
        self.previous_stamp_ns = stamp_ns


class ChassisMotionTest(Node):
    def __init__(self):
        super().__init__("chassis_motion_test")
        self.declare_parameter("turn_only", False)
        self.declare_parameter("turn_probe", False)
        self.declare_parameter("turn_in_place", False)
        self.declare_parameter("right_turn_positive", True)
        self.declare_parameter("first_straight_m", STRAIGHT_DISTANCE)
        self.declare_parameter("timed_trajectory", False)
        self.declare_parameter("right_turn_seconds", TIMED_TURN_SECONDS)
        self._timed = False
        self._turn_sign = -1.0 if self.get_parameter("right_turn_positive").value else 1.0
        turn_in_place = self.get_parameter("turn_in_place").value
        if self.get_parameter("turn_probe").value:
            probe = Step("one-second right-turn probe", TURN_PULSE_SECONDS,
                         0.0 if turn_in_place else LINEAR_SPEED, -self._turn_sign * ARC_TURN_SPEED)
            self._steps = (COUNTDOWN, probe, FINAL_STOP)
        elif self.get_parameter("turn_only").value:
            self._steps = tuple(
                replace(step, linear_x=0.0) if turn_in_place and step.angular_z else step
                for step in TURN_STEPS
            )
        else:
            self._timed = self.get_parameter("timed_trajectory").value
            self._steps = right_angle_steps(
                turn_in_place, self.get_parameter("first_straight_m").value,
                timed=self._timed, turn_sign=self._turn_sign,
                turn_seconds=self.get_parameter("right_turn_seconds").value,
            )
        self._pose: Pose | None = None
        self._step_pose: Pose | None = None
        self._progress = 0.0
        self._progress_time = 0.0
        self._turn_pulse_end: float | None = None
        self._zero_since: float | None = None
        self._still_since: float | None = None
        self._stop_latched = False
        self._stop_status: bool | None = None
        self._wheel_speed = math.nan
        self._wheel_yaw_rate = math.nan
        self._gyro_yaw_rate = math.nan
        self._publisher = self.create_publisher(Twist, "/chassis_test/cmd_vel", 1)
        self._feedback_times = {"wheel": -math.inf, "imu": -math.inf, "estimate": -math.inf}
        if not self._timed:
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
        self._wheel_yaw = YawFeedback()
        self._imu_yaw = YawFeedback()
        self._battery_voltage = math.nan
        self._minimum_battery_voltage = math.inf
        callback = self._tick_timed if self._timed else self._tick
        self._timer = self.create_timer(0.05, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))
        if not self._timed:
            self.get_logger().info("Waiting up to 20 seconds for chassis and IMU odometry feedback.")

    def _on_wheel(self, message):
        self._feedback_times["wheel"] = time.monotonic()
        twist = message.twist.twist
        self._wheel_speed = math.hypot(twist.linear.x, twist.linear.y)
        self._wheel_yaw_rate = twist.angular.z
        self._peak_linear_speed = max(self._peak_linear_speed, abs(twist.linear.x))
        self._wheel_yaw.update(twist.angular.z, message.header.stamp)

    def _on_imu(self, message):
        rate = message.angular_velocity.z
        if not math.isfinite(rate):
            return
        self._feedback_times["imu"] = time.monotonic()
        self._gyro_yaw_rate = rate
        self._imu_yaw.update(rate, message.header.stamp)

    def _on_estimate(self, message):
        pose = message.pose.pose
        x, y = pose.position.x, pose.position.y
        q = pose.orientation
        if not all(math.isfinite(value) for value in (x, y, q.x, q.y, q.z, q.w)):
            return
        if math.hypot(q.x, q.y, q.z, q.w) < 1e-6:
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))
        self._pose = Pose(x, y, yaw)
        self._feedback_times["estimate"] = time.monotonic()

    def _on_battery(self, message):
        self._battery_voltage = message.voltage
        self._minimum_battery_voltage = min(self._minimum_battery_voltage, message.voltage)

    def _missing_feedback(self, now):
        missing = [
            source for source, stamp in self._feedback_times.items()
            if now - stamp > FEEDBACK_TIMEOUT
        ]
        if self._publisher.get_subscription_count() == 0:
            missing.append("chassis command subscriber")
        return missing

    def _begin_step(self, index, now):
        step = self._steps[index]
        self._step_index = index
        self._step_pose = self._pose

        duration = step.seconds
        if step.heading_change is not None and not step.angular_z:
            duration = max(duration, 3.0 * step.distance / step.linear_x)
        self._step_end = now + duration
        self._progress = 0.0
        self._progress_time = now
        self._turn_pulse_end = None
        self._peak_linear_speed = 0.0
        self._wheel_yaw = YawFeedback()
        self._imu_yaw = YawFeedback()
        self._minimum_battery_voltage = math.inf
        self._command = Twist()
        self._command.linear.x = step.linear_x
        self._command.angular.z = step.angular_z
        if self._timed:
            self.get_logger().info(
                f"{step.name}: {duration:.2f} s, linear.x={step.linear_x:.2f} m/s, "
                f"angular.z={step.angular_z:+.2f} rad/s."
            )
        elif step.angular_z and step.heading_change is not None:
            target = math.degrees(step.heading_change)
            self.get_logger().info(f"{step.name}: target heading change {target:+.0f} deg")
        elif step.heading_change is not None:
            self.get_logger().info(f"{step.name}: {step.distance:.2f} m")
        else:
            self.get_logger().info(f"{step.name}: up to {duration:.2f} s")

    def _check_progress(self, progress, minimum_change, now):
        if progress >= self._progress + minimum_change:
            self._progress = progress
            self._progress_time = now
        elif now - self._progress_time >= PROGRESS_TIMEOUT:
            raise RuntimeError("odometry stopped progressing toward the target")

    def _straight_command(self, step, now):
        pose = self._pose
        command = Twist()
        command.linear.x = step.linear_x
        heading = self._step_pose.yaw + step.heading_change
        error = angle_error(heading, pose.yaw)
        moved_x, moved_y = self._step_pose.displacement_to(pose)
        progress = moved_x * math.cos(heading) + moved_y * math.sin(heading)
        if progress >= step.distance:
            self.get_logger().info(f"{step.name} reached {progress:.2f} m in odometry.")
            return None
        self._check_progress(progress, 0.025, now)

        correction = max(-0.25, min(0.25, error * 1.5))
        command.angular.z = self._turn_sign * correction
        return command

    def _turn_command(self, step, now):
        # Keep integrating through each stop so any coast counts toward the same turn.
        turned_right = -self._imu_yaw.angle
        remaining = -step.heading_change - turned_right
        if turned_right < -WRONG_TURN_TOLERANCE:
            raise RuntimeError("IMU measured a left turn; check right_turn_positive")

        if self._turn_pulse_end is not None and (
            self._zero_since is not None or now >= self._turn_pulse_end or remaining <= TURN_STOP_MARGIN
        ):
            if not self._check_stop(now):
                return Twist()
            self._turn_pulse_end = None
            if remaining < -TURN_HEADING_TOLERANCE:
                raise RuntimeError("right turn exceeded its heading tolerance after stopping")
            if remaining <= TURN_HEADING_TOLERANCE:
                if step.linear_x:
                    chord = math.hypot(*self._step_pose.displacement_to(self._pose))
                    radius = chord / (2.0 * math.sin(turned_right / 2.0))
                    self.get_logger().info(f"Estimated turn radius: {radius:.2f} m.")
                self.get_logger().info(f"Right turn stopped at {math.degrees(turned_right):.1f} deg.")
                return None

        self._check_progress(turned_right, math.radians(3), now)
        if self._turn_pulse_end is None:
            self._turn_pulse_end = now + TURN_PULSE_SECONDS
        command = Twist()
        command.linear.x = step.linear_x
        command.angular.z = self._turn_sign * step.angular_z
        return command

    def _check_step_feedback(self, step):
        peak_angular_speed = max(self._wheel_yaw.peak_rate, self._imu_yaw.peak_rate)
        if step.angular_z:
            battery = self._minimum_battery_voltage
            battery_text = f"{battery:.3f} V" if math.isfinite(battery) else "unknown"
            turn_sign = self._turn_sign if step.heading_change is not None else 1.0
            self.get_logger().info(
                f"{step.name} feedback: angular.z sent {turn_sign * step.angular_z:+.3f} rad/s, "
                f"peak wheel speed {self._peak_linear_speed:.3f} m/s, "
                f"wheel {math.degrees(self._wheel_yaw.angle):+.1f} deg "
                f"(peak {self._wheel_yaw.peak_rate:.3f} rad/s), "
                f"IMU {math.degrees(self._imu_yaw.angle):+.1f} deg "
                f"(peak {self._imu_yaw.peak_rate:.3f} rad/s), "
                f"minimum reported battery voltage {battery_text}."
            )
        if step.linear_x and self._peak_linear_speed < MIN_LINEAR_FEEDBACK:
            description = f"peak wheel speed {self._peak_linear_speed:.3f} m/s"
        elif step.heading_change is None and step.angular_z and peak_angular_speed < MIN_ANGULAR_FEEDBACK:
            description = f"peak wheel/IMU yaw rate {peak_angular_speed:.3f} rad/s"
        else:
            return True

        self.get_logger().error(
            f"Test stopped after '{step.name}': no motion detected in feedback ({description}). "
            f"Reported battery voltage: {self._battery_voltage:.3f} V. "
            "Check motor power, the chassis display and /diagnostics before relaunching."
        )
        return False

    def _publish_command(self, command, now):
        if command.linear.x or command.angular.z:
            self._zero_since = None
            self._still_since = None
        elif self._zero_since is None:
            self._zero_since = now
        self._publisher.publish(command)

    def _stop_confirmed(self, now):
        fresh = all(
            self._zero_since < self._feedback_times[sensor] <= now
            and now - self._feedback_times[sensor] <= FEEDBACK_TIMEOUT
            for sensor in ("wheel", "imu")
        )
        stationary = (
            self._wheel_speed <= STOP_LINEAR_SPEED
            and abs(self._wheel_yaw_rate) <= STOP_ANGULAR_SPEED
            and abs(self._gyro_yaw_rate) <= STOP_ANGULAR_SPEED
        )
        if not fresh or not stationary:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = now
        return now - self._still_since >= STOP_HOLD_TIME

    def _check_stop(self, now):
        if self._zero_since is None:
            return False
        if self._stop_confirmed(now):
            return True
        if now - self._zero_since >= STOP_CONFIRM_TIMEOUT:
            raise RuntimeError("stop not confirmed by wheel and IMU feedback")
        return False

    def stop(self):
        self._stop_latched = True
        self._publish_command(Twist(), time.monotonic())

    def _hold_stop(self, now):
        self._publish_command(Twist(), now)
        if self._stop_confirmed(now):
            if self._stop_status is not True:
                self.get_logger().info("Stop confirmed by wheel and IMU feedback; holding zero velocity.")
                self._stop_status = True
        elif now - self._zero_since >= STOP_CONFIRM_TIMEOUT and self._stop_status is not False:
            self._stop_status = False
            self.get_logger().error(
                "Stop unconfirmed; continuing to send zero velocity. "
                f"Wheel speed {self._wheel_speed:.3f} m/s, wheel yaw {self._wheel_yaw_rate:+.3f} rad/s, "
                f"IMU yaw {self._gyro_yaw_rate:+.3f} rad/s. If the chassis is moving, use the hardware stop."
            )

    def _tick_timed(self):
        now = time.monotonic()
        if self._stop_latched:
            self._publish_command(Twist(), now)
            return

        if self._step_index is None:
            self._begin_step(0, now)
        elif now >= self._step_end:
            next_step = self._step_index + 1
            if next_step == len(self._steps):
                self.stop()
                self.get_logger().info("Timed trajectory complete; holding zero velocity.")
                return
            self._begin_step(next_step, now)

        self._publish_command(self._command, now)

    def _tick(self):
        now = time.monotonic()
        if self._stop_latched:
            self._hold_stop(now)
            return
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
        step = self._steps[self._step_index]
        try:
            if step.wait_for_stop:
                self._publish_command(Twist(), now)
                if not self._check_stop(now) or now < self._step_end:
                    return
                command = None
            elif step.heading_change is not None:
                if now >= self._step_end:
                    raise RuntimeError("motion target timed out")
                command = self._turn_command(step, now) if step.angular_z else self._straight_command(step, now)
            else:
                command = self._command if now < self._step_end else None
        except RuntimeError as error:
            self.stop()
            message = f"Test stopped during '{step.name}': {error}."
            if step.angular_z:
                angle = math.degrees(self._imu_yaw.angle)
                message += f" Estimated turn so far: {angle:+.1f} deg."
            self.get_logger().error(message)
            return

        if command is not None:
            self._publish_command(command, now)
            return

        if (step.heading_change is None or step.angular_z) and not self._check_step_feedback(step):
            self.stop()
            return
        next_step = self._step_index + 1
        if next_step < len(self._steps):
            self._begin_step(next_step, now)
            if self._steps[next_step].wait_for_stop:
                self._publish_command(Twist(), now)
            return

        self.stop()
        self.get_logger().info("Test complete. RViz remains available to inspect the motion.")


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
