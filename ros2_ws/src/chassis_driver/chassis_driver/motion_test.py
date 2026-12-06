"""Run a right-turn loop for comparing wheel and IMU odometry."""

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
    heading: float | None = None
    return_to_start: bool = False
    fit_return_corner: bool = False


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

COUNTDOWN = Step("starting in 8 seconds", 8.0)
PAUSE = Step("pause", 2.0)
LEFT = Step("turn left", TURN_SECONDS, linear_x=LINEAR_SPEED, angular_z=TURN_SPEED)
RIGHT = Step("turn right", TURN_SECONDS, linear_x=LINEAR_SPEED, angular_z=-TURN_SPEED)
FINAL_STOP = Step("final stop", 2.0)

TURN_STEPS = (COUNTDOWN, RIGHT, PAUSE, LEFT, FINAL_STOP)

IN_PLACE_SIDE = 0.20
AKM_FIRST_STRAIGHT = 1.0
AKM_SIDE_STRAIGHT = 0.45
LOOP_TURN_SPEED = 0.40
LOOP_TURN_TIMEOUT = 60.0
RETURN_TOLERANCE = 0.05
HEADING_TOLERANCE = math.radians(4)
WRONG_TURN_TOLERANCE = math.radians(8)
MAX_HOME_HEADING_ERROR = math.radians(75)
PROGRESS_TIMEOUT = 6.0
SETTLE = Step("settle", 0.6)


def loop_steps(turn_in_place, first_straight_m=AKM_FIRST_STRAIGHT):
    if not math.isfinite(first_straight_m) or first_straight_m <= 0.0:
        raise ValueError("first_straight_m must be finite and positive")

    speed = 0.08 if turn_in_place else LINEAR_SPEED
    arc_speed = 0.0 if turn_in_place else speed
    first_leg = IN_PLACE_SIDE if turn_in_place else first_straight_m
    side_leg = IN_PLACE_SIDE if turn_in_place else AKM_SIDE_STRAIGHT
    quarter_turn = math.pi / 2.0
    steps = [COUNTDOWN, Step("forward", 10.0, speed, distance=first_leg, heading=0.0)]
    for corner in range(1, 4):
        heading = -corner * quarter_turn
        steps.extend((
            SETTLE,
            Step(f"right turn {corner}/3", LOOP_TURN_TIMEOUT, arc_speed, -LOOP_TURN_SPEED, heading=heading),
            SETTLE,
        ))
        if corner < 3:
            steps.append(Step(
                "forward", 10.0, speed, distance=side_leg, heading=heading,
                fit_return_corner=corner == 2 and not turn_in_place,
            ))
    return_speed = 0.05 if turn_in_place else speed
    steps.extend((
        Step("return to start", 14.0, return_speed, heading=-3 * quarter_turn, return_to_start=True),
        FINAL_STOP,
    ))
    return steps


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
        self.declare_parameter("turn_in_place", False)
        self.declare_parameter("right_turn_positive", True)
        self.declare_parameter("first_straight_m", AKM_FIRST_STRAIGHT)
        turn_in_place = self.get_parameter("turn_in_place").value
        if self.get_parameter("turn_only").value:
            self._steps = tuple(
                replace(step, linear_x=0.0) if turn_in_place and step.angular_z else step
                for step in TURN_STEPS
            )
        else:
            self._steps = loop_steps(turn_in_place, self.get_parameter("first_straight_m").value)
        self._turn_sign = -1.0 if self.get_parameter("right_turn_positive").value else 1.0
        self._pose: Pose | None = None
        self._start_pose: Pose | None = None
        self._step_pose: Pose | None = None
        self._turn_radii: list[float] = []
        self._progress = 0.0
        self._progress_time = 0.0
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
        self._wheel_yaw = YawFeedback()
        self._imu_yaw = YawFeedback()
        self._battery_voltage = math.nan
        self._minimum_battery_voltage = math.inf
        self._timer = self.create_timer(
            0.05, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.get_logger().info("Waiting up to 20 seconds for chassis and IMU odometry feedback.")

    def _on_wheel(self, message):
        self._feedback_times["wheel"] = time.monotonic()
        twist = message.twist.twist
        self._peak_linear_speed = max(self._peak_linear_speed, abs(twist.linear.x))
        self._wheel_yaw.update(twist.angular.z, message.header.stamp)

    def _on_imu(self, message):
        self._feedback_times["imu"] = time.monotonic()
        self._imu_yaw.update(message.angular_velocity.z, message.header.stamp)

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
        if step.heading is not None and self._start_pose is None:
            self._start_pose = self._pose
        if step.fit_return_corner and self._turn_radii:
            # Start the last quarter-turn about one radius ahead of the start line.
            dx, dy = self._start_pose.displacement_to(self._pose)
            x_from_start = dx * math.cos(self._start_pose.yaw) + dy * math.sin(self._start_pose.yaw)
            step = replace(step, distance=max(0.0, x_from_start - self._mean_turn_radius()))
            self._steps[index] = step

        duration = step.seconds
        if step.heading is not None and not step.angular_z:
            distance = step.distance
            if step.return_to_start:
                distance = math.hypot(*self._start_pose.displacement_to(self._pose))
            duration = max(duration, 3.0 * distance / step.linear_x)
        self._step_end = now + duration
        self._progress = 0.0
        self._progress_time = now
        self._peak_linear_speed = 0.0
        self._wheel_yaw = YawFeedback()
        self._imu_yaw = YawFeedback()
        self._minimum_battery_voltage = math.inf
        self._command = Twist()
        self._command.linear.x = step.linear_x
        self._command.angular.z = step.angular_z
        if step.angular_z and step.heading is not None:
            target = math.degrees(step.heading)
            self.get_logger().info(f"{step.name}: target heading {target:+.0f} deg from start")
        elif step.heading is not None and not step.return_to_start:
            self.get_logger().info(f"{step.name}: {step.distance:.2f} m")
        else:
            self.get_logger().info(f"{step.name}: up to {duration:.2f} s")

    def _mean_turn_radius(self):
        return sum(self._turn_radii) / len(self._turn_radii)

    def _record_turn_radius(self):
        angle = abs(angle_error(self._pose.yaw, self._step_pose.yaw))
        if angle >= math.pi / 4.0:
            chord = math.hypot(*self._step_pose.displacement_to(self._pose))
            radius = chord / (2.0 * math.sin(angle / 2.0))
            if radius > 0.0:
                self._turn_radii.append(radius)
                self.get_logger().info(f"Estimated turn radius: {radius:.2f} m.")

    def _check_progress(self, progress, minimum_change, now):
        if progress >= self._progress + minimum_change:
            self._progress = progress
            self._progress_time = now
        elif now - self._progress_time >= PROGRESS_TIMEOUT:
            raise RuntimeError("odometry stopped progressing toward the target")

    def _loop_command(self, step, now):
        pose = self._pose
        heading = self._start_pose.yaw + step.heading
        error = angle_error(heading, pose.yaw)
        command = Twist()
        command.linear.x = step.linear_x
        if step.angular_z:
            turned_right = angle_error(self._step_pose.yaw, pose.yaw)
            if turned_right < -WRONG_TURN_TOLERANCE:
                raise RuntimeError("IMU measured a left turn; check right_turn_positive")
            if error >= -HEADING_TOLERANCE:
                return None
            self._check_progress(turned_right, math.radians(3), now)
            command.angular.z = self._turn_sign * step.angular_z
            return command

        if step.return_to_start:
            dx, dy = pose.displacement_to(self._start_pose)
            distance_home = math.hypot(dx, dy)
            if distance_home <= RETURN_TOLERANCE:
                return None
            error = angle_error(math.atan2(dy, dx), pose.yaw)
            if abs(error) > MAX_HOME_HEADING_ERROR:
                raise RuntimeError("start is outside the forward return path")
            start_distance = math.hypot(*self._step_pose.displacement_to(self._start_pose))
            self._check_progress(start_distance - distance_home, 0.025, now)
            if self._turn_radii:
                # Turn response measured at the same forward speed as this return leg.
                curvature = 2.0 * math.sin(error) / max(distance_home, 0.20)
                correction = curvature * self._mean_turn_radius() * LOOP_TURN_SPEED
                correction = max(-LOOP_TURN_SPEED, min(LOOP_TURN_SPEED, correction))
                command.angular.z = self._turn_sign * correction
                return command
        else:
            moved_x, moved_y = self._step_pose.displacement_to(pose)
            progress = moved_x * math.cos(heading) + moved_y * math.sin(heading)
            if progress >= step.distance:
                return None
            self._check_progress(progress, 0.025, now)

        correction = max(-0.25, min(0.25, error * 1.5))
        command.angular.z = self._turn_sign * correction
        return command

    def _check_step_feedback(self, step):
        peak_angular_speed = max(self._wheel_yaw.peak_rate, self._imu_yaw.peak_rate)
        if step.angular_z:
            battery = self._minimum_battery_voltage
            battery_text = f"{battery:.3f} V" if math.isfinite(battery) else "unknown"
            turn_sign = self._turn_sign if step.heading is not None else 1.0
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
        elif step.heading is None and step.angular_z and peak_angular_speed < MIN_ANGULAR_FEEDBACK:
            description = f"peak wheel/IMU yaw rate {peak_angular_speed:.3f} rad/s"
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
        step = self._steps[self._step_index]
        command = self._command if now < self._step_end else None
        if step.heading is not None:
            try:
                command = self._loop_command(step, now)
                if command is not None and now >= self._step_end:
                    raise RuntimeError("motion target timed out")
            except RuntimeError as error:
                self.stop()
                message = f"Test stopped during '{step.name}': {error}."
                if step.angular_z:
                    angle = math.degrees(angle_error(self._pose.yaw, self._step_pose.yaw))
                    message += f" Estimated turn so far: {angle:+.1f} deg."
                self.get_logger().error(message)
                return

        if command is not None:
            self._publisher.publish(command)
            return

        if (step.heading is None or step.angular_z) and not self._check_step_feedback(step):
            self.stop()
            return
        if step.heading is not None and step.angular_z and step.linear_x:
            self._record_turn_radius()
        next_step = self._step_index + 1
        if next_step < len(self._steps):
            self._begin_step(next_step, now)
            if self._steps[next_step].heading is None:
                self._publisher.publish(self._command)
            return

        self.stop()
        if self._start_pose is not None:
            offset = math.hypot(*self._start_pose.displacement_to(self._pose))
            logger = self.get_logger()
            if offset > RETURN_TOLERANCE:
                logger.warning(f"Stopped {offset:.2f} m from start in odometry, outside the return tolerance.")
            else:
                logger.info(f"Estimated stop distance from start: {offset:.2f} m.")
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
