"""ROS 2 node bridging STM32 chassis feedback and cmd_vel control."""

import glob
import math
import os
import queue
import threading
import time
from dataclasses import dataclass
from typing import Optional

import serial
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu

from chassis_driver.command_log import CommandLog
from chassis_driver.protocol import FeedbackFrame, FrameParser, encode_command_frame


@dataclass(frozen=True)
class ReceivedFrame:
    frame: FeedbackFrame
    received_monotonic: float
    ros_stamp: object


@dataclass
class PlanarPose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def integrate(self, vx: float, vy: float, wz: float, dt: float) -> None:
        delta_yaw = wz * dt
        midpoint_yaw = self.yaw + delta_yaw * 0.5
        self.x += (vx * math.cos(midpoint_yaw) - vy * math.sin(midpoint_yaw)) * dt
        self.y += (vx * math.sin(midpoint_yaw) + vy * math.cos(midpoint_yaw)) * dt
        yaw = self.yaw + delta_yaw
        self.yaw = math.atan2(math.sin(yaw), math.cos(yaw))


class ChassisDriverNode(Node):
    """Bidirectional ROS 2 bridge for STM32 chassis feedback and velocity commands."""

    def __init__(self) -> None:
        super().__init__("chassis_driver")

        self._declare_parameters()
        self._read_parameters()

        # Reliable publishers work with both reliable and best-effort subscribers.
        topic_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._odom_pub = self.create_publisher(Odometry, self._odom_topic, topic_qos)
        self._raw_odom_pub = self.create_publisher(Odometry, self._odom_topic + "_raw", topic_qos)
        self._imu_pub = self.create_publisher(Imu, self._imu_topic, topic_qos)
        self._battery_pub = self.create_publisher(
            BatteryState, self._battery_topic, topic_qos
        )
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, self._diagnostics_topic, 10
        )
        if not self._feedback_only:
            self._cmd_vel_sub = self.create_subscription(
                Twist, self._cmd_vel_topic, self._cmd_vel_callback, 10
            )

        self._frame_queue: queue.Queue[ReceivedFrame] = queue.Queue(maxsize=1000)
        self._stop_event = threading.Event()
        self._state_lock = threading.Lock()
        self._connected = False
        self._last_error = ""
        self._last_frame_monotonic: Optional[float] = None
        self._last_motor_flag: Optional[int] = None
        self._last_battery_v: Optional[float] = None
        self._valid_frame_count = 0
        self._bad_tail_count = 0
        self._bad_checksum_count = 0
        self._bytes_discarded = 0
        self._queue_drop_count = 0
        self._integration_gap_count = 0
        self._cmd_vx_m_s = 0.0
        self._cmd_wz_ros_rad_s = 0.0
        self._cmd_last_received_monotonic: Optional[float] = None
        self._cmd_state = "feedback_only" if self._feedback_only else "waiting"
        self._cmd_tx_count = 0
        self._cmd_nonzero_tx_count = 0
        self._cmd_last_nonzero_frame = b""
        self._cmd_rx_count = 0
        self._cmd_timeout_count = 0
        self._cmd_saturation_count = 0
        self._cmd_unsupported_count = 0
        self._cmd_invalid_count = 0
        self._cmd_current_saturated = False
        self._cmd_current_unsupported = False
        self._cmd_current_invalid = False
        self._cmd_last_transmitted_vx = 0.0
        self._cmd_last_transmitted_wz = 0.0
        self._last_cmd_timeout_transition = False
        self._last_rate_sample_time = time.monotonic()
        self._last_rate_sample_count = 0
        self._frame_rate_hz = 0.0

        self._raw_pose = PlanarPose()
        self._imu_pose = PlanarPose()
        self._last_odom_monotonic: Optional[float] = None

        self._command_log = None if self._feedback_only else CommandLog(self.get_logger())
        self._serial_thread = threading.Thread(
            target=self._serial_worker,
            name="chassis-serial-reader",
            daemon=True,
        )
        self._serial_thread.start()

        self._publish_timer = self.create_timer(self._publish_period_sec, self._publish_pending)
        self._diagnostics_timer = self.create_timer(
            self._diagnostics_period_sec, self._publish_diagnostics
        )

        command_mode = "feedback only" if self._feedback_only else f"subscribing to {self._cmd_vel_topic}"
        self.get_logger().info(
            f"Chassis driver started for {self._port} at {self._baudrate} baud; "
            f"{command_mode}; odometry yaw source: {self._odom_yaw_source}"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("feedback_only", False, ParameterDescriptor(read_only=True))
        defaults = {
            "port": "auto",
            "baudrate": 115200,
            "serial_timeout_sec": 0.01,
            "serial_write_timeout_sec": 0.1,
            "reconnect_interval_sec": 1.0,
            "frame_timeout_sec": 0.5,
            "max_integration_dt_sec": 0.25,
            "publish_period_sec": 0.005,
            "diagnostics_period_sec": 1.0,
            "odom_frame_id": "odom",
            "base_frame_id": "base_link",
            "imu_frame_id": "imu_link",
            "odom_topic": "/odom",
            "odom_yaw_source": "wheel",
            "imu_topic": "/imu/data_raw",
            "battery_topic": "/battery_state",
            "diagnostics_topic": "/diagnostics",
            "cmd_vel_topic": "/cmd_vel",
            "cmd_publish_rate_hz": 5.0,
            "cmd_vel_timeout_sec": 0.5,
            "max_linear_x_m_s": 0.2,
            "max_angular_z_rad_s": 0.5,
            "odom_pose_variance_xy_m2": 0.05,
            "odom_pose_variance_yaw_rad2": 0.1,
            "odom_twist_variance_xy_m2ps2": 0.02,
            "odom_twist_variance_wz_rad2ps2": 0.05,
            "imu_acceleration_variance_m2ps4": 0.0,
            "imu_angular_velocity_variance_rad2ps2": 0.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self) -> None:
        get = lambda name: self.get_parameter(name).value
        self._feedback_only = get("feedback_only")
        self._port = str(get("port"))
        self._baudrate = int(get("baudrate"))
        self._serial_timeout_sec = float(get("serial_timeout_sec"))
        self._serial_write_timeout_sec = float(get("serial_write_timeout_sec"))
        self._reconnect_interval_sec = float(get("reconnect_interval_sec"))
        self._frame_timeout_sec = float(get("frame_timeout_sec"))
        self._max_integration_dt_sec = float(get("max_integration_dt_sec"))
        self._publish_period_sec = float(get("publish_period_sec"))
        self._diagnostics_period_sec = float(get("diagnostics_period_sec"))

        self._odom_frame_id = str(get("odom_frame_id"))
        self._base_frame_id = str(get("base_frame_id"))
        self._imu_frame_id = str(get("imu_frame_id"))
        self._odom_topic = str(get("odom_topic"))
        self._odom_yaw_source = str(get("odom_yaw_source"))
        if self._odom_yaw_source not in ("wheel", "imu"):
            raise ValueError("parameter 'odom_yaw_source' must be 'wheel' or 'imu'")
        self._imu_topic = str(get("imu_topic"))
        self._battery_topic = str(get("battery_topic"))
        self._diagnostics_topic = str(get("diagnostics_topic"))
        self._cmd_vel_topic = str(get("cmd_vel_topic"))
        self._cmd_publish_rate_hz = float(get("cmd_publish_rate_hz"))
        self._cmd_vel_timeout_sec = float(get("cmd_vel_timeout_sec"))
        self._max_linear_x_m_s = float(get("max_linear_x_m_s"))
        self._max_angular_z_rad_s = float(get("max_angular_z_rad_s"))

        self._odom_pose_variance_xy = float(get("odom_pose_variance_xy_m2"))
        self._odom_pose_variance_yaw = float(get("odom_pose_variance_yaw_rad2"))
        self._odom_twist_variance_xy = float(get("odom_twist_variance_xy_m2ps2"))
        self._odom_twist_variance_wz = float(get("odom_twist_variance_wz_rad2ps2"))
        self._imu_acceleration_variance = float(get("imu_acceleration_variance_m2ps4"))
        self._imu_angular_velocity_variance = float(
            get("imu_angular_velocity_variance_rad2ps2")
        )

        if not self._port:
            raise ValueError("parameter 'port' must not be empty")
        if self._baudrate <= 0:
            raise ValueError("parameter 'baudrate' must be positive")
        for name, value in (
            ("serial_timeout_sec", self._serial_timeout_sec),
            ("serial_write_timeout_sec", self._serial_write_timeout_sec),
            ("reconnect_interval_sec", self._reconnect_interval_sec),
            ("frame_timeout_sec", self._frame_timeout_sec),
            ("max_integration_dt_sec", self._max_integration_dt_sec),
            ("publish_period_sec", self._publish_period_sec),
            ("diagnostics_period_sec", self._diagnostics_period_sec),
            ("cmd_publish_rate_hz", self._cmd_publish_rate_hz),
            ("cmd_vel_timeout_sec", self._cmd_vel_timeout_sec),
            ("max_linear_x_m_s", self._max_linear_x_m_s),
            ("max_angular_z_rad_s", self._max_angular_z_rad_s),
        ):
            if value <= 0.0:
                raise ValueError(f"parameter '{name}' must be positive")
        for name, value in (
            ("odom_pose_variance_xy_m2", self._odom_pose_variance_xy),
            ("odom_pose_variance_yaw_rad2", self._odom_pose_variance_yaw),
            ("odom_twist_variance_xy_m2ps2", self._odom_twist_variance_xy),
            ("odom_twist_variance_wz_rad2ps2", self._odom_twist_variance_wz),
            ("imu_acceleration_variance_m2ps4", self._imu_acceleration_variance),
            ("imu_angular_velocity_variance_rad2ps2", self._imu_angular_velocity_variance),
        ):
            if value < 0.0:
                raise ValueError(f"parameter '{name}' must be zero or positive")

        if self._max_linear_x_m_s > 32.767:
            raise ValueError("max_linear_x_m_s exceeds the command frame's int16 range")
        if self._max_angular_z_rad_s > 32.767:
            raise ValueError("max_angular_z_rad_s exceeds the command frame's int16 range")

    def _cmd_vel_callback(self, message: Twist) -> None:
        now = time.monotonic()
        requested = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        )
        invalid = not all(math.isfinite(value) for value in requested)
        unsupported = False if invalid else any(
            abs(value) > 1.0e-6
            for value in (
                message.linear.y,
                message.linear.z,
                message.angular.x,
                message.angular.y,
            )
        )

        if invalid:
            vx = 0.0
            wz = 0.0
            saturated = False
        else:
            vx = max(
                -self._max_linear_x_m_s,
                min(self._max_linear_x_m_s, message.linear.x),
            )
            wz = max(
                -self._max_angular_z_rad_s,
                min(self._max_angular_z_rad_s, message.angular.z),
            )
            saturated = vx != message.linear.x or wz != message.angular.z

        with self._state_lock:
            was_saturated = self._cmd_current_saturated
            was_unsupported = self._cmd_current_unsupported
            was_invalid = self._cmd_current_invalid
            self._cmd_rx_count += 1
            self._cmd_vx_m_s = vx
            self._cmd_wz_ros_rad_s = wz
            self._cmd_last_received_monotonic = now
            self._cmd_state = "invalid_zeroed" if invalid else "active"
            self._cmd_current_saturated = saturated
            self._cmd_current_unsupported = unsupported
            self._cmd_current_invalid = invalid
            if saturated:
                self._cmd_saturation_count += 1
            if unsupported:
                self._cmd_unsupported_count += 1
            if invalid:
                self._cmd_invalid_count += 1

        if invalid and not was_invalid:
            self.get_logger().warning("Non-finite cmd_vel received; sending zero velocity")
        if saturated and not was_saturated:
            self.get_logger().warning(
                "cmd_vel exceeded configured speed limits and was clipped"
            )
        if unsupported and not was_unsupported:
            self.get_logger().warning(
                "This L150 base cannot move laterally; unsupported Twist components are ignored"
            )

    def _serial_worker(self) -> None:
        last_reported_error = None
        command_period = 1.0 / self._cmd_publish_rate_hz
        last_command_was_nonzero = False
        while not self._stop_event.is_set():
            port = None
            parser = FrameParser()
            try:
                port_path = self._resolve_serial_port(self._port)
                port = serial.Serial(
                    port=port_path,
                    baudrate=self._baudrate,
                    timeout=self._serial_timeout_sec,
                    write_timeout=self._serial_write_timeout_sec,
                    exclusive=True,
                )
                with self._state_lock:
                    self._connected = True
                    self._last_error = ""
                last_reported_error = None
                self.get_logger().info(f"Opened chassis serial port {port_path}")
                next_command_time = time.monotonic()

                while not self._stop_event.is_set():
                    available = port.in_waiting
                    data = port.read(min(available, 512) if available > 0 else 1)
                    if data:
                        old_bad_tail = parser.bad_tail_count
                        old_bad_checksum = parser.bad_checksum_count
                        old_discarded = parser.bytes_discarded
                        frames = parser.feed(data)
                        with self._state_lock:
                            self._bad_tail_count += parser.bad_tail_count - old_bad_tail
                            self._bad_checksum_count += (
                                parser.bad_checksum_count - old_bad_checksum
                            )
                            self._bytes_discarded += parser.bytes_discarded - old_discarded

                        for frame in frames:
                            received_monotonic = time.monotonic()
                            if self._command_log is not None:
                                self._command_log.feedback = (time.monotonic_ns(), frame.vx_m_s, frame.wz_rad_s)
                            with self._state_lock:
                                self._valid_frame_count += 1
                                self._last_frame_monotonic = received_monotonic
                                self._last_motor_flag = frame.motor_flag
                                self._last_battery_v = frame.battery_v
                            ros_stamp = self.get_clock().now().to_msg()
                            self._enqueue_frame(
                                ReceivedFrame(frame, received_monotonic, ros_stamp)
                            )

                    if self._command_log is None:
                        continue
                    now = time.monotonic()
                    if now >= next_command_time or last_command_was_nonzero:
                        vx_m_s, wz_ros_rad_s, command_state = self._command_for_transmit(now)
                        # A stop edge (including command timeout) bypasses the periodic gate.
                        if now < next_command_time and (vx_m_s or wz_ros_rad_s):
                            continue
                        # The 2026 L150-C30D SE manual defines positive Z as
                        # counter-clockwise, matching ROS REP-103 angular.z.
                        command = encode_command_frame(vx_m_s, 0.0, wz_ros_rad_s)
                        self._command_log.write(port, command, command_state)
                        nonzero_command = any(command[3:9])
                        first_nonzero_command = False
                        with self._state_lock:
                            self._cmd_tx_count += 1
                            if nonzero_command:
                                first_nonzero_command = self._cmd_nonzero_tx_count == 0
                                self._cmd_nonzero_tx_count += 1
                                self._cmd_last_nonzero_frame = command
                            self._cmd_state = command_state
                            self._cmd_last_transmitted_vx = vx_m_s
                            self._cmd_last_transmitted_wz = wz_ros_rad_s
                        if first_nonzero_command:
                            self.get_logger().info(
                                f"First nonzero command written to {port_path}: {command.hex(' ')}"
                            )
                        if last_command_was_nonzero and not nonzero_command:
                            self.get_logger().info(f"Zero-velocity frame written to {port_path}: {command.hex(' ')}")
                        last_command_was_nonzero = nonzero_command
                        next_command_time = now + command_period

            except (serial.SerialException, OSError) as error:
                message = str(error)
                with self._state_lock:
                    self._connected = False
                    self._last_error = message
                if message != last_reported_error:
                    self.get_logger().warning(
                        f"Chassis serial unavailable ({message}); retrying"
                    )
                    last_reported_error = message
            finally:
                if port is not None:
                    try:
                        if self._command_log is not None:
                            # Retry the stop on orderly shutdown while the port is still open.
                            if self._stop_event.is_set():
                                self._write_shutdown_stop(port)
                            else:
                                self._command_log.write(
                                    port, encode_command_frame(0.0, 0.0, 0.0), 'disconnect_stop')
                    except (serial.SerialException, OSError) as error:
                        self.get_logger().warning(f"Could not write the stop frame before closing serial: {error}")
                    try:
                        port.close()
                    except (serial.SerialException, OSError):
                        pass
                with self._state_lock:
                    self._connected = False

            self._stop_event.wait(self._reconnect_interval_sec)

    def _write_shutdown_stop(self, port) -> None:
        command = encode_command_frame(0.0, 0.0, 0.0)
        successful = False
        last_error = None
        for attempt in range(3):
            if attempt:
                time.sleep(0.05)
            try:
                self._command_log.write(port, command, 'shutdown_stop')
                successful = True
            except (serial.SerialException, OSError) as error:
                last_error = error
        if not successful and last_error is not None:
            raise last_error

    @staticmethod
    def _resolve_serial_port(configured_port: str) -> str:
        if configured_port.strip().lower() != "auto":
            return configured_port

        stable_candidates = sorted(
            path for path in glob.glob("/dev/serial/by-id/*") if os.path.exists(path)
        )
        fallback_candidates = sorted(
            set(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
        )
        all_candidates = stable_candidates + fallback_candidates
        resolved_candidates = {}
        for path in all_candidates:
            resolved_candidates.setdefault(os.path.realpath(path), path)
        if len(resolved_candidates) == 1:
            resolved_path = next(iter(resolved_candidates))
            stable_path = next(
                (path for path in stable_candidates
                 if os.path.realpath(path) == resolved_path),
                None,
            )
            return stable_path or next(iter(resolved_candidates.values()))
        if len(resolved_candidates) > 1:
            raise serial.SerialException(
                "Multiple serial devices found for port='auto': " +
                ", ".join(all_candidates) +
                "; set the chassis port explicitly"
            )
        raise serial.SerialException(
            "No chassis serial device found; connect the chassis or set port:=/dev/ttyUSB0"
        )

    def _command_for_transmit(self, now: float):
        with self._state_lock:
            last_received = self._cmd_last_received_monotonic
            if last_received is None:
                self._cmd_state = "waiting"
                self._last_cmd_timeout_transition = False
                return 0.0, 0.0, "waiting"

            if now - last_received > self._cmd_vel_timeout_sec:
                if not self._last_cmd_timeout_transition:
                    self._cmd_timeout_count += 1
                self._last_cmd_timeout_transition = True
                self._cmd_state = "timeout_zeroed"
                return 0.0, 0.0, "timeout_zeroed"

            self._last_cmd_timeout_transition = False
            if self._cmd_current_invalid:
                self._cmd_state = "invalid_zeroed"
                return 0.0, 0.0, "invalid_zeroed"

            self._cmd_state = "active"
            return self._cmd_vx_m_s, self._cmd_wz_ros_rad_s, "active"

    def _enqueue_frame(self, received: ReceivedFrame) -> None:
        try:
            self._frame_queue.put_nowait(received)
            return
        except queue.Full:
            pass

        # Keep the most recent state if the ROS executor has fallen behind.
        try:
            self._frame_queue.get_nowait()
        except queue.Empty:
            pass
        with self._state_lock:
            self._queue_drop_count += 1
        try:
            self._frame_queue.put_nowait(received)
        except queue.Full:
            with self._state_lock:
                self._queue_drop_count += 1

    def _publish_pending(self) -> None:
        while True:
            try:
                received = self._frame_queue.get_nowait()
            except queue.Empty:
                break
            self._publish_frame(received)

    def _publish_frame(self, received: ReceivedFrame) -> None:
        frame = received.frame
        stamp = received.ros_stamp

        dt = None
        if self._last_odom_monotonic is not None:
            dt = received.received_monotonic - self._last_odom_monotonic
        self._last_odom_monotonic = received.received_monotonic

        use_imu_yaw = self._odom_yaw_source == "imu"
        gyro_z = frame.gyro_rad_s[2]
        if dt is not None and 0.0 < dt <= self._max_integration_dt_sec:
            self._raw_pose.integrate(frame.vx_m_s, frame.vy_m_s, frame.wz_rad_s, dt)
            if use_imu_yaw:
                self._imu_pose.integrate(frame.vx_m_s, frame.vy_m_s, gyro_z, dt)
        elif dt is not None and dt > self._max_integration_dt_sec:
            with self._state_lock:
                self._integration_gap_count += 1

        raw_odom = self._make_odom(frame, stamp, self._raw_pose, frame.wz_rad_s,
                                   self._odom_twist_variance_wz)
        self._raw_odom_pub.publish(raw_odom)
        odom = raw_odom
        if use_imu_yaw:
            gyro_variance = self._imu_angular_velocity_variance or self._odom_twist_variance_wz
            odom = self._make_odom(frame, stamp, self._imu_pose, gyro_z, gyro_variance)
        self._odom_pub.publish(odom)
        self._publish_imu(frame, stamp)
        self._publish_battery(frame, stamp)

    def _make_odom(self, frame: FeedbackFrame, stamp, pose: PlanarPose,
                   yaw_rate: float, yaw_rate_variance: float) -> Odometry:
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self._odom_frame_id
        message.child_frame_id = self._base_frame_id

        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
        message.pose.pose.orientation.z = math.sin(pose.yaw * 0.5)
        message.pose.pose.orientation.w = math.cos(pose.yaw * 0.5)
        message.pose.covariance = self._planar_covariance(
            self._odom_pose_variance_xy, self._odom_pose_variance_yaw
        )

        message.twist.twist.linear.x = frame.vx_m_s
        message.twist.twist.linear.y = frame.vy_m_s
        message.twist.twist.angular.z = yaw_rate
        message.twist.covariance = self._planar_covariance(
            self._odom_twist_variance_xy, yaw_rate_variance
        )
        return message

    def _publish_imu(self, frame: FeedbackFrame, stamp) -> None:
        message = Imu()
        message.header.stamp = stamp
        message.header.frame_id = self._imu_frame_id

        # This frame contains no orientation estimate.
        message.orientation_covariance[0] = -1.0
        message.angular_velocity.x = frame.gyro_rad_s[0]
        message.angular_velocity.y = frame.gyro_rad_s[1]
        message.angular_velocity.z = frame.gyro_rad_s[2]
        message.angular_velocity_covariance = self._imu_covariance(
            self._imu_angular_velocity_variance
        )
        message.linear_acceleration.x = frame.accel_m_s2[0]
        message.linear_acceleration.y = frame.accel_m_s2[1]
        message.linear_acceleration.z = frame.accel_m_s2[2]
        message.linear_acceleration_covariance = self._imu_covariance(
            self._imu_acceleration_variance
        )
        self._imu_pub.publish(message)

    def _publish_battery(self, frame: FeedbackFrame, stamp) -> None:
        message = BatteryState()
        message.header.stamp = stamp
        message.voltage = frame.battery_v
        message.percentage = float("nan")
        message.current = float("nan")
        message.charge = float("nan")
        message.capacity = float("nan")
        message.design_capacity = float("nan")
        message.temperature = float("nan")
        message.present = frame.battery_v > 0.0
        message.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        message.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        message.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self._battery_pub.publish(message)

    def _publish_diagnostics(self) -> None:
        now_monotonic = time.monotonic()
        with self._state_lock:
            connected = self._connected
            last_error = self._last_error
            last_frame = self._last_frame_monotonic
            motor_flag = self._last_motor_flag
            battery_v = self._last_battery_v
            valid_count = self._valid_frame_count
            bad_tail_count = self._bad_tail_count
            bad_checksum_count = self._bad_checksum_count
            bytes_discarded = self._bytes_discarded
            queue_drops = self._queue_drop_count
            integration_gaps = self._integration_gap_count
            cmd_state = self._cmd_state
            cmd_last_received = self._cmd_last_received_monotonic
            cmd_tx_count = self._cmd_tx_count
            cmd_nonzero_tx_count = self._cmd_nonzero_tx_count
            cmd_last_nonzero_frame = self._cmd_last_nonzero_frame
            cmd_rx_count = self._cmd_rx_count
            cmd_timeout_count = self._cmd_timeout_count
            cmd_saturation_count = self._cmd_saturation_count
            cmd_unsupported_count = self._cmd_unsupported_count
            cmd_invalid_count = self._cmd_invalid_count
            cmd_saturated = self._cmd_current_saturated
            cmd_unsupported = self._cmd_current_unsupported
            cmd_invalid = self._cmd_current_invalid
            cmd_last_tx_vx = self._cmd_last_transmitted_vx
            cmd_last_tx_wz = self._cmd_last_transmitted_wz

            sample_dt = now_monotonic - self._last_rate_sample_time
            if sample_dt > 0.0:
                self._frame_rate_hz = (valid_count - self._last_rate_sample_count) / sample_dt
                self._last_rate_sample_time = now_monotonic
                self._last_rate_sample_count = valid_count
            frame_rate = self._frame_rate_hz

        frame_age = None if last_frame is None else max(0.0, now_monotonic - last_frame)
        cmd_age = (
            None
            if cmd_last_received is None
            else max(0.0, now_monotonic - cmd_last_received)
        )
        motor_state = self._motor_state_name(motor_flag)

        status = DiagnosticStatus()
        status.name = "chassis_driver/serial_feedback"
        status.hardware_id = self._port
        status.level = DiagnosticStatus.OK
        status.message = "serial feedback is current"

        if not connected:
            status.level = DiagnosticStatus.ERROR
            status.message = "serial port is disconnected"
        elif frame_age is None:
            status.level = DiagnosticStatus.WARN
            status.message = "waiting for the first valid feedback frame"
        elif frame_age > self._frame_timeout_sec:
            status.level = DiagnosticStatus.ERROR
            status.message = "feedback frame timeout"
        elif motor_flag not in (0, 1):
            status.level = DiagnosticStatus.WARN
            status.message = "unknown motor status flag"
        elif queue_drops:
            status.level = DiagnosticStatus.WARN
            status.message = "ROS publisher queue has dropped feedback frames"
        elif cmd_invalid:
            status.level = DiagnosticStatus.WARN
            status.message = "invalid cmd_vel was replaced with zero velocity"
        elif cmd_unsupported:
            status.level = DiagnosticStatus.WARN
            status.message = "unsupported cmd_vel components were ignored"
        elif cmd_saturated:
            status.level = DiagnosticStatus.WARN
            status.message = "cmd_vel was clipped to configured speed limits"
        elif cmd_state == "timeout_zeroed":
            status.level = DiagnosticStatus.WARN
            status.message = "cmd_vel timeout; zero velocity is being sent"

        values = [
            ("connected", str(connected).lower()),
            ("port", self._port),
            ("baudrate", str(self._baudrate)),
            ("frame_rate_hz", f"{frame_rate:.2f}"),
            ("valid_frame_count", str(valid_count)),
            ("bad_tail_count", str(bad_tail_count)),
            ("bad_checksum_count", str(bad_checksum_count)),
            ("bytes_discarded", str(bytes_discarded)),
            ("queue_drop_count", str(queue_drops)),
            ("integration_gap_count", str(integration_gaps)),
            ("motor_flag", "unknown" if motor_flag is None else str(motor_flag)),
            ("motor_state", motor_state),
            ("battery_voltage_v", "unknown" if battery_v is None else f"{battery_v:.3f}"),
            ("last_frame_age_s", "unknown" if frame_age is None else f"{frame_age:.3f}"),
            ("cmd_vel_topic", self._cmd_vel_topic),
            ("cmd_vel_state", cmd_state),
            ("cmd_vel_age_s", "unknown" if cmd_age is None else f"{cmd_age:.3f}"),
            ("cmd_vel_received_count", str(cmd_rx_count)),
            ("command_frame_sent_count", str(cmd_tx_count)),
            ("nonzero_command_frame_sent_count", str(cmd_nonzero_tx_count)),
            ("last_nonzero_command_frame_hex", cmd_last_nonzero_frame.hex(" ") or "none"),
            ("command_timeout_count", str(cmd_timeout_count)),
            ("command_saturation_count", str(cmd_saturation_count)),
            ("unsupported_command_count", str(cmd_unsupported_count)),
            ("invalid_command_count", str(cmd_invalid_count)),
            ("last_command_linear_x_m_s", f"{cmd_last_tx_vx:.3f}"),
            ("last_command_angular_z_rad_s", f"{cmd_last_tx_wz:.3f}"),
            ("last_serial_error", last_error or "none"),
        ]
        status.values = [KeyValue(key=key, value=value) for key, value in values]

        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._diagnostics_pub.publish(array)

    @staticmethod
    def _motor_state_name(flag: Optional[int]) -> str:
        if flag == 0:
            return "enabled"
        if flag == 1:
            return "disabled"
        return "unknown"

    @staticmethod
    def _planar_covariance(xy_variance: float, yaw_variance: float) -> list:
        covariance = [0.0] * 36
        covariance[0] = xy_variance
        covariance[7] = xy_variance
        covariance[14] = 1.0e6
        covariance[21] = 1.0e6
        covariance[28] = 1.0e6
        covariance[35] = yaw_variance
        return covariance

    @staticmethod
    def _imu_covariance(variance: float) -> list:
        covariance = [0.0] * 9
        if variance <= 0.0:
            covariance[0] = -1.0
        else:
            covariance[0] = variance
            covariance[4] = variance
            covariance[8] = variance
        return covariance

    def destroy_node(self):
        self._stop_event.set()
        if self._serial_thread.is_alive():
            self._serial_thread.join(timeout=self._serial_timeout_sec + 4 * self._serial_write_timeout_sec + 1.0)
        if self._command_log is not None:
            self._command_log.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ChassisDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
