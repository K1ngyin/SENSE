import csv
import math
import os
from datetime import datetime
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class DepthProjection:
    """Project Astra depth and probe known free space in base_link."""

    def __init__(self, info):
        self.matrix = np.asarray(info.k).reshape(3, 3)
        self.distortion = np.asarray(info.d)
        if (
            not np.isfinite(self.matrix).all()
            or not np.isfinite(self.distortion).all()
            or min(self.matrix[0, 0], self.matrix[1, 1]) <= 0
            or info.distortion_model not in ("", "plumb_bob", "rational_polynomial")
        ):
            raise ValueError("missing or unsupported camera calibration")

        rows, columns = np.mgrid[:info.height:4, :info.width:4]
        self.rows, self.columns = rows.ravel(), columns.ravel()
        pixels = np.column_stack((self.columns, self.rows)).astype(float)
        rays = cv2.undistortPoints(pixels, self.matrix, self.distortion).reshape(-1, 2)
        self.rays = np.column_stack((rays, np.ones(len(rays))))

    @staticmethod
    def image_in_meters(image):
        encoding = {"16UC1": ("u2", 0.001), "32FC1": ("f4", 1.0)}
        if image.encoding not in encoding:
            raise ValueError("expected 16UC1 or 32FC1 depth")
        type_code, scale = encoding[image.encoding]
        dtype = np.dtype((">" if image.is_bigendian else "<") + type_code)
        if min(image.width, image.height) <= 0 or image.step < image.width * dtype.itemsize:
            raise ValueError("invalid depth image size")
        view = np.ndarray(
            (image.height, image.width),
            dtype=dtype,
            buffer=image.data,
            strides=(image.step, dtype.itemsize),
        )
        return view.astype(np.float32) * scale

    def points_in_base(self, depth, rotation, position):
        samples = depth[self.rows, self.columns]
        valid = np.isfinite(samples) & (samples > 0)
        return (self.rays[valid] * samples[valid, None]) @ rotation.T + position

    def visible(self, probes, depth, rotation, position):
        optical = (probes.reshape(-1, 3) - position) @ rotation
        in_front = optical[:, 2] > 0.01
        visible = np.zeros(len(optical), dtype=bool)
        points = optical[in_front]
        if len(points):
            pixels, _ = cv2.projectPoints(
                points, np.zeros(3), np.zeros(3), self.matrix, self.distortion
            )
            xy = pixels.reshape(-1, 2)
            inside = (
                (xy[:, 0] >= 0) & (xy[:, 0] < depth.shape[1] - 0.5)
                & (xy[:, 1] >= 0) & (xy[:, 1] < depth.shape[0] - 0.5)
            )
            x, y = np.rint(xy[inside]).astype(int).T
            measured = depth[y, x]
            visible[np.flatnonzero(in_front)[inside]] = (
                np.isfinite(measured) & (measured > 0)
                & (measured + 0.02 >= points[inside, 2])
            )
        return visible.reshape(probes.shape[:-1])


def camera_pose(transform):
    translation = transform.translation
    quaternion = transform.rotation
    values = np.array([quaternion.x, quaternion.y, quaternion.z, quaternion.w])
    position = np.array([translation.x, translation.y, translation.z])
    norm = np.linalg.norm(values)
    if not np.isfinite(norm) or norm < 1e-6 or not np.isfinite(position).all():
        raise ValueError("invalid camera transform")
    x, y, z, w = values / norm
    rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])
    return rotation, position


class CandidateArc:
    def __init__(self, curvature, config, distances):
        self.curvature = curvature
        heading = distances * curvature
        if curvature == 0:
            axle_x, axle_y = distances, np.zeros_like(distances)
        else:
            axle_x = np.sin(heading) / curvature
            axle_y = (1 - np.cos(heading)) / curvature
        cos, sin = np.cos(heading), np.sin(heading)
        offset = config["rear_axle_offset_m"]
        self.x = axle_x + offset * (cos - 1)
        self.y = axle_y + offset * sin
        self.cos, self.sin = cos, sin
        self.distances = distances

        margin = config["footprint_margin_m"]
        self.front = config["front_extent_m"] + margin
        self.rear = config["rear_extent_m"] + margin
        self.half_width = config["half_width_m"] + margin

    def clearance(self, obstacles):
        if not len(obstacles):
            return float(self.distances[-1])

        dx = obstacles[:, 0] - self.x[:, None]
        dy = obstacles[:, 1] - self.y[:, None]
        cos, sin = self.cos[:, None], self.sin[:, None]
        local_x = dx * cos + dy * sin
        local_y = -dx * sin + dy * cos
        collision = np.any(
            (local_x >= -self.rear) & (local_x <= self.front)
            & (np.abs(local_y) <= self.half_width), axis=1
        )
        clear = self.distances[np.logical_and.accumulate(~collision)]
        return float(clear[-1]) if len(clear) else 0.0


DEFAULTS = {
    "speed_mps": 0.10,
    "min_turn_radius_m": 0.25,
    "lookahead_m": 0.80,
    "front_extent_m": 0.22,
    "rear_extent_m": 0.22,
    "half_width_m": 0.21,
    "rear_axle_offset_m": 0.14,
    "footprint_margin_m": 0.06,
    "blind_zone_end_x_m": 0.56,
    "min_obstacle_height_m": 0.035,
    "max_obstacle_height_m": 0.32,
    "braking_margin_m": 0.12,
    "braking_deceleration_mps2": 0.15,
    "reaction_time_s": 0.65,
    "depth_timeout_s": 0.35,
    "odom_timeout_s": 0.40,
    "avoid_distance_m": 0.55,
    "turn_hold_s": 1.0,
}


MOTION_LOG_COLUMNS = (
    "timestamp", "elapsed_s", "mode", "state", "detail",
    "cmd_vx_mps", "cmd_wz_radps",
    "wheel_vx_mps", "wheel_wz_radps", "wheel_x_m", "wheel_y_m", "wheel_yaw_rad",
    "wheel_stamp_ns", "wheel_age_s", "curvature_inv_m", "clearance_m",
)


class AutonomousExplore(Node):
    def __init__(self):
        super().__init__("autonomous_explore")
        parameters = {
            **DEFAULTS,
            "move": False,
            "right_turn_positive": True,
            "depth_topic": "/camera/depth/image_raw",
            "camera_info_topic": "/camera/depth/camera_info",
            "odom_topic": "/wheel/odom_raw",
            "cmd_vel_topic": "/chassis_explore/cmd_vel",
            "base_frame": "base_link",
        }
        for name, value in parameters.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self.config = {name: self.get_parameter(name).value for name in DEFAULTS}
        self._validate_config()
        self.move_enabled = self.get_parameter("move").value
        self.turn_sign = -1.0 if self.get_parameter("right_turn_positive").value else 1.0
        self.base_frame = self.get_parameter("base_frame").value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.image = None
        self.info = None
        self.odom = None
        self.intrinsics = None
        self.projector = None
        self.last_status = None

        cfg = self.config
        distance = np.linspace(0, cfg["lookahead_m"], math.ceil(cfg["lookahead_m"] / 0.04) + 1)
        curvature = 1.0 / cfg["min_turn_radius_m"]
        self.arcs = {
            "straight": CandidateArc(0.0, cfg, distance),
            "right": CandidateArc(-curvature, cfg, distance),
            "left": CandidateArc(curvature, cfg, distance),
        }
        straight = self.arcs["straight"]
        x = np.linspace(cfg["blind_zone_end_x_m"], straight.front + cfg["lookahead_m"], 3)
        z = np.linspace(cfg["min_obstacle_height_m"], cfg["max_obstacle_height_m"], 4)[1:-1]
        lane = np.linspace(-0.8, 0.8, 5) * straight.half_width
        side = np.linspace(0.45, 1.45, 5) * straight.half_width
        self.sector_probes = np.stack([
            np.stack(np.meshgrid(x, y, z, indexing="ij"), axis=-1)
            for y in (lane, -side, side)
        ])
        self.turn_direction = None
        self.turn_until = 0.0

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.get_parameter("depth_topic").value, self._image, qos)
        self.create_subscription(
            CameraInfo, self.get_parameter("camera_info_topic").value, self._info, qos
        )
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self._odom, qos)
        self.command = self.create_publisher(Twist, self.get_parameter("cmd_vel_topic").value, 1)
        self.motion_mode = "drive" if self.move_enabled else "observe"
        self.motion_start = monotonic()
        self.motion_log_file = None
        self.motion_log_writer = None
        self._open_motion_log()
        self.create_timer(0.1, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _validate_config(self):
        cfg = self.config
        for name, value in cfg.items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if cfg["speed_mps"] > 0.2 or cfg["speed_mps"] / cfg["min_turn_radius_m"] > 0.5:
            raise ValueError("requested velocity exceeds the chassis defaults")
        if cfg["min_obstacle_height_m"] >= cfg["max_obstacle_height_m"]:
            raise ValueError("obstacle height interval is empty")
        if cfg["rear_axle_offset_m"] > cfg["rear_extent_m"]:
            raise ValueError("rear axle must lie within the footprint")
        if cfg["blind_zone_end_x_m"] >= cfg["front_extent_m"] + cfg["lookahead_m"]:
            raise ValueError("lookahead does not extend beyond the blind zone")
        if cfg["avoid_distance_m"] >= cfg["lookahead_m"]:
            raise ValueError("avoid_distance_m must be shorter than lookahead_m")

    def _image(self, message):
        self.image = (message, monotonic())

    def _info(self, message):
        self.info = message

    def _odom(self, message):
        self.odom = (message, monotonic())

    def _fresh(self, sample, now, timeout):
        if sample is None or now - sample[1] > timeout:
            return False
        stamp = Time.from_msg(sample[0].header.stamp, clock_type=self.get_clock().clock_type)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return stamp.nanoseconds > 0 and -0.10 <= age <= timeout

    def _measure(self, image):
        info = self.info
        if info is None or (info.width, info.height, info.header.frame_id) != (
            image.width, image.height, image.header.frame_id
        ):
            raise ValueError("waiting for matching depth CameraInfo")
        intrinsics = (info.width, info.height, info.distortion_model, tuple(info.k), tuple(info.d))
        if intrinsics != self.intrinsics:
            self.projector = DepthProjection(info)
            self.intrinsics = intrinsics
        transform = self.buffer.lookup_transform(
            self.base_frame, image.header.frame_id, Time.from_msg(image.header.stamp)
        ).transform
        rotation, position = camera_pose(transform)
        depth = self.projector.image_in_meters(image)
        points = self.projector.points_in_base(depth, rotation, position)
        cfg = self.config
        within_height = (
            (points[:, 2] >= cfg["min_obstacle_height_m"])
            & (points[:, 2] <= cfg["max_obstacle_height_m"])
        )
        straight = self.arcs["straight"]
        nearby = (
            (points[:, 0] >= -straight.rear)
            & (points[:, 0] <= straight.front + cfg["lookahead_m"] + straight.half_width)
            & (np.abs(points[:, 1]) <= straight.half_width + cfg["lookahead_m"])
        )
        obstacles = points[within_height & nearby, :2]
        clearance = {name: arc.clearance(obstacles) for name, arc in self.arcs.items()}
        for name, sign in (("right", -1), ("left", 1)):
            lateral = sign * obstacles[:, 1]
            in_side = (
                (obstacles[:, 0] >= straight.front)
                & (lateral >= 0.45 * straight.half_width)
                & (lateral <= 1.45 * straight.half_width)
            )
            if in_side.any():
                side_room = obstacles[in_side, 0].min() - straight.front
                clearance[name] = min(clearance[name], float(side_room))

        # A few missing depth pixels are expected. For turns, require evidence ahead
        # of the nearest cross-section as well as enough braking room.
        columns = self.projector.visible(self.sector_probes, depth, rotation, position).any(axis=3)
        observed = columns[:, :, 2] & (columns.sum(axis=2) >= 3)
        covered = {
            "straight": observed[0].any(),
            "right": observed[1, 1:].any(),
            "left": observed[2, 1:].any(),
        }
        return clearance, covered

    def _pick_direction(self, clearance, covered, stop_distance, now):
        front = clearance["straight"]
        if front <= stop_distance:
            return None, "front obstacle inside braking distance"

        avoid_distance = self.config["avoid_distance_m"]
        front_open = covered["straight"] and front > avoid_distance
        sides = [
            side for side in ("right", "left")
            if covered[side] and clearance[side] > stop_distance
        ]
        if self.turn_direction in sides:
            release_distance = min(avoid_distance + 0.12, self.config["lookahead_m"] - 0.04)
            if now < self.turn_until or not front_open or front < release_distance:
                return self.turn_direction, f"continue {self.turn_direction} turn"

        if front_open:
            self.turn_direction = None
            return "straight", "front clear"
        if front > avoid_distance and self.turn_direction is None:
            return None, "front depth coverage insufficient"
        if not sides:
            return None, "no confirmed side passage"

        self.turn_direction = max(sides, key=clearance.get)
        self.turn_until = now + self.config["turn_hold_s"]
        return self.turn_direction, f"obstacle ahead: turn {self.turn_direction}"

    def _tick(self):
        now = monotonic()
        cfg = self.config
        try:
            if not self._fresh(self.image, now, cfg["depth_timeout_s"]):
                self._stop("waiting for fresh depth")
                return
            if not self._fresh(self.odom, now, cfg["odom_timeout_s"]):
                self._stop("waiting for fresh wheel odometry")
                return
            actual_speed = self.odom[0].twist.twist.linear.x
            if not math.isfinite(actual_speed):
                self._stop("invalid wheel velocity")
                return
            clearance, covered = self._measure(self.image[0])
        except (TransformException, ValueError, TypeError, cv2.error) as error:
            self._stop(str(error).splitlines()[0])
            return

        # Guard against stale inputs even when depth processing itself was delayed.
        now = monotonic()
        if not self._fresh(self.image, now, cfg["depth_timeout_s"]) or not self._fresh(
            self.odom, now, cfg["odom_timeout_s"]
        ):
            self._stop("inputs expired during processing")
            return
        speed = max(cfg["speed_mps"], abs(actual_speed))
        stop_distance = (
            cfg["braking_margin_m"] + speed * cfg["reaction_time_s"]
            + speed**2 / (2 * cfg["braking_deceleration_mps2"])
        )
        direction, detail = self._pick_direction(clearance, covered, stop_distance, now)
        if direction is None:
            self._stop(detail)
            return

        arc = self.arcs[direction]
        command = Twist()
        if self.move_enabled:
            command.linear.x = cfg["speed_mps"]
            command.angular.z = self.turn_sign * command.linear.x * arc.curvature
        self.command.publish(command)
        mode = "driving" if self.move_enabled else "observe only"
        self._record_motion(
            command, self.motion_mode, detail, curvature=arc.curvature, clearance=clearance[direction]
        )
        self._status(f"{mode}: {detail}")

    def _stop(self, reason):
        command = Twist()
        self.command.publish(command)
        self._record_motion(command, "stopped", reason)
        self._status(f"stopped: {reason}")

    def _open_motion_log(self):
        root = Path(os.environ.get("SENSE_PROJECT_ROOT") or Path.home() / "project" / "SENSE")
        directory = root.expanduser() / "maps" / "autonomous_explore"
        timestamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        path = directory / f"autonomous_explore_{self.motion_mode}_{timestamp}_{os.getpid()}.csv"
        try:
            directory.mkdir(parents=True, exist_ok=True)
            self.motion_log_file = path.open("x", newline="", encoding="utf-8", buffering=1)
            self.motion_log_writer = csv.writer(self.motion_log_file)
            self.motion_log_writer.writerow(MOTION_LOG_COLUMNS)
        except OSError as error:
            self.get_logger().error(f"Could not open motion log {path}: {error}")
            self._close_motion_log()
        else:
            self.get_logger().info(f"Motion log: {path}")

    def _record_motion(self, command, state, detail="", *, curvature=None, clearance=None):
        if self.motion_log_writer is None:
            return

        now = monotonic()
        wheel = (None,) * 7
        if self.odom is not None:
            odom, received = self.odom
            twist, pose = odom.twist.twist, odom.pose.pose
            q = pose.orientation
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
            stamp = odom.header.stamp
            wheel = (
                twist.linear.x, twist.angular.z, pose.position.x, pose.position.y, yaw,
                stamp.sec * 1_000_000_000 + stamp.nanosec, round(now - received, 3),
            )
        velocity = (command.linear.x, command.angular.z) if command is not None else (None, None)
        try:
            self.motion_log_writer.writerow((
                datetime.now().astimezone().isoformat(timespec="milliseconds"),
                round(now - self.motion_start, 3), self.motion_mode, state, detail,
                *velocity, *wheel, curvature, clearance,
            ))
        except OSError as error:
            self.get_logger().error(f"Could not write motion log: {error}")
            self._close_motion_log()

    def _close_motion_log(self):
        if self.motion_log_file is not None:
            try:
                self.motion_log_file.close()
            except OSError as error:
                self.get_logger().error(f"Could not close motion log: {error}")
            self.motion_log_file = None
            self.motion_log_writer = None

    def destroy_node(self):
        self._close_motion_log()
        return super().destroy_node()

    def _status(self, status):
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AutonomousExplore()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            command = Twist() if rclpy.ok() else None
            if command is not None:
                node.command.publish(command)
            node._record_motion(command, "shutdown")
            node.destroy_node()
        rclpy.try_shutdown()
