"""RTAB-Map exploration controller for SENSE."""
from concurrent.futures import ThreadPoolExecutor
import math
import signal
from time import monotonic

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from .depth import DepthGuard
from .feedback import Feedback
from .motion_log import MotionLog
from .planner import CURVATURES, Grid, Planner
from .recovery import ReverseRecovery


def planar(position, q):
    values = np.array([q.x, q.y, q.z, q.w])
    norm = np.linalg.norm(values)
    if not 0.95 < norm < 1.05 or not math.isfinite(position.x + position.y):
        raise ValueError('invalid pose')
    x, y, z, w = values / norm
    return position.x, position.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def difference(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


class DepthTimeout(ValueError):
    """A temporary gap in the front camera stream."""


class Explorer(Node):
    def __init__(self):
        super().__init__('sense_explore')
        self.move = self.declare_parameter('move', False).value
        require_chassis_feedback = self.declare_parameter('require_chassis_feedback', False).value
        self.speed = self.declare_parameter('speed', 0.09).value
        self.sign = -1. if self.declare_parameter('right_turn_positive', True).value else 1.
        if not 0.0 < self.speed <= 0.10:
            raise ValueError('speed must be in (0, 0.10] m/s')
        distance = self.declare_parameter('reverse_distance', 0.20).value
        self.recovery = ReverseRecovery(distance, self.speed)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.samples = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for msg_type, topic in (
            (OccupancyGrid, '/map'), (Odometry, '/odometry/filtered'),
            (Odometry, '/wheel/odom_raw'), (Image, '/camera/depth/image_raw'),
            (CameraInfo, '/camera/depth/camera_info')
        ):
            def receive(msg, key=topic):
                self.samples[key] = (msg, monotonic())
            self.create_subscription(msg_type, topic, receive, qos)

        self.path_pub = self.create_publisher(Path, '/explore/path', 1)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1) if self.move else None
        self.guard = DepthGuard()
        self.planner = Planner()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.plan_time = -math.inf
        self.selected = None
        self.anchor = None
        self.pause = None
        self.driving = None
        self.turn_start = None
        self.last_arc = None
        self.stop_since = None
        self.last_motion = self.changed_at = self.reverse_until = -math.inf
        self.turn_failed = False
        self.feedback = Feedback(require_diagnostics=require_chassis_feedback)
        if self.move:
            self.create_subscription(DiagnosticArray, '/diagnostics',
                                     lambda msg: self.feedback.diagnostics(msg, monotonic()), 10)
        self.no_route = None
        self.status = None
        self.local_pose = self.map_pose = None
        self.motion_log = MotionLog(self.move, self.get_logger())
        self.create_timer(0.10, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def age(self, header):
        stamp = Time.from_msg(header.stamp)
        if stamp.nanoseconds <= 0:
            return math.inf
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def sample(self, topic, timeout):
        if topic in self.samples:
            msg, received = self.samples[topic]
            if monotonic() - received <= timeout and -0.15 <= self.age(msg.header) <= timeout:
                return msg
        error = DepthTimeout if topic == '/camera/depth/image_raw' else ValueError
        raise error('waiting for fresh ' + topic)

    def output(self, state, steering=None, *, reverse=False):
        if state != self.status:
            self.get_logger().info(state)
            self.status = state
        # Brief missing frames should not restart the progress watchdog.
        now = monotonic()
        if steering is not None:
            if steering != self.last_arc:
                self.changed_at = now
            self.last_arc, self.last_motion = steering, now
        elif reverse or self.feedback.since is not None:
            self.driving = self.turn_start = self.last_arc = None
        elif now - self.last_motion > .8:
            self.driving = self.turn_start = None
        msg = None
        if self.cmd is not None:
            if reverse or steering is not None:
                self.stop_since = None
            elif self.stop_since is None:
                self.stop_since = now
            msg = Twist()
            if reverse:
                msg.linear.x = -self.recovery.speed
            elif steering is not None:
                msg.linear.x = self.speed
                msg.angular.z = float(self.sign * self.speed * CURVATURES[steering])
            self.cmd.publish(msg)
        self.motion_log.record(state, msg, self.samples, self.local_pose, self.map_pose,
                               self.get_clock().now().nanoseconds, self.feedback)

    def destroy_node(self):
        self.motion_log.close()
        return super().destroy_node()

    def preview(self, route):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in route:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z = math.sin(yaw / 2)
            p.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(p)
        self.path_pub.publish(path)

    def search(self, grid, pose, allowed, revisit):
        self.planner.observe(*pose)
        return self.planner.plan(grid, pose, allowed, revisit=revisit)

    def steering_options(self, allowed, now):
        if self.last_arc is None:
            return allowed
        # Avoid steering chatter. Reject the arc instead of clipping a
        # command whose swept path would no longer match the checked path.
        change = np.abs(np.arange(len(CURVATURES)) - self.last_arc)
        return allowed & (change <= (0 if now - self.changed_at < .5 else 1))

    def update_plan(self, grid, pose, allowed, now):
        if self.pending is not None and self.pending.done():
            result = self.pending.result()
            self.pending = None
            if result is None and self.revisiting and now - self.started <= 1.1:
                # Even the relaxed search couldn't connect two feasible arcs.
                self.reverse_until = now + 1.5
            self.selected = result[0] if result is not None else None
            self.plan_time, self.plan_pose = self.started, self.start_pose
            self.preview(result[1] if result is not None else [])
        if self.pending is None and now - self.plan_time >= 0.55:
            self.started, self.start_pose = now, pose
            self.revisiting = self.no_route is not None and now - self.no_route >= 3.
            self.pending = self.worker.submit(self.search, grid, pose, allowed, self.revisiting)
        if self.selected is None or now - self.plan_time > 1.1:
            return None
        # Discard old commands after a loop closure, map change or new obstacle.
        x, y, yaw = self.plan_pose
        if (math.hypot(pose[0]-x, pose[1]-y) > 0.14
                or abs(difference(pose[2], yaw)) > 0.42 or not allowed[self.selected]):
            return None
        return self.selected

    def discard_plan(self):
        if self.pending is not None:
            self.pending.cancel()
            self.pending = None
        self.selected = None
        self.plan_time = -math.inf
        self.preview([])

    def suspend(self, reason, *, stalled=False):
        if self.feedback.since is None:
            self.discard_plan()
            self.no_route = None
            self.recovery.interrupt(self.get_clock().now().nanoseconds, False)
        self.feedback.stop(monotonic(), self.local_pose, stalled=stalled)
        self.output(reason)

    def tick(self):
        self.local_pose = self.map_pose = None
        try:
            self.control()
        except (ValueError, TypeError, TransformException, cv2.error) as exc:
            self.selected = None
            # A dropped depth frame pauses motion without resetting the retreat
            # origin or deadline. Other input faults terminate the maneuver.
            reason = str(exc).splitlines()[0]
            if self.move and not isinstance(exc, DepthTimeout):
                return self.suspend(reason)
            self.recovery.interrupt(self.get_clock().now().nanoseconds, True)
            self.output(reason)

    def validate_motion(self, now):
        if monotonic() - now > 0.20:
            raise ValueError('processing timeout')
        self.sample('/camera/depth/image_raw', 0.35)
        self.sample('/wheel/odom_raw', 0.4)
        self.sample('/odometry/filtered', 0.4)
        self.sample('/map', 4.5)

    def control(self):
        if self.cmd and self.count_publishers(self.cmd.topic_name) > 1:
            return self.suspend('stopped: another velocity publisher detected')
        msg = self.sample('/map', 4.5)
        odom = self.sample('/odometry/filtered', 0.4)
        wheel = self.sample('/wheel/odom_raw', 0.4)
        image = self.sample('/camera/depth/image_raw', 0.35)
        info = self.sample('/camera/depth/camera_info', 1.0)
        if msg.header.frame_id != 'map' or odom.header.frame_id != 'odom':
            raise ValueError('unexpected map or odometry frame')
        transform = self.tf.lookup_transform('map', 'base_link', Time())
        if not -0.15 <= self.age(transform.header) <= 0.5:
            raise ValueError('waiting for current map transform')
        pose = planar(transform.transform.translation, transform.transform.rotation)
        op = odom.pose.pose
        local = planar(op.position, op.orientation)
        self.local_pose, self.map_pose = local, pose
        vx = wheel.twist.twist.linear.x
        if not math.isfinite(vx) or abs(vx) > 0.20:
            raise ValueError('invalid or excessive wheel speed')

        now = monotonic()
        if self.move:
            if not self.feedback.online(now):
                return self.suspend('recovering: waiting for chassis feedback')
            if self.stop_since is not None:
                # Continue sampling actual forward travel after commanding zero.
                # Do not attribute it to a new forward command or rearm a retreat.
                if (now - self.last_motion <= 12. and self.recovery.origin is None
                        and vx > .015 and odom.twist.twist.linear.x > .01):
                    self.recovery.trail.append((now, local))
                if now - self.stop_since > .8 and abs(vx) > .03:
                    return self.suspend('stopped: wheel motion after zero command')
            if self.feedback.since is not None:
                if self.feedback.waiting(now, vx, odom.twist.twist.linear.x, self.samples):
                    return self.output('recovering: waiting for stable feedback and new map')
                if self.turn_failed:
                    self.reverse_until = now + 1.5
                    self.turn_failed = False
                if self.anchor is not None:
                    self.anchor, self.pause = local, None
                self.get_logger().info('Feedback restored, replanning from current pose')
            self.feedback.progress(local)
        if abs(vx) <= .015 and now - self.last_motion > .8 and self.recovery.blocked is None:
            self.last_arc = None
        if self.anchor is None:
            self.anchor = local
            self.pause = now
        # Let the 1 Hz mapper integrate a stationary frame at each new viewpoint.
        ax, ay, aa = self.anchor
        if (self.pause is None and not self.recovery.active
                and (math.hypot(local[0]-ax, local[1]-ay) >= 0.8
                     or abs(difference(local[2], aa)) >= 0.62)):
            self.pause = now
            self.selected = None
        if self.pause is not None:
            if now - self.pause < 1.3 or self.samples['/map'][1] < self.pause + 0.5:
                return self.output('scanning: waiting for map update')
            self.anchor, self.pause = local, None

        if self.driving is not None:
            since, x, y = self.driving
            if math.hypot(local[0]-x, local[1]-y) > 0.04:
                self.driving = None
            elif now - since > 3.0:
                self.turn_failed = self.turn_start is not None
                return self.suspend('stopped: no odometry progress', stalled=True)

        if msg is not getattr(self, 'map_msg', None):
            m = msg.info
            if not 0.01 <= m.resolution <= 0.2 or min(m.width, m.height) < 2:
                raise ValueError('invalid map dimensions')
            cells = np.asarray(msg.data).reshape(m.height, m.width)
            self.grid = Grid(cells, m.resolution, planar(m.origin.position, m.origin.orientation))
            self.map_msg = msg

        camera = self.tf.lookup_transform('base_link', image.header.frame_id,
                                          Time.from_msg(image.header.stamp))
        allowed = self.guard.allowed(image, info, camera.transform, max(self.speed, abs(vx)))
        blocked = not allowed.any()
        trapped = sharp = False
        if self.move and not blocked and not self.recovery.active:
            # Check the map as well as depth: a clear first step can still
            # require an abrupt steering reversal or lead to a dead end.
            options = [i for i in np.flatnonzero(allowed & self.grid.turn_space(pose))
                       if self.grid.safe_step(pose, i)]
            trapped = not options and self.no_route is not None and now - self.no_route >= 2.
            sharp = (self.last_arc is not None and len(options) > 0
                     and all(abs(i - self.last_arc) > 1 for i in options))
        prefer_reverse = (self.move and (sharp or now < self.reverse_until) and not blocked
                          and self.recovery.distance > 0. and self.recovery.origin is None
                          and self.recovery.recent_distance(now, local) > 0.)
        if (blocked or trapped or prefer_reverse) and (
                self.selected is not None or self.pending is not None):
            self.discard_plan()
        if self.move:
            if (self.guard.all_zero and not self.recovery.active
                    and not abs(odom.twist.twist.linear.x) <= .025):
                self.recovery.interrupt(self.get_clock().now().nanoseconds, False)
                return self.output('recovering: waiting for stop with all-zero depth')
            state = self.recovery.step(
                now, self.get_clock().now().nanoseconds, Time.from_msg(image.header.stamp).nanoseconds,
                local, vx, (blocked and self.guard.nearby) or trapped or prefer_reverse,
                self.grid, pose, all_zero=self.guard.all_zero)
            if state is not None:
                if self.recovery.fault:
                    return self.suspend(state, stalled=True)
                if self.recovery.active:
                    self.reverse_until = -math.inf
                    self.no_route = None
                    self.validate_motion(now)
                return self.output(state, reverse=self.recovery.active)
        if blocked:
            if self.guard.all_zero:
                if self.recovery.origin is not None:
                    return self.output('stopped: all-zero depth after reverse')
                return self.output('stopped: all-zero depth')
            return self.output('stopped: insufficient depth clearance')
        if trapped:
            return self.output('stopped: map blocks current arc')
        if prefer_reverse:
            return self.output('recovering: braking before reverse')
        allowed = self.steering_options(allowed, now)
        steering = self.update_plan(self.grid, pose, allowed, now)
        if steering is None or not (allowed[steering] and self.grid.safe_step(pose, steering)
                                    and self.grid.turn_space(pose)[steering]):
            if self.no_route is None:
                self.no_route = now
            return self.output('stopped: searching for a reachable new view' if steering is None
                               else 'stopped: map blocks current arc')
        self.no_route = None
        if not self.move:
            return self.output('preview only: /explore/path')
        self.validate_motion(now)
        if self.driving is None:
            self.driving = now, local[0], local[1]
        direction = np.sign(CURVATURES[steering])
        if not direction:
            self.turn_start = None
        elif self.turn_start is None or self.turn_start[0] != direction:
            self.turn_start = direction, local[2], now
        else:
            _, heading, since = self.turn_start
            progress = direction * difference(local[2], heading)
            if progress < -0.12 or (now - since > 2.0 and progress < 0.05):
                self.turn_failed = True
                return self.suspend('stopped: steering did not match odometry', stalled=True)
            if progress > 0.4:
                self.turn_start = direction, local[2], now
        self.recovery.forward(now, local)
        self.output('exploring', steering)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        try:
            if rclpy.ok():
                node.local_pose = node.map_pose = None
                node.output('shutdown')
        finally:
            node.worker.shutdown(wait=True)
            node.destroy_node()
            rclpy.try_shutdown()
