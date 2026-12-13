"""Offline recovery tests. No ROS node or velocity publisher is started."""
import math
from unittest.mock import Mock

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import ClockType
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from sense_explore.feedback import Feedback
from sense_explore.node import Explorer
from sense_explore.planner import Grid
from sense_explore.recovery import ReverseRecovery


def make_grid():
    return Grid(np.zeros((60, 60), np.int8), .05, (-1.5, -1.5, 0.))


def test_reverse_checks_body_sides_unknown_edges_and_rotated_map():
    cells = np.zeros((60, 60), np.int8)
    origin = (1.5, -1.5, math.pi / 2)
    pose = (0., 0., math.pi / 2)
    grid = Grid(cells, .05, origin)
    assert grid.safe_reverse(pose, .37)
    assert not grid.safe_reverse((0., -1.2, math.pi / 2), .37)
    for value in [-1, 100]:
        cells[35, 18] = value
        assert not Grid(cells, .05, origin).safe_reverse(pose, .37)


def step(r, t, x=0., blocked=True, grid=None):
    pose = (x, 0., 0.)
    return r.step(t, int(t*1e9), int(t*1e9), pose, 0., blocked, grid or make_grid(), pose)


def test_disabled_missing_trail_and_transient_blockage():
    with pytest.raises(ValueError):
        ReverseRecovery(.21, .09)
    r = ReverseRecovery(0., .09)
    r.forward(1., (-.21, 0., 0.))
    assert step(r, 2.) is None
    r = ReverseRecovery(.20, .09)
    assert 'confirming' in step(r, 2.)
    assert step(r, 2.2, blocked=False) is None
    assert 'confirming' in step(r, 2.5)
    assert 'no recent' in step(r, 3.)
    r.forward(3.1, (-.22, .12, 0.))
    assert 'no recent' in step(r, 3.2)
    assert not r.active


def test_blocked_rear_and_input_loss():
    r = ReverseRecovery(.20, .09)
    r.forward(1., (-.23, 0., 0.))
    grid = make_grid()
    grid.free[30, 18] = False
    assert 'confirming' in step(r, 2.)
    assert 'rear corridor' in step(r, 2.5, grid=grid)
    assert not r.active
    assert 'reversing' in step(r, 2.6)
    r.interrupt(2800000000, depth_timeout=False)
    assert not r.active
    assert 'confirming' in step(r, 3.)
    assert 'rear corridor' in step(r, 3.5, grid=grid)
    assert not r.active
    assert 'reversing' in step(r, 4.)


def start_recovery():
    r = ReverseRecovery(.20, .09)
    r.forward(1., (-.21, 0., 0.))
    assert 'confirming' in step(r, 3.)
    assert 'reversing' in step(r, 3.5)
    assert r.active
    return r


@pytest.mark.parametrize('time,x,reason', [
    (3.7, .025, 'mismatch'), (5.6, 0., 'no reverse progress'), (8.6, -.1, 'timeout')])
def test_motion_limits(time, x, reason):
    r = start_recovery()
    assert reason in step(r, time, x)
    assert not r.active


def test_new_obstacle_interrupts_and_same_site_cannot_retrigger():
    r = start_recovery()
    grid = make_grid()
    grid.free[30, 19] = False
    assert 'rear corridor' in step(r, 4., -.04, grid=grid)
    assert not r.active
    r.forward(4.5, (-.23, 0., 0.))
    assert step(r, 5.) is None
    assert step(r, 6.) is None
    assert not r.active
    r.forward(7., (.34, 0., 0.))
    assert r.origin is None


@pytest.fixture
def controller(monkeypatch):
    node = Explorer.__new__(Explorer)
    node.speed, node.move, node.sign = .09, True, -1.
    node.recovery = ReverseRecovery(.20, node.speed)
    node.recovery.forward(8., (-.22, 0., 0.))
    node.cmd = Mock()
    node.count_publishers = Mock(return_value=1)
    node.motion_log, node.get_logger = Mock(), Mock()
    node.preview = Mock()
    node.selected, node.pending = 2, Mock()
    old = node.pending
    node.last_arc = node.stop_since = None
    node.last_motion = node.changed_at = node.reverse_until = -math.inf
    node.turn_failed = False
    node.feedback = Feedback()
    node.no_route = node.status = node.pause = node.driving = node.turn_start = None
    node.anchor = (0., 0., 0.)
    node.guard = Mock(nearby=True, all_zero=False)
    node.guard.allowed.return_value = np.zeros(5, bool)
    node.update_plan = Mock(return_value=2)
    node.map_msg = OccupancyGrid()
    node.map_msg.header.frame_id = 'map'
    node.grid = make_grid()
    odom, wheel, image = Odometry(), Odometry(), Image()
    odom.header.frame_id = 'odom'
    odom.pose.pose.orientation.w = 1.
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    node.tf = Mock()
    node.tf.lookup_transform.return_value = tf
    clock = Mock()
    node.get_clock = lambda: clock
    messages = {'/map': node.map_msg, '/odometry/filtered': odom, '/wheel/odom_raw': wheel,
                '/camera/depth/image_raw': image, '/camera/depth/camera_info': CameraInfo()}

    def tick(t, x=0., age=0., speed=0.):
        wheel.twist.twist.linear.x = odom.twist.twist.linear.x = speed
        monkeypatch.setattr('sense_explore.node.monotonic', lambda: t)
        clock.now.return_value = Time(seconds=t, clock_type=ClockType.ROS_TIME)
        tf.header.stamp = clock.now().to_msg()
        odom.pose.pose.position.x = tf.transform.translation.x = x
        node.samples = {}
        for topic, msg in messages.items():
            received = t - age if msg is image else t
            msg.header.stamp = Time(seconds=received).to_msg()
            node.samples[topic] = msg, received
        node.tick()
        command = node.cmd.publish.call_args.args[0]
        assert command.angular.z == 0.
        return command.linear.x

    return node, tick, old


def test_controller_drops_old_plan_pauses_on_stale_depth_and_resumes(controller):
    node, tick, old = controller
    assert tick(10.) == 0.
    old.cancel.assert_called_once()
    assert node.selected is node.pending is None
    assert tick(10.5) == -.06
    assert tick(11., -.03, .45) == 0.
    assert tick(11.2, -.04) == -.06
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(13., -.16) == -.06
    assert tick(13.8, -.201) == 0.
    assert tick(13.9, -.201, .2) == 0.
    node.update_plan.assert_not_called()
    assert tick(14., -.201) == .09
    node.update_plan.assert_called_once()
    assert node.status == 'exploring'


def test_reverse_stall_rechecks_and_finishes_original_distance(controller):
    node, tick, _ = controller
    assert tick(10.) == 0.
    assert tick(10.5) == -.06
    origin = node.recovery.origin
    assert tick(12.6, -.009) == 0.
    assert node.status == 'stopped: no reverse progress'
    assert tick(13., -.009) == 0.
    assert tick(14.5, -.009) == 0.
    assert tick(14.7, -.009) == 0.
    node.grid.free[30, 19] = False
    assert tick(15.2, -.009) == 0.
    assert 'rear corridor' in node.status
    node.grid.free[30, 19] = True
    assert tick(15.3, -.009) == -.06
    assert node.recovery.origin == origin
    assert tick(18.6, -.201) == 0.
    assert 'distance reached' in node.status
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(18.9, -.201) == .09
    assert node.feedback.failures == 0


def test_new_forward_route_takes_priority_after_reset(controller):
    node, tick, _ = controller
    assert tick(10.) == 0.
    assert tick(10.5) == -.06
    assert tick(12.6) == 0.
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(13.) == 0.
    assert tick(14.8, age=.5) == 0.
    assert tick(15.) == .09
    node.update_plan.assert_called_once()
    assert not node.recovery.retry


def test_repeated_stalls_back_off_and_require_updated_map():
    monitor = Feedback()
    samples = {key: (None, 1.) for key in (
        '/map', '/camera/depth/image_raw', '/wheel/odom_raw', '/odometry/filtered')}
    for t, delay in enumerate((2, 4, 8, 16, 16), 1):
        start = 20. * t
        monitor.stop(start, (0., 0., 0.), stalled=True)
        assert monitor.delay == delay
        assert monitor.waiting(start + .1, 0., 0., samples)
        assert monitor.waiting(start + delay, 0., 0., samples)
        samples = dict.fromkeys(samples, (None, start + delay))
        assert not monitor.waiting(start + delay, 0., 0., samples)


def test_required_chassis_diagnostics_block_motion(controller):
    node, tick, _ = controller
    node.feedback = Feedback(require_diagnostics=True)
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(10.) == 0.
    assert 'waiting for chassis feedback' in node.status


def test_link_stall_reset_and_motor_disable(controller):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    node, tick, _ = controller
    node.guard.allowed.return_value = np.ones(5, bool)

    def report(t, count, motor='enabled', command='0.0'):
        fields = dict(connected='true', motor_state=motor, last_frame_age_s='0.02',
                      valid_frame_count=str(count), cmd_vel_received_count=str(count),
                      command_frame_sent_count=str(count), last_command_linear_x_m_s=command,
                      last_command_angular_z_rad_s='0.0')
        status = DiagnosticStatus(name='chassis_driver/serial_feedback',
                                  values=[KeyValue(key=k, value=v) for k, v in fields.items()])
        node.feedback.diagnostics(DiagnosticArray(status=[status]), t)

    report(8., 50)
    report(9., 60)
    assert tick(9.1) == .09
    report(10., 60)
    assert tick(10.1) == 0.
    assert 'chassis' in node.status
    report(11., 1)
    assert tick(11.1) == 0.
    report(12., 11, motor='disabled')
    assert tick(12.1) == 0.
    report(13., 21, command='0.09')
    assert tick(13.1) == 0.
    assert tick(13.8) == 0.
    report(14., 31)
    assert tick(14.1) == .09
    assert tick(17.) == 0.


def test_forward_stall_and_velocity_conflict_are_recoverable(controller):
    node, tick, _ = controller
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(10.) == .09
    assert tick(13.2) == 0.
    assert 'no odometry progress' in node.status
    assert tick(14.) == 0.
    assert tick(15.3) == .09
    node.count_publishers.return_value = 2
    assert tick(16.) == 0.
    assert tick(20.) == 0.
    node.count_publishers.return_value = 1
    assert tick(20.1) == 0.
    assert tick(20.7) == .09


def test_no_safe_forward_arc_can_trigger_checked_reverse(controller):
    node, tick, _ = controller
    node.guard.allowed.return_value = np.ones(5, bool)
    node.update_plan.return_value = None
    node.grid.safe_step = Mock(return_value=False)
    assert tick(10.) == 0.
    assert tick(12.1) == 0.
    assert tick(12.6) == -.06


def test_curved_approach_and_intermittent_depth_use_partial_retreat(controller):
    node, tick, _ = controller
    r = node.recovery
    r.trail.clear()
    # Last part of the 21:15 run, expressed in the stopped chassis frame.
    for t, back, side in [(92.92, .216, -.127), (93.74, .170, -.071),
                          (94.36, .127, -.038), (94.45, .121, -.034)]:
        r.forward(t, (-back, side, .5))
    assert tick(96.41) == 0.
    assert tick(96.62, age=.45) == 0.
    assert tick(97.11) == -.06
    assert r.target == pytest.approx(.17)
    assert tick(98., -.05, age=.5) == 0.
    assert tick(99., -.09) == -.06
    assert tick(100.6, -.171) == 0.
    assert not r.active


def test_long_depth_outage_or_too_short_trail_prevents_reverse(controller):
    node, tick, _ = controller
    node.recovery.trail.clear()
    node.recovery.forward(9., (-.04, 0., 0.))
    assert tick(10.) == 0.
    assert tick(10.5, age=.5) == 0.
    assert tick(11.1) == 0.
    assert 'confirming' in node.status
    assert tick(11.6) == 0.
    assert 'no recent' in node.status


def test_only_sharp_turn_prompts_reverse_with_rear_check(controller):
    node, tick, _ = controller
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(10.) == .09
    node.grid.safe_step = Mock(side_effect=lambda pose, i: i == 0)
    assert tick(10.1) == 0.
    node.grid.free[30, 19] = False
    assert tick(10.6) == 0.
    assert 'rear corridor' in node.status
    node.grid.free[30, 19] = True
    assert tick(10.9) == -.06


def test_steering_dwell_and_no_instant_direction_change(controller):
    node, _, _ = controller
    node.last_arc, node.changed_at = 1, 10.
    allowed = np.ones(5, bool)
    assert node.steering_options(allowed, 10.3).tolist() == [False, True, False, False, False]
    assert node.steering_options(allowed, 10.6).tolist() == [True, True, True, False, False]
    allowed[1] = False
    assert not node.steering_options(allowed, 10.3).any()


def test_relaxed_search_failure_prefers_retreat(controller):
    node, tick, _ = controller
    node.guard.allowed.return_value = np.ones(5, bool)
    node.pending.done.return_value = True
    node.pending.result.return_value = None
    node.started, node.start_pose, node.revisiting = 9.9, node.anchor, True
    node.no_route = 6.
    assert Explorer.update_plan(node, node.grid, node.anchor, np.ones(5, bool), 10.) is None
    assert tick(10.1) == 0.
    assert tick(10.6) == -.06


def test_zero_depth_uses_new_rear_strip_once(controller):
    node, tick, _ = controller
    node.guard.all_zero, node.guard.nearby = True, False
    node.grid.free[30, 31] = False  # already under the front of the vehicle
    assert not node.grid.safe_reverse(node.anchor, .27)
    assert tick(10.) == 0.
    assert 'confirming all-zero' in node.status
    assert tick(10.3, age=.45) == 0.
    assert tick(10.5) == -.06
    assert node.recovery.target == .10
    assert 'reversing after all-zero' in node.status
    assert tick(12.2, -.101) == 0.
    assert tick(12.4, -.101) == 0.
    assert node.status == 'stopped: all-zero depth after reverse'
    assert tick(14., -.101) == 0.
    node.guard.all_zero = False
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(14.2, -.101) == 0.  # foreground map cell still blocks travel
    node.grid.free[30, 31] = True
    assert tick(14.4, -.101) == .09


def test_all_zero_needs_actual_trail_fresh_images_and_rear_clearance(controller):
    node, tick, _ = controller
    node.guard.all_zero, node.guard.nearby = True, False
    node.recovery.trail.clear()
    assert tick(10.) == 0.
    assert tick(10.6) == 0.
    assert 'no recent' in node.status
    node.recovery.forward(11., (-.17, 0., 0.))
    node.grid.free[30, 22] = False
    assert tick(11.1) == 0.
    assert 'rear corridor' in node.status
    node.grid.free[30, 22] = True
    assert tick(11.6, age=.5) == 0.
    assert tick(12.2) == 0.
    assert tick(12.7) == -.06
    node.grid.free[30, 22] = False
    assert tick(13., -.01) == 0.
    assert 'rear corridor' in node.status


def test_forward_roll_after_zero_is_tracked_and_stopped_before_reverse(controller):
    node, tick, _ = controller
    node.recovery.trail.clear()
    node.guard.allowed.return_value = np.ones(5, bool)
    assert tick(10.) == .09
    node.guard.nearby, node.guard.all_zero = False, True
    node.guard.allowed.return_value = np.zeros(5, bool)
    for i in range(1, 41):
        assert tick(10. + .1*i, .009*i, speed=.09) == 0.
    assert 'wheel motion after zero' in node.status
    assert tick(14.1, .36) == 0.
    assert tick(14.7, .36) == 0.
    assert tick(15.2, .36) == -.06
    assert node.recovery.target == .10
