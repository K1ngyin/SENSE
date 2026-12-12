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
    assert step(r, 3.) is None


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


def test_controller_drops_old_plan_pauses_on_stale_depth_and_resumes(monkeypatch):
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
    node.fault = node.status = node.pause = node.driving = node.turn_start = None
    node.anchor = (0., 0., 0.)
    node.guard = Mock(nearby=True)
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

    def tick(t, x=0., age=0.):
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
