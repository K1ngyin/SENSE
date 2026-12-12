import math

import numpy as np
from geometry_msgs.msg import Transform
from sensor_msgs.msg import CameraInfo, Image

from sense_explore.depth import DepthGuard
from sense_explore.planner import CURVATURES, STEP, Grid, Planner


def test_initial_camera_cone_and_blocked_path():
    row, col = np.indices((81, 100))
    cells = np.where(np.abs(row - 40) <= (col - 9) * 0.53, 0, -1)
    pose = (0., 0., 0.)
    origin = (-0.525, -2.025, 0.)
    planner = Planner()
    planner.observe(*pose)
    allowed = np.ones(5, bool)
    grid = Grid(cells, 0.05, origin)
    assert grid.turn_space(pose).tolist() == [False, False, True, False, False]
    steer, path = planner.plan(grid, pose, allowed)
    assert steer == 2
    assert path[-1, 0] > 0.4
    assert planner.plan(grid, pose, ~allowed) is None
    cells[:, 19] = 100
    blocked = Grid(cells, 0.05, origin)
    assert planner.plan(blocked, pose, allowed) is None
    assert not blocked.safe_step(pose, steer)


def test_turn_before_wall_and_avoid_unseen_side():
    cells = np.zeros((100, 120), np.int8)
    cells[:, 100:] = 100
    cells[:50, :] = -1
    pose = (4., 2.8, 0.)
    planner = Planner()
    planner.observe(*pose)
    grid = Grid(cells, 0.05, (0., 0., 0.))
    assert not grid.turn_space(pose)[0]
    steer, path = planner.plan(grid, pose, np.ones(5, bool))
    assert steer > 2
    assert grid.safe_step(pose, steer)
    assert path[-1, 1] > pose[1]
    curvature = np.diff(np.r_[pose[2], path[:, 2]]) / STEP
    assert np.max(np.abs(curvature)) <= 3.2 + 1e-8
    assert np.all(np.abs(np.diff(curvature)) <= 1.6 + 1e-8)
    assert np.max(np.abs(CURVATURES)) == 3.2


def test_occlusion_and_rotated_map():
    cells = np.zeros((80, 100), np.int8)
    cells[:, 60:] = -1
    origin = (2., -1., math.pi / 2)
    x, y = np.array([0.]), np.array([0.])
    angle = np.array([math.pi / 2])
    grid = Grid(cells, 0.05, origin)
    assert grid.view_gain(x, y, angle)[0] > 0.9
    cells[:, 48] = 100
    grid = Grid(cells, 0.05, origin)
    assert grid.view_gain(x, y, angle)[0] == 0


def test_never_drive_into_unknown_or_revisit_exhausted_area():
    planner = Planner()
    pose = (0., 0., 0.)
    allowed = np.ones(5, bool)
    cells = np.full((60, 60), -1, np.int8)
    origin = (-1.5, -1.5, 0.)
    assert planner.plan(Grid(cells, .05, origin), pose, allowed) is None
    cells[20:40, 20:40] = 0
    for angle in np.linspace(-math.pi, math.pi, 12):
        for x in [-0.3, 0.3]:
            planner.observe(x, 0., angle)
    grid = Grid(cells, .05, origin)
    assert planner.plan(grid, pose, allowed) is None
    assert planner.plan(grid, pose, allowed, revisit=True) is not None
    assert planner.plan(grid, pose, ~allowed, revisit=True) is None


def test_depth_guard():
    info = CameraInfo(width=160, height=120, distortion_model='plumb_bob')
    info.k = [136., 0., 80., 0., 136., 60., 0., 0., 1.]
    info.d = [0.] * 5
    tf = Transform()
    tf.translation.z = 0.1
    tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = -0.5, 0.5, -0.5, 0.5
    image = Image(width=160, height=120, encoding='16UC1', step=320)
    guard = DepthGuard()
    depth = np.full((120, 160), 2000, np.uint16)
    image.data = depth.tobytes()
    assert guard.allowed(image, info, tf, .09).all()
    depth[50:70, 70:90] = 420
    image.data = depth.tobytes()
    assert not guard.allowed(image, info, tf, .09).any()
    assert guard.nearby and not guard.all_zero
    depth.fill(0)
    image.data = depth.tobytes()
    assert not guard.allowed(image, info, tf, .09).any()
    assert not guard.nearby and guard.all_zero
    depth[1, 1] = 400
    image.data = depth.tobytes()
    guard.allowed(image, info, tf, .09)
    assert not guard.all_zero
