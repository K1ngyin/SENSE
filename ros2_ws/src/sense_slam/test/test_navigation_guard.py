"""Exercise command gating without creating ROS publishers or opening the chassis."""

from unittest.mock import Mock

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist
from rtabmap_msgs.msg import Info, MapGraph

from sense_slam.navigation_guard import NavigationGuard


def guard():
    node = Mock(spec=NavigationGuard)
    node.output, node.status, node.arrow = Mock(), Mock(), Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
    node.limits = dict(match=20.0, info=4.0, cloud=0.8, wheel=0.5)
    node.stamps = {key: 10_000_000_000 for key in node.limits}
    node.has_map = node.active = node.ready = True
    node.moving = False
    node.starting = Mock()
    node.first_ref = node.pending_graph = None
    node.reset_ns = -1
    node.match_detail = ""
    node.missing.side_effect = lambda: NavigationGuard.missing(node)
    node.record.side_effect = lambda key, msg: NavigationGuard.record(node, key, msg)
    return node


def send(node, v=0.12, w=0.3):
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    NavigationGuard.command(node, msg)
    out = node.output.publish.call_args.args[0]
    return out.linear.x, out.angular.z


def test_saved_pose_does_not_unlock_navigation():
    node = guard()
    node.stamps.pop("match")
    info = Info()
    info.header.stamp.sec = 10
    NavigationGuard.on_info(node, info)
    assert send(node) == (0., 0.)
    info.loop_closure_id = 6
    NavigationGuard.on_info(node, info)
    assert send(node) == (0.12, 0.3)


def test_stale_inputs_stop_motion_even_without_another_command():
    for source in guard().limits:
        node = guard()
        send(node)
        node.stamps[source] -= int(node.limits[source] * 1e9) + 1
        NavigationGuard.check(node)
        assert not node.ready
        assert not node.moving
        assert node.output.publish.call_args.args[0] == Twist()
        assert send(node) == (0., 0.)


def test_limits_and_invalid_commands():
    node = guard()
    assert send(node, 1., -2.) == (0.15, -0.45)
    assert send(node, -1., 0.) == (0., 0.)
    assert send(node, float("nan"), 0.1) == (0., 0.)
    node.has_map = False
    assert send(node) == (0., 0.)


def test_pose_hint_blocks_old_matches_until_a_new_frame_is_accepted():
    node = guard()
    node.check.side_effect = lambda: NavigationGuard.check(node)
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = "map"
    send(node)
    NavigationGuard.on_initial_pose(node, pose)
    assert not node.ready and not node.moving
    info = Info()
    info.header.stamp.sec = 9
    info.loop_closure_id = 75
    NavigationGuard.on_info(node, info)
    assert node.missing() == "match"
    info.header.stamp.sec = 10
    info.header.stamp.nanosec = 1
    node.get_clock.return_value.now.return_value.nanoseconds += 1
    info.loop_closure_id = 0
    info.stats_keys = ["Loop/Highest_hypothesis_id/", "Loop/RejectedHypothesis/"]
    info.stats_values = [75.0, 1.0]
    NavigationGuard.on_info(node, info)
    assert "75" in node.match_detail and node.missing() == "match"
    info.proximity_detection_id = 76
    NavigationGuard.on_info(node, info)
    node.check()
    assert node.ready


def test_latched_graph_before_info_excludes_current_pose():
    node = guard()
    node.graph_sub, node.views = Mock(), Mock()
    node.on_graph.side_effect = lambda msg: NavigationGuard.on_graph(node, msg)
    graph = MapGraph(poses_id=[1, 2, 3], poses=[Pose(), Pose(), Pose()])
    graph.header.frame_id = "map"
    node.on_graph(graph)
    node.views.publish.assert_not_called()
    NavigationGuard.on_info(node, Info(ref_id=3))
    assert len(node.views.publish.call_args.args[0].poses) == 2
    assert node.pending_graph is None
