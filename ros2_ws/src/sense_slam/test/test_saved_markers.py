"""Test map association and RViz coordinates without starting the robot."""

import json

import pytest
from visualization_msgs.msg import Marker

from semantic.saved_markers import object_markers, read_objects


LANDMARK = {"id": 3, "category": "suitcase", "map_xyz_m": [1.0068, -2.6864, 0.2346]}


def test_load_map_and_keep_original_coordinates(tmp_path):
    db = tmp_path / "example.db"
    data = {"frame_id": "map", "slam_database": str(db), "objects": [LANDMARK]}
    (tmp_path / "semantic_map.json").write_text(json.dumps(data))
    markers = object_markers(read_objects(db)[0])
    point = next(m for m in markers if m.ns == "objects")
    label = next(m for m in markers if m.ns == "labels")
    assert all(m.header.frame_id == "map" and m.id == 3 for m in markers)
    assert len({(m.ns, m.id) for m in markers}) == len(markers)
    pos = point.pose.position
    assert [pos.x, pos.y, pos.z] == LANDMARK["map_xyz_m"]
    assert label.type == Marker.TEXT_VIEW_FACING and label.text == "suitcase #3"


def test_selected_landmark_has_visible_halo_and_distinct_label():
    landmark = dict(LANDMARK, map_xyz_m=[1.0, -2.0, -0.3])
    selected = object_markers(landmark, selected=True)
    ordinary = object_markers(landmark)
    ring = next(marker for marker in selected if marker.ns == "target_ring")
    label = next(marker for marker in selected if marker.ns == "labels")
    assert ring.type == Marker.LINE_STRIP and ring.header.frame_id == "map"
    assert (ring.pose.position.x, ring.pose.position.y) == (1.0, -2.0)
    assert ring.pose.position.z > 0 and selected[0].pose.position.z > 0
    assert len(ring.points) == 49 and ring.points[0].x == pytest.approx(ring.points[-1].x)
    assert label.text == "TARGET  suitcase #3" and label.scale.z > ordinary[-1].scale.z
    assert selected[0].color.b > ordinary[0].color.b
    assert all(marker.ns != "target_ring" for marker in ordinary)


@pytest.mark.parametrize("frame,source", [("odom", "map.db"), ("map", "another.db")])
def test_wrong_frame_or_database_is_rejected(tmp_path, frame, source):
    data = {"frame_id": frame, "slam_database": source, "objects": [LANDMARK]}
    (tmp_path / "semantic_map.json").write_text(json.dumps(data))
    with pytest.raises(ValueError):
        read_objects(tmp_path / "map.db")


@pytest.mark.parametrize("xyz", [[1, 2], [1, 2, float("nan")], [None, 2, 3]])
def test_invalid_object_cannot_generate_a_marker(xyz):
    with pytest.raises(ValueError):
        object_markers(dict(LANDMARK, map_xyz_m=xyz))
