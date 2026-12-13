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
