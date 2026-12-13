"""Display saved RTAB-Map landmarks without loading a detector or changing the map."""

import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def read_objects(database):
    path = database.with_name("semantic_map.json")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("frame_id") != "map":
        raise ValueError("expected frame_id=map")
    source = data.get("slam_database")
    if not isinstance(source, str) or Path(source).name != database.name:
        raise ValueError("slam_database does not match the selected database")
    if not isinstance(data.get("objects"), list):
        raise ValueError("expected an objects list")
    return data["objects"]


def object_markers(obj, *, selected=False):
    identifier = obj["id"]
    category = obj["category"]
    x, y, z = obj["map_xyz_m"]
    if type(identifier) is not int or not 0 <= identifier < 2**31:
        raise ValueError("invalid object id")
    if not isinstance(category, str) or not category.strip():
        raise ValueError("invalid category")
    if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, z)):
        raise ValueError("invalid object coordinates")

    height = max(z, 0.10) if selected else z
    accent = (1.0, 0.02, 0.7) if selected else (1.0, 0.32, 0.02)

    def marker(namespace, kind, size, rgb):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type = namespace, identifier, kind
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(height)
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        return m

    point = marker("objects", Marker.SPHERE, 0.36 if selected else 0.23, accent)
    markers = [point]
    if selected:
        ring = marker("target_ring", Marker.LINE_STRIP, 0.07, accent)
        ring.pose.position.z = 0.12
        ring.points = [
            Point(x=0.52 * math.cos(i * math.tau / 48), y=0.52 * math.sin(i * math.tau / 48))
            for i in range(49)
        ]
        markers.append(ring)
    # In the default top-down view, the label sits above the object's exact position.
    # A thin light outline keeps it readable across black walls and gray free space.
    labels = []
    offsets = [(-0.021, 0.0), (0.021, 0.0), (0.0, -0.021), (0.0, 0.021)]
    for i, (dx, dy) in enumerate(offsets + [(0.0, 0.0)]):
        front = i == len(offsets)
        namespace = "labels" if front else f"outline_{i}"
        fill = (0.52, 0.01, 0.30) if selected else (0.53, 0.13, 0.01)
        color = fill if front else (1.0, 1.0, 1.0)
        label = marker(namespace, Marker.TEXT_VIEW_FACING, 0.40 if selected else 0.28, color)
        label.pose.position.x += dx - (0.65 if selected else 0.38)
        label.pose.position.y += dy
        label.pose.position.z += 0.20 if front else 0.18
        title = f"{category.strip()} #{identifier}"
        label.text = f"TARGET  {title}" if selected else title
        labels.append(label)
    return [*markers, *labels]


class SavedSemanticMarkers(Node):
    def __init__(self):
        super().__init__("saved_semantic_markers")
        database = Path(self.declare_parameter("database_path", "").value)
        selected_id = self.declare_parameter("target_object_id", -1).value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, "/navigation/semantic_objects", qos)
        self.target_publisher = (
            self.create_publisher(MarkerArray, "/navigation/semantic_target", qos) if selected_id >= 0 else None
        )
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = "map"
        self.snapshot = MarkerArray(markers=[clear])
        self.target_snapshot = MarkerArray(markers=[clear])
        try:
            objects = read_objects(database)
        except (OSError, ValueError) as exc:
            self.get_logger().warning(f"未加载语义标注，栅格导航仍可用。{exc}")
            objects = []

        seen = set()
        for index, obj in enumerate(objects):
            try:
                selected = obj["id"] == selected_id
                markers = object_markers(obj, selected=selected)
                point = markers[0]
                if point.id in seen:
                    raise ValueError(f"duplicate object id {point.id}")
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self.get_logger().warning(f"跳过第 {index + 1} 个语义标注。{exc}")
                continue
            seen.add(point.id)
            destination = self.target_snapshot if selected else self.snapshot
            destination.markers.extend(markers)

        self.get_logger().info(f"{database.name} 已加载 {len(seen)} 个历史语义标注。")
        if self.target_publisher and selected_id not in seen:
            self.get_logger().warning(f"语义地图中没有选定的目标 #{selected_id}。")
        self.publish_snapshot()
        # RViz clears displays on a simulation clock reset, even after discovery.
        if seen:
            self.create_timer(2.0, self.publish_snapshot)

    def publish_snapshot(self):
        self.publisher.publish(self.snapshot)
        if self.target_publisher:
            self.target_publisher.publish(self.target_snapshot)


def main(args=None):
    rclpy.init(args=args)
    node = SavedSemanticMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
