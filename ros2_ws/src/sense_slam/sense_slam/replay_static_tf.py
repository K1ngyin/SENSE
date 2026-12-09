"""Replay sensor transforms while rebuilding the map-to-odometry transform."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage


class ReplayStaticTf(Node):
    def __init__(self):
        super().__init__("replay_static_tf")
        self.transforms = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(TFMessage, "/tf_static", latched)
        self.subscription = self.create_subscription(
            TFMessage,
            "/sense/replay/tf_static",
            self._on_static_tf,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def _on_static_tf(self, message):
        for transform in message.transforms:
            # The new run owns this transform, even if the bag has a static copy.
            if (transform.header.frame_id, transform.child_frame_id) == ("map", "odom"):
                continue
            self.transforms[transform.child_frame_id] = transform
        if self.transforms:
            self.publisher.publish(TFMessage(transforms=list(self.transforms.values())))


def main(args=None):
    rclpy.init(args=args)
    node = ReplayStaticTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
