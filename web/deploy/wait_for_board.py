"""Observe the board graph from one DDS participant during startup."""

import subprocess
import sys
from time import monotonic

import rclpy


def main(unit, expected):
    rclpy.init(args=[])
    node = rclpy.create_node("sense_bringup_probe", enable_rosout=False)
    try:
        deadline = monotonic() + 55
        missing = set(expected)
        while monotonic() < deadline:
            if subprocess.run(["systemctl", "--user", "is-active", "--quiet", unit]).returncode:
                print("ROS 2 服务已退出。", file=sys.stderr)
                return 1
            rclpy.spin_once(node, timeout_sec=1)
            visible = {f"{ns.rstrip('/')}/{name}" for name, ns in node.get_node_names_and_namespaces()}
            missing = set(expected) - visible
            if not missing:
                return 0
        print("节点启动超时 " + "、".join(sorted(missing)), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1], sys.argv[2:]))
