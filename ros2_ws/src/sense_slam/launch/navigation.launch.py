"""Navigation servers for an existing RTAB-Map localization session."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = Path(get_package_share_directory("sense_slam"))
    bt_share = Path(get_package_share_directory("nav2_bt_navigator"))
    params = str(share / "config/navigation.yaml")
    replay = IfCondition(LaunchConfiguration("replay")).evaluate(context)
    rviz_config = LaunchConfiguration("nav_rviz_config").perform(context) or str(share / "rviz/navigation.rviz")
    clock = {"use_sim_time": replay}
    output_topic = "/navigation/replay_cmd_vel" if replay else LaunchConfiguration("navigation_output_topic")
    servers = [
        ("nav2_controller", "controller_server"),
        ("nav2_planner", "planner_server"),
        ("nav2_bt_navigator", "bt_navigator"),
    ]
    nodes = [
        Node(
            package="rtabmap_util", executable="point_cloud_xyz",
            name="depth_cloud", output="screen",
            parameters=[params, clock],
            remappings=[
                ("depth/image", "/camera/depth/image_raw"),
                ("depth/camera_info", "/camera/color/camera_info"),
                ("cloud", "/navigation/depth_cloud"),
            ],
        ),
        Node(
            package="sense_slam", executable="navigation_guard", output="screen",
            on_exit=Shutdown(reason="Navigation guard exited"),
            parameters=[params, clock],
            remappings=[("cmd_vel", output_topic)],
        ),
    ]
    for package, name in servers:
        overrides = dict(clock)
        if name == "bt_navigator":
            # Periodic replanning without automatic reverse or blind recoveries.
            overrides.update({
                "default_nav_to_pose_bt_xml": str(
                    bt_share / "behavior_trees/navigate_w_replanning_time.xml"
                ),
                "default_nav_through_poses_bt_xml": str(share / "config/through_poses.xml"),
            })
        nodes.append(Node(
            package=package, executable=name, name=name, output="screen",
            on_exit=Shutdown(reason=f"{name} exited"),
            parameters=[params, overrides],
            remappings=[("cmd_vel", "/navigation/cmd_vel"), ("odom", "/odometry/filtered")],
        ))
    nodes.extend([
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation", output="screen",
            parameters=[clock, {"autostart": False, "node_names": [n for _, n in servers]}],
        ),
        Node(
            package="rviz2", executable="rviz2", parameters=[clock],
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("nav_rviz")),
            # Keep plugin callbacks loaded through rclcpp teardown on Humble/arm64.
            additional_env={"LD_PRELOAD": "libnav2_rviz_plugins.so"},
            remappings=[
                ("/lifecycle_manager_navigation/is_active", "/navigation/is_active"),
                ("/lifecycle_manager_localization/is_active", "/navigation/is_localized"),
            ],
            on_exit=Shutdown(reason="Navigation window closed"),
        ),
    ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("replay", default_value="false"),
        DeclareLaunchArgument("nav_rviz", default_value="false"),
        DeclareLaunchArgument("nav_rviz_config", default_value=""),
        DeclareLaunchArgument("navigation_output_topic", default_value="/cmd_vel"),
        OpaqueFunction(function=_nodes),
    ])
