"""Start the existing SENSE stacks with velocity inputs routed via local safety."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start_slam(context):
    slam_launch = Path(get_package_share_directory("sense_slam")) / "launch" / "sense_slam.launch.py"
    options = {
        "semantic_map": "true",
        "nav_rviz": "false",
        "port": LaunchConfiguration("port"),
        "chassis_cmd_vel_topic": "/sense/safety/cmd_vel",
        "navigation_output_topic": "/sense/control/nav_input",
    }
    if LaunchConfiguration("with_navigation").perform(context) == "true":
        options["navigation"] = "true"
        options["database_path"] = LaunchConfiguration("saved_database")
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam_launch)),
                                     launch_arguments=options.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("with_navigation", default_value="false"),
        DeclareLaunchArgument("saved_database", default_value=""),
        DeclareLaunchArgument("port", default_value="auto"),
        DeclareLaunchArgument("agent_python"),
        OpaqueFunction(function=start_slam),
        ExecuteProcess(
            cmd=[LaunchConfiguration("agent_python"), "-m", "cloud_agent.backend.ros.explore_server",
                 "--ros-args", "-p", "move:=true", "-r", "/cmd_vel:=/sense/control/explore_input"],
            additional_env={"SENSE_EXPLORE_ENABLED": "1"},
            name="agent_explore",
            output="screen",
            on_exit=Shutdown(reason="Agent exploration Action exited"),
        ),
    ])
