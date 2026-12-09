from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    chassis_share = FindPackageShare("chassis_driver")
    camera_share = FindPackageShare("astra_camera_driver")
    cmd_vel_topic = "/chassis_explore/cmd_vel"
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="auto", description="STM32 serial port."),
        DeclareLaunchArgument(
            "move", default_value="false",
            description="Enable autonomous driving. The default only observes and commands zero.",
        ),
        DeclareLaunchArgument("use_rviz", default_value="true", description="Start RViz2."),
        DeclareLaunchArgument(
            "right_turn_positive", default_value="true",
            description="Use a positive angular command for physical right turns.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                chassis_share, "config", "autonomous_explore_test.yaml",
            ]),
            description="Autonomous exploration and footprint configuration.",
        ),
        DeclareLaunchArgument(
            "camera_params_file",
            default_value=PathJoinSubstitution([camera_share, "config", "astra_camera.yaml"]),
            description="Astra device and calibration configuration.",
        ),
        GroupAction(actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    chassis_share, "launch", "wheel_imu_test.launch.py",
                ])),
                launch_arguments={
                    "port": LaunchConfiguration("port"),
                    "move": "false",
                    "use_rviz": LaunchConfiguration("use_rviz"),
                    "cmd_vel_topic": cmd_vel_topic,
                }.items(),
            ),
        ]),
        GroupAction(actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    camera_share, "launch", "astra_camera.launch.py",
                ])),
                launch_arguments={
                    "params_file": LaunchConfiguration("camera_params_file"),
                    "use_rviz": "false",
                    "publish_robot_description": "false",
                }.items(),
            ),
        ]),
        Node(
            package="chassis_driver",
            executable="autonomous_explore",
            output="screen",
            parameters=[LaunchConfiguration("params_file"), {
                "move": ParameterValue(LaunchConfiguration("move"), value_type=bool),
                "right_turn_positive": ParameterValue(
                    LaunchConfiguration("right_turn_positive"), value_type=bool
                ),
                "cmd_vel_topic": cmd_vel_topic,
            }],
        ),
    ])
