from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    chassis_share = FindPackageShare("chassis_driver")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="auto", description="STM32 serial port."),
        DeclareLaunchArgument(
            "move", default_value="false",
            description="Run timed forward, right turn, and forward commands, then send zero velocity.",
        ),
        DeclareLaunchArgument(
            "turn_only", default_value="false", description="Test turns only, starting with right."
        ),
        DeclareLaunchArgument(
            "turn_probe", default_value="false",
            description="Send one second of right-turn motion and verify the stop.",
        ),
        DeclareLaunchArgument(
            "turn_in_place", default_value="false",
            description="Use zero forward speed in turns for a chassis that can turn in place.",
        ),
        DeclareLaunchArgument(
            "right_turn_positive", default_value="true",
            description="Send a positive angular command for the right turn of the trajectory.",
        ),
        DeclareLaunchArgument(
            "first_straight_m", default_value="1.0",
            description="Nominal first straight distance used to calculate its command duration.",
        ),
        DeclareLaunchArgument(
            "right_turn_seconds", default_value="4.0",
            description="Duration of the nominal trajectory's right-turn command in seconds.",
        ),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/chassis_test/cmd_vel",
                              description="Velocity command topic for the test."),
        DeclareLaunchArgument("use_rviz", default_value="true", description="Start RViz2."),
        DeclareLaunchArgument(
            "odom_yaw_source", default_value="imu", choices=["imu", "wheel"],
            description="Yaw source for the orange odometry trail.",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                chassis_share, "launch", "chassis_driver.launch.py",
            ])),
            launch_arguments={
                "port": LaunchConfiguration("port"),
                "odom_topic": "/wheel/odom",
                "odom_yaw_source": LaunchConfiguration("odom_yaw_source"),
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
            }.items(),
        ),
        GroupAction(actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare("robot_description"), "launch", "robot_description.launch.py",
                ])),
                launch_arguments={"use_rviz": "false"}.items(),
            ),
        ]),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="wheel_imu_test_ekf",
            output="screen",
            parameters=[PathJoinSubstitution([chassis_share, "config", "ekf.yaml"])],
            remappings=[("odometry/filtered", "/chassis_test/imu_odom")],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", PathJoinSubstitution([chassis_share, "rviz", "wheel_imu_test.rviz"])],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
        Node(
            package="chassis_driver",
            executable="chassis_motion_test",
            output="screen",
            remappings=[
                ("/wheel/odom", "/wheel/odom_raw"),
                ("/chassis_test/cmd_vel", LaunchConfiguration("cmd_vel_topic")),
            ],
            parameters=[{
                "timed_trajectory": True,
                "right_turn_seconds": ParameterValue(
                    LaunchConfiguration("right_turn_seconds"), value_type=float
                ),
                "turn_only": ParameterValue(LaunchConfiguration("turn_only"), value_type=bool),
                "turn_probe": ParameterValue(LaunchConfiguration("turn_probe"), value_type=bool),
                "right_turn_positive": ParameterValue(
                    LaunchConfiguration("right_turn_positive"), value_type=bool
                ),
                "first_straight_m": ParameterValue(
                    LaunchConfiguration("first_straight_m"), value_type=float
                ),
                "turn_in_place": ParameterValue(
                    LaunchConfiguration("turn_in_place"), value_type=bool
                ),
            }],
            condition=IfCondition(LaunchConfiguration("move")),
        ),
    ])
