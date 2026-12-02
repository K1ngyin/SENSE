from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution(
        [FindPackageShare("astra_camera_driver"), "config", "astra_camera.yaml"]
    )
    robot_description_launch = PathJoinSubstitution(
        [
            FindPackageShare("robot_description"),
            "launch",
            "robot_description.launch.py",
        ]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("astra_camera_driver"), "rviz", "astra_camera.rviz"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", default_value=default_params,
                description="Astra camera node parameter YAML",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the robot model and live RGB/depth images.",
            ),
            DeclareLaunchArgument(
                "publish_robot_description",
                default_value="true",
                description="Start robot_state_publisher with the camera driver.",
            ),
            GroupAction(
                scoped=True,
                condition=IfCondition(LaunchConfiguration("publish_robot_description")),
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(robot_description_launch),
                        launch_arguments={"use_rviz": "false"}.items(),
                    )
                ],
            ),
            Node(
                package="astra_camera_driver",
                executable="astra_camera_node",
                name="astra_camera_node",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
                condition=IfCondition(LaunchConfiguration("use_rviz")),
            ),
        ]
    )
