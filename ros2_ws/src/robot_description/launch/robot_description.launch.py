from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


_POSE_ARGUMENTS = (
    "imu_x",
    "imu_y",
    "imu_z",
    "imu_roll",
    "imu_pitch",
    "imu_yaw",
    "camera_x",
    "camera_y",
    "camera_z",
    "camera_roll",
    "camera_pitch",
    "camera_yaw",
)


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "urdf", "sense_robot.urdf.xacro"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "rviz", "robot_description.rviz"]
    )
    xacro_arguments = [
        item
        for name in _POSE_ARGUMENTS
        for item in (f" {name}:=", LaunchConfiguration(name))
    ]
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, *xacro_arguments]), value_type=str
    )

    return LaunchDescription(
        [
            *[
                DeclareLaunchArgument(
                    name,
                    default_value=(
                        "-1.57079632679"
                        if name == "imu_yaw"
                        else "0.20"
                        if name == "camera_z"
                        else "0.0"
                    ),
                    description=f"Fixed {name} for the robot description (meters or radians).",
                )
                for name in _POSE_ARGUMENTS
            ],
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the SENSE robot model configuration.",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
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
