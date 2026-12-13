from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
import os
import yaml


def generate_launch_description():
    config_path = os.path.join(
        get_package_share_directory("chassis_driver"), "config", "chassis_driver.yaml"
    )
    with open(config_path, encoding="utf-8") as config_file:
        limits = yaml.safe_load(config_file)["chassis_driver"]["ros__parameters"]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port",
                default_value="auto",
                description=(
                    "Serial device connected to the STM32 chassis; auto selects "
                    "a unique /dev/serial/by-id, /dev/ttyUSB*, or /dev/ttyACM* device"
                ),
            ),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/odom",
                description="Odometry topic. The wheel-only reference is published with the _raw suffix.",
            ),
            DeclareLaunchArgument(
                "odom_yaw_source",
                default_value="imu",
                choices=["imu", "wheel"],
                description="Yaw source for odometry: calibrated chassis IMU or STM32 wheel feedback.",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/cmd_vel",
                description="Velocity command topic for the chassis driver.",
            ),
            DeclareLaunchArgument("max_linear_x_m_s", default_value=str(limits["max_linear_x_m_s"])),
            DeclareLaunchArgument(
                "feedback_only", default_value="false", choices=["true", "false"],
                description="Read STM32 feedback without subscribing to or transmitting motor commands.",
            ),
            DeclareLaunchArgument("max_angular_z_rad_s", default_value=str(limits["max_angular_z_rad_s"])),
            Node(
                package="chassis_driver",
                executable="chassis_driver",
                name="chassis_driver",
                output="screen",
                parameters=[
                    config_path,
                    {
                        "port": LaunchConfiguration("port"),
                        "odom_topic": LaunchConfiguration("odom_topic"),
                        "odom_yaw_source": LaunchConfiguration("odom_yaw_source"),
                        "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                        "feedback_only": ParameterValue(LaunchConfiguration("feedback_only"), value_type=bool),
                        "max_linear_x_m_s": LaunchConfiguration("max_linear_x_m_s"),
                        "max_angular_z_rad_s": LaunchConfiguration("max_angular_z_rad_s"),
                    },
                ],
            )
        ]
    )
