import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


KEYBOARD = r'''
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist

rclpy.init()
node = rclpy.create_node('chassis_keyboard_test')
pub = node.create_publisher(Twist, sys.argv[1], 10)
linear, angular = float(sys.argv[2]), float(sys.argv[3])
initial_timeout, repeat_timeout = float(sys.argv[4]), float(sys.argv[5])
if initial_timeout <= 0 or repeat_timeout <= 0:
    raise ValueError('keyboard timeouts must be positive')
terminal = open('/dev/tty', 'r')
old = termios.tcgetattr(terminal)
try:
    tty.setcbreak(terminal.fileno())
    print('Q W E / A S D / Z C: 8 directions; Space: stop; X/Ctrl+C: quit', flush=True)
    print('Diagonal keys Q/E/Z/C are individual keys; do not combine keys.', flush=True)
    print('Hold a key to move; release it to stop.', flush=True)
    last = 0.0
    command = ''
    repeated = False
    while rclpy.ok():
        if select.select([terminal], [], [], 0.05)[0]:
            for byte in os.read(terminal.fileno(), 1024):
                key = chr(byte).lower()
                if key in ('x', '\x03'):
                    raise KeyboardInterrupt
                now = time.monotonic()
                timeout = repeat_timeout if repeated else initial_timeout
                repeated = key in 'qweasdzc' and key == command and now - last < timeout
                command = key if key in 'qweasdzc' else ''
                last = now
        msg = Twist()
        timeout = repeat_timeout if repeated else initial_timeout
        if command and time.monotonic() - last < timeout:
            # Match the APP's A-H mapping after STM32 sign conversion.
            if command in 'qwe': msg.linear.x = linear
            elif command in 'zsc': msg.linear.x = -linear
            if command in 'edc': msg.angular.z = angular
            elif command in 'qaz': msg.angular.z = -angular
        pub.publish(msg)
except KeyboardInterrupt:
    pass
finally:
    pub.publish(Twist())
    termios.tcsetattr(terminal, termios.TCSADRAIN, old)
    terminal.close()
    node.destroy_node()
    rclpy.shutdown()
'''


def generate_launch_description():
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('chassis_driver'), 'launch', 'chassis_driver.launch.py')),
        launch_arguments={'port': LaunchConfiguration('port'),
                          'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
                          'max_linear_x_m_s': LaunchConfiguration('linear_speed'),
                          'max_angular_z_rad_s': LaunchConfiguration('angular_speed')}.items(),
    )
    keyboard = ExecuteProcess(
        cmd=['python3', '-u', '-c', KEYBOARD, LaunchConfiguration('cmd_vel_topic'),
             LaunchConfiguration('linear_speed'), LaunchConfiguration('angular_speed'),
             LaunchConfiguration('initial_key_timeout'), LaunchConfiguration('repeat_key_timeout')],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='auto'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('linear_speed', default_value='0.35'),
        DeclareLaunchArgument('angular_speed', default_value='0.7853981634'),
        DeclareLaunchArgument('initial_key_timeout', default_value='0.3'),
        DeclareLaunchArgument('repeat_key_timeout', default_value='0.3'),
        driver,
        keyboard,
        RegisterEventHandler(OnProcessExit(target_action=keyboard,
            on_exit=[EmitEvent(event=Shutdown(reason='Keyboard control exited'))])),
    ])
