from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    return LaunchDescription([
        # Puerto del ESP32 (no el del myCobot)
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0'),
        Node(
            package='mycobot_gripper',
            executable='gripper_node',
            name='mycobot_gripper',
            output='screen',
            parameters=[{
                'port': port,
                'baud': 115200,
                'open_angle': 110,
                'close_angle': 11,
            }],
        ),
    ])
