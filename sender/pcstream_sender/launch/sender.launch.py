import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('pcstream_sender'), 'config', 'sender.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('dest_host', default_value='10.8.0.2'),
        Node(
            package='pcstream_sender',
            executable='sender_node',
            name='pcstream_sender',
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'dest_host': LaunchConfiguration('dest_host')}],
        ),
    ])
