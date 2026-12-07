"""Two pcstream receivers, one per LiDAR, plus their mounting transforms.

  /os_a/points  (frame os_a_sensor)  from UDP port_a
  /os_b/points  (frame os_b_sensor)  from UDP port_b

With publish_tf:=true, static transforms base_link -> os_a_sensor and
base_link -> os_b_sensor are published so both clouds can be shown together
in RViz2 with Fixed Frame = base_link. Set the a_* / b_* arguments to the
real mounting positions (metres) and angles (radians).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_POSE = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


def _lidar(ns, port_arg, params_file):
    return Node(
        package='pcstream_receiver',
        executable='receiver_node',
        name='pcstream_receiver',
        namespace=ns,
        output='screen',
        parameters=[params_file, {'port': LaunchConfiguration(port_arg)}],
    )


def _mount_tf(prefix, child_frame):
    args = []
    for k in _POSE:
        args += ['--' + k, LaunchConfiguration(prefix + '_' + k)]
    args += ['--frame-id', LaunchConfiguration('base_frame'), '--child-frame-id', child_frame]
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=prefix + '_mount_tf',
        arguments=args,
        condition=IfCondition(LaunchConfiguration('publish_tf')),
    )


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('pcstream_receiver'), 'config', 'receiver.yaml')
    params_file = LaunchConfiguration('params_file')

    decls = [
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('port_a', default_value='47000',
                              description='UDP port of LiDAR A'),
        DeclareLaunchArgument('port_b', default_value='47002',
                              description='UDP port of LiDAR B'),
        DeclareLaunchArgument('publish_tf', default_value='true',
                              description='publish base_frame -> os_X_sensor'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
    ]
    for prefix in ('a', 'b'):
        for k in _POSE:
            decls.append(DeclareLaunchArgument(prefix + '_' + k, default_value='0.0'))

    return LaunchDescription(decls + [
        _lidar('os_a', 'port_a', params_file),
        _lidar('os_b', 'port_b', params_file),
        _mount_tf('a', 'os_a_sensor'),
        _mount_tf('b', 'os_b_sensor'),
    ])
