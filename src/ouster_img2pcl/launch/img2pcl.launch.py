from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensor_frame = LaunchConfiguration("output_in_sensor_frame")
    organized = LaunchConfiguration("organized")
    return LaunchDescription([
        DeclareLaunchArgument("output_in_sensor_frame", default_value="false"),
        DeclareLaunchArgument("organized", default_value="true"),
        Node(
            package="ouster_img2pcl",
            executable="img2pcl",
            name="ouster_img2pcl",
            output="screen",
            parameters=[{
                "range_topic": "/os_b/range_image",
                "signal_topic": "/os_b/signal_image",
                "metadata_topic": "/os_b/metadata",
                "output_topic": "/os_b/points_from_images",
                "range_unit_mm": 4.0,
                "destaggered": True,
                "output_in_sensor_frame": sensor_frame,
                "organized": organized,
            }],
        ),
    ])
