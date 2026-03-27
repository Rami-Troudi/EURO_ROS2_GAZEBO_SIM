"""Launch file for the vision color combo detector node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_index',
            default_value='0',
            description='Camera device index (/dev/videoN)',
        ),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='5.0',
            description='Detection loop rate in Hz',
        ),
        Node(
            package='vision_color_mapper',
            executable='color_combo_detector',
            name='color_combo_detector',
            output='screen',
            parameters=[{
                'camera_index': LaunchConfiguration('camera_index'),
                'publish_rate': LaunchConfiguration('publish_rate'),
            }],
        ),
    ])