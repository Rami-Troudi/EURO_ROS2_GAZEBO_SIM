#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """Launch the subscriber node"""
    
    subscriber_node = Node(
        package='subscriber_pkg',
        executable='subscriber',
        name='subscriber_node',
        output='screen'
    )
    
    return LaunchDescription([
        subscriber_node
    ])
