#!/usr/bin/env python3
"""
Launch file for Static Navigation Behavior Tree

This launches the static navigation BT node which:
1. Executes static navigation (cursor task, crate pickup/placement)
2. Transitions to dynamic mode after static phase completes
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """Generate launch description for static navigation system."""
    sim_share = get_package_share_directory('simulation')
    ydlidar_share = None
    try:
        ydlidar_share = get_package_share_directory('ydlidar_ros2_driver')
    except Exception:
        ydlidar_share = None
    
    # Launch Arguments
    use_sim = DeclareLaunchArgument(
        'use_sim',
        default_value='false',
        description='Use simulation instead of real hardware'
    )
    enemy_trigger_sec = DeclareLaunchArgument(
        'enemy_trigger_sec',
        default_value='-1.0',
        description='Enemy detection trigger time in sim mode'
    )
    enemy_duration_sec = DeclareLaunchArgument(
        'enemy_duration_sec',
        default_value='1.5',
        description='Enemy detection duration in sim mode'
    )
    jack_delay_sec = DeclareLaunchArgument(
        'jack_delay_sec',
        default_value='1.5',
        description='Delay before fake jack signal goes high in sim mode'
    )
    block_after_sec = DeclareLaunchArgument(
        'block_after_sec',
        default_value='-1.0',
        description='Navigator block injection time in sim mode'
    )
    simulate_odom = DeclareLaunchArgument(
        'simulate_odom',
        default_value='false',
        description='Let sim adapters generate internal odometry'
    )
    initial_x_m = DeclareLaunchArgument(
        'initial_x_m',
        default_value='0.225',
        description='Initial X pose for internal sim odometry'
    )
    initial_y_m = DeclareLaunchArgument(
        'initial_y_m',
        default_value='1.700',
        description='Initial Y pose for internal sim odometry'
    )
    initial_yaw_deg = DeclareLaunchArgument(
        'initial_yaw_deg',
        default_value='0.0',
        description='Initial yaw for internal sim odometry'
    )
    
    lidar_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ydlidar_share, 'launch', 'ydlidar_launch.py')
        ),
        condition=UnlessCondition(LaunchConfiguration('use_sim'))
    ) if ydlidar_share else None

    sim_adapters_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim_adapters.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_sim')),
        launch_arguments={
            'enemy_trigger_sec': LaunchConfiguration('enemy_trigger_sec'),
            'enemy_duration_sec': LaunchConfiguration('enemy_duration_sec'),
            'jack_delay_sec': LaunchConfiguration('jack_delay_sec'),
            'block_after_sec': LaunchConfiguration('block_after_sec'),
            'simulate_odom': LaunchConfiguration('simulate_odom'),
            'initial_x_m': LaunchConfiguration('initial_x_m'),
            'initial_y_m': LaunchConfiguration('initial_y_m'),
            'initial_yaw_deg': LaunchConfiguration('initial_yaw_deg'),
        }.items(),
    )

    # Static Navigation BT Node
    static_nav_bt_node = Node(
        package='eurobot2026_bt',
        executable='static_navigation_bt',
        name='static_navigation_bt',
        output='screen'
    )

    lidar_enemy_monitor_node = Node(
        package='lidar_scripts',
        executable='enemy_proximity_monitor',
        name='enemy_proximity_monitor',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_sim'))
    )
    
    # Create launch description
    return LaunchDescription([
        use_sim,
        enemy_trigger_sec,
        enemy_duration_sec,
        jack_delay_sec,
        block_after_sec,
        simulate_odom,
        initial_x_m,
        initial_y_m,
        initial_yaw_deg,
        *([lidar_driver_launch] if lidar_driver_launch else []),
        sim_adapters_launch,
        lidar_enemy_monitor_node,
        static_nav_bt_node,
    ])
