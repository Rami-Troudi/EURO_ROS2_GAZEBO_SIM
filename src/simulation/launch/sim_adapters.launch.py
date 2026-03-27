#!/usr/bin/env python3
"""Shared simulation adapters for BT dry-runs."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    combo = LaunchConfiguration('combo')
    enemy_trigger_sec = LaunchConfiguration('enemy_trigger_sec')
    enemy_duration_sec = LaunchConfiguration('enemy_duration_sec')
    jack_delay_sec = LaunchConfiguration('jack_delay_sec')
    mechanism_fail_actions = LaunchConfiguration('mechanism_fail_actions')
    block_after_sec = LaunchConfiguration('block_after_sec')
    simulate_odom = LaunchConfiguration('simulate_odom')
    initial_x_m = LaunchConfiguration('initial_x_m')
    initial_y_m = LaunchConfiguration('initial_y_m')
    initial_yaw_deg = LaunchConfiguration('initial_yaw_deg')

    return LaunchDescription([
        DeclareLaunchArgument('combo', default_value='b,y,b,y'),
        DeclareLaunchArgument('enemy_trigger_sec', default_value='-1.0'),
        DeclareLaunchArgument('enemy_duration_sec', default_value='1.5'),
        DeclareLaunchArgument('jack_delay_sec', default_value='1.5'),
        DeclareLaunchArgument('mechanism_fail_actions', default_value=''),
        DeclareLaunchArgument('block_after_sec', default_value='-1.0'),
        DeclareLaunchArgument('simulate_odom', default_value='false'),
        DeclareLaunchArgument('initial_x_m', default_value='0.225'),
        DeclareLaunchArgument('initial_y_m', default_value='1.700'),
        DeclareLaunchArgument('initial_yaw_deg', default_value='0.0'),
        Node(
            package='simulation',
            executable='fake_jack_signal',
            name='fake_jack_signal',
            output='screen',
            parameters=[{'startup_delay_sec': jack_delay_sec}],
        ),
        Node(
            package='simulation',
            executable='fake_navigator_bridge',
            name='fake_navigator_bridge',
            output='screen',
            parameters=[{
                'block_after_sec': block_after_sec,
                'simulate_odom': simulate_odom,
                'initial_x_m': initial_x_m,
                'initial_y_m': initial_y_m,
                'initial_yaw_deg': initial_yaw_deg,
            }],
        ),
        Node(
            package='simulation',
            executable='fake_mechanism_status',
            name='fake_mechanism_status',
            output='screen',
            parameters=[{'fail_actions': mechanism_fail_actions}],
        ),
        Node(
            package='simulation',
            executable='fake_enemy_nearby',
            name='fake_enemy_nearby',
            output='screen',
            parameters=[{'trigger_at_sec': enemy_trigger_sec, 'duration_sec': enemy_duration_sec}],
        ),
        Node(
            package='simulation',
            executable='fake_vision_combo',
            name='fake_vision_combo',
            output='screen',
            parameters=[{'combo': combo}],
        ),
    ])
