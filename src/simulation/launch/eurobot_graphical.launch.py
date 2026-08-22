#!/usr/bin/env python3
"""Top-level graphical bringup for Eurobot simulation workflows."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    combo = LaunchConfiguration('combo')
    enemy_trigger_sec = LaunchConfiguration('enemy_trigger_sec')
    enemy_duration_sec = LaunchConfiguration('enemy_duration_sec')
    jack_delay_sec = LaunchConfiguration('jack_delay_sec')
    mechanism_fail_actions = LaunchConfiguration('mechanism_fail_actions')
    block_after_sec = LaunchConfiguration('block_after_sec')

    bt_pkg = get_package_share_directory('eurobot2026_bt')
    gazebo_pkg = get_package_share_directory('eurobot_gazebo')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch', 'gazebo_foundation.launch.py')),
        launch_arguments={
            'headless': headless,
            'use_rviz': use_rviz,
            'robot_x': PythonExpression(["'2.775' if '", mode, "' == 'yellow_bt' else '0.225'"]),
            'robot_y': '1.700',
            'robot_yaw': PythonExpression(["'180.0' if '", mode, "' == 'yellow_bt' else '0.0'"]),
        }.items(),
    )

    blue_bt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bt_pkg, 'launch', 'blue_side.launch.py')),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'blue_bt'"])),
        launch_arguments={
            'use_sim': 'true',
            'simulate_odom': 'true',
            'combo': combo,
            'enemy_trigger_sec': enemy_trigger_sec,
            'enemy_duration_sec': enemy_duration_sec,
            'jack_delay_sec': jack_delay_sec,
            'mechanism_fail_actions': mechanism_fail_actions,
            'block_after_sec': block_after_sec,
        }.items(),
    )

    yellow_bt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bt_pkg, 'launch', 'yellow_side.launch.py')),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'yellow_bt'"])),
        launch_arguments={
            'use_sim': 'true',
            'simulate_odom': 'true',
            'combo': combo,
            'enemy_trigger_sec': enemy_trigger_sec,
            'enemy_duration_sec': enemy_duration_sec,
            'jack_delay_sec': jack_delay_sec,
            'mechanism_fail_actions': mechanism_fail_actions,
            'block_after_sec': block_after_sec,
        }.items(),
    )

    static_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bt_pkg, 'launch', 'static_navigation.launch.py')),
        condition=IfCondition(PythonExpression(["'", mode, "' == 'static_nav'"])),
        launch_arguments={
            'use_sim': 'true',
            'simulate_odom': 'true',
            'enemy_trigger_sec': enemy_trigger_sec,
            'enemy_duration_sec': enemy_duration_sec,
            'jack_delay_sec': jack_delay_sec,
            'block_after_sec': block_after_sec,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='blue_bt'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('combo', default_value='b,y,b,y'),
        DeclareLaunchArgument('enemy_trigger_sec', default_value='-1.0'),
        DeclareLaunchArgument('enemy_duration_sec', default_value='1.5'),
        DeclareLaunchArgument('jack_delay_sec', default_value='1.5'),
        DeclareLaunchArgument('mechanism_fail_actions', default_value=''),
        DeclareLaunchArgument('block_after_sec', default_value='-1.0'),
        gazebo,
        blue_bt,
        yellow_bt,
        static_nav,
    ])
