#!/usr/bin/env python3
"""Gazebo foundation launch for the Eurobot 2026 field."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_desc = get_package_share_directory('eurobot_description')
    pkg_gazebo = get_package_share_directory('eurobot_gazebo')
    gazebo_resource_path = os.pathsep.join([
        pkg_gazebo,
        os.path.join(pkg_gazebo, 'worlds'),
        os.path.join(pkg_gazebo, 'materials'),
    ])
    gazebo_plugin_path = os.pathsep.join(filter(None, [
        '/opt/ros/humble/lib',
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ''),
    ]))
    gazebo_env = {
        'IGN_GAZEBO_RESOURCE_PATH': gazebo_resource_path,
        'GZ_SIM_RESOURCE_PATH': gazebo_resource_path,
        'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': gazebo_plugin_path,
        'GZ_SIM_SYSTEM_PLUGIN_PATH': gazebo_plugin_path,
    }

    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    robot_x = LaunchConfiguration('robot_x')
    robot_y = LaunchConfiguration('robot_y')
    robot_yaw = LaunchConfiguration('robot_yaw')
    use_sim_time = LaunchConfiguration('use_sim_time')

    urdf_file = os.path.join(pkg_desc, 'urdf', 'eurobot_base.urdf.xacro')
    world_file = os.path.join(pkg_gazebo, 'worlds', 'eurobot_2026_field.sdf')
    controllers_file = os.path.join(pkg_gazebo, 'config', 'controllers.yaml')
    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        urdf_file,
        ' ',
        'controller_config:=',
        controllers_file,
    ])

    gazebo_server = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', '-s', world_file],
        output='screen',
        additional_env=gazebo_env,
    )

    gazebo_gui = ExecuteProcess(
        cmd=['ign', 'gazebo', '-g'],
        output='screen',
        condition=UnlessCondition(headless),
        additional_env=gazebo_env,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_eurobot',
        output='screen',
        arguments=[
            '-name', 'eurobot',
            '-world', 'eurobot_2026_world',
            '-topic', 'robot_description',
            '-x', robot_x,
            '-y', robot_y,
            '-z', '0.10',
            '-Y', robot_yaw,
        ],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', os.path.join(get_package_share_directory('simulation'), 'rviz', 'eurobot_sim.rviz')],
                condition=IfCondition(use_rviz),
                parameters=[{'use_sim_time': use_sim_time}],
            )
        ],
    )

    joint_state_broadcaster = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        ],
    )

    diff_drive_controller = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['diff_drive_base_controller', '--controller-manager', '/controller_manager'],
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        ],
    )

    info = LogInfo(
        msg=[
            '\n============================================================\n',
            ' Eurobot 2026 Gazebo simulation foundation\n',
            ' Field: 3.0m x 2.0m with 2026 zones and geometry\n',
            ' GUI: ',
            PythonExpression(["'enabled' if '", headless, "' == 'false' else 'headless'"]),
            ' | RViz: ',
            PythonExpression(["'enabled' if '", use_rviz, "' == 'true' else 'disabled'"]),
            '\n============================================================',
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_x', default_value='0.225'),
        DeclareLaunchArgument('robot_y', default_value='1.700'),
        DeclareLaunchArgument('robot_yaw', default_value='0.0'),
        info,
        gazebo_server,
        gazebo_gui,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        joint_state_broadcaster,
        diff_drive_controller,
        rviz,
    ])
