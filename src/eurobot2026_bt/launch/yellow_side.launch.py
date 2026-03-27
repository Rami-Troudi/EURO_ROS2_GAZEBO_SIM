#!/usr/bin/env python3

from launch import LaunchDescription
import launch_ros.actions
from launch.actions import TimerAction
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    """Generate launch description for Yellow side (Team Yellow)."""
    
    # Get package directories
    eurobot_share = get_package_share_directory('eurobot2026_bt')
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
    camera_index = DeclareLaunchArgument(
        'camera_index',
        default_value='0',
        description='Camera device index for vision node (/dev/videoN)'
    )
    vision_publish_rate = DeclareLaunchArgument(
        'vision_publish_rate',
        default_value='5.0',
        description='Vision combo detector publish rate in Hz'
    )
    combo = DeclareLaunchArgument(
        'combo',
        default_value='b,y,b,y',
        description='Simulated combo payload for use_sim mode'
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
    mechanism_fail_actions = DeclareLaunchArgument(
        'mechanism_fail_actions',
        default_value='',
        description='Comma-separated simulated mechanism actions that should fail'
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
        default_value='2.775',
        description='Initial X pose for internal sim odometry'
    )
    initial_y_m = DeclareLaunchArgument(
        'initial_y_m',
        default_value='1.700',
        description='Initial Y pose for internal sim odometry'
    )
    initial_yaw_deg = DeclareLaunchArgument(
        'initial_yaw_deg',
        default_value='180.0',
        description='Initial yaw for internal sim odometry'
    )
    
    # Nodes
    
    # 1. Include vision pipeline (camera + ArUco detection)
    """vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('aruco_detection'),
            '/launch/vision_pipeline.launch.py'
        ])
    )"""
    
    # 2. Jack signal node
    jack_node = Node(
        package='jack_signal',
        executable='jack_signal_publisher',
        name='jack_detector',
        output='log',
        condition=UnlessCondition(LaunchConfiguration('use_sim'))
    )
    #retrieve jack signal from GPIO pin and publish to 'jack_signal' topic once the hardware is ready
    
    # 3. YDLiDAR driver launch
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
            'combo': LaunchConfiguration('combo'),
            'enemy_trigger_sec': LaunchConfiguration('enemy_trigger_sec'),
            'enemy_duration_sec': LaunchConfiguration('enemy_duration_sec'),
            'jack_delay_sec': LaunchConfiguration('jack_delay_sec'),
            'mechanism_fail_actions': LaunchConfiguration('mechanism_fail_actions'),
            'block_after_sec': LaunchConfiguration('block_after_sec'),
            'simulate_odom': LaunchConfiguration('simulate_odom'),
            'initial_x_m': LaunchConfiguration('initial_x_m'),
            'initial_y_m': LaunchConfiguration('initial_y_m'),
            'initial_yaw_deg': LaunchConfiguration('initial_yaw_deg'),
        }.items(),
    )

    # 4. Mechanism action controller node
    mechanism_node = Node(
        package='mecanisme',
        executable='mechanism_action_controller',
        name='mechanism_controller',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_sim'))
    )

    # 5. Lidar enemy proximity monitor (map-coordinate based)
    lidar_enemy_monitor_node = Node(
        package='lidar_scripts',
        executable='enemy_proximity_monitor',
        name='enemy_proximity_monitor',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_sim'))
    )

    # 6. Vision color combination detector for dynamic mechanism mapping
    vision_color_mapper_node = Node(
        package='vision_color_mapper',
        executable='color_combo_detector',
        name='color_combo_detector',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_sim')),
        parameters=[{
            'camera_index': LaunchConfiguration('camera_index'),
            'publish_rate': LaunchConfiguration('vision_publish_rate'),
        }]
    )
    
    # 7. Yellow side behavior tree node
    bt_node = Node(
        package='eurobot2026_bt',
        executable='bt_yellow',
        name='behavior_tree_yellow',
        output='screen'
    )
    
    
    
    # Create launch description
    
    # Add launch arguments
    return LaunchDescription([
        use_sim,
        camera_index,
        vision_publish_rate,
        jack_node,
        combo,
        enemy_trigger_sec,
        enemy_duration_sec,
        jack_delay_sec,
        mechanism_fail_actions,
        block_after_sec,
        simulate_odom,
        initial_x_m,
        initial_y_m,
        initial_yaw_deg,
        *([lidar_driver_launch] if lidar_driver_launch else []),
        sim_adapters_launch,
        mechanism_node,
        lidar_enemy_monitor_node,
        vision_color_mapper_node,
        bt_node,
        #vision_launch,
    ])
