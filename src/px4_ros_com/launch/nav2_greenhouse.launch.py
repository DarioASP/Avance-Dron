#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_px4_ros_com = get_package_share_directory('px4_ros_com')
    
    map_file = os.path.join(pkg_px4_ros_com, 'maps', 'greenhouse_map.yaml')
    params_file = os.path.join(pkg_px4_ros_com, 'config', 'minimal_nav2_params.yaml')
    bridge_config = os.path.join(pkg_px4_ros_com, 'config', 'px4_gz_bridge.yaml')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        
        # Bridge de Gazebo para LiDAR
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_config}],
            output='screen'
        ),
        
        # Bridge de TF
        Node(
            package='px4_ros_com',
            executable='px4_tf_bridge.py',
            name='px4_tf_bridge',
            output='screen'
        ),
        
        # Bridge de Odometría
        Node(
            package='px4_ros_com',
            executable='px4_odometry_bridge.py',
            name='px4_odometry_bridge',
            output='screen'
        ),
        
        # Map server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': map_file
            }]
        ),
        
        # TF Static broadcaster para map->odom (temporal)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
        ),
        
        # Controller
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file]
        ),
        
        # Planner
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file]
        ),
        
        # BT Navigator
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file]
        ),
        
        # Lifecycle manager
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['map_server', 'controller_server', 'planner_server', 'bt_navigator']
            }]
        )
    ])