#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_px4_ros_com = get_package_share_directory('px4_ros_com')
    nav2_bt_navigator = get_package_share_directory('nav2_bt_navigator')
    
    map_file = os.path.join(pkg_px4_ros_com, 'maps', 'greenhouse_map.yaml')
    
    # Bridge minimal
    bridge_node = Node(
        package='px4_ros_com',
        executable='minimal_px4_nav2_bridge.py',
        name='minimal_px4_nav2_bridge',
        output='screen'
    )
    
    # Map server simple
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': map_file
        }]
    )
    
    # Controller simple con DWB
    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'controller_frequency': 10.0,
            'controller_plugins': ['FollowPath'],
            'FollowPath': {
                'plugin': 'dwb_core::DWBLocalPlanner',
                'min_vel_x': -0.5,
                'max_vel_x': 0.5,
                'min_vel_y': -0.5,
                'max_vel_y': 0.5,
                'max_vel_theta': 1.0,
                'critics': ['GoalDist']
            }
        }]
    )
    
    # Planner simple
    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'planner_plugins': ['GridBased'],
            'GridBased': {
                'plugin': 'nav2_straightline_planner::StraightLine',
                'interpolation_resolution': 0.1
            }
        }]
    )
    
    # BT Navigator mínimo
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'global_frame': 'map',
            'robot_base_frame': 'base_link',
            'default_bt_xml_filename': os.path.join(
                nav2_bt_navigator,
                'behavior_trees',
                'navigate_to_pose_w_replanning_goal_patience_and_recovery.xml'
            )
        }]
    )
    
    # Lifecycle manager único
    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server', 'controller_server', 'planner_server', 'bt_navigator']
        }]
    )
    
    return LaunchDescription([
        bridge_node,
        map_server,
        controller,
        planner,
        bt_navigator,
        lifecycle
    ])