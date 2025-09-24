#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_px4_ros_com = get_package_share_directory('px4_ros_com')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    map_file = os.path.join(pkg_px4_ros_com, 'maps', 'greenhouse_map.yaml')
    
    
    # Bridge minimal que funciona
    bridge_node = Node(
        package='px4_ros_com',
        executable='minimal_px4_nav2_bridge.py',
        name='minimal_px4_nav2_bridge',
        output='screen'
    )
    
    # Nav2
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'map': map_file
        }.items()
    )
    
    return LaunchDescription([
        bridge_node,
        nav2_bringup
    ])