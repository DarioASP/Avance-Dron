#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Obtener directorio del paquete
    pkg_px4_ros_com = get_package_share_directory('px4_ros_com')
    
    # Path al mapa
    map_file = os.path.join(pkg_px4_ros_com, 'maps', 'greenhouse_map.yaml')
    
    # Bridge de TF para PX4
    px4_tf_bridge = Node(
        package='px4_ros_com',
        executable='px4_tf_bridge.py',
        name='px4_tf_bridge',
        output='screen'
    )
    
    # Map server solo
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'yaml_filename': map_file}
        ]
    )
    
    # Lifecycle manager para activar el map server
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server']}
        ]
    )
    
    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    
    return LaunchDescription([
        px4_tf_bridge,
        map_server,
        lifecycle_manager,
        rviz
    ])