#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Obtener directorios
    pkg_px4_ros_com = get_package_share_directory('px4_ros_com')
    
    # Declarar argumentos
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # Paths - USAR SOLO UNO
    map_file = os.path.join(pkg_px4_ros_com, 'maps', 'greenhouse_map.yaml')
    bridge_config = os.path.join(pkg_px4_ros_com, 'config', 'px4_gz_bridge.yaml')
    nav2_params_file = os.path.join(pkg_px4_ros_com, 'config', 'nav2_params.yaml')  # Tu archivo modificado
    
    # Bridge de Gazebo para LiDAR
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen'
    )

    # Bridge de TF para PX4 
    px4_tf_bridge = Node(
        package='px4_ros_com',
        executable='px4_tf_bridge.py',  
        name='px4_tf_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # Bridge de Odometría para PX4
    px4_odom_bridge = Node(
        package='px4_ros_com',
        executable='px4_odometry_bridge.py',
        name='px4_odometry_bridge',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # IMPORTANTE: Lista de nodos SIN collision_monitor si lo desactivaste
    lifecycle_nodes = [
        'map_server',
        'amcl',
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower'
        # NO incluir 'velocity_smoother' si no está configurado
    ]

    # Lifecycle Manager para Nav2
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': lifecycle_nodes,
            'bond_timeout': 4.0
        }]
    )

    # Map Server
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            nav2_params_file,
            {'yaml_filename': map_file}
        ]
    )

    # AMCL
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params_file]
    )

    # Controller Server
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_params_file]
    )

    # Planner Server
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file]
    )

    # Behavior Server
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_params_file]
    )

    # BT Navigator
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params_file]
    )

    # Waypoint Follower
    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[nav2_params_file]
    )

    # OPCIONAL: Velocity Smoother (comentarlo si no está en tu nav2_params.yaml)
    # velocity_smoother = Node(
    #     package='nav2_velocity_smoother',
    #     executable='velocity_smoother',
    #     name='velocity_smoother',
    #     output='screen',
    #     parameters=[nav2_params_file],
    #     remappings=[
    #         ('/cmd_vel', '/cmd_vel_nav'),
    #         ('/cmd_vel_smoothed', '/cmd_vel')
    #     ]
    # )

    # COMENTADO POR AHORA: Controlador del dron 
    # Solo descomentarlo cuando Nav2 funcione correctamente
    # drone_controller = TimerAction(
    #     period=5.0,
    #     actions=[
    #         Node(
    #             package='px4_ros_com',
    #             executable='drone_nav2_controller.py',
    #             name='drone_nav2_controller',
    #             output='screen',
    #             parameters=[{
    #                 'use_sim_time': use_sim_time,
    #                 'working_heights': [3.0, 5.0],
    #                 'obstacle_threshold': 1.0,
    #                 'enable_keyboard': False
    #             }]
    #         )
    #     ]
    # )

    # RViz - opcional
    # rviz_config_file = os.path.join(pkg_px4_ros_com, 'rviz', 'drone_nav2.rviz')
    rviz_node = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                # arguments=['-d', rviz_config_file] if os.path.exists(rviz_config_file) else [],
                parameters=[{'use_sim_time': use_sim_time}]
            )
        ]
    )

    return LaunchDescription([
        # Primero los bridges fundamentales
        gz_bridge,
        px4_tf_bridge,
        px4_odom_bridge,
        
        # Luego Nav2 con un pequeño delay
        TimerAction(
            period=2.0,
            actions=[
                # Servidores Nav2
                map_server,
                amcl,
                controller_server,
                planner_server,
                behavior_server,
                bt_navigator,
                waypoint_follower,
                # velocity_smoother,  # Comentado si no está configurado
                lifecycle_manager
            ]
        ),
        
        # RViz para visualización
        rviz_node
        
        # drone_controller - COMENTADO hasta que Nav2 funcione
    ])