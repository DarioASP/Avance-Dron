#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition
from std_msgs.msg import String
import math

class DroneNav2ControllerFixed(Node):
    def __init__(self):
        super().__init__('drone_nav2_controller_fixed')
        
        # Parámetros
        self.declare_parameter('flying_height', 3.0)
        self.flying_height = self.get_parameter('flying_height').value
        
        # Estado del dron
        self.is_armed = False
        self.offboard_enabled = False
        self.current_position = [0.0, 0.0, 0.0]
        self.target_position = [0.0, 0.0, -self.flying_height]
        self.cmd_vel = [0.0, 0.0, 0.0]
        self.takeoff_timer = None  # Timer para takeoff
        
        # QoS para PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Publishers PX4
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        # Subscribers
        self.vehicle_local_position_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.vehicle_local_position_callback, qos_profile)
        
        # Subscriber para cmd_vel de Nav2
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Subscriber para clicked points
        self.clicked_point_sub = self.create_subscription(
            PointStamped, '/clicked_point', self.clicked_point_callback, 10)
        
        # Subscriber para comandos
        self.command_sub = self.create_subscription(
            String, '/drone/command', self.command_callback, 10)
        
        # Timer para publicar setpoints continuamente (CRÍTICO para PX4)
        self.timer = self.create_timer(0.02, self.timer_callback)  # 50 Hz
        self.offboard_counter = 0
        
        self.get_logger().info('Drone Nav2 Controller Fixed iniciado')
        self.get_logger().info(f'Altura de vuelo: {self.flying_height}m')
        self.get_logger().info('Comandos: ros2 topic pub /drone/command std_msgs/String "data: [takeoff/land]"')
    
    def vehicle_local_position_callback(self, msg):
        """Actualiza posición actual del dron (NED)"""
        self.current_position[0] = msg.x
        self.current_position[1] = msg.y
        self.current_position[2] = msg.z
    
    def cmd_vel_callback(self, msg):
        """Recibe comandos de velocidad de Nav2 y los convierte para PX4"""
        if self.is_armed and self.offboard_enabled:
            # Convertir de ENU (ROS) a NED (PX4)
            # ROS: x=forward, y=left, z=up
            # PX4: x=north, y=east, z=down
            self.cmd_vel[0] = msg.linear.x  # Forward
            self.cmd_vel[1] = -msg.linear.y  # Right (invertido)
            self.cmd_vel[2] = 0.0  # Mantener altura
            
            # Actualizar posición objetivo basado en velocidad
            dt = 0.02  # 50Hz
            self.target_position[0] = self.current_position[0] + self.cmd_vel[0] * dt
            self.target_position[1] = self.current_position[1] + self.cmd_vel[1] * dt
            # Mantener altura constante
            self.target_position[2] = -self.flying_height
    
    def clicked_point_callback(self, msg):
        """Maneja clicked points y los pasa a Nav2"""
        if not self.is_armed:
            self.get_logger().warn('Dron no armado. Usa: ros2 topic pub /drone/command std_msgs/String "data: takeoff"')
            return
        
        # Publicar el goal para Nav2
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = msg.point.x
        goal.pose.position.y = msg.point.y
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        
        # Publicar en /goal_pose para Nav2
        goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        goal_pub.publish(goal)
        
        self.get_logger().info(f'Objetivo enviado a Nav2: ({msg.point.x:.2f}, {msg.point.y:.2f})')
    
    def command_callback(self, msg):
        """Procesa comandos de texto"""
        command = msg.data.lower()
        
        if command == 'takeoff':
            self.takeoff()
        elif command == 'land':
            self.land()
        else:
            self.get_logger().warn(f'Comando desconocido: {command}')
    
    def timer_callback(self):
        """Callback principal - DEBE ejecutarse continuamente para mantener OFFBOARD"""
        # Publicar modo offboard continuamente
        self.publish_offboard_control_mode()
        
        # Publicar setpoint
        if self.offboard_enabled or self.offboard_counter > 0:
            self.publish_trajectory_setpoint()
    
    def publish_offboard_control_mode(self):
        """Publica modo de control offboard"""
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_pub.publish(msg)
    
    def publish_trajectory_setpoint(self):
        """Publica setpoint de trayectoria"""
        msg = TrajectorySetpoint()
        msg.position = [
            self.target_position[0],
            self.target_position[1],
            self.target_position[2]
        ]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)
    
    def publish_vehicle_command(self, command, **params):
        """Publica comando de vehículo"""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.param3 = params.get("param3", 0.0)
        msg.param4 = params.get("param4", 0.0)
        msg.param5 = params.get("param5", 0.0)
        msg.param6 = params.get("param6", 0.0)
        msg.param7 = params.get("param7", 0.0)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)
    
    def takeoff(self):
        """Despegue del dron"""
        self.get_logger().info('Iniciando despegue...')
        
        # Establecer posición objetivo antes de cambiar a OFFBOARD
        self.target_position = [
            self.current_position[0],
            self.current_position[1],
            -self.flying_height
        ]
        
        # Publicar setpoints por 2 segundos antes de cambiar modo
        self.offboard_counter = 100  # 2 segundos a 50Hz
        
        # Esperar un poco para que se envíen setpoints
        self.create_timer(2.0, self.arm_and_set_offboard, once=True)
    
    def arm_and_set_offboard(self):
        """Arma y cambia a modo OFFBOARD"""
        # Armar
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0
        )
        
        # Cambiar a modo OFFBOARD
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,  # custom mode
            param2=6.0   # OFFBOARD
        )
        
        self.is_armed = True
        self.offboard_enabled = True
        self.get_logger().info('Dron armado y en modo OFFBOARD')
    
    def land(self):
        """Aterriza el dron"""
        self.get_logger().info('Aterrizando...')
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.is_armed = False
        self.offboard_enabled = False

def main(args=None):
    rclpy.init(args=args)
    node = DroneNav2ControllerFixed()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Cerrando controlador')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()