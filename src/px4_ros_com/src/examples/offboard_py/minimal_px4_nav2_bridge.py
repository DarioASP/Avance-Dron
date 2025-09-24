#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleAttitude
from tf2_ros import TransformBroadcaster
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

class MinimalPX4Nav2Bridge(Node):
    def __init__(self):
        super().__init__('minimal_px4_nav2_bridge')
        
        # QoS para PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Estado
        self.position = [0.0, 0.0, 0.0]
        self.orientation = [0.0, 0.0, 0.0, 1.0]
        self.velocity_cmd = [0.0, 0.0, 0.0]
        self.is_flying = False
        
        # Publishers PX4
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        # Subscribers PX4
        self.pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.position_callback, qos_profile)
        self.att_sub = self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self.attitude_callback, qos_profile)
        
        # Subscriber para cmd_vel de Nav2
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Timer principal
        self.timer = self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info('Minimal PX4-Nav2 Bridge iniciado')
        self.get_logger().info('1. Despega manualmente con: commander takeoff')
        self.get_logger().info('2. Envía goals con clicked_point')
    
    def position_callback(self, msg):
        # NED a ENU
        self.position[0] = msg.y
        self.position[1] = msg.x
        self.position[2] = -msg.z
        
        # Detectar si está volando
        if abs(msg.z) > 0.5:  # Si está a más de 0.5m del suelo
            self.is_flying = True
    
    def attitude_callback(self, msg):
        # Quaternion [w,x,y,z] a [x,y,z,w]
        self.orientation[0] = float(msg.q[1])
        self.orientation[1] = float(msg.q[2])
        self.orientation[2] = float(msg.q[3])
        self.orientation[3] = float(msg.q[0])
    
    def cmd_vel_callback(self, msg):
        """Convierte cmd_vel de Nav2 a comandos para PX4"""
        if self.is_flying:
            # Convertir velocidades ENU a NED
            self.velocity_cmd[0] = msg.linear.x  # Forward
            self.velocity_cmd[1] = -msg.linear.y  # Right
            self.velocity_cmd[2] = 0.0  # Mantener altura
            
            self.get_logger().debug(f'cmd_vel recibido: x={msg.linear.x:.2f}, y={msg.linear.y:.2f}')
    
    def timer_callback(self):
        """Publica TFs y comandos a PX4"""
        # Publicar TFs
        self.publish_transforms()
        
        # Si está volando, mantener modo offboard
        if self.is_flying:
            self.publish_offboard_mode()
            self.publish_trajectory()
    
    def publish_transforms(self):
        """Publica las transformaciones necesarias"""
        current_time = self.get_clock().now()
        
        # map -> odom
        t1 = TransformStamped()
        t1.header.stamp = current_time.to_msg()
        t1.header.frame_id = 'map'
        t1.child_frame_id = 'odom'
        t1.transform.rotation.w = 1.0
        
        # odom -> base_link
        t2 = TransformStamped()
        t2.header.stamp = current_time.to_msg()
        t2.header.frame_id = 'odom'
        t2.child_frame_id = 'base_link'
        t2.transform.translation.x = self.position[0]
        t2.transform.translation.y = self.position[1]
        t2.transform.translation.z = self.position[2]
        t2.transform.rotation.x = self.orientation[0]
        t2.transform.rotation.y = self.orientation[1]
        t2.transform.rotation.z = self.orientation[2]
        t2.transform.rotation.w = self.orientation[3]
        
        # base_link -> link (para LiDAR)
        t3 = TransformStamped()
        t3.header.stamp = current_time.to_msg()
        t3.header.frame_id = 'base_link'
        t3.child_frame_id = 'link'
        t3.transform.translation.z = 0.1
        t3.transform.rotation.w = 1.0
        
        self.tf_broadcaster.sendTransform([t1, t2, t3])
    
    def publish_offboard_mode(self):
        """Mantiene el modo offboard activo"""
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)
    
    def publish_trajectory(self):
        """Publica comandos de posición basados en velocidad"""
        msg = TrajectorySetpoint()
        
        # Integrar velocidad a posición
        dt = 0.05
        msg.position = [
            self.position[0] + self.velocity_cmd[0] * dt,
            self.position[1] + self.velocity_cmd[1] * dt,
            self.position[2]  # Mantener altura actual
        ]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        self.trajectory_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MinimalPX4Nav2Bridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()