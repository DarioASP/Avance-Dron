#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math
import numpy as np


class PX4OdometryBridge(Node):
    def __init__(self):
        super().__init__('px4_odometry_bridge')

        # QoS más estable para PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publisher de odometría para Nav2
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # Subscriber a vehicle_odometry de PX4
        self.vehicle_odom_sub = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.vehicle_odometry_callback,
            qos_profile
        )

        self.get_logger().info(
            'PX4 Odometry Bridge started - Converting /fmu/out/vehicle_odometry to /odom'
        )
        
    def quaternion_from_px4_to_ros(self, q_px4):
        """
        Convierte quaternion de PX4 [w,x,y,z] a ROS [x,y,z,w]
        y aplica transformación NED->ENU si es necesario
        """
        # PX4 usa formato [w, x, y, z]
        w, x, y, z = q_px4[0], q_px4[1], q_px4[2], q_px4[3]
        
        # Para navegación 2D, podríamos extraer solo yaw, pero mantenemos quaternion completo
        # La conversión NED->ENU para quaternion es más compleja, por ahora mantenemos como está
        return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))

    def vehicle_odometry_callback(self, msg: VehicleOdometry):
        """Convierte VehicleOdometry de PX4 a Odometry de ROS"""

        odom = Odometry()

        # ========== HEADER ==========
        # Convertir timestamp de microsegundos a ROS Time
        timestamp_sec = msg.timestamp // 1_000_000
        timestamp_nanosec = (msg.timestamp % 1_000_000) * 1000
        
        odom.header.stamp.sec = int(timestamp_sec)
        odom.header.stamp.nanosec = int(timestamp_nanosec)
        odom.header.frame_id = 'odom'
        
        # IMPORTANTE: Debe coincidir con lo que publicas en el TF bridge
        # En tu TF bridge publicas: odom -> base_footprint -> base_link
        odom.child_frame_id = 'base_footprint'  

        # ========== POSICIÓN (NED -> ENU) ==========
        if len(msg.position) == 3 and not any(math.isnan(v) for v in msg.position):
            # Conversión NED a ENU:
            # NED: X=North, Y=East, Z=Down
            # ENU: X=East, Y=North, Z=Up
            odom.pose.pose.position.x = float(msg.position[1])   # East (Y en NED)
            odom.pose.pose.position.y = float(msg.position[0])   # North (X en NED)
            # Para base_footprint, Z debe ser 0 (proyección en el suelo)
            odom.pose.pose.position.z = 0.0  # base_footprint está en el suelo
        else:
            self.get_logger().warn("PX4 position invalid (NaN), skipping update")
            return

        # ========== ORIENTACIÓN (Quaternion) ==========
        if len(msg.q) == 4 and not any(math.isnan(v) for v in msg.q):
            # Convertir quaternion de PX4 a ROS
            odom.pose.pose.orientation = self.quaternion_from_px4_to_ros(msg.q)
        else:
            self.get_logger().warn("PX4 orientation invalid (NaN), using identity")
            odom.pose.pose.orientation.w = 1.0
            odom.pose.pose.orientation.x = 0.0
            odom.pose.pose.orientation.y = 0.0
            odom.pose.pose.orientation.z = 0.0

        # ========== VELOCIDAD LINEAL (NED -> ENU) ==========
        if msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_NED:
            # Velocidad en frame NED
            if len(msg.velocity) == 3 and not any(math.isnan(v) for v in msg.velocity):
                odom.twist.twist.linear.x = float(msg.velocity[1])   # vx East (vY en NED)
                odom.twist.twist.linear.y = float(msg.velocity[0])   # vy North (vX en NED)
                odom.twist.twist.linear.z = float(-msg.velocity[2])  # vz Up (-vZ en NED)
            else:
                odom.twist.twist.linear.x = 0.0
                odom.twist.twist.linear.y = 0.0
                odom.twist.twist.linear.z = 0.0
                
        elif msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
            # Velocidad en frame del cuerpo FRD
            # Necesitaríamos rotar según la orientación actual
            if len(msg.velocity) == 3 and not any(math.isnan(v) for v in msg.velocity):
                # Por simplicidad, asumimos que las velocidades ya están en el frame correcto
                # En un caso más complejo, deberías rotar estas velocidades
                odom.twist.twist.linear.x = float(msg.velocity[0])
                odom.twist.twist.linear.y = float(msg.velocity[1])
                odom.twist.twist.linear.z = float(msg.velocity[2])
            else:
                odom.twist.twist.linear.x = 0.0
                odom.twist.twist.linear.y = 0.0
                odom.twist.twist.linear.z = 0.0
        else:
            # Frame desconocido o FRD
            if len(msg.velocity) == 3 and not any(math.isnan(v) for v in msg.velocity):
                odom.twist.twist.linear.x = float(msg.velocity[0])
                odom.twist.twist.linear.y = float(msg.velocity[1])
                odom.twist.twist.linear.z = float(msg.velocity[2])

        # ========== VELOCIDAD ANGULAR ==========
        # Las velocidades angulares están en body frame (FRD)
        if len(msg.angular_velocity) == 3 and not any(math.isnan(v) for v in msg.angular_velocity):
            # FRD a body frame de ROS (puede necesitar ajuste)
            odom.twist.twist.angular.x = float(msg.angular_velocity[0])  # roll rate
            odom.twist.twist.angular.y = float(msg.angular_velocity[1])  # pitch rate
            odom.twist.twist.angular.z = float(msg.angular_velocity[2])  # yaw rate
        else:
            odom.twist.twist.angular.x = 0.0
            odom.twist.twist.angular.y = 0.0
            odom.twist.twist.angular.z = 0.0

        # ========== COVARIANZAS ==========
        # Convertir varianzas de PX4 a matriz de covarianza para ROS
        
        # Pose covariance (6x6 matrix en formato row-major)
        # índices: [x, y, z, rot_x, rot_y, rot_z]
        pose_cov = [0.0] * 36
        
        # Covarianza de posición
        if len(msg.position_variance) == 3 and not any(math.isnan(v) for v in msg.position_variance):
            pose_cov[0] = float(msg.position_variance[0])   # var_x
            pose_cov[7] = float(msg.position_variance[1])   # var_y
            pose_cov[14] = float(msg.position_variance[2])  # var_z
        else:
            # Valores por defecto si no hay información
            pose_cov[0] = 0.01   # var_x
            pose_cov[7] = 0.01   # var_y
            pose_cov[14] = 0.01  # var_z
        
        # Covarianza de orientación
        if len(msg.orientation_variance) == 3 and not any(math.isnan(v) for v in msg.orientation_variance):
            pose_cov[21] = float(msg.orientation_variance[0])  # var_rot_x
            pose_cov[28] = float(msg.orientation_variance[1])  # var_rot_y
            pose_cov[35] = float(msg.orientation_variance[2])  # var_rot_z
        else:
            # Valores por defecto
            pose_cov[21] = 0.05  # var_rot_x
            pose_cov[28] = 0.05  # var_rot_y
            pose_cov[35] = 0.05  # var_rot_z
        
        odom.pose.covariance = pose_cov
        
        # Twist covariance (6x6 matrix)
        twist_cov = [0.0] * 36
        
        # Covarianza de velocidad lineal
        if len(msg.velocity_variance) == 3 and not any(math.isnan(v) for v in msg.velocity_variance):
            twist_cov[0] = float(msg.velocity_variance[0])   # var_vx
            twist_cov[7] = float(msg.velocity_variance[1])   # var_vy
            twist_cov[14] = float(msg.velocity_variance[2])  # var_vz
        else:
            # Valores por defecto
            twist_cov[0] = 0.1   # var_vx
            twist_cov[7] = 0.1   # var_vy
            twist_cov[14] = 0.1  # var_vz
        
        # Para velocidad angular, usar valores por defecto ya que PX4 no proporciona
        twist_cov[21] = 0.1  # var_wx
        twist_cov[28] = 0.1  # var_wy
        twist_cov[35] = 0.1  # var_wz
        
        odom.twist.covariance = twist_cov

        # ========== PUBLICAR ==========
        self.odom_pub.publish(odom)
        
        # Debug ocasional (cada ~5 segundos)
        if self.get_clock().now().nanoseconds % int(5e9) < int(1e8):
            self.get_logger().debug(
                f'Odom published - Frame: {msg.pose_frame}, Vel Frame: {msg.velocity_frame}, '
                f'Pos: [{odom.pose.pose.position.x:.2f}, {odom.pose.pose.position.y:.2f}, {odom.pose.pose.position.z:.2f}] '
                f'Vel: [{odom.twist.twist.linear.x:.2f}, {odom.twist.twist.linear.y:.2f}] '
                f'Yaw rate: {odom.twist.twist.angular.z:.2f} rad/s, '
                f'Quality: {msg.quality}, Reset counter: {msg.reset_counter}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PX4OdometryBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()