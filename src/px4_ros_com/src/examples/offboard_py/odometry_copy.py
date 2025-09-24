#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math


class PX4OdometryBridge(Node):
    def __init__(self):
        super().__init__('px4_odometry_bridge')

        # QoS más estable para PX4 -> evita pérdida de mensajes en arranque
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

    def vehicle_odometry_callback(self, msg: VehicleOdometry):
        """Convierte VehicleOdometry de PX4 a Odometry de ROS"""

        odom = Odometry()

        # Header
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # ---- Posición (NED -> ENU) ----
        if len(msg.position) == 3 and not any(math.isnan(v) for v in msg.position):
            odom.pose.pose.position.x = float(msg.position[1])   # East
            odom.pose.pose.position.y = float(msg.position[0])   # North
            odom.pose.pose.position.z = float(-msg.position[2])  # Up
        else:
            self.get_logger().warn("PX4 position invalid (NaN), skipping")

        # ---- Orientación (quaternion) ----
        if len(msg.q) == 4 and not math.isnan(msg.q[0]):
            odom.pose.pose.orientation.w = float(msg.q[0])
            odom.pose.pose.orientation.x = float(msg.q[1])
            odom.pose.pose.orientation.y = float(msg.q[2])
            odom.pose.pose.orientation.z = float(msg.q[3])
        else:
            self.get_logger().warn("PX4 orientation invalid (NaN), skipping")

        # ---- Velocidad lineal (NED -> ENU) ----
        if len(msg.velocity) == 3 and not any(math.isnan(v) for v in msg.velocity):
            odom.twist.twist.linear.x = float(msg.velocity[1])   # vx (East)
            odom.twist.twist.linear.y = float(msg.velocity[0])   # vy (North)
            odom.twist.twist.linear.z = float(-msg.velocity[2])  # vz (Up)

        # ---- Velocidad angular (directa) ----
        if len(msg.angular_velocity) == 3 and not any(math.isnan(v) for v in msg.angular_velocity):
            odom.twist.twist.angular.x = float(msg.angular_velocity[0])
            odom.twist.twist.angular.y = float(msg.angular_velocity[1])
            odom.twist.twist.angular.z = float(msg.angular_velocity[2])

        # Publicar
        self.odom_pub.publish(odom)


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
