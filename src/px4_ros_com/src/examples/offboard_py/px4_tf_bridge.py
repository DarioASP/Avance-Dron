#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

class PX4TFBridge(Node):
    def __init__(self):
        super().__init__('px4_tf_bridge')
        
        # QoS para PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribers PX4
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback,
            qos_profile
        )
        
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            qos_profile
        )
        
        # Estado
        self.position = [0.0, 0.0, 0.0]
        self.orientation = [0.0, 0.0, 0.0, 1.0]  # quaternion [x,y,z,w]
        
        # Timer para publicar TFs
        self.timer = self.create_timer(0.05, self.publish_transforms)  # 20 Hz
        
        self.get_logger().info('PX4 TF Bridge started')
    
    def local_position_callback(self, msg):
        """Actualiza posición desde PX4 (NED a ENU)"""
        # PX4 usa NED, ROS usa ENU
        # NED: X=North, Y=East, Z=Down
        # ENU: X=East, Y=North, Z=Up
        self.position[0] = msg.y  # East
        self.position[1] = msg.x  # North  
        self.position[2] = -msg.z  # Up
    
    def attitude_callback(self, msg):
        """Actualiza orientación desde PX4"""
        # PX4 publica quaternion como array [w, x, y, z]
        # ROS espera [x, y, z, w]
        # Asegurarse de que son floats
        self.orientation[0] = float(msg.q[1])  # x
        self.orientation[1] = float(msg.q[2])  # y
        self.orientation[2] = float(msg.q[3])  # z
        self.orientation[3] = float(msg.q[0])  # w
    
    def publish_transforms(self):
        """Publica transformaciones TF"""
        current_time = self.get_clock().now()
        
        # map -> odom (fijo por ahora, AMCL lo actualizará después)
        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = current_time.to_msg()
        map_to_odom.header.frame_id = 'map'
        map_to_odom.child_frame_id = 'odom'
        map_to_odom.transform.translation.x = 0.0
        map_to_odom.transform.translation.y = 0.0
        map_to_odom.transform.translation.z = 0.0
        map_to_odom.transform.rotation.x = 0.0
        map_to_odom.transform.rotation.y = 0.0
        map_to_odom.transform.rotation.z = 0.0
        map_to_odom.transform.rotation.w = 1.0
        
        # odom -> base_link (posición del dron)
        odom_to_base = TransformStamped()
        odom_to_base.header.stamp = current_time.to_msg()
        #odom_to_base.header.frame_id = 'odom'
        odom_to_base.header.frame_id = 'base_footprint'
        odom_to_base.child_frame_id = 'base_link'
        odom_to_base.transform.translation.x = self.position[0]
        odom_to_base.transform.translation.y = self.position[1]
        odom_to_base.transform.translation.z = self.position[2]
        odom_to_base.transform.rotation.x = 0.0 #self.orientation[0]
        odom_to_base.transform.rotation.y = 0.0 #self.orientation[1]
        odom_to_base.transform.rotation.z = self.orientation[2]
        odom_to_base.transform.rotation.w = self.orientation[3]
        
        # base_link -> link (para el LiDAR que usa frame_id='link')
        base_to_laser = TransformStamped()
        base_to_laser.header.stamp = current_time.to_msg()
        base_to_laser.header.frame_id = 'base_link'
        base_to_laser.child_frame_id = 'link'
        base_to_laser.transform.translation.x = 0.0
        base_to_laser.transform.translation.y = 0.0
        base_to_laser.transform.translation.z = 0.1  # LiDAR 10cm arrib
        base_to_laser.transform.rotation.x = 0.0
        base_to_laser.transform.rotation.y = 0.0
        base_to_laser.transform.rotation.z = 0.0
        base_to_laser.transform.rotation.w = 1.0

        #odom -> base_footprint

        odom_to_base_ft = TransformStamped()
        odom_to_base_ft.header.stamp = current_time.to_msg()
        odom_to_base_ft.header.frame_id = 'odom'
        odom_to_base_ft.child_frame_id = 'base_footprint'
        odom_to_base_ft.transform.translation.x = self.position[0]
        odom_to_base_ft.transform.translation.y = self.position[1]
        odom_to_base_ft.transform.translation.z = self.position[2]/2
        odom_to_base_ft.transform.rotation.x = 0.0
        odom_to_base_ft.transform.rotation.y = 0.0
        odom_to_base_ft.transform.rotation.z = self.orientation[2]
        odom_to_base_ft.transform.rotation.w = self.orientation[3]
        
        # Publicar transformaciones
        self.tf_broadcaster.sendTransform([map_to_odom, odom_to_base, base_to_laser, odom_to_base_ft])
        
        # Debug cada segundo
        if int(current_time.nanoseconds / 1e9) % 5 == 0:
            self.get_logger().debug(f'Publishing TF - Pos: [{self.position[0]:.2f}, {self.position[1]:.2f}, {self.position[2]:.2f}]')

def main(args=None):
    rclpy.init(args=args)
    node = PX4TFBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
