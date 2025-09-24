#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus, VehicleLocalPosition
import sys
import math
import numpy as np

class AutonomousDrone(Node):
    def __init__(self):
        super().__init__('autonomous_drone')
        
        # QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Publishers
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        # Subscriber for drone position
        self.vehicle_local_position = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', 
            self.position_callback, qos_profile)
        
        # Current position and state
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_yaw = 0.0
        
        # Target position
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = -2.0
        self.target_yaw = 0.0
        
        # Waypoints
        self.waypoints = [
            {"name": "Pasillo_4_1", "x": -2.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_2", "x": -3.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_3", "x": -4.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_4", "x": -5.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_5", "x": -6.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_6", "x": -7.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_7", "x": -8.5, "y": -0.56, "yaw": np.pi},
            {"name": "Pasillo_4_8", "x": -8.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_9", "x": -7.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_10", "x": -6.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_11", "x": -5.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_12", "x": -4.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_13", "x": -3.5, "y": -0.56, "yaw": 0.0},
            {"name": "Pasillo_4_14", "x": -2.5, "y": -0.56, "yaw": 0.0},

            {"name": "Pasillo_Central_1", "x": 0.5, "y": -5.18, "yaw": np.pi},
            {"name": "Pasillo_Central_2", "x": 0.5, "y": -2.85, "yaw": np.pi/2},

            {"name": "Pasillo_2_1", "x": 2.5, "y": -2.85, "yaw": 0.0},
            # ... (todos los waypoints que proporcionaste)
            {"name": "Pasillo_Central_10", "x": 0.0, "y": -5.18, "yaw": 0.0},
        ]
        
        self.current_waypoint_index = 0
        self.mission_started = False
        self.waypoint_reached = False
        self.waypoint_threshold = 0.3  # meters
        
        # State machine
        self.state = "DISARMED"
        self.state_transition_time = self.get_clock().now().seconds_nanoseconds()[0]
        
        # Timer for publishing
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        print("Autonomous Drone Node Inicializado")
        print(f"Total de waypoints: {len(self.waypoints)}")
    
    def position_callback(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_z = msg.z
        self.current_yaw = msg.heading  # Asumiendo que el heading está disponible
    
    def distance_to_target(self):
        dx = self.current_x - self.target_x
        dy = self.current_y - self.target_y
        dz = self.current_z - self.target_z
        return math.sqrt(dx*dx + dy*dy + dz*dz)
    
    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)
    
    def publish_position_setpoint(self):
        msg = TrajectorySetpoint()
        msg.position = [self.target_x, self.target_y, self.target_z]
        msg.yaw = self.target_yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)
    
    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        print("Armando dron...")
        
    def takeoff(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.arm()
        print("Despegando...")
        
    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        print("Aterrizando...")
        
    def publish_vehicle_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)
    
    def set_next_waypoint(self):
        if self.current_waypoint_index < len(self.waypoints):
            waypoint = self.waypoints[self.current_waypoint_index]
            self.target_x = waypoint["x"]
            self.target_y = waypoint["y"]
            self.target_yaw = waypoint["yaw"]
            # Mantenemos la misma altitud (self.target_z no cambia)
            print(f"Dirigiéndose a: {waypoint['name']} "
                  f"(X: {waypoint['x']}, Y: {waypoint['y']}, Yaw: {waypoint['yaw']})")
        else:
            print("Mission completada!")
            self.state = "LANDING"
    
    def timer_callback(self):
        current_time = self.get_clock().now().seconds_nanoseconds()[0]
        
        # Publicar modo offboard continuamente
        self.publish_offboard_control_mode()
        
        # Máquina de estados
        if self.state == "DISARMED":
            if not self.mission_started:
                print("Iniciando misión en 3 segundos...")
                self.state_transition_time = current_time + 3
                self.state = "WAITING_TO_START"
        
        elif self.state == "WAITING_TO_START":
            if current_time >= self.state_transition_time:
                self.takeoff()
                self.state_transition_time = current_time + 10  # Esperar 5 segundos para despegue
                self.state = "TAKING_OFF"
        
        elif self.state == "TAKING_OFF":
            if current_time >= self.state_transition_time:
                self.state = "MISSION"
                self.set_next_waypoint()
                print("Iniciando misión de waypoints")
        
        elif self.state == "MISSION":
            # Publicar setpoint actual
            self.publish_position_setpoint()
            
            # Verificar si hemos llegado al waypoint actual
            distance = self.distance_to_target()
            if distance < self.waypoint_threshold and not self.waypoint_reached:
                print(f"Waypoint {self.waypoints[self.current_waypoint_index]['name']} alcanzado!")
                self.waypoint_reached = True
                self.state_transition_time = current_time + 1  # Esperar 1 segundo
                self.state = "WAYPOINT_REACHED"
            
            # Si no hemos llegado, continuar publicando el setpoint
        
        elif self.state == "WAYPOINT_REACHED":
            if current_time >= self.state_transition_time:
                self.current_waypoint_index += 1
                self.waypoint_reached = False
                
                if self.current_waypoint_index < len(self.waypoints):
                    self.set_next_waypoint()
                    self.state = "MISSION"
                else:
                    print("Mission completada!")
                    self.state = "LANDING"
        
        elif self.state == "LANDING":
            self.land()
            self.state_transition_time = current_time + 8  # Esperar 8 segundos para aterrizar
            self.state = "FINISHED"
        
        elif self.state == "FINISHED":
            if current_time >= self.state_transition_time:
                print("Misión finalizada. Use Ctrl+C para salir.")
                # Puedes agregar aquí un comando para disarmar si es necesario

def main(args=None):
    rclpy.init(args=args)
    autonomous_drone = AutonomousDrone()
    
    try:
        rclpy.spin(autonomous_drone)
    except KeyboardInterrupt:
        print("\nInterrupción recibida, aterrizando y cerrando...")
        autonomous_drone.land()
    finally:
        autonomous_drone.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()