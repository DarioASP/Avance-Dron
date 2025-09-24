#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus
import sys, select, termios, tty
import math

msg = """
Control Your Drone!
---------------------------
Moving around:
   q    w    e
   a    s    d
   z    x    c

w/x : increase/decrease altitude
a/d : move left/right (relative to drone)
q/e : move forward/backward (relative to drone)
z/c : rotate left/right

space : hold position
h : return home
l : land
t : takeoff
m : toggle between GLOBAL/RELATIVE movement

CTRL-C to quit
"""

class DroneKeyboardControl(Node):
    def __init__(self):
        super().__init__('drone_keyboard_control')
        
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
        
        # Current position
        self.x = 0.0
        self.y = 0.0
        self.z = -5.0
        self.yaw = 0.0
        
        # Movement mode
        self.relative_movement = True  # True = relative to drone, False = global
        
        # Movement speed
        self.linear_speed = 1.0
        self.angular_speed = 0.5
        
        # Timer for publishing
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # Keyboard settings
        self.settings = termios.tcgetattr(sys.stdin)
        
        print(msg)
        print(f"Movement mode: {'RELATIVE' if self.relative_movement else 'GLOBAL'}")
        
    def getKey(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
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
        msg.position = [self.x, self.y, self.z]
        msg.yaw = self.yaw
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)
    
    def move_relative(self, forward, right):
        """Mueve el dron relativo a su orientación actual"""
        # Convertir movimiento relativo a global usando el yaw actual
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        
        # Transformar del frame del dron al frame global
        delta_x = forward * cos_yaw - right * sin_yaw
        delta_y = forward * sin_yaw + right * cos_yaw
        
        self.x += delta_x
        self.y += delta_y
    
    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        
    def takeoff(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.arm()
        self.z = -5.0
        
    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        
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
    
    def timer_callback(self):
        self.publish_offboard_control_mode()
        self.publish_position_setpoint()
        
        key = self.getKey()
        
        if key == 'w':  # Subir
            self.z -= 0.5
            print(f"Subiendo: z = {self.z}")
        elif key == 'x':  # Bajar
            self.z += 0.5
            print(f"Bajando: z = {self.z}")
        elif key == 'a':  # Izquierda
            if self.relative_movement:
                self.move_relative(0, -self.linear_speed)
                print(f"Izquierda (relativo): x={self.x:.2f}, y={self.y:.2f}")
            else:
                self.y -= self.linear_speed
                print(f"Izquierda (global): y = {self.y}")
        elif key == 'd':  # Derecha
            if self.relative_movement:
                self.move_relative(0, self.linear_speed)
                print(f"Derecha (relativo): x={self.x:.2f}, y={self.y:.2f}")
            else:
                self.y += self.linear_speed
                print(f"Derecha (global): y = {self.y}")
        elif key == 'q':  # Adelante
            if self.relative_movement:
                self.move_relative(self.linear_speed, 0)
                print(f"Adelante (relativo): x={self.x:.2f}, y={self.y:.2f}")
            else:
                self.x += self.linear_speed
                print(f"Adelante (global): x = {self.x}")
        elif key == 'e':  # Atrás
            if self.relative_movement:
                self.move_relative(-self.linear_speed, 0)
                print(f"Atrás (relativo): x={self.x:.2f}, y={self.y:.2f}")
            else:
                self.x -= self.linear_speed
                print(f"Atrás (global): x = {self.x}")
        elif key == 'z':  # Rotar izquierda
            self.yaw -= self.angular_speed
            print(f"Rotando izquierda: yaw = {self.yaw:.2f} rad ({math.degrees(self.yaw):.1f}°)")
        elif key == 'c':  # Rotar derecha
            self.yaw += self.angular_speed
            print(f"Rotando derecha: yaw = {self.yaw:.2f} rad ({math.degrees(self.yaw):.1f}°)")
        elif key == 'm':  # Cambiar modo de movimiento
            self.relative_movement = not self.relative_movement
            print(f"Movement mode: {'RELATIVE' if self.relative_movement else 'GLOBAL'}")
        elif key == ' ':  # Mantener posición
            print("Manteniendo posición")
        elif key == 'h':  # Home
            self.x = 0.0
            self.y = 0.0
            self.yaw = 0.0
            print("Regresando a home")
        elif key == 't':  # Takeoff
            self.takeoff()
            print("Despegando")
        elif key == 'l':  # Land
            self.land()
            print("Aterrizando")
        elif key == '\x03':  # CTRL-C
            self.land()
            raise KeyboardInterrupt

def main(args=None):
    rclpy.init(args=args)
    drone_control = DroneKeyboardControl()
    
    try:
        rclpy.spin(drone_control)
    except KeyboardInterrupt:
        print("\nAterrizando y cerrando...")
    finally:
        drone_control.destroy_node()
        rclpy.shutdown()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, drone_control.settings)

if __name__ == '__main__':
    main()