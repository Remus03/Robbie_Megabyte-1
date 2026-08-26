#!/usr/bin/env python3

import math
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
import serial


class Bridge(Node):
    def __init__(self):
        super().__init__("bridge")

        self.declare_parameter("serial_port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("steering_range_deg", 60.0)
        self.declare_parameter("motor_range", 50)

        port = self.get_parameter("serial_port").value
        baudrate = self.get_parameter("baudrate").value
        self.steering_range = float(self.get_parameter("steering_range_deg").value)
        self.motor_range = int(self.get_parameter("motor_range").value)
        self.speed = 0.0

        try:
            self.serial_port = serial.Serial(port, baudrate, timeout=0.1)
            self.get_logger().info(f"Connected to serial port {port} at {baudrate} baud")
        except serial.SerialException as exc:
            self.get_logger().error(f"Could not open serial port {port}: {exc}")
            raise

        self.subscriber = self.create_subscription(Twist, "cmd_vel", self.cmd_vel_cb, 10)
#        self.odom_subscriber = self.create_subscription(
#            Odometry, "/scan_odom", self.scan_odom_cb, 10
#        )

#    def scan_odom_cb(self, msg: Odometry):
#        self.speed = msg.twist.twist.linear.x

    def map_range(self, value, in_min, in_max, out_min, out_max):
        if in_max == in_min:
            return out_min
        mapped = (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
        return max(out_min, min(out_max, mapped))

    def cmd_vel_cb(self, msg: Twist):
        # Use angular.z for steering, linear.x for motor command.
        L = 0.165  # wheelbase in meters
        
        # Calculate steering angle using bicycle model
        if msg.linear.x != 0:
            steering = math.degrees(math.atan(L * msg.angular.z / msg.linear.x)-0.12)
        else:
            steering = self.map_range(msg.angular.z-0.12, -1.0, 1.0, -self.steering_range, self.steering_range)

        if msg.linear.x < 0.36 and msg.linear.x > -0.36:
            motor = 0
        elif msg.linear.x >= 0.36:
            motor = self.map_range(msg.linear.x, 0.36, 1.0, 25.0, float(self.motor_range))
        else:
            motor = self.map_range(msg.linear.x, -1.0, -0.36, -float(self.motor_range), -25.0)

        steering_cmd = 90 - int(round(steering))
        motor_cmd = int(round(motor))

        packet = f"{steering_cmd} {motor_cmd}\n".encode("utf-8")
        try:
            self.serial_port.write(packet)
            self.serial_port.flush()
        except serial.SerialException as exc:
            self.get_logger().warn(f"Failed to write to serial: {exc}")

    def cmd_vel_cb_test(self, lin, ang):
        # Use angular.z for steering, linear.x for motor command.
        steering = ang
        motor = lin

        steering_cmd = 90 - int(round(steering))
        motor_cmd = int(round(motor))

        packet = f"{steering_cmd} {motor_cmd}\n".encode("utf-8")
        print(packet)
        try:
            self.serial_port.write(packet)
            self.serial_port.flush()
        except serial.SerialException as exc:
            self.get_logger().warn(f"Failed to write to serial: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
