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
        self.declare_parameter("motor_range", 255)

        port = self.get_parameter("serial_port").value
        baudrate = self.get_parameter("baudrate").value
        self.steering_range = float(self.get_parameter("steering_range_deg").value)
        self.motor_range = int(self.get_parameter("motor_range").value)

        try:
            self.serial_port = serial.Serial(port, baudrate, timeout=0.1)
            self.get_logger().info(f"Connected to serial port {port} at {baudrate} baud")
        except serial.SerialException as exc:
            self.get_logger().error(f"Could not open serial port {port}: {exc}")
            raise

        self.subscriber = self.create_subscription(Twist, "cmd_vel", self.cmd_vel_cb, 10)

    def map_range(self, value, in_min, in_max, out_min, out_max):
        if in_max == in_min:
            return out_min
        mapped = (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
        return max(out_min, min(out_max, mapped))

    def cmd_vel_cb(self, msg: Twist):
        # Use angular.z for steering, linear.x for motor command.
        steering = self.map_range(msg.angular.z, -1.0, 1.0, -self.steering_range, self.steering_range)
        motor = self.map_range(msg.linear.x, -1.0, 1.0, float(-self.motor_range), float(self.motor_range))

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
