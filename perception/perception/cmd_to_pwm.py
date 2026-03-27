#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time


class CmdVelToPWM(Node):
    def __init__(self):
        super().__init__('cmdvel_to_pwm')

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel_actual', self.cmd_vel_callback, 10)

        # Parameters
        self.wheel_base = 0.225  # meters
        self.max_speed = 2.5    # m/s
        self.max_pwm = 255

        # Initialize serial connection to Arduino
        try:
            self.serial_port = serial.Serial('/dev/ttyUSB1', 9600, timeout=1)
            time.sleep(2)  # Allow Arduino to reset after serial open
            self.get_logger().info("Serial connection established with Arduino")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to connect to Arduino: {e}")
            self.serial_port = None

    def velocity_to_pwm(self, v):
        v = max(-self.max_speed, min(self.max_speed, v))
        pwm = int((v / self.max_speed) * self.max_pwm)
        return pwm

    def send_pwm_to_arduino(self, left_pwm, right_pwm):
        if self.serial_port and self.serial_port.is_open:
            msg = f"L:{left_pwm} R:{right_pwm}\n"
            self.serial_port.write(msg.encode('utf-8'))

    def cmd_vel_callback(self, msg):
        v = msg.linear.x
        w = msg.angular.z * 2.5
        # v=-v
        # Differential drive equations
        v_left = v - (w * self.wheel_base / 2)
        v_right = v + (w * self.wheel_base / 2)

        pwm_left = self.velocity_to_pwm(v_left)
        pwm_right = self.velocity_to_pwm(v_right)

        self.get_logger().info(f'Sending -> Left PWM: {pwm_left}, Right PWM: {pwm_right}')
        self.send_pwm_to_arduino(pwm_left, pwm_right)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToPWM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.serial_port and node.serial_port.is_open:
            node.serial_port.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()