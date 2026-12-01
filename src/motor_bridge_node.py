import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import math


class MotorBridge(Node):

    def __init__(self):
        super().__init__('motor_bridge')

        self.serial_port = serial.Serial(
            '/dev/ttyACM0',
            115200,
            timeout=1
        )

        self.wheel_radius = 0.05
        self.wheel_base = 0.30

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.get_logger().info('Motor bridge started')

    def cmd_vel_callback(self, msg):

        linear = msg.linear.x
        angular = msg.angular.z

        left_velocity = linear - (angular * self.wheel_base / 2.0)
        right_velocity = linear + (angular * self.wheel_base / 2.0)

        left_rpm = (
            left_velocity /
            (2.0 * math.pi * self.wheel_radius)
        ) * 60.0

        right_rpm = (
            right_velocity /
            (2.0 * math.pi * self.wheel_radius)
        ) * 60.0

        command = f'{left_rpm:.1f},{right_rpm:.1f}\r\n'

        self.serial_port.write(command.encode())

        self.get_logger().info(command.strip())


def main(args=None):
    rclpy.init(args=args)

    node = MotorBridge()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
