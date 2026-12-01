import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class AngleTest(Node):
    def __init__(self):
        super().__init__('angle_test')
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.callback, 10
        )
        self.count = 0

    def callback(self, msg):
        self.count += 1

        if self.count % 10 != 0:
            return

        valid = [
            (distance, math.degrees(
                msg.angle_min + i * msg.angle_increment))
            for i, distance in enumerate(msg.ranges)
            if math.isfinite(distance)
            and msg.range_min <= distance <= msg.range_max
        ]

        if valid:
            distance, angle = min(valid)
            print(
                f'Nearest object: {distance:.2f} m '
                f'at {angle:.1f} degrees',
                flush=True
            )
        else:
            print('No valid measurements', flush=True)


def main():
    rclpy.init()
    node = AngleTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
