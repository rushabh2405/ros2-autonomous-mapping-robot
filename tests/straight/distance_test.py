
import rclpy
import time
import math

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

TARGET_RPM = 200.0
RUN_TIME = 4.0
WHEEL_RADIUS = 0.03409
WHEEL_BASE = 0.2391

COMMAND_INTERVAL = 0.1
FEEDBACK_TIMEOUT = 0.5

LINEAR_SPEED = (
    TARGET_RPM * 2 * math.pi * WHEEL_RADIUS / 60
)


class DistanceTest(Node):

    def __init__(self):
        super().__init__('bridge_distance_test')

        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_feedback = None
        self.start_pose = None
        self.running = False

    def odom_callback(self, msg):

        self.last_feedback = time.monotonic()

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        left_rpm = (
            (v - w * WHEEL_BASE / 2)
            * 60 / (2 * math.pi * WHEEL_RADIUS)
        )

        right_rpm = (
            (v + w * WHEEL_BASE / 2)
            * 60 / (2 * math.pi * WHEEL_RADIUS)
        )

        if self.running:

            x0, y0, _ = self.start_pose

            distance = math.hypot(
                self.x - x0,
                self.y - y0
            )

            print(
                f"L: {left_rpm:6.1f} RPM | "
                f"R: {right_rpm:6.1f} RPM | "
                f"Distance: {distance * 100:.1f} cm"
            )

    def send(self, speed):

        msg = Twist()
        msg.linear.x = speed
        msg.angular.z = 0.0

        self.pub.publish(msg)

    def run_for(self, duration, speed):

        end = time.monotonic() + duration
        next_command = time.monotonic()

        while rclpy.ok():

            now = time.monotonic()

            if now >= end:
                break

            if (
                self.last_feedback is None
                or now - self.last_feedback > FEEDBACK_TIMEOUT
            ):
                self.send(0.0)
                raise RuntimeError("Odometry feedback lost")

            if self.count_publishers('/cmd_vel') != 1:
                self.send(0.0)
                raise RuntimeError("Conflicting cmd_vel publisher")

            if now >= next_command:

                self.send(speed)
                next_command = now + COMMAND_INTERVAL

            rclpy.spin_once(self, timeout_sec=0.01)

        self.send(0.0)


def main():

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DistanceTest()

    try:

        print("\nMOTOR BRIDGE DISTANCE TEST")
        print(f"Target RPM: {TARGET_RPM}")
        print(f"Linear speed: {LINEAR_SPEED:.3f} m/s")
        print(f"Running time: {RUN_TIME} seconds")
        print("Command interval: 100 ms")
        print("Waiting for motor bridge...")

        deadline = time.monotonic() + 5

        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        if node.last_feedback is None:
            raise RuntimeError("No odometry received")

        if node.pub.get_subscription_count() != 1:
            raise RuntimeError("Expected one motor bridge subscriber")

        if node.count_publishers('/odom') != 1:
            raise RuntimeError("Expected one odometry publisher")

        print("Starting in 3 seconds...")

        node.run_for(3.0, 0.0)

        node.start_pose = (
            node.x, node.y, node.yaw
        )

        node.running = True

        node.run_for(RUN_TIME, LINEAR_SPEED)

        print("\nSTOP COMMAND SENT")

        node.run_for(1.5, 0.0)

        node.running = False

        x0, y0, yaw0 = node.start_pose

        dx = node.x - x0
        dy = node.y - y0

        forward = (
            dx * math.cos(yaw0)
            + dy * math.sin(yaw0)
        )

        lateral = (
            -dx * math.sin(yaw0)
            + dy * math.cos(yaw0)
        )

        delta_yaw = math.atan2(
            math.sin(node.yaw - yaw0),
            math.cos(node.yaw - yaw0)
        )

        print("\n========== RESULTS ==========")
        print(f"Forward distance: {forward * 100:.2f} cm")
        print(f"Lateral movement: {lateral * 100:.2f} cm")
        print(f"Heading change: {math.degrees(delta_yaw):.2f} deg")
        print("=============================")

    except KeyboardInterrupt:
        print("\nTest interrupted.")

    except Exception as e:
        print(f"\nERROR: {e}")

    finally:

        if rclpy.ok():

            for _ in range(10):
                node.send(0.0)
                time.sleep(0.05)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
