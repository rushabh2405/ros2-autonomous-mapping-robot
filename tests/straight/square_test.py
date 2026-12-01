
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# =====================================
# ROBOT PARAMETERS
# =====================================

WHEEL_RADIUS = 0.03409
WHEEL_BASE = 0.2391

SIDE_LENGTH = 1.0
TURN_DEGREES = 90.0

# Negative means clockwise
TURN_DIRECTION = -1.0

FEEDBACK_TIMEOUT = 0.6
STRAIGHT_TIMEOUT = 18.0
TURN_TIMEOUT = 12.0


def rpm_to_angular(rpm):
    wheel_velocity = (
        2.0 * math.pi * WHEEL_RADIUS * rpm / 60.0
    )

    return (
        TURN_DIRECTION
        * 2.0 * wheel_velocity
        / WHEEL_BASE
    )


class SquareTest(Node):

    def __init__(self):
        super().__init__('square_test')

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.x = 0.0
        self.y = 0.0
        self.yaw = None
        self.total_yaw = 0.0
        self.last_feedback = 0.0

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.yaw is not None:
            change = math.atan2(
                math.sin(yaw - self.yaw),
                math.cos(yaw - self.yaw)
            )
            self.total_yaw += change

        self.yaw = yaw
        self.last_feedback = time.monotonic()

    def command(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.publisher.publish(msg)

    def update(self):
        rclpy.spin_once(self, timeout_sec=0.04)

        if time.monotonic() - self.last_feedback > FEEDBACK_TIMEOUT:
            raise RuntimeError("Odometry feedback lost")

    def stop(self):
        start = time.monotonic()

        while time.monotonic() - start < 1.0:
            self.command()
            rclpy.spin_once(self, timeout_sec=0.04)

    # =====================================
    # MOVE FORWARD
    # =====================================
    def move_forward(self, side_number):

        start_x = self.x
        start_y = self.y
        start_heading = self.yaw

        start_time = time.monotonic()
        last_print = start_time

        print(f"\nSIDE {side_number}: Moving forward 1 meter")

        while rclpy.ok():
            self.update()

            elapsed = time.monotonic() - start_time

            if elapsed > STRAIGHT_TIMEOUT:
                raise RuntimeError(
                    f"Side {side_number}: movement timeout"
                )

            dx = self.x - start_x
            dy = self.y - start_y

            # Forward progress along the starting heading
            distance = (
                dx * math.cos(start_heading)
                + dy * math.sin(start_heading)
            )

            remaining = SIDE_LENGTH - distance

            if remaining <= 0.01:
                print("Distance target reached")
                break

            if distance < 0.75:
                speed = 0.15

            elif distance < 0.94:
                speed = 0.07

            else:
                speed = 0.05

            self.command(linear=speed)

            if time.monotonic() - last_print >= 0.3:
                print(
                    f"Distance: {distance:.3f} m "
                    f"| Speed: {speed:.2f} m/s"
                )
                last_print = time.monotonic()

        self.stop()

        dx = self.x - start_x
        dy = self.y - start_y

        final_distance = (
            dx * math.cos(start_heading)
            + dy * math.sin(start_heading)
        )

        print(
            f"Final forward distance: "
            f"{final_distance:.3f} m"
        )

    # =====================================
    # TURN CLOCKWISE 90 DEGREES
    # =====================================
    def turn_90(self, turn_number):

        start_yaw = self.total_yaw
        start_time = time.monotonic()
        last_print = start_time

        print(f"\nTURN {turn_number}: Clockwise 90 degrees")

        while rclpy.ok():
            self.update()

            elapsed = time.monotonic() - start_time

            if elapsed > TURN_TIMEOUT:
                raise RuntimeError(
                    f"Turn {turn_number}: rotation timeout"
                )

            angle = math.degrees(
                (self.total_yaw - start_yaw)
                * TURN_DIRECTION
            )

            if angle >= TURN_DEGREES:
                print("Rotation target reached")
                break

            if angle < 65.0:
                rpm = 50.0

            elif angle < 82.0:
                rpm = 25.0

            else:
                rpm = 10.0

            self.command(
                angular=rpm_to_angular(rpm)
            )

            if time.monotonic() - last_print >= 0.3:
                print(
                    f"Rotation: {angle:.2f} degrees "
                    f"| RPM: {rpm:.0f}"
                )
                last_print = time.monotonic()

        self.stop()

        final_angle = math.degrees(
            (self.total_yaw - start_yaw)
            * TURN_DIRECTION
        )

        print(
            f"Final turn: {final_angle:.2f} degrees"
        )


def main():
    rclpy.init()
    node = SquareTest()

    try:
        print("Waiting for odometry...")

        deadline = time.monotonic() + 5.0

        while rclpy.ok() and node.yaw is None:
            rclpy.spin_once(node, timeout_sec=0.05)

            if time.monotonic() > deadline:
                raise RuntimeError("No odometry received")

        # Clear any queued feedback
        for _ in range(5):
            node.update()

        print("\n============================")
        print("1 METER SQUARE TEST")
        print("============================")
        print("4 straight movements")
        print("4 clockwise 90 degree turns")
        print(f"Wheelbase: {WHEEL_BASE} m")
        print("Starting in 3 seconds...")

        time.sleep(3)

        for _ in range(5):
            node.update()

        # Save starting position
        origin_x = node.x
        origin_y = node.y
        origin_yaw = node.total_yaw
        origin_heading = node.yaw

        for side in range(1, 5):
            node.move_forward(side)
            node.turn_90(side)

        # Calculate position relative to start
        dx = node.x - origin_x
        dy = node.y - origin_y

        # Rotate into robot's original coordinate frame
        relative_x = (
            dx * math.cos(origin_heading)
            + dy * math.sin(origin_heading)
        )

        relative_y = (
            -dx * math.sin(origin_heading)
            + dy * math.cos(origin_heading)
        )

        position_error = math.hypot(dx, dy)

        rotation = math.degrees(
            node.total_yaw - origin_yaw
        )

        # Clockwise full square = -360 degrees
        heading_error = rotation + 360.0

        print("\n============================")
        print("SQUARE TEST RESULTS")
        print("============================")

        print(f"X error: {relative_x:.3f} m")
        print(f"Y error: {relative_y:.3f} m")

        print(
            f"Distance from start: "
            f"{position_error:.3f} m"
        )

        print(
            f"Total rotation: "
            f"{rotation:.2f} degrees"
        )

        print(
            f"Heading error: "
            f"{heading_error:+.2f} degrees"
        )

        print("============================")

    except (KeyboardInterrupt, RuntimeError) as error:
        print(f"\nTEST STOPPED: {error}")

    finally:
        print("\nSending stop commands...")
        try:
            node.stop()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
