
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# ==================================
# ROBOT PARAMETERS
# ==================================

WHEEL_RADIUS = 0.03409
WHEEL_BASE = 0.2391

TARGET_DEGREES = 360.0
MAX_TIME = 15.0

# Clockwise rotation
DIRECTION = -1.0

# Rotation speed stages
FAST_RPM = 60.0
SLOW_RPM = 25.0
FINAL_RPM = 10.0


def rpm_to_angular_velocity(rpm):
    """Convert wheel RPM into robot angular velocity."""

    wheel_speed = (
        2.0 * math.pi * WHEEL_RADIUS * rpm / 60.0
    )

    angular_speed = (
        2.0 * wheel_speed / WHEEL_BASE
    )

    return DIRECTION * angular_speed


class RotationTest(Node):

    def __init__(self):

        super().__init__('rotation_test')

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.last_yaw = None
        self.total_rotation = 0.0

        self.feedback_time = 0.0

    # ==================================
    # ODOMETRY CALLBACK
    # ==================================

    def odom_callback(self, msg):

        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        if self.last_yaw is not None:

            delta_yaw = math.atan2(
                math.sin(yaw - self.last_yaw),
                math.cos(yaw - self.last_yaw)
            )

            self.total_rotation += delta_yaw

        self.last_yaw = yaw
        self.feedback_time = time.monotonic()

    # ==================================
    # SEND MOVEMENT COMMAND
    # ==================================

    def command_rpm(self, rpm):

        msg = Twist()

        msg.linear.x = 0.0

        msg.angular.z = rpm_to_angular_velocity(
            rpm
        )

        self.publisher.publish(msg)

    # ==================================
    # CURRENT ROTATION
    # ==================================

    def rotation_degrees(self):

        return (
            math.degrees(self.total_rotation)
            * DIRECTION
        )


def main():

    rclpy.init()

    node = RotationTest()

    print("Waiting for odometry...")

    deadline = time.monotonic() + 5.0

    while rclpy.ok() and node.last_yaw is None:

        rclpy.spin_once(node, timeout_sec=0.05)

        if time.monotonic() > deadline:

            print("ERROR: No odometry received.")

            node.command_rpm(0)

            node.destroy_node()
            rclpy.shutdown()
            return

    print("\n================================")
    print("CLOCKWISE 360 DEGREE TEST")
    print("AUTOMATIC DECELERATION")
    print("================================")

    print(f"Wheel radius: {WHEEL_RADIUS} m")
    print(f"Wheelbase: {WHEEL_BASE} m")

    print("\nSpeed stages:")
    print("0 - 300 degrees   : 60 RPM")
    print("300 - 345 degrees : 25 RPM")
    print("345 - 360 degrees : 10 RPM")

    print("\nStarting in 3 seconds...")

    time.sleep(3)

    # Read pending odometry before starting
    for _ in range(5):
        rclpy.spin_once(
            node,
            timeout_sec=0.02
        )

    node.total_rotation = 0.0

    start = time.monotonic()
    last_print = start
    previous_rpm = None

    target_reached = False

    try:

        while rclpy.ok():

            rclpy.spin_once(
                node,
                timeout_sec=0.04
            )

            now = time.monotonic()

            # Safety timeout
            if now - start >= MAX_TIME:

                print("\nTIME LIMIT REACHED")
                break

            # Feedback safety
            if now - node.feedback_time > 0.6:

                print("\nODOMETRY FEEDBACK LOST")
                break

            angle = node.rotation_degrees()

            # ==================================
            # SPEED CONTROL
            # ==================================

            if angle >= TARGET_DEGREES:

                print("\n360 DEGREE TARGET REACHED")
                target_reached = True
                break

            elif angle >= 345.0:

                current_rpm = FINAL_RPM

            elif angle >= 300.0:

                current_rpm = SLOW_RPM

            else:

                current_rpm = FAST_RPM

            # Print speed transitions
            if current_rpm != previous_rpm:

                print(
                    f"\nSpeed changed to "
                    f"{current_rpm:.0f} RPM"
                )

                previous_rpm = current_rpm

            # Command movement
            node.command_rpm(current_rpm)

            # Display progress
            if now - last_print >= 0.2:

                print(
                    f"Rotation: {angle:.2f} degrees "
                    f"| RPM command: {current_rpm:.0f}"
                )

                last_print = now

    except KeyboardInterrupt:

        print("\nTEST INTERRUPTED")

    finally:

        # ==================================
        # STOP ROBOT
        # ==================================

        print("\nStopping motors...")

        stop_start = time.monotonic()

        # Keep publishing zero velocity
        # while measuring remaining motion
        while time.monotonic() - stop_start < 1.5:

            node.command_rpm(0.0)

            rclpy.spin_once(
                node,
                timeout_sec=0.05
            )

        final_rotation = node.rotation_degrees()

        print("\n================================")
        print("FINAL RESULTS")
        print("================================")

        print(
            f"Target rotation: "
            f"{TARGET_DEGREES:.2f} degrees"
        )

        print(
            f"Final odometry rotation: "
            f"{final_rotation:.2f} degrees"
        )

        print(
            f"Error: "
            f"{final_rotation - TARGET_DEGREES:+.2f} degrees"
        )

        print(
            f"Target reached: {target_reached}"
        )

        print("================================")

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
