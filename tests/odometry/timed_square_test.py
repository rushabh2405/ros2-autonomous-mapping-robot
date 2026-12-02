
import math
import time
import rclpy

from odometry_test import OdometryTest

SIDE = 1.0
LINEAR = 0.12
ANGULAR = 0.95


def main():
    rclpy.init()
    node = OdometryTest()

    try:
        print("\nAUTOMATIC SQUARE TEST")
        print("Keep the entire test area clear.")
        print("No obstacle avoidance.")
        print("Ctrl+C to stop.")

        deadline = time.monotonic() + 8

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

            if (
                node.last is not None
                and node.pub.get_subscription_count() == 1
                and node.count_publishers('/cmd_vel') == 1
                and node.count_publishers('/odom') == 1
            ):
                break

        node.verify()

        origin = node.begin()

        for i in range(1, 5):

            print(f"\nSIDE {i}: FORWARD")

            start = node.begin()
            node.run_for(SIDE / LINEAR, LINEAR, 0.0)
            node.run_for(0.5)
            node.measure(start)

            print(f"\nTURN {i}: LEFT 90 DEGREES")

            start = node.begin()
            node.run_for(
                (math.pi / 2) / ANGULAR,
                0.0,
                ANGULAR
            )
            node.run_for(0.5)
            node.measure(start)

        x, y, yaw, total = origin

        dx = node.pose[0] - x
        dy = node.pose[1] - y

        error = math.hypot(dx, dy)
        rotation = math.degrees(node.pose[3] - total)

        print("\n==========================")
        print("FINAL SQUARE TEST RESULTS")
        print("==========================")

        print(f"Final X change: {dx:+.3f} m")
        print(f"Final Y change: {dy:+.3f} m")
        print(f"Return error: {error:.3f} m")
        print(f"Total rotation: {rotation:+.2f} degrees")

        print("\nExpected return error: near 0 m")
        print("Expected rotation: +360 degrees")

    except KeyboardInterrupt:
        print("\nTest stopped.")

    except Exception as e:
        print(f"\nERROR: {e}")

    finally:
        node.stop()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

