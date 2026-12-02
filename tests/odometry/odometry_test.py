#!/usr/bin/env python3
"""Standalone physical odometry diagnostic for ROS 2 Jazzy.
Run with ONLY the motor_bridge node running. No Nav2/explorer/teleop.
Measure actual movement of the drive axle centre and actual heading.
"""
import math
import time
import statistics
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

LINEAR_SPEED = 0.12     # about 34 RPM with the calibrated radius
ANGULAR_SPEED = 0.95    # about 32 RPM per wheel in an in-place turn
DISTANCE = 1.0
ANGLE = math.pi / 2
FEEDBACK_TIMEOUT = 0.5
STATIONARY_SECONDS = 30.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdometryTest(Node):
    def __init__(self):
        super().__init__('odometry_diagnostic')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.receive, 10)
        self.pose = None
        self.yaw_total = 0.0
        self.last = None
        self.samples = []
        self.record = False

    def receive(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        if not all(math.isfinite(x) for x in (p.x, p.y, yaw, v, w)):
            return
        if self.pose is not None:
            self.yaw_total += wrap(yaw - self.pose[2])
        self.pose = (p.x, p.y, yaw, self.yaw_total)
        self.last = time.monotonic()
        if self.record:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.samples.append((self.last, stamp, *self.pose, v, w))

    def send(self, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.pub.publish(msg)

    def verify(self):
        if self.last is None or time.monotonic() - self.last > FEEDBACK_TIMEOUT:
            raise RuntimeError('Odometry feedback lost or stale. Stopping.')
        if self.count_publishers('/odom') != 1:
            raise RuntimeError('Expected exactly one /odom publisher. Stop other nodes.')
        if self.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('Another /cmd_vel publisher detected (or discovery incomplete). Stop other nodes.')
        if self.pub.get_subscription_count() != 1:
            raise RuntimeError('Expected one /cmd_vel subscriber: the motor bridge.')

    def run_for(self, seconds, linear=0.0, angular=0.0):
        deadline = time.monotonic() + seconds
        next_send = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            self.verify()
            now = time.monotonic()
            if now >= next_send:
                self.send(linear, angular)
                next_send = now + 0.05
        self.send()
        if not rclpy.ok():
            raise KeyboardInterrupt

    def stop(self):
        if rclpy.ok():
            for _ in range(10):
                self.send()
                time.sleep(0.05)

    def begin(self):
        # Drain queued feedback after an operator prompt, then establish a fresh baseline.
        self.record = False
        self.run_for(1.0)
        self.samples = []
        start = self.pose
        self.record = True
        return start

    def measure(self, start):
        self.record = False
        if len(self.samples) < 2:
            raise RuntimeError('Insufficient odometry samples.')
        x, y, yaw, total = start
        dx, dy = self.pose[0]-x, self.pose[1]-y
        forward = math.cos(yaw)*dx + math.sin(yaw)*dy
        lateral = -math.sin(yaw)*dx + math.cos(yaw)*dy
        angle = math.degrees(self.pose[3]-total)
        peak_drift = max(math.hypot(s[2]-x, s[3]-y) for s in self.samples)
        peak_yaw = max(abs(math.degrees(s[5]-total)) for s in self.samples)
        stamps = [s[1] for s in self.samples]
        gaps = [b-a for a,b in zip(stamps, stamps[1:])]
        span = stamps[-1]-stamps[0]
        hz = (len(stamps)-1)/span if span > 0 else float('nan')
        peak_v = max(abs(s[6]) for s in self.samples)
        peak_w = max(abs(math.degrees(s[7])) for s in self.samples)
        print(f'  Odom forward={forward:+.3f} m, lateral={lateral:+.3f} m, yaw={angle:+.2f} deg')
        print(f'  Peak displacement={peak_drift:.3f} m, peak yaw change={peak_yaw:.2f} deg')
        print(f'  Feedback: {len(stamps)} samples, {hz:.2f} Hz, median stamp gap={statistics.median(gaps):.3f} s, max gap={max(gaps):.3f} s')
        if any(g <= 0 for g in gaps) or not 8 <= hz <= 12:
            print('  WARNING: Feedback timing differs from the nominal 100 ms assumption.')
        return forward, lateral, angle, peak_drift, peak_yaw, peak_v, peak_w


def actual_value(prompt):
    while True:
        answer = input(prompt + ' (Enter to skip): ').strip()
        if not answer:
            return None
        try:
            val = float(answer)
            if math.isfinite(val):
                return val
        except ValueError:
            pass
        print('Enter a signed number, or press Enter to skip.')


def compare(name, measured, actual, tolerance):
    if actual is None:
        print(f'  {name}: NOT VERIFIED (physical measurement missing)')
        return 'NOT VERIFIED'
    error = measured - actual
    if abs(actual) > tolerance and abs(measured) > tolerance and measured * actual < 0:
        result = 'FAIL: opposite sign to physical movement'
    elif abs(error) > tolerance:
        result = 'CHECK: magnitude differs from physical movement'
    else:
        result = 'PASS within diagnostic tolerance'
    print(f'  {name}: physical={actual:+.3f}, odom={measured:+.3f}, error={error:+.3f} -> {result}')
    return result


def main():
    rclpy.init()
    node = OdometryTest()
    results = []
    try:
        print('\nODOMETRY DIAGNOSTIC - motor bridge only')
        print('Keep at least 2 m of clear floor ahead and clear space for turns.')
        print('No obstacle avoidance in this test. Keep a physical emergency stop/power cutoff ready.')
        print('Ctrl+C stops the test. The motor bridge also has a command watchdog.')
        print('Mark the centre of the driving axle and heading on the floor for measurements.')
        deadline = time.monotonic()+8
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.last is not None and node.pub.get_subscription_count() == 1 and node.count_publishers('/cmd_vel') == 1 and node.count_publishers('/odom') == 1:
                break
        node.verify()
        if input('Robot stationary and area clear? Type YES: ').strip() != 'YES':
            return
        print('\nTEST 1: stationary, 30 seconds. Do not touch the robot.')
        start = node.begin()
        node.run_for(STATIONARY_SECONDS)
        _, _, _, d, a, v, w = node.measure(start)
        print(f'  Peak reported speed={v:.4f} m/s, angular speed={w:.2f} deg/s')
        passed = d <= 0.02 and a <= 2.0 and v <= 0.01 and w <= 3.0
        print('  PASS' if passed else '  FAIL: stationary drift or nonzero velocity')
        if not passed:
            print('Do not proceed with powered motion until stationary feedback is investigated.')
            return
        steps = [
            ('2: Forward ~1 m', LINEAR_SPEED, 0.0, DISTANCE/LINEAR_SPEED),
            ('3: Left ~90 degrees', 0.0, ANGULAR_SPEED, ANGLE/ANGULAR_SPEED),
            ('4: Right ~90 degrees', 0.0, -ANGULAR_SPEED, ANGLE/ANGULAR_SPEED),
        ]
        for name, lin, ang, duration in steps:
            print('\nTEST '+name)
            if input('Mark starting position/heading. Area clear? Type GO: ').strip() != 'GO':
                break
            start = node.begin()
            print(f'  Moving for at most {duration:.2f} seconds.')
            node.run_for(duration, lin, ang)
            node.run_for(1.5)  # include motor stopping/settling
            f, l, a, *_ = node.measure(start)
            if lin:
                actual = actual_value('Physical forward displacement in cm (+forward / -backward)')
                actual = None if actual is None else actual/100
                result = compare('Forward displacement (m)', f, actual, max(0.05, 0.10*abs(actual or 0)))
                if actual is not None and actual <= 0.05:
                    print('  WARNING: physical movement did not follow forward command.')
                    result = 'FAIL: physical command direction or no movement'
                actual_yaw = actual_value('Physical heading change in degrees (+left / -right)')
                heading_result = compare('Straight heading (deg)', a, actual_yaw, 5.0)
                results.append(('Straight heading', heading_result))
                if abs(a) > 5 or (actual_yaw is not None and abs(actual_yaw) > 5):
                    print('  WARNING: robot did not remain straight.')
            else:
                actual = actual_value('Physical turn in degrees (+left / -right)')
                result = compare('Rotation (deg)', a, actual, 5.0)
                if actual is not None and (actual*ang <= 0 or abs(actual) < 10):
                    print('  WARNING: physical turn did not follow command.')
                    result = 'FAIL: physical command direction or insufficient movement'
                if math.hypot(f,l) > 0.05:
                    print('  WARNING: odometry reports more than 5 cm translation during in-place turn.')
            results.append((name, result))
            if result.startswith('FAIL') or (lin and heading_result.startswith('FAIL')):
                print('Stopping further powered tests after a direction failure.')
                break
        print('\n========== SUMMARY ==========')
        print('Stationary: PASS')
        for name, result in results:
            print(f'{name}: {result}')
        if len(results) < 4:
            print('Not all motion tests completed.')
        print('Compare physical and odometry directions before changing encoder signs.')
        print('A passing test does not independently validate LiDAR yaw or TF timing.')
    except (KeyboardInterrupt, EOFError):
        print('\nTest stopped by operator.')
    except RuntimeError as exc:
        print(f'\nABORT: {exc}')
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
