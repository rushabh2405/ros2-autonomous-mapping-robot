#!/usr/bin/env python3
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y),
                      1 - 2 * (q.y*q.y + q.z*q.z))


class Monitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')
        self.grid = None
        self.pose = None
        self.odom = None
        self.odom_rx = 0.0
        self.scans = deque(maxlen=20)
        self.offsets = []
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, latched)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0, self.check)
        print('Read-only localization monitor. Ctrl+C to exit.', flush=True)

    def on_map(self, msg):
        self.grid = msg
        r = msg.info.resolution
        if r <= 0:
            self.offsets = []
            return
        n = math.ceil(0.15 / r)
        self.offsets = [(x, y) for x in range(-n, n+1) for y in range(-n, n+1)
                        if math.hypot(x, y)*r <= 0.15 + 1e-9]

    def on_pose(self, msg):
        self.pose = msg

    def on_odom(self, msg):
        self.odom, self.odom_rx = msg, time.monotonic()

    def on_scan(self, msg):
        self.scans.append((time.monotonic(), msg))

    def age(self, msg):
        return (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9

    def score(self, scan, tf):
        g = self.grid
        info = g.info
        t = tf.transform.translation
        a = yaw(tf.transform.rotation)
        o = info.origin.position
        b = yaw(info.origin.orientation)
        cb, sb = math.cos(b), math.sin(b)
        w, h, r = info.width, info.height, info.resolution
        hits = total = 0
        step = max(1, math.ceil(len(scan.ranges)/180))
        for i in range(0, len(scan.ranges), step):
            d = scan.ranges[i]
            if not math.isfinite(d) or not max(0.15, scan.range_min) <= d < min(3.0, scan.range_max):
                continue
            angle = a + scan.angle_min + i*scan.angle_increment
            x = t.x + d*math.cos(angle) - o.x
            y = t.y + d*math.sin(angle) - o.y
            ix = math.floor((cb*x + sb*y)/r)
            iy = math.floor((-sb*x + cb*y)/r)
            total += 1
            for ox, oy in self.offsets:
                gx, gy = ix+ox, iy+oy
                if 0 <= gx < w and 0 <= gy < h and g.data[gy*w+gx] >= 65:
                    hits += 1
                    break
        return (100*hits/total if total else 0.0), total

    def check(self):
        now = time.monotonic()
        if self.grid is None or self.pose is None or self.odom is None or not self.scans:
            print('WAITING | map, AMCL pose, odom or scan missing', flush=True)
            return
        rx, latest = self.scans[-1]
        if (now-rx > 0.75 or now-self.odom_rx > 0.75 or
                not -0.2 <= self.age(latest) <= 0.75 or
                not -0.2 <= self.age(self.odom) <= 0.75):
            print('LOST? | stale scan or odometry', flush=True)
            return
        chosen = None
        for received, scan in reversed(self.scans):
            if not 0.15 <= now-received <= 0.75 or not -0.2 <= self.age(scan) <= 1.0:
                continue
            try:
                transform = self.tf.lookup_transform('map', scan.header.frame_id,
                                                     Time.from_msg(scan.header.stamp))
                chosen = (scan, transform)
                break
            except TransformException:
                continue
        if chosen is None:
            print('WAITING | scan-time TF unavailable (no latest-TF fallback)', flush=True)
            return
        cov = self.pose.pose.covariance
        xx, xy, yy, aa = cov[0], (cov[1]+cov[6])/2, cov[7], cov[35]
        if not all(math.isfinite(v) for v in (xx, xy, yy, aa)) or min(xx, yy, aa) < 0:
            print('UNCERTAIN | invalid AMCL covariance', flush=True)
            return
        sigma = math.sqrt(max(0.0, (xx+yy)/2 + math.hypot((xx-yy)/2, xy)))
        heading = math.degrees(math.sqrt(aa))
        score, count = self.score(*chosen)
        moving = (abs(self.odom.twist.twist.linear.x) > 0.02 or
                  abs(self.odom.twist.twist.angular.z) > 0.05)
        pose_age = self.age(self.pose)
        if count < 20:
            state = 'UNCERTAIN (few beams)'
        elif sigma > 0.40 or heading > 30 or score < 45:
            state = 'LOST?'
        elif sigma > 0.25 or heading > 15 or score < 70 or (moving and pose_age > 2):
            state = 'UNCERTAIN'
        else:
            state = 'LOCALIZED?'
        print(f'{state} | match={score:5.1f}% ({count} beams) | '
              f'pos_sigma={sigma*100:.1f}cm | yaw_sigma={heading:.1f}deg | '
              f'pose_age={pose_age:.1f}s | scan_age={self.age(latest):.2f}s | '
              f'{"MOVING" if moving else "STILL"}', flush=True)


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

