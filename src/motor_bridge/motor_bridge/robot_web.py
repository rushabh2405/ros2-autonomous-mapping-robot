#!/usr/bin/env python3
"""Phone/laptop web page for the robot: Navigate (on a saved map) and Drive (joystick + sensor check).

Open http://<pi-ip>:8080 .

Localization is done by SLAM Toolbox in localization mode (started by `start_robot.sh navigate`): it loads
the map's saved pose-graph, keeps matching every live LiDAR scan onto it and publishes map->odom.
This page only adds the steps around it:
  Set position - snaps your rough mark onto the walls (scan_matcher.py, wide search), then hands that pose
                 to SLAM Toolbox on /initialpose, which refines it with its own matcher and keeps tracking.
  Arrival      - after every arrival (or a goal it gives up on): stand still, check the walls, re-snap if needed.
  Driving      - if the walls stop matching for LOST_AFTER_S, the goal is stopped and the position re-checked,
                 instead of driving on with a wrong position.
  Sensor check - drives 30 cm forward and turns 90 deg left, and compares what the wheels report with what
                 the LiDAR measured (scan against scan, no map). Wheels and LiDAR must agree, or no localizer works.
"""
import base64
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import DeserializePoseGraph
from tf2_ros import Buffer, TransformException, TransformListener

from motor_bridge.scan_matcher import MapMatcher, wrap

MAPS = Path.home() / 'maps'
PORT = 8080
# Scan-to-map scores measured on the real map: right pose 0.90+ (0.71+ with 20% unmapped clutter),
# wrong poses from a bad mark up to 0.76. So: >= CONFIDENT accept; MATCH_MIN..CONFIDENT needs the
# whole-map search to agree; below MATCH_MIN reject.
CONFIDENT = 0.80
MATCH_MIN = 0.65
AMBIGUOUS_RATIO = 0.85    # runner-up / best above this = two places look alike
LOST_BELOW = 0.45         # walls fit below this...
LOST_AFTER_S = 4.0        # ...for this long in a row = lost
RECHECK_FIX_M = 0.05      # after arriving, only re-send the pose if our snap disagrees by more than this
RECHECK_FIX_RAD = math.radians(3)
SETTLE_S = 1.0            # wait after stopping before checking, so the scan is not smeared
SCAN_POINTS = 120
SCAN_MAX_RANGE = 8.0      # A1 is noisy further out
# Joystick: the motors top out at 200 RPM = 0.71 m/s; keep headroom so the outer wheel can still speed up
# to steer. Commands go into the collision monitor's input, so it still slows down near obstacles.
JOY_MAX_V = 0.50          # m/s  (~140 RPM)
JOY_MAX_W = 2.0           # rad/s (turning in place: ~67 RPM per wheel)
JOY_TOPIC = '/cmd_vel_nav'
CHECK_MOVES = [('Forward 30 cm', 0.15, 0.0, 2.0), ('Turn 90° left', 0.0, 0.8, math.pi / 2 / 0.8)]  # name, v, w, seconds
WHEEL_BASE = 0.2391       # same as motor_bridge_node.py, for the fix the sensor check suggests
WHEEL_RADIUS = 0.03409


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tf_to_xyyaw(t):
    return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))


def compose(a, b):
    """Pose b expressed in a's frame -> pose in the outer frame (2D)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], float(wrap(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def scan_motion(a, b):
    """How the robot moved between scan a and scan b (both N x 2 in base_link), measured by the LiDAR alone:
    scan a becomes a little map and scan b is searched on it over +-0.6 m and the full circle, so a wrong
    sign shows up instead of being hidden. Returns (dx, dy, dtheta, score) in a's frame, or None."""
    res = 0.05
    d = np.diff(a, axis=0)
    near = np.nonzero(np.hypot(d[:, 0], d[:, 1]) < 0.3)[0]       # join neighbouring hits into wall lines
    a = np.vstack([a] + [a[i] + np.outer(np.linspace(0, 1, 7), d[i]) for i in near])
    ext = float(np.abs(a).max()) + 1.0
    n = int(2 * ext / res) + 1
    grid = np.zeros((n, n), np.int16)                     # all free...
    gx = ((a[:, 0] + ext) / res).astype(int)
    gy = ((a[:, 1] + ext) / res).astype(int)
    grid[gy, gx] = 100                                    # ...except where scan a hit something
    r = MapMatcher(grid, res, -ext, -ext).search(b, (0.0, 0.0, 0.0), lin=0.6, ang=math.pi,
                                                 lin_step=0.05, ang_step=math.radians(3))
    return None if r is None else r[:4]


def verdict(rows):
    """rows: [(name, wheel (dx,dy,dth), lidar (dx,dy,dth,score))] -> list of plain-language findings."""
    out = []
    (_, wf, lf), (_, wt, lt) = rows
    if lf is None or lt is None or min(lf[3], lt[3]) < 0.5:
        return ['The LiDAR could not measure the moves clearly (too few walls nearby?). Try in a spot with walls '
                'within 2-3 m on several sides.']
    wd, ld, wa, la = wf[0], lf[0], wt[2], lt[2]
    if abs(ld) < 0.08:
        out.append('Forward: the LiDAR saw almost no movement. Was the robot blocked, or lifted?')
    elif ld < 0 < wd:
        out.append('Forward: the wheels say forward but the LiDAR says BACKWARD. The LiDAR is mounted the other way '
                   'round from the robot model: in robot.urdf.xacro, laser_joint rpy="0 0 3.14159" should be "0 0 0" '
                   '(or the other way round).')
    elif wd < 0 and ld < 0:
        out.append('Forward: the robot drove BACKWARD when told forward. The motor directions are reversed.')
    elif wd < 0 < ld:
        out.append('Forward: the robot went forward but the wheels counted BACKWARD. The encoder sign is reversed '
                   'in motor_bridge_node.py.')
    elif abs(wd / ld - 1) > 0.10:
        out.append(f'Forward: the wheels report {wd / ld * 100:.0f}% of the real distance. In motor_bridge_node.py set '
                   f'wheel_radius = {WHEEL_RADIUS * ld / wd:.5f} (now {WHEEL_RADIUS}).')
    else:
        out.append(f'Forward: OK (wheels and LiDAR agree within {abs(wd / ld - 1) * 100:.0f}%).')
    if abs(la) < 0.3:
        out.append('Turn: the LiDAR saw almost no turning. Was the robot blocked?')
    elif la < 0 < wa:
        out.append('Turn: the wheels say LEFT but the LiDAR says RIGHT. Did the robot really turn left '
                   '(anticlockwise seen from above)? If yes, the LiDAR scan is mirrored (sllidar "inverted" setting). '
                   'If it turned right, the left and right motors are swapped.')
    elif wa < 0 < la:
        out.append('Turn: the robot turned left but the wheels counted RIGHT. The turn direction is reversed in the '
                   'odometry: swap left/right RPM (or their signs) in motor_bridge_node.py update_odometry.')
    elif wa < 0 and la < 0:
        out.append('Turn: the robot turned RIGHT when told left. The left and right motors are swapped.')
    elif abs(wa / la - 1) > 0.10:
        out.append(f'Turn: the wheels report {wa / la * 100:.0f}% of the real angle. In motor_bridge_node.py set '
                   f'wheel_base = {WHEEL_BASE * wa / la:.4f} (now {WHEEL_BASE}).')
    else:
        out.append(f'Turn: OK (wheels and LiDAR agree within {abs(wa / la - 1) * 100:.0f}%).')
    return out


class RobotWeb(Node):

    def __init__(self, map_name):
        super().__init__('robot_web')
        self.map_name = map_name
        self.map_msg = None
        self.map_version = 0
        self.matcher = None
        self.locked = False         # you set the position and the walls confirmed it
        self.lost = False
        self.bad_since = None
        self.match = None
        self.ambiguous = False
        self.laser_in_base = None
        self.scan_base = None       # latest scan, N x 2 points in base_link
        self.scan_stamp = None
        self.scan_pts = []          # map-frame points for the page
        self.last_scan_at = 0.0
        self.nav_state = 'idle'
        self.goal_handle = None
        self.goal_xy = None
        self.goal_seq = 0
        self.busy = ''
        self.working = False        # Set position / Find myself / re-check / sensor check running
        self.by_hand = False        # driven with the joystick since the last check
        self.joy_at = 0.0
        self.odom_pose = None
        self.odom_times = deque(maxlen=30)
        self.scan_times = deque(maxlen=30)
        self.check_result = None

        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.joy_pub = self.create_publisher(Twist, JOY_TOPIC, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.deser = self.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
        self.create_timer(0.25, self.watch)
        self.create_timer(2.0, self.save_last_pose)

    # ---------- files: per-map places and last known pose ----------
    def _file(self, kind):
        return MAPS / f'{self.map_name}.{kind}.json'

    def read_json(self, kind, default):
        try:
            return json.loads(self._file(kind).read_text())
        except (OSError, ValueError):
            return default

    def write_json(self, kind, data):
        self._file(kind).write_text(json.dumps(data, indent=1))

    @staticmethod
    def list_maps():
        return sorted(p.stem for p in MAPS.glob('*.posegraph'))   # localization needs the saved SLAM session

    # ---------- ROS callbacks ----------
    def on_map(self, msg):
        grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.matcher = MapMatcher(grid, msg.info.resolution,
                                  msg.info.origin.position.x, msg.info.origin.position.y)
        self.map_msg = msg
        self.map_version += 1

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom_pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.odom_times.append(time.monotonic())

    @staticmethod
    def rate(t):
        if len(t) < 2 or time.monotonic() - t[-1] > 1.0:
            return 0.0
        return (len(t) - 1) / max(t[-1] - t[0], 1e-6)

    def on_scan(self, scan):
        now = time.monotonic()
        self.scan_times.append(now)
        if now - self.last_scan_at < 0.2:
            return
        if self.laser_in_base is None:
            try:
                self.laser_in_base = tf_to_xyyaw(
                    self.tf.lookup_transform('base_link', scan.header.frame_id, Time()))
            except TransformException:
                return
        lx, ly, lyaw = self.laser_in_base
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, SCAN_MAX_RANGE))
        r, a = r[ok], a[ok] + lyaw
        if len(r) < 30:
            return
        pts = np.column_stack([lx + r * np.cos(a), ly + r * np.sin(a)])
        self.scan_base, self.scan_stamp = pts[:: max(1, len(pts) // SCAN_POINTS)], scan.header.stamp
        self.last_scan_at = now

    def pose_in(self, frame, stamp=None):
        """Robot pose in `frame` ('map' from SLAM Toolbox, 'odom' from the wheels) at a time, else the latest."""
        try:
            if stamp is not None:
                return tf_to_xyyaw(self.tf.lookup_transform(frame, 'base_link', Time.from_msg(stamp)))
        except TransformException:
            pass
        try:
            return tf_to_xyyaw(self.tf.lookup_transform(frame, 'base_link', Time()))
        except TransformException:
            return None

    def robot_pose(self):
        return self.pose_in('map')

    def fresh_scan(self, timeout=3.0):
        """Wait for a scan newer than now; return (points, stamp)."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if self.last_scan_at > start and self.scan_base is not None:
                return self.scan_base, self.scan_stamp
            time.sleep(0.05)
        return None, None

    def save_last_pose(self):
        p = self.robot_pose()
        if p and self.locked and not self.lost and not self.working:
            self.write_json('lastpose', {'x': p[0], 'y': p[1], 'yaw': p[2]})

    # ---------- watch: do the walls still match where SLAM Toolbox says we are? ----------
    def watch(self):
        pts, stamp = self.scan_base, self.scan_stamp
        if self.matcher is None or pts is None:
            return
        pose = self.pose_in('map', stamp)
        if pose is None:
            self.scan_pts = []
            return
        self.match = self.matcher.score(*pose, pts)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.scan_pts = np.round(np.column_stack([pose[0] + c * pts[:, 0] - s * pts[:, 1],
                                                  pose[1] + s * pts[:, 0] + c * pts[:, 1]]), 3).tolist()
        if self.working or not self.locked:
            return
        now = time.monotonic()
        if self.match >= LOST_BELOW:
            self.bad_since = None
            if self.lost and self.match >= MATCH_MIN:     # SLAM Toolbox found its way back
                self.lost, self.busy = False, ''
        elif self.bad_since is None:
            self.bad_since = now
        elif now - self.bad_since > LOST_AFTER_S and not self.lost:
            self.lost = True
            self.busy = 'Lost: the walls stopped matching. Place the car again.'
            self.get_logger().warn('Lost: walls have not matched for %.0f s' % LOST_AFTER_S)
            if self.goal_xy is not None:   # don't keep driving on a position we no longer trust
                self.cancel()
                threading.Thread(target=self.recheck, args=('Lost while driving',), daemon=True).start()

    # ---------- Set position / Find myself / re-check ----------
    def send_initialpose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2
        m.pose.covariance[35] = math.radians(3) ** 2
        self.initpose_pub.publish(m)

    def _snap(self, center, label, min_fix=0.0):
        """Snap to the best wall fit (around center, or the whole map if None) and give it to SLAM Toolbox.
        min_fix: only re-send if the fit differs from center by more than this (keeps a good track undisturbed)."""
        if self.matcher is None:
            self.busy = 'No map yet. Is SLAM Toolbox running? (~/robot_logs/localization.log)'
            return False
        pts, stamp = self.fresh_scan()
        if pts is None:
            self.busy = 'No LiDAR scan. Is the LiDAR running?'
            return False
        if center is None:
            r = self.matcher.search(pts)
        else:
            r = self.matcher.search(pts, center, lin=1.0, ang=math.radians(45))
        note = ''
        if r is not None and center is not None and r[3] < CONFIDENT:
            # Not a confident fit near the mark: check the whole map before trusting it.
            g = self.matcher.search(pts)
            agrees = g is not None and math.hypot(g[0] - r[0], g[1] - r[1]) < 0.3 \
                and abs(wrap(g[2] - r[2])) < math.radians(15)
            if agrees:
                pass
            elif g is not None and g[3] >= CONFIDENT and g[4] / g[3] <= AMBIGUOUS_RATIO:
                r, note = g, 'Your mark looked off, so I placed it where the walls fit best. '
            else:
                r = None
        if r is None or r[3] < MATCH_MIN:
            self.busy = (f'{label}: the walls do not fit well there '
                         f'({(r[3] if r else 0) * 100:.0f}%). Place the car closer to the real spot.')
            return False
        x, y, t, score, runner = r
        moved = center is None or math.hypot(x - center[0], y - center[1]) > min_fix \
            or abs(wrap(t - center[2])) > RECHECK_FIX_RAD
        if moved:
            self.send_initialpose(x, y, t)
            time.sleep(1.5)     # SLAM Toolbox matches the next scan around it and moves map->odom
            p = self.robot_pose()
            if p is None or math.hypot(p[0] - x, p[1] - y) > 0.3:
                self.busy = ('SLAM Toolbox did not take the position. Is it running? '
                             '(~/robot_logs/localization.log)')
                return False
        self.locked, self.lost, self.bad_since, self.match = True, False, None, score
        self.by_hand = False
        self.ambiguous = runner / score > AMBIGUOUS_RATIO
        self.busy = note + (f'Locked ({score * 100:.0f}% match), but another spot looks similar: '
                            'check the car on the map, and place it again if it is wrong.' if self.ambiguous else '')
        return True

    def set_position(self, x, y, yaw):
        self.cancel()
        self._run_exclusive(lambda: self._snap((x, y, yaw), 'Set position'), 'Snapping to the walls...')

    def find_myself(self):
        self.cancel()
        self._run_exclusive(lambda: self._snap(None, 'Find myself'), 'Searching the whole map...')

    def recheck(self, why):
        """Stand still, then check the walls around where the robot thinks it is (re-snap if needed)."""
        def job():
            time.sleep(SETTLE_S)
            before = self.robot_pose()
            if before is None:
                self.busy = 'No position yet: place the car first.'
                return
            if self._snap(before, why, min_fix=RECHECK_FIX_M):
                after = self.robot_pose() or before
                fix = math.hypot(after[0] - before[0], after[1] - before[1])
                extra = self.busy
                self.busy = (f'{why}. Position checked: walls {self.match * 100:.0f}% matched'
                             + (f', corrected {fix * 100:.0f} cm' if fix > 0.01 else '')
                             + '. Ready for the next destination.' + (' ' + extra if extra else ''))
            else:
                self.locked = False   # _snap left the reason in self.busy
        self._run_exclusive(job, f'{why}. Checking the position against the walls...')

    def _run_exclusive(self, job, msg):
        if self.working:
            return
        self.working = True
        self.busy = msg
        try:
            job()
        finally:
            self.working = False

    # ---------- sensor check: do wheels and LiDAR agree? ----------
    def _drive(self, v, w, secs):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.joy_pub.publish(t)
            time.sleep(0.1)
        self.joy_pub.publish(Twist())

    def sensor_check(self):
        def job():
            rows = []
            for name, v, w, secs in CHECK_MOVES:
                self.busy = f'Sensor check: {name}...'
                a, sa = self.fresh_scan()
                oa = self.pose_in('odom', sa) if a is not None else None
                if a is None or oa is None:
                    self.busy = 'Sensor check stopped: no LiDAR scan or no wheel odometry.'
                    return
                self._drive(v, w, secs)
                time.sleep(SETTLE_S)
                b, sb = self.fresh_scan()
                ob = self.pose_in('odom', sb) if b is not None else None
                if b is None or ob is None:
                    self.busy = 'Sensor check stopped: no LiDAR scan or no wheel odometry.'
                    return
                rows.append((name, compose(inverse(oa), ob), scan_motion(a, b)))
            self.check_result = {
                'rows': [[n, [round(v, 3) for v in wh], None if li is None else [round(v, 3) for v in li]]
                         for n, wh, li in rows],
                'verdict': verdict(rows)}
            self.by_hand = True       # it moved: re-check the position before the next trip
            self.busy = 'Sensor check done: see the Drive tab.'
        self.cancel()
        self._run_exclusive(job, 'Sensor check: starting...')

    # ---------- navigation ----------
    def goto(self, x, y):
        if self.working:
            return 'Busy checking the position, wait a moment.'
        if not self.locked or self.lost:
            return 'Position not locked. Place the car first.'
        if not self.nav.wait_for_server(timeout_sec=2.0):
            return 'Nav2 is not running.'
        p = self.robot_pose()
        yaw = math.atan2(y - p[1], x - p[0]) if p else 0.0
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal_xy = (x, y)
        self.busy = ''
        self.nav_state = f'driving to ({x:.2f}, {y:.2f})'
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self._on_ack(f, seq))
        return 'ok'

    def _on_ack(self, fut, seq):
        if seq != self.goal_seq:
            return
        handle = fut.result()
        if not handle.accepted:
            self.nav_state = 'goal rejected'
            self.goal_xy = None
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, seq))

    def _on_result(self, fut, seq):
        if seq != self.goal_seq:
            return  # replaced by a newer goal
        status = fut.result().status
        self.nav_state = {4: 'arrived', 5: 'stopped', 6: 'could not reach goal'}.get(status, f'status {status}')
        self.goal_handle, self.goal_xy = None, None
        if status in (4, 6):
            why = 'Arrived' if status == 4 else 'Could not reach the goal, stopped'
            threading.Thread(target=self.recheck, args=(why,), daemon=True).start()

    def cancel(self):
        self.goal_seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.goal_xy is not None:
            self.nav_state = 'stopped'
        self.goal_handle, self.goal_xy = None, None

    def joy(self, fwd, turn):
        """Joystick: fwd/turn in -1..1 (turn +1 = left). The motor bridge stops by itself 0.5 s
        after the last command, so a dropped connection can't leave the robot driving."""
        if self.working:
            return 'Busy, wait a moment.'
        if self.goal_xy is not None:
            self.cancel()             # taking over by hand ends the current goal
        t = Twist()
        t.linear.x = JOY_MAX_V * max(-1.0, min(1.0, float(fwd)))
        t.angular.z = JOY_MAX_W * max(-1.0, min(1.0, float(turn)))
        if t.linear.x or t.angular.z:
            self.by_hand = True
            self.joy_at = time.monotonic()
        self.joy_pub.publish(t)
        return 'ok'

    def load_map(self, name):
        if name not in self.list_maps():
            return 'No such map (it needs a .posegraph file).'
        if not self.deser.wait_for_service(timeout_sec=10.0):
            return 'SLAM Toolbox is not running.'
        self.cancel()
        p = json.loads((MAPS / f'{name}.lastpose.json').read_text()) \
            if (MAPS / f'{name}.lastpose.json').exists() else {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
        req = DeserializePoseGraph.Request()
        req.filename = str(MAPS / name)
        req.match_type = DeserializePoseGraph.Request.LOCALIZE_AT_POSE
        req.initial_pose.x, req.initial_pose.y, req.initial_pose.theta = p['x'], p['y'], p['yaw']
        fut = self.deser.call_async(req)
        end = time.monotonic() + 30.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        if not fut.done():
            return 'Loading the map timed out.'
        self.map_name = name
        (MAPS / 'current.txt').write_text(name)
        self.locked, self.lost, self.match, self.busy = False, False, None, ''
        return 'ok'

    # ---------- what the page shows ----------
    def state(self):
        pose = self.robot_pose()
        return {
            'map': self.map_name, 'maps': self.list_maps(), 'map_version': self.map_version,
            'pose': pose, 'locked': self.locked and not self.lost, 'lost': self.lost,
            'working': self.working, 'match': self.match, 'ambiguous': self.ambiguous,
            'busy': self.busy, 'nav': self.nav_state, 'goal': self.goal_xy, 'by_hand': self.by_hand,
            'scan': self.scan_pts, 'places': self.read_json('places', {}),
            'odom': self.odom_pose, 'odom_hz': round(self.rate(self.odom_times), 1),
            'scan_hz': round(self.rate(self.scan_times), 1), 'slam_ok': pose is not None,
            'joy_max': [JOY_MAX_V, JOY_MAX_W], 'check': self.check_result,
        }

    def map_payload(self):
        m = self.map_msg
        if m is None:
            return None
        g = np.asarray(m.data, dtype=np.int16)
        cells = np.where(g < 0, 2, np.where(g >= 65, 1, 0)).astype(np.uint8)  # 0 free 1 wall 2 unknown
        return {'w': m.info.width, 'h': m.info.height, 'res': m.info.resolution,
                'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y,
                'cells': base64.b64encode(cells.tobytes()).decode()}


def make_handler(node):

    def background(fn, *args):
        threading.Thread(target=fn, args=args, daemon=True).start()

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def handle(self):
            try:
                super().handle()
            except (ConnectionResetError, BrokenPipeError):
                pass   # the phone closed an idle connection: normal, not an error

        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj))

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._send(200, PAGE, 'text/html; charset=utf-8')
            elif self.path == '/api/state':
                self._json(node.state())
            elif self.path == '/api/map':
                self._json(node.map_payload())
            else:
                self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n) or b'{}')
            except (ValueError, TypeError):
                return self._json({'msg': 'bad request'}, 400)
            try:
                self._route(body)
            except (KeyError, ValueError, TypeError):
                self._json({'msg': 'bad request'}, 400)

        def _route(self, body):
            places = node.read_json('places', {})
            busy_msg = 'Already working out the position, please wait.'
            if self.path == '/api/goto':
                if 'place' in body:
                    pl = places.get(body['place'])
                    if pl is None:
                        return self._json({'msg': 'Unknown place.'}, 404)
                    msg = node.goto(pl['x'], pl['y'])
                else:
                    msg = node.goto(float(body['x']), float(body['y']))
            elif self.path == '/api/stop':
                node.cancel()
                msg = 'ok'
            elif self.path == '/api/joy':
                msg = node.joy(body['fwd'], body['turn'])
            elif self.path in ('/api/set_pose', '/api/find_myself', '/api/recheck', '/api/sensor_check'):
                if node.working:
                    msg = busy_msg
                elif self.path == '/api/set_pose':
                    background(node.set_position, float(body['x']), float(body['y']), float(body['yaw']))
                    msg = 'ok'
                elif self.path == '/api/find_myself':
                    background(node.find_myself)
                    msg = 'ok'
                elif self.path == '/api/sensor_check':
                    background(node.sensor_check)
                    msg = 'ok'
                else:
                    background(node.recheck, 'Re-check')
                    msg = 'ok'
            elif self.path == '/api/place':
                name = str(body.get('name', '')).strip()[:30]
                if not name:
                    return self._json({'msg': 'Give the place a name.'}, 400)
                places[name] = {'x': float(body['x']), 'y': float(body['y'])}
                node.write_json('places', places)
                msg = 'ok'
            elif self.path == '/api/delete_place':
                places.pop(str(body.get('name')), None)
                node.write_json('places', places)
                msg = 'ok'
            elif self.path == '/api/load_map':
                msg = node.load_map(str(body.get('name')))
            else:
                return self._json({'msg': 'not found'}, 404)
            self._json({'msg': msg}, 200 if msg == 'ok' else 409)

    return Handler


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0b1220">
<title>Robot</title>
<style>
 :root{--bg:#0b1220;--panel:#121a2b;--panel2:#1a2540;--line:#26324d;--text:#e7ecf6;--mute:#8e9bb5;
  --blue:#3b82f6;--green:#22c55e;--amber:#f59e0b;--red:#ef4444;--r:16px}
 *{box-sizing:border-box}
 html,body{margin:0;background:var(--bg);color:var(--text);font:15px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
 button,select,input{font:inherit;color:inherit}
 h2{margin:0 0 6px;font-size:18px}h3{margin:16px 0 8px;font-size:13px;color:var(--mute);text-transform:uppercase;letter-spacing:.6px}
 p{margin:6px 0 10px}.mute{color:var(--mute)}.hint{color:var(--mute);font-size:13px}
 header{position:sticky;top:0;z-index:5;display:flex;align-items:center;gap:10px;padding:10px 14px;
  background:rgba(11,18,32,.9);backdrop-filter:blur(10px);border-bottom:1px solid var(--line)}
 .brand{font-weight:700;display:flex;align-items:center;gap:8px;font-size:16px}
 .dot{width:9px;height:9px;border-radius:50%;background:var(--red);box-shadow:0 0 0 3px rgba(239,68,68,.2)}
 .dot.on{background:var(--green);box-shadow:0 0 0 3px rgba(34,197,94,.2)}
 .tabs{display:flex;background:var(--panel);border:1px solid var(--line);border-radius:999px;padding:3px;margin-left:auto}
 .tabs button{border:0;background:none;padding:7px 16px;border-radius:999px;color:var(--mute);cursor:pointer}
 .tabs button[aria-selected=true]{background:var(--blue);color:#fff;font-weight:600}
 .btn{border:1px solid var(--line);background:var(--panel2);padding:10px 14px;border-radius:12px;cursor:pointer;min-height:44px}
 .btn:hover:not(:disabled){border-color:#40507a}.btn:disabled{opacity:.4;cursor:not-allowed}
 .btn.primary{background:var(--blue);border-color:var(--blue);color:#fff;font-weight:600}
 .btn.stop{background:var(--red);border-color:var(--red);color:#fff;font-weight:700}
 .btn.ghost{background:none}.wide{width:100%;margin-top:8px}
 select.btn{appearance:none;background-image:linear-gradient(45deg,transparent 50%,var(--mute) 50%),linear-gradient(135deg,var(--mute) 50%,transparent 50%);
  background-position:calc(100% - 18px) 50%,calc(100% - 13px) 50%;background-size:5px 5px;background-repeat:no-repeat;padding-right:34px}
 input.btn{cursor:text;flex:1;min-width:0}
 :focus-visible{outline:2px solid var(--blue);outline-offset:2px}
 main{max-width:1240px;margin:0 auto;padding:12px}
 .card{background:var(--panel);border:1px solid var(--line);border-radius:var(--r);padding:14px}
 .grid{display:grid;gap:12px}
 @media(min-width:900px){.grid{grid-template-columns:minmax(0,1fr) 360px;align-items:start}aside{position:sticky;top:70px}}
 ol.steps{display:flex;gap:6px;margin:0 0 12px;padding:0}
 ol.steps li{flex:1;list-style:none;display:flex;align-items:center;gap:8px;padding:8px 10px;border-radius:12px;
  background:var(--panel);border:1px solid var(--line);color:var(--mute);font-size:13px;min-width:0}
 ol.steps li span{white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
 ol.steps li b{display:grid;place-items:center;width:22px;height:22px;border-radius:50%;background:var(--panel2);font-size:12px;flex:none}
 ol.steps li.cur{color:var(--text);border-color:var(--blue)}ol.steps li.cur b{background:var(--blue);color:#fff}
 ol.steps li.done b{background:var(--green);color:#052e14}
 .bar{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-bottom:10px}
 .pill{display:inline-flex;align-items:center;gap:6px;padding:4px 11px;border-radius:999px;font-size:13px;font-weight:600;background:var(--panel2)}
 .pill.ok{background:rgba(34,197,94,.14);color:#4ade80}.pill.warn{background:rgba(245,158,11,.14);color:#fbbf24}
 .pill.bad{background:rgba(239,68,68,.14);color:#f87171}
 .mapbox{display:flex;justify-content:center;background:#0d1524;border-radius:12px;padding:8px}
 canvas{display:block;border-radius:8px;touch-action:none;cursor:crosshair}
 .legend{display:flex;gap:14px;flex-wrap:wrap;margin-top:8px;font-size:12px;color:var(--mute)}
 .legend i{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:5px;vertical-align:-1px}
 .row{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}.row>.btn{flex:1}
 .box{border-radius:12px;padding:10px 12px;margin:8px 0;font-size:14px;background:var(--panel2);border-left:3px solid var(--blue)}
 #health .bad{color:#f87171;font-weight:600}#health .box{flex-basis:100%;margin:4px 0 0;color:var(--text)}
 .ctab{width:100%;border-collapse:collapse;margin:10px 0;font-variant-numeric:tabular-nums}.ctab td,.ctab th{padding:6px 8px;text-align:left;border-bottom:1px solid var(--line)}.ctab th{color:var(--mute);font-weight:500}
 .box.ok{border-color:var(--green)}.box.warn{border-color:var(--amber)}.box.bad{border-color:var(--red)}
 .chips{display:flex;gap:6px;flex-wrap:wrap}
 .chip{display:inline-flex;border:1px solid var(--line);border-radius:999px;overflow:hidden}
 .chip button{border:0;background:var(--panel2);padding:7px 12px;cursor:pointer}.chip button+button{padding:7px 10px;color:var(--mute);border-left:1px solid var(--line)}
 .spin::before{content:"";display:inline-block;width:14px;height:14px;margin-right:8px;vertical-align:-2px;border:2px solid var(--amber);
  border-right-color:transparent;border-radius:50%;animation:r .8s linear infinite}@keyframes r{to{transform:rotate(1turn)}}
 .drive{display:grid;gap:12px}@media(min-width:900px){.drive{grid-template-columns:1fr 1fr}}
 .pad{position:relative;width:min(80vw,300px);aspect-ratio:1;margin:14px auto;border-radius:50%;touch-action:none;user-select:none;-webkit-user-select:none;
  background:radial-gradient(circle,#1f2b49 0,#141d31 68%);border:2px solid var(--line);cursor:grab}
 .pad::before,.pad::after{content:"";position:absolute;background:var(--line)}.pad::before{left:50%;top:12%;bottom:12%;width:1px}.pad::after{top:50%;left:12%;right:12%;height:1px}
 .pad .lbl{position:absolute;color:var(--mute);font-size:12px}
 .knob{position:absolute;left:50%;top:50%;width:34%;aspect-ratio:1;border-radius:50%;transform:translate(-50%,-50%);z-index:1;
  background:radial-gradient(circle at 35% 30%,#7fb0ff,var(--blue));box-shadow:0 8px 24px rgba(59,130,246,.45)}
 .stats{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
 .stat{background:var(--panel2);border-radius:12px;padding:10px 12px}.stat small{display:block;color:var(--mute);font-size:12px}
 .stat span{font-size:21px;font-weight:650;font-variant-numeric:tabular-nums}.stat.warn span{color:#fbbf24}
 label.row{align-items:center}input[type=range]{flex:1;accent-color:var(--blue)}
 details{margin-top:12px}summary{cursor:pointer;font-weight:600}details ol{padding-left:20px;margin:8px 0}details li{margin:4px 0}
 #toast{position:fixed;left:50%;bottom:20px;transform:translateX(-50%);max-width:92vw;background:#2a1418;border:1px solid var(--red);
  color:#fecaca;padding:10px 16px;border-radius:12px;opacity:0;pointer-events:none;transition:opacity .2s;z-index:9}
 #toast.show{opacity:1}
 @media(max-width:560px){header{padding:8px 10px;gap:6px}.tabs button{padding:6px 11px}.btn{padding:9px 11px}main{padding:8px}ol.steps li{padding:7px}}
</style></head><body>
<header>
 <div class="brand"><span class="dot" id="conn" title="Connection"></span>Robot</div>
 <div class="tabs" role="tablist">
  <button role="tab" id="tnav" aria-selected="true" aria-controls="vnav">Navigate</button>
  <button role="tab" id="tdrive" aria-selected="false" aria-controls="vdrive">Drive</button>
 </div>
 <button class="btn stop" id="stop">Stop</button>
</header>
<main>
<section id="vnav">
 <ol class="steps" aria-label="Steps"><li id="s1"><b>1</b><span>Map</span></li><li id="s2"><b>2</b><span>Position</span></li><li id="s3"><b>3</b><span>Destination</span></li></ol>
 <div class="grid">
  <div class="card">
   <div class="bar"><span class="pill" data-pill>Connecting...</span><span class="mute" id="navtxt"></span></div>
   <div class="mapbox"><canvas id="c" aria-label="Map of the area"></canvas></div>
   <div class="legend"><span><i style="background:#3b82f6"></i>Robot (yellow = front)</span><span><i style="background:#ef4444"></i>LiDAR</span>
    <span><i style="background:#f59e0b"></i>Selected</span><span><i style="background:#a855f7"></i>Goal</span><span><i style="background:#22c55e"></i>Saved place</span></div>
   <div class="legend" id="health"></div>
  </div>
  <aside class="card"><div id="pbody"></div><div id="msg" role="status" aria-live="polite"></div></aside>
 </div>
</section>
<section id="vdrive" hidden>
 <div class="drive">
  <div class="card">
   <div class="bar"><h2 style="margin:0">Joystick</h2><span class="pill" data-pill></span></div>
   <p class="mute">Drag the blue knob and let go to stop. On a laptop, use the arrow keys or WASD. The robot still slows down by itself near obstacles.</p>
   <div class="pad" id="pad" aria-label="Joystick">
    <span class="lbl" style="top:5%;left:50%;transform:translateX(-50%)">Forward</span><span class="lbl" style="bottom:5%;left:50%;transform:translateX(-50%)">Back</span>
    <span class="lbl" style="left:5%;top:50%;transform:translateY(-50%)">Left</span><span class="lbl" style="right:5%;top:50%;transform:translateY(-50%)">Right</span>
    <div class="knob" id="knob"></div></div>
   <label class="row">Speed <input type="range" id="speed" min="30" max="100" value="60" aria-label="Speed"><b id="speedv">60%</b></label>
   <p class="mute" id="joyinfo">Stopped</p>
  </div>
  <div>
  <div class="card" style="margin-bottom:12px">
   <h2>Sensor check</h2>
   <p class="mute">Checks that the wheels and the LiDAR agree. The robot drives <b>30 cm forward</b>, then <b>turns 90&deg; left</b>.
    Give it about 50 cm of clear space, with walls within 2-3 m. Takes about 15 s.</p>
   <button class="btn primary wide" id="scheck">Run sensor check</button>
   <div id="sresult"></div>
  </div>
  <div class="card">
   <h2>Wheel odometry</h2>
   <p class="mute">Raw <code>/odom</code> from the motor bridge, so you can check it against a tape measure.</p>
   <div class="stats">
    <div class="stat"><small>x</small><span id="ox">-</span></div><div class="stat"><small>y</small><span id="oy">-</span></div>
    <div class="stat"><small>Heading</small><span id="oh">-</span></div><div class="stat" id="hzbox"><small>Wheel feedback</small><span id="ohz">-</span></div>
   </div>
   <h3>Since zero</h3>
   <div class="stats">
    <div class="stat"><small>Forward</small><span id="zf">-</span></div><div class="stat"><small>Turn (+ = left)</small><span id="zt">-</span></div>
   </div>
   <button class="btn wide" id="zero">Zero here</button>
  </div>

  </div>
 </div>
</section>
</main>
<div id="toast" role="alert"></div>
<script>
const $=id=>document.getElementById(id),c=$('c'),ctx=c.getContext('2d');
// robot outline in metres from base_link (rear axle centre): matches the URDF/Nav2 footprint
const CAR={back:-0.08,front:0.24,half:0.1365,wheelY:0.1196,wheelR:0.034,wheelW:0.025,lidarX:0.146,lidarR:0.035};
let S=null,M=null,img=null,mapV=-1,view='nav',step='map',first=true,chosenMap=null;
let tap=null,setXY=null,setYaw=0,down=null,waitLock=0,pkey='',zero=null;
const esc=s=>String(s).replace(/[&<>"']/g,ch=>'&#'+ch.charCodeAt(0)+';');
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a)),deg=a=>(a*180/Math.PI).toFixed(0)+'°';
function toast(t){const e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(e._t);e._t=setTimeout(()=>e.classList.remove('show'),4000);}
async function post(url,body,quiet){try{const r=await fetch(url,{method:'POST',body:JSON.stringify(body||{})});
 const j=await r.json();if(j.msg!=='ok'&&!quiet)toast(j.msg);return j;}catch(e){if(!quiet)toast('No connection to the robot');return{msg:'offline'};}}

// ---------- map drawing ----------
function w2p(x,y){const k=c.width/M.w;return[(x-M.ox)/M.res*k,(M.h-(y-M.oy)/M.res)*k];}
function p2w(px,py){const k=c.width/M.w;return[M.ox+px/k*M.res,M.oy+(M.h-py/k)*M.res];}
async function loadMap(){const m=await (await fetch('/api/map')).json();if(!m)return;M=m;
 const raw=atob(m.cells),off=document.createElement('canvas');off.width=m.w;off.height=m.h;
 const o=off.getContext('2d'),id=o.createImageData(m.w,m.h),col=[[241,245,249],[15,23,42],[44,56,82]]; // free, wall, unknown
 for(let r=0;r<m.h;r++)for(let q=0;q<m.w;q++){const v=raw.charCodeAt(r*m.w+q),i=((m.h-1-r)*m.w+q)*4;
  id.data[i]=col[v][0];id.data[i+1]=col[v][1];id.data[i+2]=col[v][2];id.data[i+3]=255;}
 o.putImageData(id,0,0);img=off;c.style.width='';resize();}
function resize(){if(!M||view!=='nav')return;const box=c.parentElement,wide=innerWidth>=900;
 const top=box.getBoundingClientRect().top+scrollY,availH=Math.max(240,wide?innerHeight-top-70:innerHeight*0.62);
 const sc=Math.min((box.clientWidth-16)/M.w,availH/M.h),cw=Math.floor(M.w*sc),ch=Math.floor(M.h*sc);
 if(c.style.width===cw+'px'&&c.style.height===ch+'px')return;
 c.style.width=cw+'px';c.style.height=ch+'px';c.width=Math.round(cw*devicePixelRatio);c.height=Math.round(ch*devicePixelRatio);draw();}
function car(x,y,t,body,alpha){ // drawn to scale; enlarged only if it would be too small to see
 const k=c.width/M.w/M.res,g=Math.max(1,30*devicePixelRatio/((CAR.front-CAR.back)*k)),co=Math.cos(t),si=Math.sin(t);
 const P=(a,b)=>w2p(x+g*(co*a-si*b),y+g*(si*a+co*b));
 const poly=(pts,fill,stroke)=>{ctx.beginPath();pts.forEach(([a,b],i)=>{const[u,v]=P(a,b);i?ctx.lineTo(u,v):ctx.moveTo(u,v);});
  ctx.closePath();ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=Math.max(1.5,devicePixelRatio);ctx.stroke();}};
 const B=CAR.back,F=CAR.front,H=CAR.half,wy=CAR.wheelY,ww=CAR.wheelW/2,wr=CAR.wheelR;
 ctx.save();ctx.globalAlpha=alpha;
 poly([[B,-H],[F,-H],[F,H],[B,H]],body,'#0b1220');
 poly([[F-0.035,-H],[F,-H],[F,H],[F-0.035,H]],'#facc15');                    // front bumper
 for(const sy of[-1,1])poly([[-wr,sy*(wy-ww)],[wr,sy*(wy-ww)],[wr,sy*(wy+ww)],[-wr,sy*(wy+ww)]],'#111');
 poly([[0.105,0],[0.0,-0.065],[0.0,0.065]],'#fff');                         // arrow = forward
 const[lu,lv]=P(CAR.lidarX,0);ctx.beginPath();ctx.arc(lu,lv,CAR.lidarR*g*k,0,7);ctx.fillStyle='#1e293b';ctx.fill();
 ctx.restore();}
function dot(x,y,r,color,ring){const[p,q]=w2p(x,y);ctx.beginPath();ctx.arc(p,q,r,0,7);ctx.fillStyle=color;ctx.fill();
 if(ring){ctx.lineWidth=2*devicePixelRatio;ctx.strokeStyle='#fff';ctx.stroke();}}
function draw(){if(!M||!img)return;ctx.imageSmoothingEnabled=false;ctx.drawImage(img,0,0,c.width,c.height);
 if(!S)return;const s=devicePixelRatio,fs=Math.round(12*s);
 for(const[x,y]of S.scan)dot(x,y,1.6*s,'#ef4444');
 for(const[n,p]of Object.entries(S.places)){dot(p.x,p.y,6*s,'#22c55e',1);const[a,b]=w2p(p.x,p.y);
  ctx.font=`600 ${fs}px system-ui,sans-serif`;ctx.lineWidth=3*s;ctx.strokeStyle='#fff';ctx.strokeText(n,a+9*s,b+4*s);ctx.fillStyle='#14532d';ctx.fillText(n,a+9*s,b+4*s);}
 if(S.goal&&S.pose){const[a,b]=w2p(S.pose[0],S.pose[1]),[u,v]=w2p(S.goal[0],S.goal[1]);
  ctx.save();ctx.setLineDash([6*s,6*s]);ctx.strokeStyle='#a855f7';ctx.lineWidth=2*s;ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(u,v);ctx.stroke();ctx.restore();}
 if(S.goal)dot(S.goal[0],S.goal[1],7*s,'#a855f7',1);
 if(tap&&curStep()==='dest')dot(tap[0],tap[1],7*s,'#f59e0b',1);
 if(S.pose&&(S.locked||S.working||curStep()!=='pose')){const[x,y,t]=S.pose,col=S.working?'#f59e0b':S.locked?'#3b82f6':'#64748b';
  car(x,y,t,col,S.locked||S.working?1:0.45);}
 if(setXY&&curStep()==='pose')car(setXY[0],setXY[1],setYaw,'#a855f7',0.9);}

// ---------- the 3 steps ----------
function curStep(){return S&&S.goal?'driving':step;}
function go(st){step=st;tap=null;setXY=null;down=null;pkey='';render();draw();}
function statusPill(){if(!S)return['Connecting...','warn'];
 const m=S.match==null?'':` · walls ${Math.round(S.match*100)}%`;
 if(S.working)return['Checking position...','warn'];
 if(S.lost)return['Lost'+m,'bad'];
 if(S.locked)return['\u{1F512} Locked'+m,'ok'];
 return['Position not set','bad'];}
function render(){if(!S)return;const st=curStep(),[pt,pc]=statusPill();
 document.querySelectorAll('[data-pill]').forEach(e=>{e.textContent=pt;e.className='pill '+pc;});
 const order={map:1,pose:2,dest:3,driving:3};
 ['s1','s2','s3'].forEach((id,i)=>{$(id).className=i+1===order[st]?'cur':i+1<order[st]?'done':'';});
 $('navtxt').textContent=st==='map'?'':`Map: ${S.map} · ${S.nav}`;
 const hw=S.scan_hz<1?'LiDAR: no scans arriving. Check the LiDAR (~/robot_logs/lidar.log).':
  S.odom_hz<1?'Wheels: no odometry arriving. Check the motor bridge / STM32 (~/robot_logs/motor.log).':
  !S.slam_ok?'No map position from SLAM Toolbox. Is it running? (~/robot_logs/localization.log)':'';
 $('health').innerHTML=`<span class="${S.scan_hz<1?'bad':''}">LiDAR ${S.scan_hz} Hz</span> · <span class="${S.odom_hz<1?'bad':''}">wheels ${S.odom_hz} Hz</span>`+(hw?`<div class="box bad">${hw}</div>`:'');
 const mc=S.working?'warn':S.lost||(!S.locked&&st!=='map')?'bad':'ok';
 $('msg').innerHTML=S.busy?`<div class="box ${mc}${S.working?' spin':''}">${esc(S.busy)}</div>`:'';
 const key=[st,!!setXY,S.locked,S.lost,S.working,S.by_hand,tap&&tap.join(),Object.keys(S.places).join('|'),S.map,S.maps.join('|'),S.nav].join('~');
 if(key===pkey)return;pkey=key;let h='';
 if(st==='map'){
  const sel=chosenMap&&S.maps.includes(chosenMap)?chosenMap:S.map;
  h=`<h2>Choose the map</h2><p class="mute">Pick the map of the area the robot is in now.</p>`+
   (S.maps.length?`<select class="btn wide" id="maps" aria-label="Map">${S.maps.map(n=>`<option ${n===sel?'selected':''}>${esc(n)}</option>`).join('')}</select>
   <button class="btn primary wide" id="usemap">Use this map &rarr;</button>`
   :`<div class="box bad">No saved maps yet. Run <code>./start_robot.sh drive</code> to map the area first.</div>`);
 }else if(st==='pose'){
  h=`<h2>Where is the robot?</h2><p>${!setXY?'Tap the map where your car is.':
   'Now tap or drag toward the way the car faces (yellow end = front). Then press <b>Set position</b>.'}</p>
   <p class="hint">Within about half a metre is enough: the LiDAR snaps it onto the walls.</p>
   ${setXY?`<button class="btn primary wide" id="setpose" ${S.working?'disabled':''}>Set position &rarr;</button>
   <div class="row"><button class="btn" id="replace">Place again</button></div>`:''}
   <div class="row"><button class="btn" id="findme" ${S.working?'disabled':''}>Search the whole map</button>
   <button class="btn ghost" id="back">&larr; Map</button>${S.locked&&!S.working?'<button class="btn ghost" id="keep">Keep current</button>':''}</div>`;
 }else if(st==='dest'){
  const ready=S.locked&&!S.working;
  if(!S.locked&&!S.working)h+=`<div class="box bad">${S.lost?'The robot lost its position.':'The position is not locked.'}
   <div class="row"><button class="btn primary" id="remark2">Mark the robot</button></div></div>`;
  if(S.by_hand&&ready)h+=`<div class="box warn">You drove it by hand. Re-check the position before the next trip.
   <div class="row"><button class="btn" id="recheck2">Re-check position</button></div></div>`;
  h+=`<h2>Where should it go?</h2><p class="mute">Tap a spot on the map, or pick a saved place.</p>`;
  if(tap)h+=`<div class="box"><b>Selected:</b> (${tap[0].toFixed(2)}, ${tap[1].toFixed(2)})
   <button class="btn primary wide" id="gohere" ${ready?'':'disabled'}>Go here &rarr;</button>
   <div class="row"><input class="btn" id="pname" maxlength="30" placeholder="Name this spot" aria-label="Place name"><button class="btn" id="save" style="flex:none">Save</button></div></div>`;
  const names=Object.keys(S.places);
  h+=`<h3>Saved places</h3>`+(names.length?`<div class="chips">${names.map((n,i)=>`<span class="chip"><button data-go="${i}" ${ready?'':'disabled'}>${esc(n)}</button><button data-del="${i}" aria-label="Delete ${esc(n)}">&times;</button></span>`).join('')}</div>`
   :`<p class="hint">None yet: tap a spot, name it, Save.</p>`);
  h+=`<div class="row"><button class="btn" id="recheck" ${ready?'':'disabled'}>Re-check position</button><button class="btn ghost" id="remark">Mark again</button><button class="btn ghost" id="chmap">Change map</button></div>`;
 }else{
  h=`<h2>Driving</h2><p>${esc(S.nav)}</p><p class="mute">When it arrives it stops, matches the walls around it and corrects its position. Then you can pick the next destination.</p>
   <button class="btn stop wide" id="stop2">Stop the robot</button>`;
 }
 $('pbody').innerHTML=h;wire();}
function wire(){const on=(id,f)=>{const e=$(id);if(e)e.onclick=f;};
 const m=$('maps');if(m)m.onchange=()=>chosenMap=m.value;
 on('usemap',async()=>{const n=$('maps').value;if(n!==S.map){const j=await post('/api/load_map',{name:n});if(j.msg!=='ok')return;}go('pose');});
 on('findme',()=>post('/api/find_myself').then(j=>{if(j.msg==='ok')waitLock=Date.now();}));
 on('setpose',()=>submitPose(setXY,setYaw));on('replace',()=>{setXY=null;pkey='';render();draw();});
 on('back',()=>go('map'));on('keep',()=>go('dest'));on('chmap',()=>go('map'));
 on('remark',()=>go('pose'));on('remark2',()=>go('pose'));
 on('recheck',()=>post('/api/recheck'));on('recheck2',()=>post('/api/recheck'));
 on('gohere',()=>post('/api/goto',{x:tap[0],y:tap[1]}).then(j=>{if(j.msg==='ok'){tap=null;pkey='';}}));
 on('save',()=>post('/api/place',{name:$('pname').value,x:tap[0],y:tap[1]}).then(j=>{if(j.msg==='ok'){tap=null;pkey='';}}));
 on('stop2',stopAll);
 const names=Object.keys(S.places);
 document.querySelectorAll('[data-go]').forEach(b=>b.onclick=()=>post('/api/goto',{place:names[b.dataset.go]}));
 document.querySelectorAll('[data-del]').forEach(b=>b.onclick=()=>{const n=names[b.dataset.del];confirm(`Delete "${n}"?`)&&post('/api/delete_place',{name:n});});}

// map pointer: step 2 = press + drag (or tap, tap); step 3 = choose destination
function evtWorld(e){const r=c.getBoundingClientRect(),k=c.width/r.width;return p2w((e.clientX-r.left)*k,(e.clientY-r.top)*k);}
function submitPose(p,yaw){
 post('/api/set_pose',{x:p[0],y:p[1],yaw:yaw}).then(j=>{if(j.msg==='ok')waitLock=Date.now();});
 setXY=null;pkey='';render();draw();}
// step 2: first tap places the car, later taps or a drag turn it; nothing is sent until "Set position"
const aim=w=>{if(Math.hypot(w[0]-setXY[0],w[1]-setXY[1])>0.05)setYaw=Math.atan2(w[1]-setXY[1],w[0]-setXY[0]);};
c.onpointerdown=e=>{if(!M||!S)return;const w=evtWorld(e),st=curStep();
 if(st==='pose'){if(!setXY){setXY=w;setYaw=S.pose?S.pose[2]:0;}else aim(w);
  down={x:e.clientX,y:e.clientY};c.setPointerCapture(e.pointerId);pkey='';render();draw();return;}
 if(st==='dest'){tap=w;render();draw();}};
c.onpointermove=e=>{if(curStep()==='pose'&&down&&setXY&&Math.hypot(e.clientX-down.x,e.clientY-down.y)>12){aim(evtWorld(e));draw();}};
c.onpointerup=()=>{down=null;};

// ---------- polling ----------
async function poll(){try{S=await (await fetch('/api/state')).json();$('conn').className='dot on';
  if(S.map_version!==mapV){mapV=S.map_version;await loadMap();}
  if(first){first=false;if(S.locked)step='dest';}
  if(waitLock&&!S.working&&Date.now()-waitLock>1200){waitLock=0;if(S.locked)go('dest');else toast(S.busy||'Could not lock there. Mark again.');}
  render();if(view==='nav'){resize();draw();}else odomUI();}
 catch(e){$('conn').className='dot';document.querySelectorAll('[data-pill]').forEach(e=>{e.textContent='No connection';e.className='pill bad';});}
 setTimeout(poll,400);}

// ---------- tabs and stop ----------
function show(v){view=v;$('vnav').hidden=v!=='nav';$('vdrive').hidden=v!=='drive';
 $('tnav').setAttribute('aria-selected',v==='nav');$('tdrive').setAttribute('aria-selected',v==='drive');
 if(v==='nav'){joyRelease();keys={};resize();draw();}else odomUI();}
$('tnav').onclick=()=>show('nav');$('tdrive').onclick=()=>show('drive');
function stopAll(){joyRelease();keys={};post('/api/stop');post('/api/joy',{fwd:0,turn:0},true);}
$('stop').onclick=stopAll;

// ---------- joystick ----------
const pad=$('pad'),knob=$('knob');let joy=null,keys={},joyTimer=null,idleTicks=0;
const KEYMAP={ArrowUp:'up',w:'up',ArrowDown:'down',s:'down',ArrowLeft:'left',a:'left',ArrowRight:'right',d:'right'};
function knobAt(x,y){knob.style.left=50+x*33+'%';knob.style.top=50+y*33+'%';}
function padMove(e){const r=pad.getBoundingClientRect();let x=(e.clientX-r.left)/r.width*2-1,y=(e.clientY-r.top)/r.height*2-1;
 const m=Math.hypot(x,y);if(m>1){x/=m;y/=m;}joy={x,y};knobAt(x,y);}
pad.onpointerdown=e=>{pad.setPointerCapture(e.pointerId);padMove(e);joyStart();};
pad.onpointermove=e=>{if(joy){padMove(e);joySend();}};
pad.onpointerup=pad.onpointercancel=()=>joyRelease();
function joyRelease(){joy=null;knobAt(0,0);}
function joyCmd(){let f=0,t=0;if(joy){f=-joy.y;t=-joy.x;}else{f=(keys.up?1:0)-(keys.down?1:0);t=(keys.left?1:0)-(keys.right?1:0);}
 const dz=v=>Math.abs(v)<0.12?0:v,k=$('speed').value/100;return[dz(f)*k,dz(t)*k];}
let sending=false;
async function joySend(){if(sending)return false;sending=true;const[f,t]=joyCmd();
 try{await post('/api/joy',{fwd:f,turn:t},true);}finally{sending=false;}return true;}
function joyStart(){joySend();if(joyTimer)return;idleTicks=0;
 joyTimer=setInterval(()=>{const[f,t]=joyCmd(),lim=S&&S.joy_max||[0.22,1.1];const sent=!sending;joySend();
  $('joyinfo').textContent=f||t?`${(f*lim[0]).toFixed(2)} m/s · ${(t*lim[1]).toFixed(2)} rad/s`:'Stopped';
  if(f||t)idleTicks=0;else if(sent&&++idleTicks>=3){clearInterval(joyTimer);joyTimer=null;}},100);}  // a few zeros, then go quiet
addEventListener('keydown',e=>{const k=KEYMAP[e.key];if(view!=='drive'||!k||e.target.tagName==='INPUT'&&e.target.type!=='range')return;
 e.preventDefault();keys[k]=true;joyStart();});
addEventListener('keyup',e=>{const k=KEYMAP[e.key];if(k)keys[k]=false;});
addEventListener('blur',()=>{keys={};joyRelease();});
$('speed').oninput=()=>$('speedv').textContent=$('speed').value+'%';

// ---------- odometry readout ----------
function checkUI(){const r=S&&S.check;$('scheck').disabled=!S||S.working;
 if(S&&S.working&&S.busy.startsWith('Sensor check')){$('sresult').innerHTML=`<div class="box warn spin">${esc(S.busy)}</div>`;return;}
 if(!r){$('sresult').innerHTML='';return;}
 const f=(v,turn)=>v==null?'?':turn?((v>=0?'+':'')+(v*180/Math.PI).toFixed(0)+'\u00b0'):((v>=0?'+':'')+v.toFixed(2)+' m');
 const rows=r.rows.map(([n,w,l],i)=>`<tr><td>${esc(n)}</td><td>${f(i?w[2]:w[0],i)}</td><td>${l?f(i?l[2]:l[0],i):'?'}</td></tr>`).join('');
 $('sresult').innerHTML=`<table class="ctab"><tr><th></th><th>Wheels</th><th>LiDAR</th></tr>${rows}</table>`+
  r.verdict.map(v=>`<div class="box ${v.includes('OK')?'ok':'bad'}">${esc(v)}</div>`).join('');}
$('scheck').onclick=()=>confirm('The robot will drive 30 cm forward and turn 90\u00b0 left. Is the space clear?')&&post('/api/sensor_check');
function odomUI(){if(!S)return;checkUI();const o=S.odom;
 if(!o){['ox','oy','oh','zf','zt'].forEach(id=>$(id).textContent='-');$('ohz').textContent='no /odom';$('hzbox').className='stat warn';return;}
 if(!zero)zero=o;
 $('ox').textContent=o[0].toFixed(3)+' m';$('oy').textContent=o[1].toFixed(3)+' m';$('oh').textContent=deg(o[2]);
 $('ohz').textContent=S.odom_hz.toFixed(1)+' Hz';$('hzbox').className=Math.abs(S.odom_hz-10)>1?'stat warn':'stat';
 const dx=o[0]-zero[0],dy=o[1]-zero[1],f=Math.cos(zero[2])*dx+Math.sin(zero[2])*dy;
 $('zf').textContent=(f>=0?'+':'')+f.toFixed(3)+' m';const t=wrap(o[2]-zero[2]);$('zt').textContent=(t>=0?'+':'')+deg(t);}
$('zero').onclick=()=>{zero=S&&S.odom;odomUI();};

addEventListener('resize',resize);poll();
</script></body></html>"""


def main():
    rclpy.init()
    MAPS.mkdir(exist_ok=True)
    cur = MAPS / 'current.txt'
    maps = RobotWeb.list_maps()
    name = cur.read_text().strip() if cur.exists() else (maps[-1] if maps else 'house')
    node = RobotWeb(name)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    server = ThreadingHTTPServer(('0.0.0.0', PORT), make_handler(node))
    node.get_logger().info(f'Web page ready on port {PORT}, map "{name}"')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.cancel()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
