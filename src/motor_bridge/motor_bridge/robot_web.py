#!/usr/bin/env python3
"""Phone/laptop web page for driving the robot on a saved map, plus its localization.

Open http://<pi-ip>:8080 . Tap the map to send the robot, save named places, switch maps.

Localization = lock once, then track (replaces AMCL):
  Lock   - at startup (last saved spot), Set position (you mark roughly, the scan snaps it) or
           Find myself (whole map). Uses scan_matcher.py; needs a confident wall fit.
  Track  - the position follows the wheel odometry (steady, no jumping); 4x a second the LiDAR
           is matched near the current spot and, if clearly better, the position slides halfway there.
  Lost   - only after the walls have not fitted for LOST_AFTER_S in a row; it keeps tracking by
           wheels meanwhile and re-locks by itself when a confident fit returns.
This node publishes map->odom, so AMCL must NOT run at the same time.
"""
import base64
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration as RclDuration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from motor_bridge.scan_matcher import MapMatcher, wrap

MAPS = Path.home() / 'maps'
PORT = 8080
# Scan-to-map scores measured on the real map: right pose 0.90+ (0.71+ with 20% unmapped clutter),
# wrong poses from a bad mark up to 0.76. So: >= CONFIDENT accept; MATCH_MIN..CONFIDENT needs the
# whole-map search to agree; below MATCH_MIN reject.
CONFIDENT = 0.80
MATCH_MIN = 0.65
AMBIGUOUS_RATIO = 0.85    # runner-up / best above this = two places look alike
TRACK_MIN = 0.60          # a tracking correction is only applied if the fit there is at least this
LOST_BELOW = 0.45         # fit below this counts as "walls don't match"...
LOST_AFTER_S = 5.0        # ...and only this long in a row makes it Lost
DEADBAND_M = 0.02         # ignore corrections smaller than this (keeps a parked robot perfectly still)
DEADBAND_RAD = math.radians(1)
# Tracking corrections may only fix what the wheels could plausibly have drifted since the last fix.
# No base allowance: a parked robot gets zero budget, so wrong fits can never walk it anywhere.
BUDGET_FRAC = 0.10        # position: 10% of the distance driven...
BUDGET_M_PER_RAD = 0.02   # ...plus 2 cm per radian turned (caster drag while turning)
BUDGET_TURN_FRAC = 0.10   # heading: 10% of the angle turned...
BUDGET_RAD_PER_M = 0.02   # ...plus 0.02 rad per metre driven
TURN_SKIP_RAD = 0.30      # turned more than this between checks (~1.2 rad/s): A1 sweep too smeared, don't correct
DEBUG_LOG = Path.home() / 'robot_logs' / 'localization_debug.jsonl'
SCAN_POINTS = 120
SCAN_MAX_RANGE = 8.0      # A1 is noisy further out
VERIFY_STEPS = [('forward', 0.20), ('back', 0.20), ('turn', math.pi / 2),
                ('forward', 0.20), ('back', 0.20), ('turn', -math.pi / 2)]
VERIFY_SPEED = 0.11       # m/s, just above the 30 RPM motor floor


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


class RobotWeb(Node):

    def __init__(self, map_name):
        super().__init__('robot_web')
        self.map_name = map_name
        self.map_msg = None
        self.map_version = 0
        self.matcher = None
        self.T = None               # map -> odom correction; robot in map = compose(T, odom pose)
        self.locked = False
        self.lost = False
        self.bad_since = None
        self.last_fix_odom = None   # odom pose when the last correction was applied
        self.prev_track_odom = None
        self.scan_base = None       # N x 2 scan points in base_link frame
        self.scan_odom = None       # odom pose of the robot when that scan was taken
        self.scan_pts = []          # map-frame points for the page
        self.match = None
        self.ambiguous = False
        self.laser_in_base = None
        self.last_scan_at = 0.0
        self.nav_state = 'idle'
        self.goal_handle = None
        self.goal_xy = None
        self.goal_seq = 0
        self.busy = ''
        self.seeding = False
        self.working = False        # Set position / Find myself / Verify running
        self.lock = threading.Lock()

        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        # RViz "2D Pose Estimate" works too: treated like Set position
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_pub = TransformBroadcaster(self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.drive_client = ActionClient(self, DriveOnHeading, '/drive_on_heading')
        self.backup_client = ActionClient(self, BackUp, '/backup')
        self.load_map_cli = self.create_client(LoadMap, '/map_server/load_map')
        # map->odom must keep flowing even while a match is being computed: own callback group
        self.create_timer(0.05, self.publish_tf, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.25, self.track)
        self.create_timer(2.0, self.save_last_pose)
        threading.Thread(target=self.startup, daemon=True).start()

    def startup(self):
        # map_server may start without a map (empty yaml_filename), so always load it via its service
        msg = self.load_map(self.map_name)
        if msg != 'ok':
            self.busy = f'Could not load map "{self.map_name}": {msg}'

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
        return sorted(p.stem for p in MAPS.glob('*.yaml'))

    # ---------- ROS callbacks ----------
    def on_map(self, msg):
        grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.matcher = MapMatcher(grid, msg.info.resolution,
                                  msg.info.origin.position.x, msg.info.origin.position.y)
        self.map_msg = msg
        self.map_version += 1

    def on_initialpose(self, msg):
        p = msg.pose.pose
        if not self.working and not self.seeding:
            threading.Thread(target=self.set_position, daemon=True,
                             args=(p.position.x, p.position.y, yaw_of(p.orientation))).start()

    def odom_at(self, stamp=None):
        """Robot pose in the odom frame (wheel odometry) at a time, else the latest."""
        try:
            if stamp is not None:
                return tf_to_xyyaw(self.tf.lookup_transform('odom', 'base_link', Time.from_msg(stamp)))
        except TransformException:
            pass
        try:
            return tf_to_xyyaw(self.tf.lookup_transform('odom', 'base_link', Time()))
        except TransformException:
            return None

    def on_scan(self, scan):
        now = time.monotonic()
        if now - self.last_scan_at < 0.2:
            return
        if self.laser_in_base is None:
            try:
                self.laser_in_base = tf_to_xyyaw(
                    self.tf.lookup_transform('base_link', scan.header.frame_id, Time()))
            except TransformException:
                return
        odom = self.odom_at(scan.header.stamp)
        if odom is None:
            return
        lx, ly, lyaw = self.laser_in_base
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, SCAN_MAX_RANGE))
        r, a = r[ok], a[ok] + lyaw
        if len(r) < 30:
            return
        pts = np.column_stack([lx + r * np.cos(a), ly + r * np.sin(a)])
        self.scan_base, self.scan_odom = pts[:: max(1, len(pts) // SCAN_POINTS)], odom
        self.last_scan_at = now

    # ---------- the position ----------
    def robot_pose(self):
        odom = self.odom_at()
        return compose(self.T, odom) if (self.T is not None and odom is not None) else None

    def set_pose_at_scan(self, pose, odom_at_scan):
        """Make the robot's map pose at that scan equal `pose` (keeps following the wheels afterwards)."""
        with self.lock:
            self.T = compose(pose, inverse(odom_at_scan))
            self.last_fix_odom = odom_at_scan   # correction budget counts wheel travel from here

    def publish_tf(self):
        if self.T is None:
            return
        t = TransformStamped()
        # post-dated a little, as AMCL does, so lookups at "now" never fail for being slightly ahead
        t.header.stamp = (self.get_clock().now() + RclDuration(seconds=0.1)).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        t.transform.translation.x, t.transform.translation.y = self.T[0], self.T[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.T[2] / 2), math.cos(self.T[2] / 2)
        self.tf_pub.sendTransform(t)

    def save_last_pose(self):
        p = self.robot_pose()
        if p and self.locked and not self.lost and not self.working:
            self.write_json('lastpose', {'x': p[0], 'y': p[1], 'yaw': p[2]})

    # ---------- Track: wheels move it, the LiDAR gently corrects it ----------
    def track(self):
        pts, odom = self.scan_base, self.scan_odom
        if self.matcher is None or self.T is None or pts is None:
            return
        pred = compose(self.T, odom)
        self.match = self.matcher.score(*pred, pts)
        c, s = math.cos(pred[2]), math.sin(pred[2])
        self.scan_pts = np.round(np.column_stack([pred[0] + c * pts[:, 0] - s * pts[:, 1],
                                                  pred[1] + s * pts[:, 0] + c * pts[:, 1]]), 3).tolist()
        if self.working or self.seeding:
            return
        prev, self.prev_track_odom = self.prev_track_odom, odom
        if prev is not None and abs(wrap(odom[2] - prev[2])) > TURN_SKIP_RAD:
            return            # turning fast: smeared scan, so neither correct nor count it as "walls don't match"
        r = self.matcher.search(pts, pred, lin=0.15, ang=math.radians(6),
                                lin_step=0.05, ang_step=math.radians(2))
        if r is not None:
            bx, by, bt, score, _ = r
            dx, dy, dt = bx - pred[0], by - pred[1], wrap(bt - pred[2])
            big = math.hypot(dx, dy) > DEADBAND_M or abs(dt) > DEADBAND_RAD
            if self.lost and score >= CONFIDENT:
                self.set_pose_at_scan((bx, by, bt), odom)          # walls fit well again: re-lock fully
                self.lost, self.locked, self.bad_since, self.busy = False, True, None, ''
                self.match = score
                self.get_logger().info(f'Re-locked (match {score:.2f})')
                return
            # Parked robot: scan noise is not new information, so only a clearly better fit may move it.
            lf = self.last_fix_odom
            moved = lf is None or math.hypot(odom[0] - lf[0], odom[1] - lf[1]) > 0.01 \
                or abs(wrap(odom[2] - lf[2])) > DEADBAND_RAD
            gain = 0.02 if moved else 0.10
            if big and score >= TRACK_MIN and score > self.match + gain:
                # move halfway toward the better fit, but never more than the wheels could have drifted
                travel = 0.0 if lf is None else math.hypot(odom[0] - lf[0], odom[1] - lf[1])
                turned = 0.0 if lf is None else abs(wrap(odom[2] - lf[2]))
                max_m = BUDGET_FRAC * travel + BUDGET_M_PER_RAD * turned
                max_r = BUDGET_TURN_FRAC * turned + BUDGET_RAD_PER_M * travel
                cx, cy, ct = dx / 2, dy / 2, dt / 2
                k = min(1.0, max_m / max(math.hypot(cx, cy), 1e-9))
                cx, cy, ct = cx * k, cy * k, max(-max_r, min(max_r, ct))
                new = (pred[0] + cx, pred[1] + cy, pred[2] + ct)
                tiny = math.hypot(cx, cy) < 0.002 and abs(ct) < math.radians(0.1)
                if not tiny and self.matcher.line_clear(pred, new):   # never move the robot through a wall
                    self.set_pose_at_scan(new, odom)
                    self.last_fix_odom = odom
                    if math.hypot(cx, cy) > 0.03:
                        self.record('correction', pts, odom, new, score, f'from {pred[0]:.2f},{pred[1]:.2f}')
        if not self.locked:
            return
        now = time.monotonic()
        if self.match >= LOST_BELOW:
            self.bad_since = None
        elif self.bad_since is None:
            self.bad_since = now
        elif now - self.bad_since > LOST_AFTER_S and not self.lost:
            self.lost = True
            self.busy = "Lost: the walls stopped matching. Still following the wheels - tap 'Set position'."
            self.record('lost', pts, odom, pred, self.match)
            self.get_logger().warn('Lost: walls have not matched for %.0f s' % LOST_AFTER_S)

    def record(self, kind, pts, odom, pose, score, note=''):
        """Save what the localization saw and decided, so real failures can be replayed offline."""
        try:
            if DEBUG_LOG.exists() and DEBUG_LOG.stat().st_size > 5_000_000:
                DEBUG_LOG.replace(DEBUG_LOG.with_suffix('.old'))
            line = {'t': time.time(), 'map': self.map_name, 'kind': kind, 'note': note,
                    'score': None if score is None else round(float(score), 3),
                    'pose': None if pose is None else [round(float(v), 4) for v in pose],
                    'odom': None if odom is None else [round(float(v), 4) for v in odom],
                    'scan': None if pts is None else np.round(pts, 3).tolist()}
            with DEBUG_LOG.open('a') as f:
                f.write(json.dumps(line) + '\n')
        except OSError:
            pass

    def fresh_scan(self, timeout=3.0):
        """Wait for a scan newer than now, return (points, odom pose at that scan)."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if self.last_scan_at > start and self.scan_base is not None:
                return self.scan_base, self.scan_odom
            time.sleep(0.05)
        return None, None

    # ---------- Lock: Set position / Find myself / startup ----------
    def _locate(self, center, label):
        """Snap to the best scan fit (around center, or the whole map if None) and lock there."""
        if self.matcher is None:
            self.busy = 'No map loaded yet.'
            return False
        pts, odom = self.fresh_scan()
        if pts is None:
            self.busy = 'No LiDAR scan. Is the LiDAR running?'
            return False
        self.cancel()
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
        self.record(f'{label} (mark {center})', pts, odom, None if r is None else r[:3],
                    None if r is None else r[3], 'rejected' if (r is None or r[3] < MATCH_MIN) else note)
        if r is None or r[3] < MATCH_MIN:
            self.busy = (f'{label}: the walls do not fit well there '
                         f'({(r[3] if r else 0) * 100:.0f}%). Try again, marking closer to the real spot.')
            return False
        x, y, t, score, runner = r
        self.set_pose_at_scan((x, y, t), odom)
        self.locked, self.lost, self.bad_since, self.match = True, False, None, score
        self.ambiguous = runner / score > AMBIGUOUS_RATIO
        self.busy = note + (f'Locked ({score * 100:.0f}% match), but another spot looks similar. Tap Verify.'
                            if self.ambiguous else '')
        return True

    def set_position(self, x, y, yaw):
        self._run_exclusive(lambda: self._locate((x, y, yaw), 'Set position'), 'Snapping to the walls...')

    def find_myself(self):
        self._run_exclusive(lambda: self._locate(None, 'Find myself'), 'Searching the whole map...')

    def _run_exclusive(self, job, msg):
        if self.working:
            return
        self.working = True
        self.busy = msg
        try:
            job()
        finally:
            self.working = False

    def seed_and_check(self):
        """Start from the last known pose of this map, then snap to the walls near it."""
        self.seeding = True
        self.locked, self.lost, self.bad_since = False, False, None
        self.busy = 'Starting: waiting for odometry and LiDAR...'
        p = self.read_json('lastpose', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
        pts, odom = self.fresh_scan(timeout=30.0)
        self.seeding = False
        if pts is None:
            self.busy = 'No LiDAR scan or odometry. Check the LiDAR and motor bridge logs.'
            return
        self.set_pose_at_scan((p['x'], p['y'], p['yaw']), odom)   # rough start so Nav2 has a map frame
        if not self._locate((p['x'], p['y'], p['yaw']), 'Start') and not self.working:
            self.busy = "Not locked yet: tap 'Set position' and mark where the robot is (or 'Find myself')."

    # ---------- Verify: small moves, re-checking the fit after each ----------
    def _act(self, client, goal, timeout):
        if not client.wait_for_server(timeout_sec=3.0):
            return False
        handle = self._wait(client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return False
        res = self._wait(handle.get_result_async(), timeout)
        return res is not None and res.status == 4

    def _move(self, kind, amount):
        if kind == 'turn':
            g = Spin.Goal()
            g.target_yaw = float(amount)
            g.time_allowance = Duration(sec=15)
            return self._act(self.spin_client, g, 20.0)
        g = (DriveOnHeading if kind == 'forward' else BackUp).Goal()
        g.target.x = float(amount)
        g.speed = VERIFY_SPEED
        g.time_allowance = Duration(sec=10)
        return self._act(self.drive_client if kind == 'forward' else self.backup_client, g, 15.0)

    def verify(self):
        def job():
            if self.matcher is None or self.T is None or not self.locked:
                self.busy = "Set the position first, then Verify."
                return
            worst = 1.0
            for i, (kind, amount) in enumerate(VERIFY_STEPS, 1):
                self.busy = f'Verify {i}/{len(VERIFY_STEPS)}: {kind}...'
                if not self._move(kind, amount):
                    self.busy = f'Verify stopped: could not {kind} (blocked?). Give it more space.'
                    return
                time.sleep(0.5)                   # let the robot settle before judging the scan
                pts, odom = self.fresh_scan()
                if pts is None:
                    self.busy = 'Verify stopped: no LiDAR scan.'
                    return
                pred = compose(self.T, odom)
                r = self.matcher.search(pts, pred, lin=0.3, ang=math.radians(15),
                                        lin_step=0.05, ang_step=math.radians(3))
                if r is None or r[3] < MATCH_MIN:
                    self.locked = False
                    self.busy = ("Walls stopped lining up after moving: the position was wrong. "
                                 "Use Set position or Find myself.")
                    return
                self.set_pose_at_scan(r[:3], odom)
                worst = min(worst, r[3])
            self.ambiguous = False
            self.busy = f'Verified: walls stayed lined up after every move (worst {worst * 100:.0f}%).'
        self._run_exclusive(job, 'Verify: starting...')

    @staticmethod
    def _wait(fut, timeout):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    # ---------- navigation ----------
    def goto(self, x, y):
        if self.working or self.seeding:
            return 'Busy working out the position, wait a moment.'
        if not self.locked or self.lost:
            return "Position not locked. Tap 'Set position' first."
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
        self.nav_state = f'driving to ({x:.2f}, {y:.2f})'
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self._on_ack(f, seq))
        return 'ok'

    def _on_ack(self, fut, seq):
        if seq != self.goal_seq:
            return
        handle = fut.result()
        if not handle.accepted:
            self.nav_state = 'goal rejected'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, seq))

    def _on_result(self, fut, seq):
        if seq != self.goal_seq:
            return  # replaced by a newer goal
        status = fut.result().status
        self.nav_state = {4: 'arrived', 5: 'stopped', 6: 'could not reach goal'}.get(status, f'status {status}')
        self.goal_handle, self.goal_xy = None, None

    def cancel(self):
        self.goal_seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle, self.goal_xy = None, None
        self.nav_state = 'stopped'

    def load_map(self, name):
        if name not in self.list_maps():
            return 'No such map.'
        if not self.load_map_cli.wait_for_service(timeout_sec=15.0):
            return 'map_server is not running.'
        self.cancel()
        req = LoadMap.Request()
        req.map_url = str(MAPS / f'{name}.yaml')
        res = self._wait(self.load_map_cli.call_async(req), 10.0)
        if res is None or res.result != LoadMap.Response.RESULT_SUCCESS:
            return 'Could not load that map.'
        self.map_name = name
        (MAPS / 'current.txt').write_text(name)
        threading.Thread(target=self.seed_and_check, daemon=True).start()
        return 'ok'

    # ---------- what the page shows ----------
    def state(self):
        return {
            'map': self.map_name, 'maps': self.list_maps(), 'map_version': self.map_version,
            'pose': self.robot_pose(), 'locked': self.locked and not self.lost, 'lost': self.lost,
            'working': self.working or self.seeding, 'match': self.match, 'ambiguous': self.ambiguous,
            'busy': self.busy, 'nav': self.nav_state, 'goal': self.goal_xy,
            'scan': self.scan_pts, 'places': self.read_json('places', {}),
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
            elif self.path in ('/api/set_pose', '/api/find_myself', '/api/verify'):
                if node.working or node.seeding:
                    msg = busy_msg
                elif self.path == '/api/set_pose':
                    background(node.set_position, float(body['x']), float(body['y']), float(body['yaw']))
                    msg = 'ok'
                else:
                    background(node.find_myself if self.path == '/api/find_myself' else node.verify)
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


PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot</title>
<style>
 body{font-family:system-ui,sans-serif;margin:0;background:#f4f4f4;color:#222}
 header{padding:10px 12px;background:#fff;border-bottom:1px solid #ddd;display:flex;gap:8px;align-items:center;flex-wrap:wrap}
 select,button,input{font-size:16px;padding:8px 12px;border-radius:8px;border:1px solid #bbb;background:#fff}
 button.primary{background:#1565c0;color:#fff;border-color:#1565c0}
 button.danger{background:#c62828;color:#fff;border-color:#c62828}
 button.on{background:#ff9800;color:#fff;border-color:#ff9800}
 #status{padding:8px 12px;font-size:15px}
 .ok{color:#2e7d32}.bad{color:#c62828}.warn{color:#e65100}
 #wrap{padding:0 8px}canvas{display:block;margin:0 auto;background:#cdcdcd;border-radius:8px;touch-action:manipulation}
 @media (max-width:600px){header{gap:4px;padding:6px}select,button,input{font-size:14px;padding:6px 8px}#status{font-size:13px;padding:6px}}
 #tapbar,#places{padding:8px 12px;display:flex;gap:8px;flex-wrap:wrap;align-items:center}
 .place{display:flex;gap:2px}
</style></head><body>
<header>
 <label for="maps">Map</label><select id="maps"></select><button id="load">Load</button>
 <button id="setpos">Set position</button><button id="find">Find myself</button><button id="verify">Verify</button>
 <button class="danger" id="stop">Stop</button>
</header>
<div id="status" role="status" aria-live="polite">Connecting...</div>
<div id="wrap"><canvas id="c" aria-label="Map. Tap a spot to choose where to go."></canvas></div>
<div id="tapbar" hidden><span id="tapinfo"></span>
 <button class="primary" id="go">Go here</button>
 <input id="pname" placeholder="Place name" aria-label="Place name"><button id="save">Save place</button></div>
<div id="places"></div>
<script>
const c=document.getElementById('c'),ctx=c.getContext('2d');
let M=null,S=null,mapV=-1,tap=null,img=null,mode='go',setXY=null,hover=null;
// robot outline in metres from base_link (rear axle centre): matches the URDF/Nav2 footprint
const CAR={back:-0.08,front:0.24,half:0.1365,wheelY:0.1196,wheelR:0.034,wheelW:0.025,lidarX:0.146,lidarR:0.035};
const $=id=>document.getElementById(id);
async function post(url,body){const r=await fetch(url,{method:'POST',body:JSON.stringify(body||{})});
 const j=await r.json();if(j.msg!=='ok')alert(j.msg);return j;}
function w2p(x,y){const k=c.width/M.w;return[(x-M.ox)/M.res*k,(M.h-(y-M.oy)/M.res)*k];}
function p2w(px,py){const k=c.width/M.w;return[M.ox+px/k*M.res,M.oy+(M.h-py/k)*M.res];}
async function loadMap(){const m=await (await fetch('/api/map')).json();if(!m)return;M=m;
 const raw=atob(m.cells),off=document.createElement('canvas');off.width=m.w;off.height=m.h;
 const o=off.getContext('2d'),id=o.createImageData(m.w,m.h);const col=[[255,255,255],[20,20,20],[205,205,205]];
 for(let r=0;r<m.h;r++)for(let q=0;q<m.w;q++){const v=raw.charCodeAt(r*m.w+q),i=((m.h-1-r)*m.w+q)*4;
  id.data[i]=col[v][0];id.data[i+1]=col[v][1];id.data[i+2]=col[v][2];id.data[i+3]=255;}
 o.putImageData(id,0,0);img=off;resize();}
function resize(){if(!M)return;const wrapW=c.parentElement.clientWidth-16;
 const top=c.getBoundingClientRect().top+scrollY,availH=Math.max(220,innerHeight-top-90); // leave room for the buttons below
 const sc=Math.min(wrapW/M.w,availH/M.h),cw=Math.floor(M.w*sc),ch=Math.floor(M.h*sc);
 if(c.style.width===cw+'px'&&c.style.height===ch+'px')return;
 c.style.width=cw+'px';c.style.height=ch+'px';c.width=Math.round(cw*devicePixelRatio);c.height=Math.round(ch*devicePixelRatio);draw();}
function car(x,y,t,body,alpha){ // robot drawn to scale at map pose; enlarged only if it would be too small to see
 const k=c.width/M.w/M.res,g=Math.max(1,30*devicePixelRatio/((CAR.front-CAR.back)*k)),co=Math.cos(t),si=Math.sin(t);
 const P=(a,b)=>w2p(x+g*(co*a-si*b),y+g*(si*a+co*b));
 const poly=(pts,fill,stroke)=>{ctx.beginPath();pts.forEach(([a,b],i)=>{const[u,v]=P(a,b);i?ctx.lineTo(u,v):ctx.moveTo(u,v);});
  ctx.closePath();ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=Math.max(1.5,devicePixelRatio);ctx.stroke();}};
 const B=CAR.back,F=CAR.front,H=CAR.half,wy=CAR.wheelY,ww=CAR.wheelW/2,wr=CAR.wheelR;
 ctx.save();ctx.globalAlpha=alpha;
 poly([[B,-H],[F,-H],[F,H],[B,H]],body,'#0d1b2a');                         // body
 poly([[F-0.035,-H],[F,-H],[F,H],[F-0.035,H]],'#ffb300');                  // front bumper (yellow)
 for(const sy of[-1,1])poly([[-wr,sy*(wy-ww)],[wr,sy*(wy-ww)],[wr,sy*(wy+ww)],[-wr,sy*(wy+ww)]],'#111'); // wheels
 poly([[0.105,0],[0.0,-0.065],[0.0,0.065]],'#fff');                       // arrow pointing forward
 const[lu,lv]=P(CAR.lidarX,0);ctx.beginPath();ctx.arc(lu,lv,CAR.lidarR*g*k,0,7);ctx.fillStyle='#263238';ctx.fill(); // LiDAR
 ctx.restore();}
function dot(x,y,r,color){const[p,q]=w2p(x,y);ctx.fillStyle=color;ctx.beginPath();ctx.arc(p,q,r,0,7);ctx.fill();}
function draw(){if(!M||!img)return;ctx.imageSmoothingEnabled=false;ctx.drawImage(img,0,0,c.width,c.height);
 const s=c.width/600;if(!S)return;
 for(const[x,y]of S.scan)dot(x,y,2*s+1,'#e53935');
 for(const[n,p]of Object.entries(S.places)){dot(p.x,p.y,7*s+3,'#2e7d32');const[a,b]=w2p(p.x,p.y);
  ctx.fillStyle='#1b5e20';ctx.font=`${14*s+8}px sans-serif`;ctx.fillText(n,a+10*s+4,b);}
 if(S.goal)dot(S.goal[0],S.goal[1],8*s+3,'#1565c0');
 if(tap&&mode==='go')dot(tap[0],tap[1],7*s+3,'#ff9800');
 if(S.pose){const[x,y,t]=S.pose;car(x,y,t,S.locked?'#1e88e5':'#9e9e9e',1);}
 if(setXY){if(hover)car(setXY[0],setXY[1],Math.atan2(hover[1]-setXY[1],hover[0]-setXY[0]),'#8e24aa',0.85);
  else dot(setXY[0],setXY[1],10*s+4,'#ff9800');}}
function setMode(m){mode=m;setXY=null;hover=null;$('setpos').className=m==='go'?'':'on';$('tapbar').hidden=true;renderUI();draw();}
function renderUI(){if(!S)return;const sel=$('maps');if(sel.options.length!==S.maps.length||sel.dataset.cur!==S.map){
  sel.innerHTML=S.maps.map(n=>`<option ${n===S.map?'selected':''}>${n}</option>`).join('');sel.dataset.cur=S.map;}
 let loc,cls;
 if(mode==='set1'){loc='Tap where the robot is on the map';cls='warn';}
 else if(mode==='set2'){loc='Now tap the direction the robot faces';cls='warn';}
 else if(S.busy){loc=S.busy;cls=S.working?'warn':(S.locked?'ok':'bad');}
 else if(S.locked){loc='\u{1F512} Locked';cls='ok';}
 else if(S.lost){loc="Lost - tap 'Set position'";cls='bad';}
 else{loc="Not locked yet - tap 'Set position'";cls='bad';}
 const m=S.match==null?'':` &nbsp; <b>Walls matched:</b> ${Math.round(S.match*100)}%`;
 $('status').innerHTML=`<b>Map:</b> ${S.map} &nbsp; <span class="${cls}">${loc}</span>${m}<br><b>Robot:</b> ${S.nav}`;
 const names=Object.keys(S.places),key=names.join('|');if($('places').dataset.k!==key){$('places').dataset.k=key;
  $('places').innerHTML=names.length?'<b>Places:</b> ':'<i>No saved places yet: tap the map, type a name, Save place.</i>';
  for(const n of names){const d=document.createElement('span');d.className='place';
   const g=document.createElement('button');g.className='primary';g.textContent='Go: '+n;g.onclick=()=>post('/api/goto',{place:n});
   const x=document.createElement('button');x.textContent='x';x.setAttribute('aria-label','Delete '+n);
   x.onclick=()=>confirm('Delete '+n+'?')&&post('/api/delete_place',{name:n});d.append(g,x);$('places').append(d);}}}
async function poll(){try{S=await (await fetch('/api/state')).json();
  if(S.map_version!==mapV){mapV=S.map_version;await loadMap();}renderUI();resize();draw();}
 catch(e){$('status').textContent='Lost connection to robot...';}setTimeout(poll,500);}
function evtWorld(e){const r=c.getBoundingClientRect(),k=c.width/r.width;return p2w((e.clientX-r.left)*k,(e.clientY-r.top)*k);}
c.onpointermove=e=>{if(mode==='set2'&&M){hover=evtWorld(e);draw();}};  // ghost car turns to follow the pointer
c.onclick=e=>{if(!M)return;const w=evtWorld(e);
 if(mode==='set1'){setXY=w;mode='set2';renderUI();draw();return;}
 if(mode==='set2'){const yaw=Math.atan2(w[1]-setXY[1],w[0]-setXY[0]);post('/api/set_pose',{x:setXY[0],y:setXY[1],yaw:yaw});setMode('go');return;}
 tap=w;$('tapbar').hidden=false;$('tapinfo').textContent=`(${tap[0].toFixed(2)}, ${tap[1].toFixed(2)})`;draw();};
$('go').onclick=()=>tap&&post('/api/goto',{x:tap[0],y:tap[1]});
$('save').onclick=()=>tap&&post('/api/place',{name:$('pname').value,x:tap[0],y:tap[1]}).then(()=>{$('pname').value='';});
$('setpos').onclick=()=>setMode(mode==='go'?'set1':'go');
$('stop').onclick=()=>{setMode('go');post('/api/stop');};$('find').onclick=()=>post('/api/find_myself');
$('verify').onclick=()=>confirm('The robot will drive 20 cm forward and back and turn 90 degrees. Clear space around it?')&&post('/api/verify');
$('load').onclick=()=>{const n=$('maps').value;if(n!==S.map&&confirm('Switch to map "'+n+'"?')){tap=null;post('/api/load_map',{name:n});}};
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
