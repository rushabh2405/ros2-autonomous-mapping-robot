#!/usr/bin/env python3
"""One ROS 2 Jazzy explorer: frontier navigation + short-range boundary coverage.

Default is preview mode. Supervised navigation requires:
    ros2 run motor_bridge explorer_node --ros-args -p enable_navigation:=true

No /cmd_vel publishers. All driving is handled by Nav2.
"""
from collections import deque
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Exact robot footprint is enforced separately by Nav2's costmaps.
FREE_MAX = 20
WALL_MIN = 65
MIN_GOAL_TRAVEL_M = 0.55
PASSAGE_CLEARANCE_M = 0.14         # From WALLS only: ~robot half-width; 40cm gaps (8 cells) stay passable
GOAL_CLEARANCE_M = 0.30            # From walls: footprint swing radius 0.276m + margin (turn in place)
GOAL_UNKNOWN_CLEARANCE_M = 0.15    # From unknown: unknown is not an obstacle, just unseen
FRONTIER_MIN_M = 0.25
FRONTIER_MAX_M = 1.00
FRONTIER_GROUP_MIN = 5
VERIFY_WALL_M = 1.50
VIEWPOINT_MIN_WALL_M = 0.95
VIEWPOINT_MAX_WALL_M = 1.45
LOCAL_WALL_M = 2.5                 # While frontiers remain, only check walls of the room we're in
EARLY_SWITCH_M = 0.40              # Send next goal this far before arrival: no stop-and-go
GOAL_TIMEOUT_S = 45.0
STALL_TIMEOUT_S = 12.0
SLAM_JUMP_THRESH_M = 0.35
MAX_FAILURES_IN_ROW = 6
PAUSE_S = 20.0
TICK_S = 0.5                       # cheap monitor tick; choose() only runs when a new goal is needed


class Explorer(Node):

    def __init__(self):
        super().__init__('house_explorer')
        self.declare_parameter('enable_navigation', False)
        self.enabled = bool(self.get_parameter('enable_navigation').value)

        q = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, q)
        self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, '/exploration/markers', 10
        )
        self.pose_pub = self.create_publisher(
            PoseStamped, '/exploration/goal_preview', 10
        )

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.map_msg = None
        self.last_map_at = 0.0
        self.last_scan_at = 0.0

        self.goal_handle = None
        self.goal = None
        self.goal_started = 0.0
        self.last_progress = 0.0
        self.last_progress_pose = None
        self.last_tf_xy = None
        self.best_remaining = float('inf')
        self.cancel_sent = False
        self.cancel_is_slam_jump = False

        self.failures = []          # (world x, world y, monotonic expiry)
        self.visited = []           # successful viewpoint positions
        self.wall_verified = set()  # approx 20cm world bins observed <= 1.5m
        self.last_log = None
        self.failure_streak = 0
        self.paused_until = 0.0
        self.next_search_at = 0.0  # idle back-off when nothing is left to explore
        self.empty_searches = 0
        self.completed = False
        self.pending_acks = set()
        self.goal_seq = 0           # ignores callbacks from goals we already replaced
        self.seen_far = False
        self.switch_tried = False

        self.create_timer(TICK_S, self.tick)
        self.get_logger().warn(
            'AUTONOMOUS MODE ENABLED: supervise robot.'
            if self.enabled
            else 'PREVIEW ONLY: no navigation goals will be sent.'
        )

    def report(self, msg):
        if msg != self.last_log:
            self.get_logger().info(msg)
            self.last_log = msg

    def map_callback(self, msg):
        self.map_msg = msg
        self.last_map_at = time.monotonic()

    @staticmethod
    def bin_at(x, y):
        return round(x / 0.2), round(y / 0.2)

    def scan_callback(self, scan):
        # Sample a scan at most once per second to keep Pi 4 CPU low.
        now = time.monotonic()
        if now - self.last_scan_at < 1.0:
            return
        self.last_scan_at = now
        if not self.map_msg:
            return
        try:
            t = self.tf.lookup_transform('map', scan.header.frame_id, Time())
        except TransformException:
            return
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        px, py = t.transform.translation.x, t.transform.translation.y
        step = max(1, len(scan.ranges) // 120)
        for i in range(0, len(scan.ranges), step):
            r = scan.ranges[i]
            if not math.isfinite(r) or r < max(0.15, scan.range_min):
                continue
            # Only a real laser hit within 1.5m verifies the wall section.
            if r <= VERIFY_WALL_M and r < scan.range_max - 0.05:
                angle = yaw + scan.angle_min + i * scan.angle_increment
                wx = px + r * math.cos(angle)
                wy = py + r * math.sin(angle)
                self.wall_verified.add(self.bin_at(wx, wy))

    @staticmethod
    def yaw(info):
        q = info.origin.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @classmethod
    def cell_to_world(cls, x, y, info):
        a = cls.yaw(info)
        dx, dy = (x + 0.5) * info.resolution, (y + 0.5) * info.resolution
        return (
            info.origin.position.x + dx * math.cos(a) - dy * math.sin(a),
            info.origin.position.y + dx * math.sin(a) + dy * math.cos(a),
        )

    @classmethod
    def world_to_cell(cls, wx, wy, info):
        a = cls.yaw(info)
        dx, dy = wx - info.origin.position.x, wy - info.origin.position.y
        return (
            math.floor((dx * math.cos(a) + dy * math.sin(a)) / info.resolution),
            math.floor((-dx * math.sin(a) + dy * math.cos(a)) / info.resolution),
        )

    @staticmethod
    def dilate(mask, radius):
        """Cells within `radius` cells of any True cell in mask."""
        h, w = mask.shape
        p = np.pad(mask, radius)
        out = np.zeros_like(mask)
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if dx * dx + dy * dy <= radius * radius:
                    out |= p[radius + dy : radius + dy + h, radius + dx : radius + dx + w]
        return out

    @staticmethod
    def speckles(free, unknown):
        """Unknown cells mostly surrounded by free: gaps between far-away LiDAR rays."""
        h, w = free.shape
        p = np.pad(free, 1).astype(np.uint8)
        n = sum(p[1 + dy : 1 + dy + h, 1 + dx : 1 + dx + w]
                for dy in (-1, 0, 1) for dx in (-1, 0, 1)) - free
        return unknown & (n >= 5)

    @staticmethod
    def has_line_of_sight(x0, y0, x1, y1, grid):
        """Checks that all intermediate cells between (x0, y0) and (x1, y1) are non-wall."""
        dx = x1 - x0
        dy = y1 - y0
        steps = max(abs(dx), abs(dy))
        if steps <= 1:
            return True
        for s in range(1, steps):
            cx = int(round(x0 + dx * (s / steps)))
            cy = int(round(y0 + dy * (s / steps)))
            val = grid[cy, cx]
            if val >= WALL_MIN or val == -1:
                return False
        return True

    @staticmethod
    def distance_map(sources, allowed, max_depth=None):
        h, w = allowed.shape
        dist = np.full((h, w), -1, dtype=np.int32)
        q = deque()
        for x, y in sources:
            if 0 <= x < w and 0 <= y < h and allowed[y, x] and dist[y, x] < 0:
                dist[y, x] = 0
                q.append((x, y))
        while q:
            x, y = q.popleft()
            if max_depth is not None and dist[y, x] >= max_depth:
                continue
            for nx, ny in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if 0 <= nx < w and 0 <= ny < h and allowed[ny, nx] and dist[ny, nx] < 0:
                    dist[ny, nx] = dist[y, x] + 1
                    q.append((nx, ny))
        return dist

    @staticmethod
    def frontier_groups(free, unknown):
        touching = np.zeros_like(free)
        touching[1:, :] |= unknown[:-1, :]
        touching[:-1, :] |= unknown[1:, :]
        touching[:, 1:] |= unknown[:, :-1]
        touching[:, :-1] |= unknown[:, 1:]
        border = free & touching
        seen = np.zeros_like(border)
        h, w = border.shape
        groups = []
        for sy, sx in np.argwhere(border):
            if seen[sy, sx]:
                continue
            q = deque([(int(sx), int(sy))])
            seen[sy, sx] = True
            group = []
            while q:
                x, y = q.popleft()
                group.append((x, y))
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < w and 0 <= ny < h and border[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((nx, ny))
            if len(group) >= FRONTIER_GROUP_MIN:
                groups.append(group)
        return groups

    def choose(self, rx, ry):
        msg = self.map_msg
        info = msg.info
        if info.width <= 0 or info.height <= 0 or len(msg.data) != info.width * info.height:
            return None, [], 0

        grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        free = (grid >= 0) & (grid <= FREE_MAX)
        wall = grid >= WALL_MIN
        unknown = grid == -1
        speck = self.speckles(free, unknown)
        unknown &= ~speck

        def cells(m):
            return max(1, math.ceil(m / info.resolution))

        # Only walls block passage; speckled doorways seen from afar stay open.
        passage_safe = (free | speck) & ~self.dilate(wall, cells(PASSAGE_CLEARANCE_M))
        goal_safe = (
            free
            & ~self.dilate(wall, cells(GOAL_CLEARANCE_M))
            & ~self.dilate(unknown, cells(GOAL_UNKNOWN_CLEARANCE_M))
        )

        cx, cy = self.world_to_cell(rx, ry, info)
        near = []
        r = max(1, math.ceil(0.35 / info.resolution))
        for y in range(max(0, cy - r), min(info.height, cy + r + 1)):
            for x in range(max(0, cx - r), min(info.width, cx + r + 1)):
                if passage_safe[y, x]:
                    near.append((x, y))
        if not near:
            self.report('No safe known-free cell near robot. Check SLAM map/footprint.')
            return None, [], 0

        start = min(near, key=lambda pt: (pt[0] - cx) ** 2 + (pt[1] - cy) ** 2)
        reachable = self.distance_map([start], passage_safe)
        groups = self.frontier_groups(free, unknown)
        self.failures = [f for f in self.failures if f[2] > time.monotonic()]

        candidates = []

        # Priority 1: Frontier destinations offset into Nav2-safe free space
        max_cells = math.ceil(FRONTIER_MAX_M / info.resolution)
        for group in groups:
            stride = max(1, len(group) // 8)
            for fx, fy in group[::stride]:
                for gy in range(max(0, fy - max_cells), min(info.height, fy + max_cells + 1), 3):
                    for gx in range(max(0, fx - max_cells), min(info.width, fx + max_cells + 1), 3):
                        if reachable[gy, gx] < 0 or not goal_safe[gy, gx]:
                            continue
                        d = math.hypot(gx - fx, gy - fy) * info.resolution
                        if not FRONTIER_MIN_M <= d <= FRONTIER_MAX_M:
                            continue
                        wx, wy = self.cell_to_world(gx, gy, info)
                        if math.hypot(wx - rx, wy - ry) < MIN_GOAL_TRAVEL_M:
                            continue
                        if any(math.hypot(wx - x, wy - y) < 0.48 for x, y, _ in self.failures):
                            continue
                        if any(math.hypot(wx - x, wy - y) < 0.45 for x, y in self.visited):
                            continue
                        path = reachable[gy, gx] * info.resolution
                        # Mostly nearest-first (finishes this room), small bonus for big openings.
                        score = path + 0.5 * d - 0.01 * min(60, len(group))
                        candidates.append((score, wx, wy, fx, fy, 'frontier'))

        # Close-range wall verification (0.95 - 1.45m, clear line of sight).
        # While frontiers remain, only nearby walls compete with them, so the
        # current room's edges/corners get inspected before driving elsewhere.
        wall_points = np.argwhere(wall)
        if candidates:
            lim = LOCAL_WALL_M / info.resolution
            near_mask = np.hypot(wall_points[:, 1] - cx, wall_points[:, 0] - cy) <= lim
            wall_points = wall_points[near_mask]
        radius = math.ceil(VIEWPOINT_MAX_WALL_M / info.resolution)
        for wy_cell, wx_cell in wall_points[:: max(1, len(wall_points) // 200)]:
            ww_x, ww_y = self.cell_to_world(int(wx_cell), int(wy_cell), info)
            if self.bin_at(ww_x, ww_y) in self.wall_verified:
                continue
            for gy in range(max(0, wy_cell - radius), min(info.height, wy_cell + radius + 1), 5):
                for gx in range(max(0, wx_cell - radius), min(info.width, wx_cell + radius + 1), 5):
                    if reachable[gy, gx] < 0 or not goal_safe[gy, gx]:
                        continue
                    d = math.hypot(gx - wx_cell, gy - wy_cell) * info.resolution
                    if not VIEWPOINT_MIN_WALL_M <= d <= VIEWPOINT_MAX_WALL_M:
                        continue
                    if not self.has_line_of_sight(gx, gy, int(wx_cell), int(wy_cell), grid):
                        continue
                    wx, wy = self.cell_to_world(gx, gy, info)
                    if math.hypot(wx - rx, wy - ry) < MIN_GOAL_TRAVEL_M:
                        continue
                    if any(math.hypot(wx - x, wy - y) < 0.55 for x, y in self.visited):
                        continue
                    if any(math.hypot(wx - x, wy - y) < 0.55 for x, y, _ in self.failures):
                        continue
                    score = reachable[gy, gx] * info.resolution + 0.35 * abs(d - 1.2) + 1.0
                    candidates.append((score, wx, wy, int(wx_cell), int(wy_cell), 'wall_view'))

        if not candidates:
            return None, groups, int(np.count_nonzero(reachable >= 0))
        return min(candidates, key=lambda g: g[0]), groups, int(np.count_nonzero(reachable >= 0))

    def markers(self, groups, candidate):
        frame = 'map'
        stamp = self.get_clock().now().to_msg()
        dots = Marker()
        dots.header.frame_id = frame
        dots.header.stamp = stamp
        dots.ns = 'frontiers'
        dots.id = 0
        dots.type = Marker.POINTS
        dots.action = Marker.ADD
        dots.pose.orientation.w = 1.0
        dots.scale.x = 0.05
        dots.scale.y = 0.05
        dots.color.r = 0.2
        dots.color.g = 1.0
        dots.color.a = 1.0
        if self.map_msg:
            for group in groups:
                for x, y in group:
                    wx, wy = self.cell_to_world(x, y, self.map_msg.info)
                    dots.points.append(Point(x=wx, y=wy, z=0.04))

        tgt = Marker()
        tgt.header.frame_id = frame
        tgt.header.stamp = stamp
        tgt.ns = 'selected_goal'
        tgt.id = 1
        tgt.type = Marker.SPHERE
        tgt.action = Marker.ADD if candidate else Marker.DELETE
        tgt.pose.orientation.w = 1.0
        tgt.scale.x = tgt.scale.y = tgt.scale.z = 0.16
        tgt.color.b = 1.0
        tgt.color.a = 1.0
        if candidate:
            _, wx, wy, _, _, _ = candidate
            tgt.pose.position.x = wx
            tgt.pose.position.y = wy
            tgt.pose.position.z = 0.08

        self.marker_pub.publish(MarkerArray(markers=[dots, tgt]))

    def tick(self):
        now = time.monotonic()
        if self.completed:
            return
        if (now - self.last_map_at > 15.0 or now - self.last_scan_at > 2.0
                or not self.nav.server_is_ready()):
            self.empty_searches = 0

        # Read current robot pose in map frame
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
            q = tf.transform.rotation
            ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        except TransformException as ex:
            self.empty_searches = 0
            self.report(f'Waiting for map->base_link TF: {ex}')
            return

        # Monitor active goal: SLAM jump, physical stall, or timeout
        if self.goal is not None:
            self.empty_searches = 0
            # 1. Check for sudden SLAM loop-closure correction
            if self.last_tf_xy is not None:
                jump = math.hypot(rx - self.last_tf_xy[0], ry - self.last_tf_xy[1])
                if jump > SLAM_JUMP_THRESH_M and not self.cancel_sent:
                    self.get_logger().info(
                        f'SLAM map correction ({jump:.2f}m). Re-evaluating goal.'
                    )
                    self.cancel_sent = True
                    self.cancel_is_slam_jump = True
                    if self.goal_handle is not None:
                        self.goal_handle.cancel_goal_async()
                    else:
                        self.finish(False, 'SLAM jump before ack', count_failure=False)
                    self.last_tf_xy = (rx, ry)
                    return
            self.last_tf_xy = (rx, ry)

            # 2. Check physical progress (translation or rotation)
            if self.last_progress_pose is None:
                self.last_progress_pose = (rx, ry, ryaw)
                self.last_progress = now
            else:
                moved = math.hypot(rx - self.last_progress_pose[0], ry - self.last_progress_pose[1])
                turned = abs(math.atan2(
                    math.sin(ryaw - self.last_progress_pose[2]),
                    math.cos(ryaw - self.last_progress_pose[2]),
                ))
                if moved > 0.08 or turned > 0.25:
                    self.last_progress_pose = (rx, ry, ryaw)
                    self.last_progress = now

            # 3. Cancel if timed out or physically stalled
            if not self.cancel_sent:
                timeout = (now - self.goal_started) > GOAL_TIMEOUT_S
                stalled = (now - self.last_progress) > STALL_TIMEOUT_S
                if timeout or stalled:
                    self.cancel_sent = True
                    self.cancel_is_slam_jump = False
                    reason = 'timed out' if timeout else 'stalled'
                    self.get_logger().warn(f'Goal {reason}. Requesting Nav2 cancellation.')
                    if self.goal_handle is not None:
                        self.goal_handle.cancel_goal_async()
                    else:
                        self.finish(False, f'Goal {reason} before Nav2 ack')
                    return

            # 4. Nearly there: hand Nav2 the next goal now (preempts, robot keeps rolling)
            if self.near_goal() and not self.switch_tried and not self.cancel_sent:
                self.switch_tried = True
                gx, gy, kind = self.goal
                self.visited.append((gx, gy))
                candidate, groups, _ = self.choose(rx, ry)
                self.markers(groups, candidate)
                if candidate is not None:
                    self.get_logger().info(f'PASSED {kind} ({gx:.2f}, {gy:.2f}); chaining next goal')
                    self.failure_streak = 0
                    self.send(candidate, now, rx, ry, ryaw)
            return

        self.last_tf_xy = (rx, ry)
        if now < self.paused_until:
            return
        if now < self.next_search_at:
            return
        if self.map_msg is None or (now - self.last_map_at) > 15.0:
            self.report('Waiting for fresh SLAM /map...')
            return

        candidate, groups, count = self.choose(rx, ry)
        self.markers(groups, candidate)
        if candidate is None:
            self.next_search_at = now + 3.0  # don't burn Pi CPU rescanning every 0.5 s
            # Do not mistake a bad map, stale sensors, or a temporary goal
            # blacklist for completion. Keep the existing retry behavior.
            eligible = (self.enabled and count > 0 and not self.failures
                        and not self.pending_acks and self.goal_handle is None
                        and now - self.last_scan_at <= 2.0
                        and self.nav.server_is_ready())
            self.empty_searches = self.empty_searches + 1 if eligible else 0
            if self.empty_searches >= 3:
                self.completed = True
                self.report('Exploration complete: no eligible targets; review map.')
            else:
                self.report(
                    f'No eligible target yet: frontiers={len(groups)}, '
                    f'reachable={count}, verified wall bins={len(self.wall_verified)}.'
                )
            return

        self.empty_searches = 0
        _, gx, gy, _, _, kind = candidate
        self.report(
            f'{kind} goal ({gx:.2f}, {gy:.2f}); frontiers={len(groups)}; '
            f'reachable={count}; verified wall bins={len(self.wall_verified)}'
        )
        self.send(candidate, now, rx, ry, ryaw)

    def near_goal(self):
        return self.seen_far and self.best_remaining < EARLY_SWITCH_M

    def send(self, candidate, now, rx, ry, ryaw):
        _, gx, gy, fx, fy, kind = candidate
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = gx
        pose.pose.position.y = gy
        target_x, target_y = self.cell_to_world(fx, fy, self.map_msg.info)
        heading = math.atan2(target_y - gy, target_x - gx)
        pose.pose.orientation.z = math.sin(heading / 2.0)
        pose.pose.orientation.w = math.cos(heading / 2.0)
        self.pose_pub.publish(pose)

        if not self.enabled:
            return
        if not self.nav.server_is_ready():
            self.report('Waiting for Nav2 NavigateToPose action server...')
            return

        self.goal = (gx, gy, kind)
        self.goal_handle = None
        self.goal_started = now
        self.last_progress = now
        self.last_progress_pose = (rx, ry, ryaw)
        self.best_remaining = float('inf')
        self.seen_far = False
        self.switch_tried = False
        self.cancel_sent = False
        self.cancel_is_slam_jump = False
        self.goal_seq += 1
        seq = self.goal_seq

        request = NavigateToPose.Goal()
        request.pose = pose
        self.pending_acks.add(seq)
        self.nav.send_goal_async(
            request, feedback_callback=lambda m: self.on_feedback(m, seq)
        ).add_done_callback(lambda f: self.on_goal_ack(f, seq))
        self.get_logger().info(f'NAVIGATING to {kind} ({gx:.2f}, {gy:.2f})')

    def on_feedback(self, msg, seq):
        if self.goal is None or seq != self.goal_seq:
            return
        try:
            remaining = msg.feedback.distance_remaining
            # distance_remaining reads 0 until a path exists; require a real reading first
            if remaining > EARLY_SWITCH_M + 0.1:
                self.seen_far = True
            if remaining < self.best_remaining - 0.08:
                self.best_remaining = remaining
                self.last_progress = time.monotonic()
        except (AttributeError, ValueError, TypeError):
            pass

    def on_goal_ack(self, future, seq):
        self.pending_acks.discard(seq)
        if seq != self.goal_seq:
            return  # superseded; Nav2 aborts it on preemption
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish(False, 'Nav2 rejected goal')
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))
        except Exception as ex:
            self.finish(False, f'Action error: {ex}')

    def on_result(self, future, seq):
        if seq != self.goal_seq:
            return  # result of a goal we already replaced
        try:
            result = future.result()
            if result.status == GoalStatus.STATUS_CANCELED and self.cancel_is_slam_jump:
                self.finish(False, 'Canceled for SLAM correction', count_failure=False)
            else:
                self.finish(
                    result.status == GoalStatus.STATUS_SUCCEEDED,
                    f'Nav2 status={result.status}',
                )
        except Exception as ex:
            self.finish(False, str(ex))

    def finish(self, success, detail, count_failure=True):
        if self.goal is None:
            return
        gx, gy, kind = self.goal
        if success:
            self.get_logger().info(f'REACHED {kind} ({gx:.2f}, {gy:.2f}): {detail}')
            self.visited.append((gx, gy))
            self.failure_streak = 0
        elif count_failure:
            self.get_logger().warn(f'FAILED {kind} ({gx:.2f}, {gy:.2f}): {detail}')
            self.failures.append((gx, gy, time.monotonic() + 180.0))
            self.failure_streak += 1
            if self.failure_streak >= MAX_FAILURES_IN_ROW:
                self.failure_streak = 0
                self.paused_until = time.monotonic() + PAUSE_S
                self.get_logger().error(
                    f'{MAX_FAILURES_IN_ROW} failed goals in a row: pausing {PAUSE_S:.0f}s '
                    '(failed spots stay blacklisted for 3 min). Check Nav2 if this repeats.'
                )
        else:
            self.get_logger().info(f'REPLANNING {kind} ({gx:.2f}, {gy:.2f}): {detail}')

        self.goal = None
        self.goal_handle = None
        self.cancel_sent = False
        self.cancel_is_slam_jump = False


def main():
    rclpy.init()
    node = Explorer()
    try:
        while rclpy.ok() and not node.completed:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        if node.goal_handle is not None:
            try:
                node.goal_handle.cancel_goal_async()
                rclpy.spin_once(node, timeout_sec=1.0)
            except Exception:
                pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if node.completed else 1


if __name__ == '__main__':
    raise SystemExit(main())

