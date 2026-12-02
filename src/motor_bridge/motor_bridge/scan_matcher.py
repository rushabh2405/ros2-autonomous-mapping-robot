"""Correlative scan matching of a 2D LiDAR scan against an occupancy-grid map (numpy only).

The map is turned into a "closeness to a wall" field (1 on a wall, fading to 0 at
FIELD_RADIUS_M). A candidate pose is scored by moving the scan points there and
averaging the field under them, so 1.0 = every point on a wall. The search tries
every position/angle in a window (exhaustive, so no local minima), then refines.

Physical sanity rules (so a good-looking fit in the wrong room is impossible):
  - the robot can only be placed in known open space, not inside walls or unexplored space;
  - a point only counts if its laser beam did not pass through a map wall on the way.
(A "never cross a wall from the user's mark" rule was tried and removed: taps often land just
outside a room or behind furniture, and it then excluded the correct pose.)
"""
import math

import numpy as np

FIELD_RADIUS_M = 0.25   # a LiDAR point this far from a wall earns no credit
AMBIGUOUS_GAP_M = 0.4   # a runner-up this far away (or AMBIGUOUS_GAP_RAD turned) is "another place"
AMBIGUOUS_GAP_RAD = math.radians(25)
MIN_WALL_GAP_CELLS = 2  # robot centre at least 2 cells (10 cm) from a wall cell
BEAM_CHECK_BEFORE_HIT_M = 0.20  # beam samples stop this short of the hit (walls on the map are thick)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class MapMatcher:

    def __init__(self, grid, res, ox, oy):
        """grid: int array [rows=y, cols=x], -1 unknown, 0..100 occupancy (ROS OccupancyGrid data)."""
        self.res, self.ox, self.oy = float(res), float(ox), float(oy)
        self.h, self.w = grid.shape
        wall = grid >= 65
        r = max(1, int(round(FIELD_RADIUS_M / self.res)))
        dist = np.full(grid.shape, r, np.float32)
        dist[wall] = 0
        cur = wall
        for d in range(1, r):   # grow walls one ring per step (8-neighbour) to get distance in cells
            p = np.pad(cur, 1)
            grown = cur.copy()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    grown |= p[1 + dy:1 + dy + self.h, 1 + dx:1 + dx + self.w]
            dist[grown & ~cur] = d
            cur = grown
        self.field = 1.0 - dist / r
        self.free = (grid >= 0) & (grid < 65)
        self.wall = wall
        self.pose_ok = self.free & (dist >= MIN_WALL_GAP_CELLS)

    def _cells(self, wx, wy):
        gx = np.floor((wx - self.ox) / self.res).astype(np.int32)
        gy = np.floor((wy - self.oy) / self.res).astype(np.int32)
        inside = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        return np.clip(gy, 0, self.h - 1), np.clip(gx, 0, self.w - 1), inside

    def scores(self, xy, thetas, pts):
        """Score every (theta, position) pair. xy: P x 2 world, thetas: A, pts: N x 2 robot frame -> A x P.

        Score = share of points sitting on a map wall whose beam did not cross a map wall first.
        """
        r = np.hypot(pts[:, 0], pts[:, 1])
        # two samples along each beam: half way, and just short of the hit (only for long enough beams)
        long_beam = r > 2 * BEAM_CHECK_BEFORE_HIT_M
        f1 = np.where(long_beam, 0.5, 0.0)
        f2 = np.where(long_beam, (r - BEAM_CHECK_BEFORE_HIT_M) / np.maximum(r, 1e-6), 0.0)
        c, s = np.cos(thetas), np.sin(thetas)
        rx = c[:, None] * pts[:, 0] - s[:, None] * pts[:, 1]
        ry = s[:, None] * pts[:, 0] + c[:, None] * pts[:, 1]
        out = np.empty((len(thetas), len(xy)), np.float32)
        for a in range(len(thetas)):
            px, py = xy[:, 0, None] + rx[a], xy[:, 1, None] + ry[a]
            gy, gx, inside = self._cells(px, py)
            v = np.where(inside, self.field[gy, gx], 0.0)
            for f in (f1, f2):
                by, bx, _ = self._cells(xy[:, 0, None] + f * rx[a], xy[:, 1, None] + f * ry[a])
                v = np.where(long_beam & self.wall[by, bx], 0.0, v)   # beam passed through a wall
            out[a] = v.mean(axis=1)
        return out

    def line_clear(self, a, b):
        """True if the straight line between two map points does not cross a wall cell."""
        t = np.linspace(0.0, 1.0, max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (self.res / 2)) + 1))
        gy, gx, inside = self._cells(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        return not np.any(inside & self.wall[gy, gx])

    def _ok_positions(self, xy):
        """Keep only candidate positions in known open space (not in walls or unexplored space)."""
        gy, gx, inside = self._cells(xy[:, 0], xy[:, 1])
        return xy[inside & self.pose_ok[gy, gx]]

    def score(self, x, y, th, pts):
        return float(self.scores(np.array([[x, y]]), np.array([th]), pts)[0, 0])

    def _window(self, x, y, lin, step):
        g = np.arange(-lin, lin + 1e-9, step)
        gx, gy = np.meshgrid(g + x, g + y)
        return np.column_stack([gx.ravel(), gy.ravel()])

    def search(self, pts, center=None, lin=1.0, ang=math.pi, lin_step=0.1, ang_step=math.radians(4)):
        """Best pose for the scan. center=(x, y, th) searches a window around it; None searches the whole map.

        Returns (x, y, th, score, runner_up): runner_up is the best score at a clearly different pose,
        so runner_up close to score means two places look alike.
        """
        if center is None:
            k = max(1, int(round(lin_step / self.res)))
            free = np.zeros_like(self.free)
            free[::k, ::k] = self.pose_ok[::k, ::k]
            rows, cols = np.nonzero(free)
            xy = np.column_stack([self.ox + (cols + 0.5) * self.res, self.oy + (rows + 0.5) * self.res])
            thetas = np.arange(-math.pi, math.pi, ang_step)
        else:
            xy = self._ok_positions(self._window(center[0], center[1], lin, lin_step))
            thetas = center[2] + np.arange(-ang, ang + 1e-9, ang_step)
        if len(xy) == 0:
            return None
        S = self.scores(xy, thetas, pts)
        a, p = np.unravel_index(int(np.argmax(S)), S.shape)
        bx, by, bt = xy[p, 0], xy[p, 1], thetas[a]
        far = (np.hypot(xy[:, 0] - bx, xy[:, 1] - by)[None, :] > AMBIGUOUS_GAP_M) | \
              (np.abs(wrap(thetas - bt))[:, None] > AMBIGUOUS_GAP_RAD)
        runner = float(S[far].max()) if far.any() else 0.0
        step, astep = lin_step, ang_step
        for _ in range(3):   # refine: halve the step around the best, three times
            step, astep = step / 2, astep / 2
            xy2 = self._ok_positions(self._window(bx, by, 2 * step, step))
            if len(xy2) == 0:
                xy2 = np.array([[bx, by]])
            th2 = bt + np.arange(-2, 3) * astep
            S2 = self.scores(xy2, th2, pts)
            a, p = np.unravel_index(int(np.argmax(S2)), S2.shape)
            bx, by, bt = xy2[p, 0], xy2[p, 1], th2[a]
        return float(bx), float(by), float(wrap(bt)), float(S2[a, p]), runner
