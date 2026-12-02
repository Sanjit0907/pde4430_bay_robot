"""nav_map.py - a LiDAR obstacle map and path planner for the mission.

No prior map: the robot builds one as it drives, in the odom frame.

GridMap
    Occupancy grid (0.05 m cells, log-odds). Each scan marks the cells it hits as
    occupied and the cells its rays pass through as free, so things that move (e.g.
    an object the robot picked up) fade from the map. Points on the robot itself
    (finger posts, the folded tray, a held object) are filtered out before mapping.

plan(...)
    A* on a 0.10 m copy of the map. Obstacles are grown by the robot's radius (it
    changes with what the gripper is doing), and cells near obstacles cost extra, so
    paths keep their distance where there is room. Extra round obstacles (objects the
    camera has seen but the LiDAR cannot, like the 0.2 m small sphere, below the scan
    plane) can be added, and a circle can be cleared (the object the robot is going to
    pick up must not block its own goal).

Only numpy and OpenCV, so it can be tested without ROS.
"""
import heapq
import math

import numpy as np

RES = 0.05                    # m per map cell
PLAN_RES = 0.10               # m per planning cell
SIZE = 16.0                   # m, square map centred on the odom origin
L_HIT, L_FREE, L_MIN, L_MAX = 0.85, -0.4, -2.0, 3.5
OCCUPIED = 1.0                # log-odds above this = occupied


class GridMap:
    def __init__(self, size=SIZE, res=RES):
        self.res = res
        self.n = int(round(size / res))
        self.origin = -size / 2                      # odom coordinate of cell 0
        self.logodds = np.zeros((self.n, self.n), np.float32)   # [iy, ix]

    def to_cell(self, x, y):
        return (np.floor((np.asarray(y) - self.origin) / self.res).astype(int),
                np.floor((np.asarray(x) - self.origin) / self.res).astype(int))

    def inside(self, iy, ix):
        return (iy >= 0) & (iy < self.n) & (ix >= 0) & (ix < self.n)

    def add_scan(self, sensor_pose, ranges, angle_min, angle_inc, range_max,
                 keep=None, max_range=6.0):
        """Update from one scan. sensor_pose = (x, y, yaw) of the LiDAR in odom.
        keep(points_in_lidar_frame) -> bool mask of points that are NOT the robot."""
        r = np.asarray(ranges, float)
        a = angle_min + angle_inc * np.arange(len(r))
        hit = np.isfinite(r) & (r > 0.13) & (r < min(range_max * 0.99, max_range))
        x, y, yaw = sensor_pose
        if keep is not None:
            rr0 = np.where(np.isfinite(r), r, 0.0)
            hit &= keep(np.c_[rr0 * np.cos(a), rr0 * np.sin(a)])
        # how far each ray shows free space: to its hit; to max_range if it returned
        # nothing nearer; not at all if it ended on the robot itself
        far = ~np.isfinite(r) | (r >= max_range)
        r_free = np.where(hit, r, np.where(far, max_range, 0.0))
        # free cells: sample every ray at half-cell steps up to just before its end
        steps = np.arange(0.2, max_range, self.res / 2)
        rr = steps[None, :] * np.ones((len(r), 1))
        valid = rr < (r_free[:, None] - self.res)
        ca, sa = np.cos(a + yaw), np.sin(a + yaw)
        fx = (x + rr * ca[:, None])[valid]
        fy = (y + rr * sa[:, None])[valid]
        iy, ix = self.to_cell(fx, fy)
        ok = self.inside(iy, ix)
        cells = np.unique(iy[ok] * self.n + ix[ok])
        self.logodds.flat[cells] = np.maximum(L_MIN, self.logodds.flat[cells] + L_FREE)
        # occupied cells
        hx, hy = x + r[hit] * ca[hit], y + r[hit] * sa[hit]
        iy, ix = self.to_cell(hx, hy)
        ok = self.inside(iy, ix)
        cells = np.unique(iy[ok] * self.n + ix[ok])
        self.logodds.flat[cells] = np.minimum(L_MAX, self.logodds.flat[cells] + L_HIT)

    def occupied(self):
        return self.logodds > OCCUPIED


def plan(grid, start, goal, radius, extra=(), clear=None, margin=0.35):
    """A* path from start to goal (odom x, y), or None.
    radius  robot radius: obstacles are grown by this much
    extra   [(x, y, r)] round obstacles to add (seen by the camera only)
    clear   (x, y, r) circle to treat as free (the object being approached)
    margin  extra distance over which cells near obstacles cost more"""
    import cv2
    f = int(round(PLAN_RES / grid.res))
    occ = grid.occupied()
    n = grid.n // f
    occ = occ[:n * f, :n * f].reshape(n, f, n, f).any(axis=(1, 3)).astype(np.uint8)

    def cell(x, y):
        return (int((y - grid.origin) / PLAN_RES), int((x - grid.origin) / PLAN_RES))

    yy, xx = np.mgrid[0:n, 0:n]
    cx = grid.origin + (xx + 0.5) * PLAN_RES
    cy = grid.origin + (yy + 0.5) * PLAN_RES
    for ox, oy, r in extra:
        occ[(cx - ox) ** 2 + (cy - oy) ** 2 <= r ** 2] = 1
    if clear is not None:
        ox, oy, r = clear
        occ[(cx - ox) ** 2 + (cy - oy) ** 2 <= r ** 2] = 0
    # distance from every cell to the nearest obstacle (m)
    dist = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 5) * PLAN_RES
    blocked = dist <= radius
    cost = 1.0 + 4.0 * np.clip((radius + margin - dist) / margin, 0, 1)

    s, g = cell(*start), cell(*goal)
    if not (0 <= s[0] < n and 0 <= s[1] < n and 0 <= g[0] < n and 0 <= g[1] < n):
        return None
    # The robot may be inside the grown zone round an obstacle (e.g. after backing
    # out of the bay, or close to a wall): let it drive out - free the cells round it
    # that are not obstacles themselves (it can move away, just not into them).
    near_s = (yy - s[0]) ** 2 + (xx - s[1]) ** 2 <= (radius / PLAN_RES + 1) ** 2
    blocked[near_s & (dist > 0.2)] = False
    # A goal inside a grown zone cannot be reached: use the nearest free cell
    # within 1 m instead (planning to it failed every time otherwise)
    if blocked[g]:
        free = ~blocked & ((yy - g[0]) ** 2 + (xx - g[1]) ** 2 <= (1.0 / PLAN_RES) ** 2)
        if not free.any():
            return None
        fy, fx = np.nonzero(free)
        k = int(np.argmin((fy - g[0]) ** 2 + (fx - g[1]) ** 2))
        g = (int(fy[k]), int(fx[k]))
        goal = (grid.origin + (g[1] + 0.5) * PLAN_RES, grid.origin + (g[0] + 0.5) * PLAN_RES)
    nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    g_cost = np.full((n, n), np.inf)
    g_cost[s] = 0.0
    parent = {}
    open_set = [(0.0, s)]
    while open_set:
        _, c = heapq.heappop(open_set)
        if c == g:
            break
        for dy, dx, step in nbrs:
            nc = (c[0] + dy, c[1] + dx)
            if not (0 <= nc[0] < n and 0 <= nc[1] < n) or blocked[nc]:
                continue
            new = g_cost[c] + step * cost[nc]
            if new < g_cost[nc]:
                g_cost[nc] = new
                parent[nc] = c
                h = math.hypot(nc[0] - g[0], nc[1] - g[1])
                heapq.heappush(open_set, (new + h, nc))
    if g not in parent and g != s:
        return None
    path, c = [], g
    while c != s:
        path.append(c)
        c = parent[c]
    path.reverse()
    pts = [(grid.origin + (c[1] + 0.5) * PLAN_RES, grid.origin + (c[0] + 0.5) * PLAN_RES)
           for c in path]
    return simplify([start] + pts[:-1] + [goal])


def simplify(path, step=0.3):
    """Keep about one point every `step` metres (smoother to follow)."""
    out = [path[0]]
    for p in path[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= step:
            out.append(p)
    out.append(path[-1])
    return out


def path_blocked(grid, path, radius, extra=(), clear=None):
    """True if any point of the path is now closer than radius to an obstacle."""
    occ = grid.occupied()
    iy, ix = np.nonzero(occ)
    if len(iy) == 0 and not extra:
        return False
    ox = grid.origin + (ix + 0.5) * grid.res
    oy = grid.origin + (iy + 0.5) * grid.res
    if clear is not None:
        keep = (ox - clear[0]) ** 2 + (oy - clear[1]) ** 2 > clear[2] ** 2
        ox, oy = ox[keep], oy[keep]
    for i in range(len(path) - 1):
        (x0, y0), (x1, y1) = path[i], path[i + 1]
        for t in np.linspace(0, 1, max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1))):
            px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            if len(ox) and np.min((ox - px) ** 2 + (oy - py) ** 2) < (radius * 0.8) ** 2:
                return True
            for ex, ey, er in extra:
                if math.hypot(ex - px, ey - py) < er + radius * 0.8:
                    return True
    return False
