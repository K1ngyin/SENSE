"""Receding horizon search for the front-steered chassis, in map coordinates."""
import math

import cv2
import numpy as np

from chassis_driver.autonomous_explore import CandidateArc, DEFAULTS


# Keep a margin above the chassis test radius (0.25 m) in every path check.
CURVATURES = np.array([-3.2, -1.6, 0., 1.6, 3.2])
STEP = 0.20
BEAM = 64
HORIZON = 30
ANGLES = np.linspace(-0.44, 0.44, 11)


def arcs(distances):
    return [CandidateArc(k, DEFAULTS, distances) for k in CURVATURES]


def primitive_table():
    # Sample the swept path between lattice poses, including the axle offset.
    distance = np.linspace(0., STEP, 9)
    routes = arcs(distance)
    return np.array([[a.x, a.y, a.curvature * distance] for a in routes])


TABLE = primitive_table()


def front_corners():
    # During a turn the outside of the camera cone is not necessarily clear.
    # Check the leading edge out to the next steering update and braking delay.
    x, y, a = TABLE[:, :, :6].transpose(1, 0, 2)
    lateral = np.linspace(-DEFAULTS['half_width_m'], DEFAULTS['half_width_m'], 9)
    forward = DEFAULTS['front_extent_m']
    ca, sa = np.cos(a), np.sin(a)
    return ((x + forward * ca)[:, :, None] - sa[:, :, None] * lateral,
            (y + forward * sa)[:, :, None] + ca[:, :, None] * lateral)


FRONT_X, FRONT_Y = front_corners()


class Grid:
    def __init__(self, cells, resolution, origin):
        self.x0, self.y0, yaw = origin
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        self.r = resolution
        self.h, self.w = cells.shape
        self.free = (cells >= 0) & (cells <= 25)
        self.unknown = cells < 0
        # Circumscribed radius with margin, plus rasterization tolerance.
        safe = np.uint8(self.free | self.unknown)
        dist = cv2.distanceTransform(safe, cv2.DIST_L2, 5) * resolution
        self.clear = dist - (0.39 + 0.8 * resolution)
        # Only count unknown patches adjoining known space, ignoring pinholes.
        kernel = np.ones((3, 3), np.uint8)
        adjacent = cv2.dilate(self.free.astype('uint8'), kernel) > 0
        count = cv2.boxFilter(self.unknown.astype('uint8'), cv2.CV_16U,
                              (5, 5), normalize=False)
        self.frontier = self.unknown & adjacent & (count >= 8)

    def index(self, x, y):
        dx, dy = x - self.x0, y - self.y0
        i = np.floor((self.c * dx + self.s * dy) / self.r).astype(int)
        j = np.floor((self.c * dy - self.s * dx) / self.r).astype(int)
        valid = (i >= 0) & (j >= 0) & (i < self.w) & (j < self.h)
        return j.clip(0, self.h - 1), i.clip(0, self.w - 1), valid

    def safe_step(self, pose, steering):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy, _ = TABLE[steering]
        j, i, inside = self.index(x + c*dx - s*dy, y + s*dx + c*dy)
        return (inside & self.free[j, i] & (self.clear[j, i] > 0)).all()

    def safe_reverse(self, pose, distance, *, rear_only=False):
        """Require known free cells behind the vehicle, including braking room."""
        x, y, yaw = pose
        dx, dy = x - self.x0, y - self.y0
        u = (self.c * dx + self.s * dy) / self.r
        v = (self.c * dy - self.s * dx) / self.r
        c = self.c * math.cos(yaw) + self.s * math.sin(yaw)
        s = self.c * math.sin(yaw) - self.s * math.cos(yaw)
        # Pad by half the cell diagonal so even a corner overlap counts.
        pad = DEFAULTS['footprint_margin_m'] + self.r / math.sqrt(2)
        rear = DEFAULTS['rear_extent_m'] + distance + pad
        front = DEFAULTS['front_extent_m'] + pad
        if rear_only:
            # For a straight retreat out of a depth blind spot, check all
            # newly occupied cells from the physical rear edge backwards.
            # Cells under the existing nose can be unknown or self-occupied.
            front = -DEFAULTS['rear_extent_m'] + self.r / math.sqrt(2)
        side = DEFAULTS['half_width_m'] + pad
        radius = math.ceil(math.hypot(max(rear, front), side) / self.r) + 1
        offsets = np.arange(-radius, radius + 1)
        i, j = np.meshgrid(math.floor(u) + offsets, math.floor(v) + offsets)
        a, b = (i + 0.5 - u) * self.r, (j + 0.5 - v) * self.r
        along, across = c*a + s*b, c*b - s*a
        swept = (along >= -rear) & (along <= front) & (np.abs(across) <= side)
        i, j = i[swept], j[swept]
        if ((i < 0) | (i >= self.w) | (j < 0) | (j >= self.h)).any():
            return False
        return self.free[j, i].all()

    def turn_space(self, pose):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        j, i, inside = self.index(x + c*FRONT_X - s*FRONT_Y, y + s*FRONT_X + c*FRONT_Y)
        known = (inside & self.free[j, i]).all(axis=(1, 2))
        # The straight corridor is checked independently by depth, including
        # on the first map when the camera only covers a narrow forward cone.
        return known | (CURVATURES == 0.)

    def view_gain(self, x, y, yaw):
        # The first non-free cell along each camera ray must be a frontier.
        # The map boundary itself can be a frontier when the grid grows.
        angles = yaw[:, None, None] + ANGLES[None, :, None]
        d = np.arange(0., 3.8, self.r * 0.85)
        j, i, inside = self.index(x[:, None, None] + d * np.cos(angles),
                                  y[:, None, None] + d * np.sin(angles))
        hit = (~self.free[j, i]) | ~inside
        n, ray = np.indices(hit.shape[:2])
        first = hit.argmax(axis=2)
        visible = self.frontier[j[n, ray, first], i[n, ray, first]] | ~inside[n, ray, first]
        return (visible & (d[first] >= 0.48)).mean(axis=1)


class Planner:
    def __init__(self):
        # Map coordinates survive OccupancyGrid origin changes.
        self.views = {}
        self.last = 2

    def observe(self, x, y, yaw):
        key = (round(x / 0.35), round(y / 0.35), round(yaw * 4))
        self.views[key] = (x, y, yaw)

    def plan(self, grid, pose, allowed, *, revisit=False):
        """Return the first steering index and a preview of the selected path."""
        allowed = grid.turn_space(pose) & allowed
        if not allowed.any():
            return None
        x, y, yaw = np.array(pose, dtype=float).reshape(3, 1)
        prev = np.array([self.last])
        cost = np.zeros(1)
        path = np.empty((1, 0, 4))
        views = np.asarray(list(self.views.values())).reshape(-1, 3)
        best, route = -np.inf, None
        seen = set()
        for step in range(HORIZON):
            parent, steer = np.indices((len(x), len(TABLE))).reshape(2, -1)
            # The controller filters the first arc against the last command.
            # Later arcs can change steering by at most one level per step.
            feasible = allowed if step == 0 else np.abs(steer - prev[parent]) <= 1
            parent, steer = parent[feasible], steer[feasible]
            dx, dy, da = TABLE[steer].transpose(1, 0, 2)
            c, s = np.cos(yaw[parent, None]), np.sin(yaw[parent, None])
            px = x[parent, None] + c * dx - s * dy
            py = y[parent, None] + s * dx + c * dy
            j, i, inside = grid.index(px, py)
            margin = grid.clear[j, i].min(axis=1)
            valid = (margin > 0) & (inside & grid.free[j, i]).all(axis=1)
            if not valid.any():
                break
            x, y, yaw = px[valid, -1], py[valid, -1], yaw[parent[valid]] + da[valid, -1]
            parent, steer = parent[valid], steer[valid]
            turn = np.abs(steer - prev[parent])
            cost = (cost[parent] + 0.12 + 0.05 * np.abs(steer - 2)
                    + 0.13 * turn + 0.9 * np.maximum(0, 0.28 - margin[valid]))
            # Merge similar poses, retaining the cheapest arrival at each one.
            bins = np.column_stack((np.rint(x / 0.16), np.rint(y / 0.16),
                                    np.rint(yaw * 8 / math.pi) % 16)).astype(int)
            keep = []
            for idx in cost.argsort():
                key = tuple(bins[idx])
                if key not in seen:
                    seen.add(key)
                    keep.append(idx)
                    if len(keep) == BEAM:
                        break
            if not keep:
                break
            x, y, yaw = x[keep], y[keep], yaw[keep]
            cost, prev = cost[keep], steer[keep]
            poses = np.column_stack((x, y, yaw, prev))
            path = np.concatenate((path[parent[keep]], poses[:, None, :]), axis=1)
            if step < 1:
                continue
            gain = grid.view_gain(x, y, yaw)
            distance = np.hypot(x[:, None] - views[:, 0], y[:, None] - views[:, 1])
            similar = np.cos(yaw[:, None] - views[:, 2]) > 0.80
            fresh = ~((distance < 0.65) & similar).any(axis=1)
            unvisited = ~(distance < 0.55).any(axis=1)
            # Prefer an unobstructed view of a large frontier. Also scan known
            # places from new bearings to improve RGB-D coverage and loop closure.
            score = (5 * gain + 1.6 * unvisited + 1.0 * fresh
                     + min(step, 6) * 0.18 - cost)
            # If fresh views are exhausted, allow transit through familiar
            # viewpoints without relaxing any footprint or depth checks.
            score[~fresh] -= 10. if revisit else np.inf
            k = int(score.argmax())
            if score[k] > best:
                best, route = score[k], path[k]
        if route is None:
            return None
        self.last = int(route[0, 3])
        return self.last, route[:, :3]
