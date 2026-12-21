"""Occupancy grid in ROS row order. Coordinates in the map editor are normalized image coordinates."""

import math
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image, ImageDraw


# Match the enclosing turning circle used by sector_clearances() and Nav2.
# The margin is outside that circle, never a raw range from the laser.
BODY_RADIUS_M = 0.20
AUTO_CLEARANCE_M = 0.05


def required_spacing(res):
    """Cell-centre distance for a whole path segment past a blocked square."""
    half_diagonal = res / math.sqrt(2)
    # The nearest point can be between two path vertices, at most half a
    # diagonal from the closer vertex. Also cover the entire obstacle cell.
    return math.hypot(BODY_RADIUS_M + AUTO_CLEARANCE_M + half_diagonal, half_diagonal)


def route_gap(spacing, res):
    """Conservative lower bound on the clearance outside the body circle."""
    half_diagonal = res / math.sqrt(2)
    return math.sqrt(max(0., spacing**2 - half_diagonal**2)) - half_diagonal - BODY_RADIUS_M


def pixel_polygon(points, shape):
    if not isinstance(points, list) or not 3 <= len(points) <= 64:
        raise ValueError('区域需要 3 至 64 个顶点')
    if any(
        not isinstance(p, list)
        or len(p) != 2
        or any(type(v) not in (int, float) or not 0 <= v <= 1 for v in p)
        for p in points
    ):
        raise ValueError('地图顶点越界')
    h, w = shape
    poly = np.rint(np.array(points) * [w - 1, h - 1]).astype(np.int32)
    poly[:, 1] = h - 1 - poly[:, 1]
    x, y = poly.astype(float).T
    if abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1))) < 8:
        raise ValueError('区域太小')
    return poly


class RoomGrid:
    def __init__(self, cells, resolution, origin):
        self.cells = cells
        self.res = resolution
        self.origin = origin
        if len(origin) != 3 or abs(origin[2]) > 0.001 or not 0.01 <= resolution <= 0.2:
            raise ValueError('不支持当前地图旋转或分辨率')
        free = np.pad((cells == 0).astype(np.uint8), 1)
        self.clear = distance_transform_edt(free)[1:-1, 1:-1] * resolution

    def restrict(self, room, forbidden):
        if not isinstance(forbidden, list) or len(forbidden) > 12:
            raise ValueError('禁入区无效')
        mask = Image.new('L', self.cells.shape[::-1])
        draw = ImageDraw.Draw(mask)
        draw.polygon([tuple(p) for p in pixel_polygon(room, self.cells.shape).tolist()], fill=1)
        for polygon in forbidden:
            draw.polygon([tuple(p) for p in pixel_polygon(polygon, self.cells.shape).tolist()], fill=0)
        return RoomGrid(np.where(np.asarray(mask), self.cells, 100), self.res, self.origin)

    def world(self, cell):
        x, y = cell
        return ((x + 0.5) * self.res + self.origin[0], (y + 0.5) * self.res + self.origin[1])

    def cell(self, xy):
        return (
            math.floor((xy[0] - self.origin[0]) / self.res),
            math.floor((xy[1] - self.origin[1]) / self.res),
        )

    def safe(self, cell):
        x, y = cell
        h, w = self.cells.shape
        return 0 <= x < w and 0 <= y < h and self.clear[y, x] > required_spacing(self.res)

    def safe_segment(self, start, end, *, extra_m=0.):
        """Check the swept circle at the actual poses, including between grid centres."""
        start, end = np.asarray(start[:2]), np.asarray(end[:2])
        low, high = np.minimum(start, end), np.maximum(start, end)
        if not math.isfinite(extra_m) or extra_m < 0:
            return False
        radius = BODY_RADIUS_M + AUTO_CLEARANCE_M + extra_m
        x0, y0 = self.cell(np.nextafter(low - radius, -np.inf))
        x1, y1 = self.cell(high + radius)
        h, w = self.cells.shape
        if x0 < 0 or y0 < 0 or x1 >= w or y1 >= h:
            return False
        y, x = np.nonzero(self.cells[y0:y1 + 1, x0:x1 + 1])
        if not len(x):
            return True
        obstacles = (np.column_stack((x + x0, y + y0)) + .5) * self.res + self.origin[:2]
        relative = obstacles - start
        delta = end - start
        length_sq = delta @ delta
        if length_sq:
            t = np.clip((relative @ delta) / length_sq, 0., 1.)
            relative -= t[:, None] * delta
        return bool(np.linalg.norm(relative, axis=1).min() > radius + self.res / math.sqrt(2))

    def sees(self, a, b):
        length = max(abs(a[0] - b[0]), abs(a[1] - b[1]), 1)
        return all(
            self.cells[round(a[1] + (b[1] - a[1]) * i / length), round(a[0] + (b[0] - a[0]) * i / length)]
            == 0
            for i in range(length + 1)
        )

    def regions(self):
        step = max(1, round(0.65 / self.res))
        h, w = self.cells.shape
        return {
            (x, y) for y in range(step // 2, h, step) for x in range(step // 2, w, step) if self.safe((x, y))
        }


class Coverage:
    def __init__(self, grid):
        self.grid = grid
        self.pending = grid.regions()
        self.seen = set()
        self.blocked = set()
        self.views = []

    def visible(self, cell, yaw=None):
        candidates = set()
        for p in self.pending:
            dx, dy = p[0] - cell[0], p[1] - cell[1]
            if math.hypot(dx, dy) * self.grid.res > 2.5:
                continue
            if (
                yaw is not None
                and (dx or dy)
                and abs(math.remainder(math.atan2(dy, dx) - yaw, math.tau)) > math.radians(24)
            ):
                continue
            if self.grid.sees(cell, p):
                candidates.add(p)
        return candidates

    def record(self, pose):
        cell = self.grid.cell(pose)
        if not self.grid.safe(cell):
            return
        visible = self.visible(cell, pose[2])
        self.pending -= visible
        self.seen |= visible
        self.views.append([*cell, round(pose[2], 2)])

    def next(self, pose):
        here = self.grid.cell(pose)
        options = self.pending - self.blocked
        if not options:
            return None
        nearest = sorted(options, key=lambda p: (math.dist(here, p), p))[:16]
        return max(nearest, key=lambda p: len(self.visible(p)) / (1 + math.dist(here, p) * self.grid.res))

    def report(self):
        return {
            'seen': [list(c) for c in sorted(self.seen)],
            'unreachable': [list(c) for c in sorted(self.blocked - self.seen)],
            'views': self.views[-500:],
            'remaining': len(self.pending - self.blocked),
        }
