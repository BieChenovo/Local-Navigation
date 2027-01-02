"""Support, clearance fields and A* over a known elevation grid."""

import heapq
import math

import numpy as np
from scipy import ndimage as nd

CELL = 0.025
STEP = 0.20
RADIUS = 0.25
OFFSET = 0.18
PADDING = 0.05
BODY = 0.40
CLEAR = 0.16
BAND = 0.08
GRADE = math.tan(math.radians(30))


class Rejected(Exception):
    """A plan or geometric check failed. Distinct from a runtime error."""


def interp(field, indices):
    """Bilinear value and spatial gradient, field indexed as [x,y]."""
    ij = np.clip(indices, 0.0, np.subtract(field.shape, 1.000001))
    i, j = ij.astype(int).T
    u, v = ij[:, 0] - i, ij[:, 1] - j
    a, b, c, d = field[i, j], field[i + 1, j], field[i, j + 1], field[i + 1, j + 1]
    cross = d - b - c + a
    z = a + u * (b - a) + v * (c - a) + u * v * cross
    grad = np.column_stack((b - a + v * cross, c - a + u * cross)) / CELL
    return z, grad


class Terrain:
    """Known single-layer elevation grid in metres, indexed [x, y].

    origin is the XY centre of cell (0, 0). Surface endpoints and heights
    share the same frame. Missing support is represented by NaN or -inf.
    """

    def __init__(self, origin, elevation, start, goal, *, resolution=CELL):
        if not math.isclose(resolution, CELL, rel_tol=1e-7):
            raise ValueError(f"expected {CELL} m cells")
        self.origin = np.array(origin, dtype=float)
        self.start = np.array(start, dtype=float)
        self.goal = np.array(goal, dtype=float)
        for a, size in ((self.origin, 2), (self.start, 3), (self.goal, 3)):
            if a.shape != (size,) or not np.isfinite(a).all():
                raise ValueError(
                    "expected a finite XY origin and XYZ surface endpoints"
                )
        top = self.raw = np.array(elevation, dtype=float)
        if top.ndim != 2 or min(top.shape) < 2 or np.isposinf(top).any():
            raise ValueError("invalid elevation grid")
        top[np.isnan(top)] = -np.inf
        finite = np.isfinite(top)
        s, g = self.cell(self.start[:2]), self.cell(self.goal[:2])
        if any(not (0 <= i < m) for c in (s, g) for i, m in zip(c, top.shape)):
            raise Rejected("endpoint_outside_map")
        if s == g:
            raise Rejected("coincident_cells")
        # Cut both sides of every excessive rise/drop, even when the top
        # of the object is horizontal. Unknown cells cannot provide support.
        high = nd.maximum_filter(top, size=3)
        low = nd.minimum_filter(np.where(finite, top, np.inf), size=3)
        regions, _ = nd.label(finite & (high - low <= STEP + 1e-8))
        if not regions[s] or regions[g] != regions[s]:
            raise Rejected("disconnected_support")
        if max(abs(top[s] - self.start[2]), abs(top[g] - self.goal[2])) > 0.01:
            raise Rejected("endpoint_surface")
        self.support = support = regions == regions[s]
        # The exterior is unknown even when a caller supplies a fully dense map.
        inside = nd.distance_transform_edt(np.pad(support, 1))[1:-1, 1:-1]
        self.distance = CELL * (inside - nd.distance_transform_edt(~support))
        # Estimate height only from connected terrain, never across a shaft.
        weight = nd.gaussian_filter(support.astype(float), 0.18 / CELL)
        heights = np.where(support, top, 0.0)
        self.height = nd.gaussian_filter(heights, 0.18 / CELL) / np.maximum(
            weight, 1e-10
        )
        # Highest raw support covered by a body disk. The signed distance
        # field separately excludes holes, walls and disconnected tops.
        r = round(RADIUS / CELL)
        a, b = np.ogrid[-r : r + 1, -r : r + 1]
        self.high = nd.maximum_filter(heights, footprint=a * a + b * b <= r * r)
        self.envelope = nd.gaussian_filter(nd.maximum_filter(self.high, 3), 0.65)

    def index(self, xy):
        return (xy - self.origin) / CELL

    def cell(self, xy):
        return tuple(np.rint(self.index(xy)).astype(int))

    def guide(self):
        """Eight-neighbour A* with corner cuts forbidden and an edge cost."""
        valid = self.distance >= RADIUS + PADDING + 0.02
        start, goal = self.cell(self.start[:2]), self.cell(self.goal[:2])
        if not valid[start] or not valid[goal]:
            raise Rejected("endpoint_clearance")
        # Avoid cutting the inside corner on a landing or crossing stair
        # nosings obliquely. The heuristic is the planar distance in cells.
        cost = 1 + 5 * np.maximum(0, (0.75 - self.distance) / 0.45) ** 2
        gx, gy = np.gradient(self.height, CELL)
        moves = [
            (i, j, math.hypot(i, j)) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j
        ]
        queue = [(math.dist(start, goal), 0.0, start)]
        parent = {start: None}
        dist = {start: 0.0}
        while queue:
            _, price, key = heapq.heappop(queue)
            if price != dist[key]:
                continue
            if key == goal:
                route = []
                while key is not None:
                    route.append(key)
                    key = parent[key]
                xy = self.origin + np.array(route[::-1]) * CELL
                xy[0], xy[-1] = self.start[:2], self.goal[:2]
                return xy
            i, j = key
            for di, dj, length in moves:
                nxt = (i + di, j + dj)
                if not (valid[nxt] and valid[i + di, j] and valid[i, j + dj]):
                    continue
                transverse = (gx[key] * dj - gy[key] * di) / length
                value = price + length * (cost[nxt] + 3 * transverse**2)
                if value < dist.get(nxt, np.inf):
                    parent[nxt], dist[nxt] = key, value
                    heapq.heappush(queue, (value + math.dist(nxt, goal), value, nxt))
        raise Rejected("no_body_corridor")
