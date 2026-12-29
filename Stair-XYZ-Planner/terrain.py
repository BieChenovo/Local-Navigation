"""Single-layer Urban Stairs geometry. No class tags, colors or reference routes."""

import hashlib
import heapq
import json
import math
from pathlib import Path

import numpy as np
from scipy import ndimage as nd

ASSETS = Path(__file__).resolve().parents[1] / "stairs-benchmark/urban/assets"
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


def load_catalog(assets=ASSETS):
    """Index all catalog entries in file order. IDs also name output folders."""
    entries = {}
    for row in json.loads((assets / "catalog.json").read_text()):
        scene = row["id"]
        if not scene or scene in (".", "..") or Path(scene).name != scene:
            raise ValueError(f"invalid scene ID {scene!r}")
        if scene in entries:
            raise ValueError(f"duplicate scene ID {scene!r}")
        entries[scene] = row
    if not entries:
        raise ValueError("empty Urban Stairs catalog")
    return entries


_CATALOG = load_catalog()
SCENES = tuple(_CATALOG)


def asset(scene, assets=ASSETS):
    entries = _CATALOG if assets == ASSETS else load_catalog(assets)
    if scene not in entries:
        raise ValueError(f"unknown scene {scene!r}")
    row = entries[scene]
    path = assets / row["obj"]
    if hashlib.sha256(path.read_bytes()).hexdigest() != row["sha256"]:
        raise ValueError("OBJ checksum mismatch")
    return row, path


def raster(path):
    """Upper envelope of all triangles, including sloping rail surfaces."""
    verts, faces = [], []
    for line in path.read_text().splitlines():
        if line.startswith("v "):
            verts.append(list(map(float, line.split()[1:])))
        if line.startswith("f "):
            faces.append([int(f.split("/")[0]) - 1 for f in line.split()[1:]])
    v = np.asarray(verts)
    lo = np.floor(v[:, :2].min(0) / CELL) - 4
    shape = np.ceil(v[:, :2].max(0) / CELL - lo).astype(int) + 5
    origin = (lo + 0.5) * CELL
    v[:, :2] = (v[:, :2] - origin) / CELL
    top = np.full(shape, -np.inf)
    for a, b, c in v[np.asarray(faces)]:
        u, w = b - a, c - a
        det = u[0] * w[1] - u[1] * w[0]
        if det <= 1e-10:
            continue
        i, j = np.ceil(np.minimum(np.minimum(a, b), c)[:2] - 1e-8).astype(int)
        k, end_y = np.floor(np.maximum(np.maximum(a, b), c)[:2] + 1e-8).astype(int)
        if i > k or j > end_y:
            continue
        dx = np.arange(i, k + 1)[:, None] - a[0]
        dy = np.arange(j, end_y + 1)[None, :] - a[1]
        p, q = (dx * w[1] - dy * w[0]) / det, (dy * u[0] - dx * u[1]) / det
        inside = (p >= -1e-8) & (q >= -1e-8) & (p + q <= 1 + 1e-8)
        part = top[i : k + 1, j : end_y + 1]
        np.maximum(part, a[2] + p * u[2] + q * w[2], out=part, where=inside)
    return origin, top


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
    def __init__(self, scene, assets=ASSETS):
        self.meta, path = asset(scene, assets)
        self.origin, self.raw = raster(path)
        top = self.raw
        finite = np.isfinite(top)
        self.start = np.array(self.meta["up"][0]["surface_xyz"])
        self.goal = np.array(self.meta["down"][0]["surface_xyz"])
        # Cut both sides of every excessive rise/drop, even when the top
        # of the object is horizontal. Unknown cells cannot provide support.
        high = nd.maximum_filter(top, size=3)
        low = nd.minimum_filter(np.where(finite, top, np.inf), size=3)
        regions, _ = nd.label(finite & (high - low <= STEP + 1e-8))
        s, g = self.cell(self.start[:2]), self.cell(self.goal[:2])
        if not regions[s] or regions[g] != regions[s]:
            raise Rejected("disconnected_support")
        if max(abs(top[s] - self.start[2]), abs(top[g] - self.goal[2])) > 0.01:
            raise Rejected("endpoint_surface")
        self.support = support = regions == regions[s]
        self.distance = CELL * (
            nd.distance_transform_edt(support) - nd.distance_transform_edt(~support)
        )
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
