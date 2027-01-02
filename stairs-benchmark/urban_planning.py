"""Adapt the Urban Stairs catalog to the standalone navigation interface."""

import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "urban/assets"
sys.path.insert(0, str(HERE.parent / "XYZ-Planner"))

from interfaces.navigation import make_tracker  # noqa: E402
from mapping.terrain import CELL, Terrain  # noqa: E402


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


class UrbanTerrain(Terrain):
    def __init__(self, scene, assets=ASSETS):
        self.meta, path = asset(scene, assets)
        origin, elevation = raster(path)
        super().__init__(
            origin,
            elevation,
            self.meta["up"][0]["surface_xyz"],
            self.meta["down"][0]["surface_xyz"],
        )


def urban_tracker(plan, terrain=None):
    """Load the grid in a new rollout process, or reuse the prepared grid."""
    if plan.get("planner") == "xyz-rolling" and terrain is None:
        terrain = UrbanTerrain(plan["scene"])
        if plan["direction"] == "down":
            terrain.start, terrain.goal = terrain.goal, terrain.start
    return make_tracker(plan, terrain)
