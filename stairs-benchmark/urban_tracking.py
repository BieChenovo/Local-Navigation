"""Asset-coordinate spawn and scoring for both Urban planner rollouts."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from score import foot_diagnostics

ASSETS = Path(__file__).resolve().parent / "urban/assets"


def load_urban(plan, assets=ASSETS):
    import trimesh

    row = next(
        r
        for r in json.loads((assets / "catalog.json").read_text())
        if r["id"] == plan["scene"]
    )
    path = assets / row["obj"]
    side = plan["direction"]
    begin, end = row[side][0], row["up" if side == "down" else "down"][0]
    if (
        side not in ("up", "down")
        or plan["frame"] != "asset_local_z_up_m"
        or hashlib.sha256(path.read_bytes()).hexdigest() != row["sha256"]
        or row["sha256"] != plan["obj_sha256"]
        or row["obj"] != plan["obj"]
        or begin["surface_xyz"] != plan["start_surface"]
        or begin["yaw_deg"] != plan["yaw_deg"]
        or end["surface_xyz"] != plan["end_surface"]
    ):
        raise ValueError("Urban mesh, direction or endpoints do not match plan")
    mesh = trimesh.load_mesh(path, process=False)
    lo, hi = mesh.bounds
    half = np.maximum(abs(lo[:2]), abs(hi[:2]))
    # A single, symmetric tile. Its local origin must not move the asset.
    spec = dict(
        id=row["id"],
        width=row["width"],
        obj_sha256=row["sha256"],
        height=row["down"][0]["surface_xyz"][2],
        start_surface=begin["surface_xyz"],
        end_surface=end["surface_xyz"],
        yaw_deg=begin["yaw_deg"],
        bounds=mesh.bounds.tolist(),
    )
    return mesh, spec, float(half[0]), float(2 * half[1])


def spawn(spec):
    x, y, z = spec["start_surface"]
    yaw = math.radians(spec["yaw_deg"])
    return dict(x=x, y=y, z=z, yaw=math.atan2(math.sin(yaw), math.cos(yaw)))


def outside(position, spec):
    lo, hi = np.asarray(spec["bounds"])
    return bool(
        np.any(position[:2] < lo[:2])
        or np.any(position[:2] > hi[:2])
        or position[2] < -0.05
    )


def score_urban(data, direction, spec, end):
    """End on the target platform in any heading, including a U-turn."""
    if direction not in ("up", "down") or not np.allclose(np.diff(data["time"]), 0.02):
        raise ValueError("expected 50 Hz and up/down")
    if not all(np.isfinite(a).all() for a in data.values()):
        raise ValueError("non-finite rollout")
    target = np.asarray(spec["end_surface"])
    last = data["feet"][-50:]
    xyz = data["xyz"]
    r = Rotation.from_quat(data["quat_xyzw"]).as_matrix()
    tilt = np.degrees(np.arccos(np.clip(r[:, 2, 2], -1, 1)))
    checks = dict(
        hold_2s=end == "hold_complete" and len(xyz) >= 101,
        feet_near_target=np.max(np.linalg.norm(last[:, :, :2] - target[:2], axis=2))
        < 0.75,
        feet_near_landing=np.max(abs(last[:, :, 2] - target[2])) < 0.12,
        upright=tilt[-50:].max() < 25,
        settled=np.linalg.norm(np.ptp(xyz[-50:, :2], axis=0)) < 0.20,
        correct_level=abs(xyz[-1, 2] - target[2] - 0.40) < 0.20,
    )
    n = min(len(data["reference_xyz"]), len(xyz) - 1)
    error = xyz[1 : n + 1] - data["reference_xyz"][:n]
    return dict(
        success=all(checks.values()),
        checks={k: bool(v) for k, v in checks.items()},
        diagnostics=foot_diagnostics(data["forces"]),
        start=xyz[0].tolist(),
        final=xyz[-1].tolist(),
        max_tilt_deg=float(tilt.max()),
        distance_xy_m=float(np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1).sum()),
        tracking_rmse_xy_m=float(np.sqrt(np.mean(np.sum(error[:, :2] ** 2, axis=1))))
        if n
        else None,
        tracking_rmse_z_m=float(np.sqrt(np.mean(error[:, 2] ** 2))) if n else None,
    )
