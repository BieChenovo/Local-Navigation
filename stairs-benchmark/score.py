"""Arrival scoring and contact diagnostics for 50 Hz stair rollouts."""

import numpy as np
from scipy.spatial.transform import Rotation


def foot_diagnostics(forces):
    """Last-second Fz peaks in recorded foot order, never arrival conditions."""
    peaks = forces[-50:, :, 2].max(axis=0)
    return dict(
        peak_last1s_fz_N=peaks.tolist(),
        each_foot_supported=bool((peaks > 2).all()),
    )


def check_goal_xy(summary, final_xyz, end_surface, finish_dist):
    """Add the endpoint check shared by live tracking and offline rescoring."""
    err = float(np.linalg.norm(final_xyz[:2] - np.asarray(end_surface[:2])))
    summary["xy_error_m"] = err
    summary["checks"]["goal_xy"] = bool(err < finish_dist)
    summary["success"] = all(summary["checks"].values())


def replay_summary(summary, forces):
    """Adapt pre-change recording labels without rewriting the original summary."""
    checks = summary["checks"].copy()
    if "each_foot_supported" not in checks:
        return summary
    if len(checks) == 1 or summary["success"] != all(checks.values()):
        raise ValueError("inconsistent archived arrival checks")
    del checks["each_foot_supported"]
    return dict(
        summary, checks=checks, success=all(checks.values()),
        diagnostics=foot_diagnostics(forces),
    )


def score(data, direction, stairs, end):
    if direction not in ("up", "down"):
        raise ValueError("invalid direction")
    if not np.allclose(np.diff(data["time"]), 0.02) or not all(
        np.isfinite(x).all() for x in data.values()
    ):
        raise ValueError("expected finite 50 Hz states")
    way = 1 if direction == "up" else -1
    half = stairs["last_edge"]
    W = stairs["width"]
    target_z = stairs["height"] if way == 1 else 0
    rot = Rotation.from_quat(data["quat_xyzw"])
    tilt = np.rad2deg(np.arccos(np.clip(rot.as_matrix()[:, 2, 2], -1, 1)))
    pitch = np.rad2deg(np.arcsin(np.clip(rot.as_matrix()[:, 2, 0], -1, 1)))
    last = data["feet"][-50:]
    checks = dict(
        hold_2s=end == "hold_complete" and len(data["time"]) >= 101,
        feet_over_edge=(way * last[:, :, 0] > half).all(),
        feet_within_width=(abs(last[:, :, 1]) < W / 2).all(),
        feet_near_landing=(abs(last[:, :, 2] - target_z) < 0.12).all(),
        upright=tilt[-50:].max() < 25,
        settled=np.linalg.norm(np.ptp(data["xyz"][-50:, :2], axis=0)) < 0.20,
    )

    return dict(
        success=all(checks.values()),
        checks={k: bool(v) for k, v in checks.items()},
        diagnostics=foot_diagnostics(data["forces"]),
        start=data["xyz"][0].tolist(),
        final=data["xyz"][-1].tolist(),
        max_lateral_m=float(np.max(abs(data["xyz"][:, 1]))),
        max_tilt_deg=float(tilt.max()),
        pitch_range_deg=[float(pitch.min()), float(pitch.max())],
    )
