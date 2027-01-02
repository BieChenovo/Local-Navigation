"""In-memory navigation on a known map. This module does not publish commands."""

import numpy as np
from scipy.interpolate import BSpline

from controller.tracking import Tracker
from planner.limits import LIMITS
from planner.optimizer import fit, measure
from planner.rolling import RollingTracker, prepare_first


def build_reference(terrain, method, segments, info):
    """Apply the same geometric and dynamic checks to all cubic references."""
    metrics = measure(terrain, segments)
    pieces = []
    duration = 0.0
    previous = None
    largest_jump = 0.0
    for q, k in segments:
        curve = BSpline(k, q, 3)
        p = curve([k[3], k[-4]])
        if previous is not None:
            largest_jump = max(largest_jump, float(np.linalg.norm(p[0] - previous)))
        previous = p[-1]
        duration += float(k[-4] - k[3])
        pieces.append(dict(poles=q.tolist(), knots=k.tolist()))
    metrics["max_join_jump_m"] = largest_jump
    if largest_jump > 0.1:
        metrics["failed"].append("join")
    # Return a candidate even if it misses a *diagnostic*
    # threshold. Never feed an invalid route or a failed solve to the tracker.
    if not info.get("converged", True):
        metrics["failed"].append("solver")
    blocked = set(metrics["failed"]) & {
        "support",
        "join",
        "solver",
        "speed",
        "acceleration",
    }
    status = "rejected" if blocked else "ok"
    return dict(
        planner=method,
        degree=3,
        scan_limits=LIMITS.copy(),
        start_surface=terrain.start.tolist(),
        end_surface=terrain.goal.tolist(),
        **pieces[0],
        continuation=pieces[1:],
        duration=duration,
        metrics=metrics,
        solve=dict(status=status, **info),
    )


def plan_xyz(terrain, *, rolling=True, guide=None):
    """Solve a first window or a full route. Endpoints are on the surface."""
    if guide is None:
        guide = terrain.guide()
    if rolling:
        pieces, info, config = prepare_first(terrain, guide)
        plan = build_reference(terrain, "xyz-rolling", pieces, info)
        plan["rolling"] = config
        return plan
    return build_reference(terrain, "xyz", *fit(terrain, guide))


def make_tracker(plan, terrain=None):
    """Instantiate the feedback controller. A rolling route retains its input grid."""
    if plan["planner"] != "xyz-rolling":
        return Tracker(plan)
    if terrain is None:
        raise ValueError("rolling planning requires the original terrain")
    if not (
        np.allclose(terrain.start, plan["start_surface"], rtol=0, atol=1e-8)
        and np.allclose(terrain.goal, plan["end_surface"], rtol=0, atol=1e-8)
    ):
        raise ValueError("rolling terrain endpoints changed")
    return RollingTracker(plan, Tracker(plan), terrain)
