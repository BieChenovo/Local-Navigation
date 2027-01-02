"""Known-map, synchronous XYZ replanning for the Urban simulation only."""

from copy import copy
from dataclasses import replace
from time import perf_counter

import numpy as np
from scipy.interpolate import BSpline

import planner
from scan_limits import LIMITS, THROUGH_SPEED, REFINE_ACCEL
from terrain import BODY, Rejected, Terrain, interp

HORIZON = 3.5  # 3D arclength along the guide, in metres
TRIGGER = 1.0  # 3D displacement of the active reference, in metres


def boundary(p, v, a, dt):
    """First or last three poles of a uniform, non-clamped cubic segment."""
    d = dt * v
    e = dt**2 * a
    return np.array([p - d + e / 3, p - e / 6, p + d + e / 3])


def penalized_loss(terrain, poles, knots, xy, dt, weight):
    original = planner.objective(terrain, poles, knots, xy)

    def loss(flat):
        value, grad = original(flat)
        q = poles.copy()
        q[3:-3] = flat.reshape(-1, 3)
        g = np.zeros_like(q)
        # Small interior targets for derivative control points, then independently
        # check the original speed and acceleration limits before accepting.
        for order, limit, dims in [
            (1, planner.SPEED - 0.005, 2),
            (2, REFINE_ACCEL - 0.005, 3),
        ]:
            d = np.diff(q[:, :dims], n=order, axis=0) / dt**order
            if order == 1:
                norm = np.linalg.norm(d, axis=1)
                excess = np.maximum(0, norm - limit)
                residual = (excess / np.maximum(1e-10, norm))[:, None] * d
            else:
                residual = d - np.clip(d, -limit, limit)
            value += 0.5 * weight * np.sum(residual**2)
            back = weight * residual / dt**order
            if order == 1:
                g[:-1, :dims] -= back
                g[1:, :dims] += back
            else:
                g[:-2] += back
                g[1:-1] -= 2 * back
                g[2:] += back
        return value, grad + g[3:-3].flatten()

    return loss


def can_splice(v, a):
    """C2 fixes the first two velocity poles. Both must fit the XY cap."""
    return all(
        np.linalg.norm((v + sign * a * planner.INITIAL_DT / 2)[:2])
        <= planner.SPEED + 1e-9
        for sign in (-1, 1)
    )


def solve(terrain, guide, state, end_velocity):
    p, v, a = state
    local = copy(terrain)
    local.start = p - [0, 0, BODY]
    local.goal = guide[-1] - [0, 0, BODY]
    xy = guide[:, :2]
    q, knots = planner.initial(local, xy)
    dt = knots[4] - knots[3]
    for attempt in range(5):
        knots = (np.arange(len(q) + 4) - 3) * dt
        q[:3] = boundary(p, v, a, dt)
        q[-3:] = boundary(guide[-1], end_velocity, np.zeros(3), dt)
        loss = penalized_loss(local, q, knots, xy, dt, 80 * 4**attempt)
        result = planner.optimize(loss, q[3:-3], dt)
        if (
            not result.success
            or not np.isfinite(result.fun)
            or not np.isfinite(result.x).all()
        ):
            raise Rejected(str(result.message))
        q[3:-3] = result.x.reshape(-1, 3)
        # Blindly dilating the final knots would also change the entry derivatives.
        ratio = planner.retime(q, knots)[-4] / knots[-4]
        if ratio <= 1.00000001:
            return BSpline(knots, q, 3)
        if ratio > 1.03:
            dt *= ratio
    raise Rejected("derivative limits after five solves")


def check(terrain, curve):
    metrics = planner.measure(terrain, [(curve.c, curve.t)])
    if set(metrics["failed"]) - {"height", "grade", "clearance"}:
        raise Rejected(str(metrics["failed"]))
    return metrics


class Route:
    """Retain the common terrain and A* branch across local solves."""

    def __init__(self, terrain, xy):
        self.terrain = terrain
        if not np.allclose(xy[[0, -1]], [terrain.start[:2], terrain.goal[:2]]):
            raise ValueError("wrong guide endpoints")
        height = interp(terrain.height, terrain.index(xy))[0] + BODY
        height[[0, -1]] = [terrain.start[2] + BODY, terrain.goal[2] + BODY]
        self.xyz = np.column_stack((xy, height))
        self.arc = np.r_[
            0.0, np.cumsum(np.linalg.norm(np.diff(self.xyz, axis=0), axis=1))
        ]
        self.length = float(self.arc[-1])
        if not np.isfinite(self.length) or np.any(np.diff(self.arc) <= 0):
            raise ValueError("invalid guide")

    def at(self, s):
        return np.array([np.interp(s, self.arc, axis) for axis in self.xyz.T])

    def project(self, point, start, end):
        # Do not snap to a distant return leg on a switchback. Only search
        # the current guide interval, preferring earlier points in a tie.
        arc = self.arc
        ids = np.flatnonzero((arc >= start) & (arc <= end))
        points = self.xyz[ids, : len(point)]
        return float(arc[ids[np.linalg.norm(points - point, axis=1).argmin()]])

    def window(self, state, start, progress):
        before = perf_counter()
        end = min(progress + HORIZON, self.length)
        if start >= end:
            raise Rejected("no remaining local corridor")
        final = end == self.length
        middle = self.xyz[(self.arc > start + 1e-6) & (self.arc < end - 1e-6)]
        guide = np.vstack([state[0], middle, self.at(end)])
        direction = self.at(end + 0.20) - self.at(end - 0.20)
        speed = np.linalg.norm(direction[:2])
        if not final and speed < 1e-6:
            raise Rejected("undefined guide heading")
        velocity = np.zeros(3) if final else THROUGH_SPEED * direction / speed
        curve = solve(self.terrain, guide, state, velocity)
        jump = [float(np.linalg.norm(curve(0, i) - x)) for i, x in enumerate(state)]
        terminal = (guide[-1], velocity, np.zeros(3))
        if max(jump) > 1e-8 or any(
            np.linalg.norm(curve(curve.t[-4], i) - x) > 1e-8
            for i, x in enumerate(terminal)
        ):
            raise Rejected("invalid spline boundary")
        metrics = check(self.terrain, curve)
        return curve, dict(
            start_m=start,
            progress_m=progress,
            end_m=end,
            final=final,
            jump_pva=jump,
            metrics=metrics,
            solve_s=perf_counter() - before,
        )


def prepare_first(terrain, guide):
    route = Route(terrain, guide)
    state = (route.xyz[0], np.zeros(3), np.zeros(3))
    curve, first = route.window(state, 0.0, 0.0)
    config = dict(
        guide_xy=guide.tolist(),
        first=first,
        budget_s=route.length / THROUGH_SPEED,
        horizon_m=HORIZON,
        trigger_m=TRIGGER,
        through_speed=THROUGH_SPEED,
        speed=planner.SPEED,
        acceleration=planner.ACCEL,
    )
    return [(curve.c, curve.t)], dict(converged=True), config


class RollingTracker:
    """Replace the unused tail between policy ticks. The simulation clock
    pauses during each solve. Never treat a local endpoint as the finish.
    """

    def __init__(self, plan, tracker):
        config = plan["rolling"]
        if plan.get("scan_limits") != LIMITS or (
            config["horizon_m"],
            config["trigger_m"],
            config["through_speed"],
            config["speed"],
            config["acceleration"],
        ) != (HORIZON, TRIGGER, THROUGH_SPEED, planner.SPEED, planner.ACCEL):
            raise ValueError("rolling settings changed since preparation")
        terrain = Terrain(plan["scene"])
        if plan["direction"] == "down":
            terrain.start, terrain.goal = terrain.goal, terrain.start
        self.route = Route(terrain, np.array(config["guide_xy"]))
        self.tracker = tracker
        self.params = tracker.params
        self.curve = BSpline(plan["knots"], plan["poles"], 3)
        self.windows = [
            dict(
                config["first"],
                offset_s=0.0,
                used_s=0.0,
                knots=plan["knots"],
                poles=plan["poles"],
            )
        ]
        self.previous = None
        self.failure = None

    def _advance(self, xyz):
        old = self.windows[-1]
        if old["final"] or self.previous is None or self.previous.frozen:
            return
        t = old["used_s"]
        if t >= self.curve.t[-4]:
            raise Rejected("local reference expired before progress")
        if np.linalg.norm(self.previous.reference - self.curve(0)) < TRIGGER:
            return
        # Reference PVA determines the splice. Measured progress limits how
        # far ahead the new target may go when the robot trails the spline.
        state = tuple(self.curve(t, i) for i in range(3))
        # The two entry velocity poles are fixed by C2 continuity. Between
        # knots either can exceed the limit even when the old curve is legal.
        # Keep tracking it and retry on the next tick instead of clamping v/a.
        if not can_splice(state[1], state[2]):
            return
        start = self.route.project(state[0], old["start_m"], old["end_m"])
        progress = self.route.project(np.asarray(xyz[:2]), old["progress_m"], start)
        if progress <= old["progress_m"]:
            return
        curve, meta = self.route.window(state, start, progress)
        self.tracker.replace(curve.c, curve.t)
        self.curve = curve
        self.windows.append(
            dict(
                meta,
                offset_s=old["offset_s"] + t,
                used_s=0.0,
                pose_xyz=np.asarray(xyz).tolist(),
                knots=curve.t.tolist(),
                poles=curve.c.tolist(),
            )
        )

    def step(self, xyz, yaw, dt):
        from scan_tracking import ReplanFailed

        if self.failure:
            raise ReplanFailed(self.failure)
        try:
            self._advance(xyz)
            result = self.tracker.step(xyz, yaw, dt)
            active = self.windows[-1]
            active["used_s"] = result.elapsed
            if result.finished and not active["final"]:
                raise Rejected("local endpoint cannot complete the route")
        except Rejected as exc:
            self.failure = str(exc)
            raise ReplanFailed(self.failure) from exc
        self.previous = result
        return replace(result, elapsed=active["offset_s"] + result.elapsed)

    def report(self):
        # Do not count abandoned tails in the geometry of the tracked reference.
        used = [w for w in self.windows if w["used_s"] > 0]
        pieces = [(np.array(w["poles"]), np.array(w["knots"])) for w in used]
        metrics = (
            planner.measure(
                self.route.terrain, pieces, stop_times=[w["used_s"] for w in used]
            )
            if used
            else None
        )
        last = self.windows[-1]
        complete = last["final"] and last["used_s"] >= last["knots"][-4]
        return dict(
            windows=self.windows,
            used_metrics=metrics,
            failure=self.failure,
            reference_complete=complete,
            reference_s=sum(w["used_s"] for w in used),
            solve_s=sum(w["solve_s"] for w in self.windows),
        )
