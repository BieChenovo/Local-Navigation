"""Optimise an entire cubic XYZ reference on a connected terrain raster."""

import math

import numpy as np
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize
from scipy.sparse import csr_matrix

from terrain import BAND, BODY, CLEAR, GRADE, OFFSET, PADDING, RADIUS, interp

SPEED = 0.48
ACCEL = 0.75


def resample(xy, spacing):
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    t = np.linspace(0, s[-1], max(4, int(math.ceil(s[-1] / spacing))) + 1)
    return np.column_stack([np.interp(t, s, col) for col in xy.T])


def initial(terrain, guide):
    xy = resample(guide, 0.18)
    xy[1:-1] = gaussian_filter1d(xy, 0.95, axis=0)[1:-1]
    z = interp(terrain.height, terrain.index(xy))[0] + BODY
    z[0], z[-1] = terrain.start[2] + BODY, terrain.goal[2] + BODY
    q = np.pad(np.column_stack((xy, z)), ((2, 2), (0, 0)), mode="edge")
    return q, (np.arange(len(q) + 4) - 3) * 0.41


def basis(knots, subdivisions):
    n = len(knots) - 4
    b = BSpline(knots, np.eye(n), 3)
    ts = np.linspace(knots[3], knots[-4], (n - 3) * subdivisions + 1)
    return tuple(csr_matrix(b(ts, i)) for i in range(3))


def tangents(v, start, end):
    speed = np.linalg.norm(v[:, :2], axis=1)
    unit = v[:, :2] / np.maximum(speed[:, None], 1e-7)
    unit[speed < 1e-7] = start
    if speed[-1] < 1e-7:
        unit[-1] = end
    return speed, unit


def direction(xy):
    return xy / np.linalg.norm(xy)


def objective(terrain, base, knots, guide):
    B, V, A = basis(knots, 10)
    seed = B @ base
    start, end = direction(guide[1] - guide[0]), direction(guide[-1] - guide[-2])

    def loss(flat):
        q = base.copy()
        q[3:-3] = flat.reshape(-1, 3)
        p, v, a = B @ q, V @ q, A @ q
        dp, dv = np.zeros_like(p), np.zeros_like(p)
        speed, unit = tangents(v, start, end)
        # Half squared residuals. Re-query the support at every new XY.
        h, dh = interp(terrain.height, terrain.index(p[:, :2]))
        err = p[:, 2] - h - BODY
        excess = np.sign(err) * np.maximum(0.0, np.abs(err) - (BAND - 0.006))
        cost = np.sum(err**2 + 80 * excess**2)
        force = err + 80 * excess
        dp[:, 2] += force
        dp[:, :2] -= dh * force[:, None]

        # Stay in the A* corridor without locking the horizontal control points.
        delta = p[:, :2] - seed[:, :2]
        cost += 0.16 * np.sum(delta**2) + 0.022 * np.sum(a * a)
        dp[:, :2] += 0.16 * delta
        da = 0.022 * a
        for value, norm, limit, grad in (
            (v[:, :2], speed, SPEED, dv[:, :2]),
            (a, np.linalg.norm(a, axis=1), ACCEL, da),
        ):
            d = np.maximum(norm - limit, 0.0)
            cost += 4 * np.sum(d * d)
            grad += 4 * value * (d / np.maximum(norm, 1e-8))[:, None]

        slope = GRADE - 0.012
        d = np.maximum(np.abs(v[:, 2]) - slope * speed, 0.0)
        cost += 100 * np.sum(d * d)
        dv[:, 2] += 100 * d * np.sign(v[:, 2])
        dv[:, :2] -= 100 * slope * d[:, None] * unit

        # Upper surface and unsupported-space distance at both disk centres.
        # The chain rule includes the change in heading as XY velocity changes.
        for arm in (-OFFSET, OFFSET):
            ij = terrain.index(p[:, :2] + arm * unit)
            high, grad_high = interp(terrain.envelope, ij)
            side, grad_side = interp(terrain.distance, ij)
            low = np.maximum(high + CLEAR + 0.026 - p[:, 2], 0.0)
            near = np.maximum(RADIUS + PADDING + 0.01 - side, 0.0)
            cost += 180 * np.sum(low**2 + near**2)
            dp[:, 2] -= 180 * low
            df = 180 * (low[:, None] * grad_high - near[:, None] * grad_side)
            dp[:, :2] += df
            normal = df - unit * np.sum(unit * df, axis=1)[:, None]
            dv[:, :2] += (
                arm
                * normal
                * np.where(speed > 1e-7, 1 / np.maximum(speed, 1e-7), 0)[:, None]
            )

        gradient = B.T @ dp + V.T @ dv + A.T @ da
        return 0.5 * cost, gradient[3:-3].ravel()

    return loss


def retime(q, k):
    """Uniform dilation bounds all derivative control points, for both planners."""
    curve = BSpline(k, q, 3)
    vel = curve.derivative().c
    acc = curve.derivative(2).c
    scale = max(
        1.0,
        np.linalg.norm(vel[:, :2], axis=1).max() / SPEED,
        math.sqrt(np.linalg.norm(acc, axis=1).max() / ACCEL),
    )
    return (k - k[3]) * scale


def fit(terrain, guide):
    q, k = initial(terrain, guide)
    loss = objective(terrain, q, k, guide)
    result = minimize(
        loss,
        q[3:-3].ravel(),
        jac=True,
        method="L-BFGS-B",
        options=dict(maxiter=380, maxcor=20, ftol=1e-10),
    )
    qp = q.copy()
    qp[3:-3] = result.x.reshape(-1, 3)
    if not np.isfinite(qp).all() or not np.isfinite(result.fun):
        raise ValueError("non-finite optimisation")
    report = dict(
        converged=bool(result.success),
        reason=str(result.message),
        iterations=int(result.nit),
        cost=float(result.fun),
        max_pole_change=np.abs(qp - q).max(0).tolist(),
    )
    return [(qp, retime(qp, k))], report


def measure(terrain, segments):
    """Common post-check. Query the unsmoothed disk maximum independently."""
    chunks, velocity, accel = [], [], []
    for q, k in segments:
        b = BSpline(k, q, 3)
        t = np.linspace(k[3], k[-4], max(501, 64 * (len(q) - 3) + 1))
        chunks.append(b(t))
        velocity.append(b(t, 1))
        accel.append(b(t, 2))
    p, v = np.concatenate(chunks), np.concatenate(velocity)
    if not np.isfinite(p).all() or not np.isfinite(v).all():
        raise ValueError("non-finite samples")
    xy = p[:, :2]
    speed, unit = tangents(v, direction(xy[1] - xy[0]), direction(xy[-1] - xy[-2]))
    h = interp(terrain.height, terrain.index(xy))[0]
    error = abs(p[:, 2] - h - BODY)
    angle = np.degrees(np.arctan2(abs(v[:, 2]), np.maximum(speed, 1e-8)))
    side, gap = np.inf, np.inf
    for arm in (-OFFSET, OFFSET):
        ij = terrain.index(xy + arm * unit)
        margin = interp(terrain.distance, ij)[0] - RADIUS
        idx = np.rint(np.clip(ij, 0, np.subtract(terrain.high.shape, 1))).astype(int)
        roof = terrain.high[tuple(idx.T)]
        gap = min(gap, (p[:, 2] - roof - CLEAR).min())
        side = min(side, margin.min())
    checks = dict(
        support=side >= 0,
        clearance=gap >= -1e-6,
        grade=angle.max() <= 30.001,
        height=error.max() <= BAND + 1e-6,
        speed=speed.max() <= SPEED + 1e-6,
        acceleration=np.linalg.norm(np.concatenate(accel), axis=1).max()
        <= ACCEL + 1e-6,
    )
    return dict(
        failed=[key for key, ok in checks.items() if not ok],
        max_height_error_m=float(error.max()),
        max_grade_deg=float(angle.max()),
        min_side_margin_m=float(side),
        min_vertical_margin_m=float(gap),
        length_xy_m=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
        max_vxy=float(speed.max()),
    )
