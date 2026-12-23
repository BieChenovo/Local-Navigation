"""Validation against the exported triangles, independent of Rerun."""

import numpy as np


def verify(s, b, mesh):
    if (
        not mesh.is_volume
        or not mesh.is_watertight
        or mesh.body_count != 1
        or not mesh.is_winding_consistent
    ):
        raise ValueError(f"not one oriented closed solid: {mesh.body_count} components")
    if not np.isfinite(mesh.vertices).all() or mesh.area_faces.min() < 1e-12:
        raise ValueError(f"invalid triangle, min area {mesh.area_faces.min()}")
    if not mesh.unique_faces().all():
        raise ValueError("duplicate triangle")
    height = (
        sum(s["flights"]) * s["rise"]
        + s.get("lift", 0)
        + sum(s.get("rise_delta", {}).values())
    )
    if not all(abs(m["surface_xyz"][2] - height) < 1e-6 for m in b.ends):
        raise ValueError("wrong upper elevation")
    # Test each surface from 3cm above it, not from above the building:
    # several flights may occupy the same XY at different heights.
    points = np.array([x[:3] for x in b.probes])
    hits, ids, _ = mesh.ray.intersects_location(
        points + [0, 0, 0.03],
        np.tile([0.0, 0.0, -1.0], (len(points), 1)),
        multiple_hits=False,
    )
    err = np.full(len(points), np.inf)
    err[ids] = abs(hits[:, 2] - points[ids, 2])
    if err.max() > 0.0001:
        raise ValueError(f"surface mismatch {err.max()} at {b.probes[np.argmax(err)]}")
    if s["kind"] == "spiral":
        idx = [j for j, x in enumerate(b.probes) if x[-1] in ("tread", "spawn")]
        p = points[idx]
        q, ii, _ = mesh.ray.intersects_location(
            p + [0, 0, 0.01], np.tile([0.0, 0.0, 1.0], (len(p), 1)), multiple_hits=False
        )
        if not len(ii) or (q[:, 2] - p[ii, 2]).min() < 2.0:
            raise ValueError("missing overlap or inadequate spiral clearance")
    return dict(
        components=int(mesh.body_count),
        probes=len(points),
        max_error_mm=round(float(err.max() * 1000), 6),
        triangles=len(mesh.faces),
    )
