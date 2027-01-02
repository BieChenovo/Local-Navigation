"""SCAN's C++ local planner fed a static surface map and successive A* subgoals."""

from pathlib import Path
import os
import shutil
import subprocess
import sys
import tempfile

import numpy as np
from scipy.interpolate import BSpline

from planner.optimizer import resample
from planner.limits import LIMITS, THROUGH_SPEED
from mapping.terrain import BODY, CELL, Rejected, interp

HERE = Path(__file__).resolve().parent


def compile_scan(output, repo=HERE.parent):
    paths = [
        Path(os.environ.get("EIGEN_INCLUDE", "/usr/include/eigen3")),
        *[Path(p) / "cmeel.prefix/include/eigen3" for p in sys.path if p],
        Path("/opt/homebrew/include/eigen3"),
        Path("/usr/local/include/eigen3"),
    ]
    eigen = next((p for p in paths if (p / "Eigen/Core").is_file()), None)
    if eigen is None:
        raise RuntimeError("Set EIGEN_INCLUDE to the directory containing Eigen/Core")
    src = repo / "SCAN-Planner/src/planner"
    adapter = HERE / "scan_adapter"
    includes = [adapter / "include", eigen, src] + [
        src / name / "include"
        for name in ("bspline_opt", "path_searching", "traj_utils", "plan_manage")
    ]
    cxx = os.environ.get("CXX") or shutil.which("c++")
    if not cxx:
        raise RuntimeError("missing C++14 compiler")
    subprocess.run(
        [
            cxx,
            "-std=c++14",
            "-O1",
            "-Wno-narrowing",
            *[f"-DGO2_{name.upper()}={value}" for name, value in LIMITS.items()],
            *["-I" + str(i) for i in includes],
            str(adapter / "run.cpp"),
            "-o",
            str(output),
        ],
        check=True,
    )


def write_map(t, path):
    # Surface samples and vertical transitions in the same 2.5 cm grid as XYZ.
    # Down-quantize to unique 5 cm voxel indices just once for the C++ shim.
    top = t.raw
    good = np.isfinite(top)
    i, j = np.nonzero(good)
    top_k = np.floor(20 * top[i, j] + 1e-7).astype(int)
    bottom = top[i, j].copy()
    for a, b in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        h = top[i + a, j + b]
        bottom = np.minimum(bottom, np.where(np.isfinite(h), h, 0.0))
    n = top_k - np.floor(bottom * 20 + 1e-7).astype(int) + 1
    xy = t.origin + CELL * np.column_stack((i, j))
    z = np.repeat(top_k + n.cumsum() - n, n) - np.arange(n.sum())
    cells = np.column_stack((np.repeat(np.floor(20 * xy).astype(int), n, axis=0), z))
    np.savetxt(
        path,
        (np.unique(cells, axis=0) + 0.5) * 0.05,
        fmt="%.4f",
        header="DATA ascii",
        comments="",
    )


def targets(terrain, guide, lift=0.0):
    """Split the shared guide at bends and grade changes before local SCAN calls."""
    from scipy.ndimage import gaussian_filter1d
    from mapping.terrain import CLEAR, OFFSET

    xy = resample(guide, 0.05)
    xy[1:-1] = gaussian_filter1d(xy, 2, axis=0)[1:-1]
    tangent = np.gradient(xy, axis=0)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    z = interp(terrain.height, terrain.index(xy))[0] + BODY + lift
    for arm in [-OFFSET, OFFSET]:
        high = interp(terrain.envelope, terrain.index(xy + arm * tangent))[0]
        z = np.maximum(z, high + CLEAR + 0.026)
    z[0], z[-1] = terrain.start[2] + BODY, terrain.goal[2] + BODY
    p = np.column_stack((xy, z))
    dist = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    # Longest chord within both the lateral and vertical tolerances.
    cuts = [0]
    while cuts[-1] < len(p) - 1:
        a = cuts[-1]
        b = min(len(p) - 1, int(np.searchsorted(dist, dist[a] + 2.75)) - 1)
        while b > a + 1:
            if b < len(p) - 1 and dist[-1] - dist[b] < 0.45:
                b -= 1
                continue
            t = (dist[a:b] - dist[a]) / (dist[b] - dist[a])
            delta = p[a:b] - p[a] - t[:, None] * (p[b] - p[a])
            if (
                np.max(np.linalg.norm(delta[:, :2], axis=1)) < 0.13
                and np.max(abs(delta[:, 2])) < 0.07
            ) or dist[b] - dist[a] < 0.65:
                break
            b -= 1
        cuts.append(b)
    v = np.zeros_like(p)
    v[1:-1, :2] = THROUGH_SPEED * tangent[1:-1]
    v[1:-1, 2] = THROUGH_SPEED * np.gradient(gaussian_filter1d(z, 3.0), dist)[1:-1]
    return np.column_stack((p[cuts], v[cuts]))


def plan_scan(terrain, guide, binary, folder):
    # Retry only on local rejection. No access to the XYZ solution.
    attempts = []
    for lift in (0.0, 0.05):
        try:
            segments, info = attempt(terrain, guide, binary, folder, lift)
            return segments, dict(info, failed_attempts=attempts, lift_m=lift)
        except Rejected as error:
            attempts.append(str(error))
    raise Rejected(" / ".join(attempts))


def attempt(terrain, guide, binary, folder, lift):
    anchors = targets(terrain, guide, lift)
    name = f"scan-{round(lift * 100)}cm"
    np.savetxt(
        folder / (name + ".csv"),
        anchors,
        delimiter=",",
        header="x,y,z,vx,vy,vz",
        comments="",
    )
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        write_map(terrain, tmp / "map")
        np.savetxt(tmp / "targets", anchors)
        with (folder / (name + ".log")).open("w") as log:
            subprocess.run(
                [
                    str(binary),
                    str(tmp / "map"),
                    str(tmp / "targets"),
                    str(tmp / "result"),
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                check=True,
                timeout=60,
            )
        lines = (tmp / "result").read_text().splitlines()
    blocks = []
    for line in lines:
        row = line.split()
        if row[0] == "rejected":
            raise Rejected(
                f"SCAN rejected subgoal {len(blocks) + 1}/{len(anchors) - 1}"
            )
        if row[0] == "knots":
            blocks.append(([], np.array(row[1:], float)))
        elif row[0] == "Q":
            blocks[-1][0].append(list(map(float, row[1:])))
        else:
            raise ValueError("bad SCAN result")
    if len(blocks) != len(anchors) - 1:
        raise ValueError("missing SCAN segment")
    segments = []
    errors = []
    for i, (p, k) in enumerate(blocks):
        q = np.array(p)
        curve = BSpline(k, q, 3)
        errors.extend(
            np.linalg.norm(curve([k[3], k[-4]]) - anchors[i : i + 2, :3], axis=1)
        )
        # SCAN has already refined and limited this segment. Keep its timing.
        segments.append((q, k))
    if max(errors) > 0.10:
        raise Rejected("SCAN segment endpoint deviated by >0.10 m")
    return segments, dict(subgoals=len(blocks), max_anchor_error_m=float(max(errors)))
