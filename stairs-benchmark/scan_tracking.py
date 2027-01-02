"""Simulation adapter to SCAN's C++ tracking step. No ROS or Unitree SDK."""

import ctypes as ct
from dataclasses import dataclass
from functools import lru_cache
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import weakref
from xml.etree import ElementTree

HERE = Path(__file__).resolve().parent
PLANNER = HERE.parent / "Stair-Height-Planner"
SCAN = HERE.parent / "SCAN-Planner"
MANAGE = SCAN / "src/planner/plan_manage"
ORDER = (
    "time_forward",
    "heading_error_threshold",
    "heading_resume_threshold",
    "kp_pos",
    "kp_yaw",
    "max_vxy",
    "max_vyaw",
    "finish_dist",
)
# go2_rl_lab 6c95d9f, tasks/mixed/env_cfg.py SingleObsCfg.velocity_commands
SCALES = (0.5, 1.0, 1.0)


def parameters():
    shared = ElementTree.parse(MANAGE / "launch/advanced_param.xml")
    launch = ElementTree.parse(SCAN / "tools/go2_navigation.launch")
    args = {a.get("name"): a.get("default") for a in launch.findall("arg")}
    values = {
        a.get("name").split("/")[-1]: a.get("value")
        for a in shared.findall("param")
        if a.get("name").startswith("closed_loop_controller/")
    }
    for a in launch.findall("node[@name='closed_loop_controller']/param"):
        if a.get("name") in ORDER:
            val = a.get("value")
            values[a.get("name")] = args[val[6:-1]] if val.startswith("$(arg ") else val
    p = {key: float(values[key]) for key in ORDER}
    p["max_vyaw"] = min(p["max_vyaw"], 1.0)
    if (
        not all(math.isfinite(v) and v > 0 for v in p.values())
        or p["heading_resume_threshold"] > p["heading_error_threshold"]
    ):
        raise ValueError("invalid SCAN controller parameters")
    return p


@lru_cache(maxsize=1)
def library():
    paths = [
        Path(os.getenv("EIGEN_INCLUDE", "/usr/include/eigen3")),
        *[Path(d) / "cmeel.prefix/include/eigen3" for d in sys.path if d],
        Path("/opt/homebrew/include/eigen3"),
        Path("/usr/local/include/eigen3"),
    ]
    eigen = next((p for p in paths if (p / "Eigen/Core").is_file()), None)
    if not eigen:
        raise RuntimeError("Set EIGEN_INCLUDE to the directory containing Eigen/Core")
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "scan_tracker.so"
        subprocess.run(
            [
                os.getenv("CXX", "c++"),
                "-std=c++14",
                "-O2",
                "-fPIC",
                "-shared",
                "-I",
                str(eigen),
                "-I",
                str(MANAGE / "include"),
                "-I",
                str(PLANNER),
                str(HERE / "scan_tracker.cpp"),
                "-o",
                str(lib),
            ],
            check=True,
        )
        dll = ct.CDLL(str(lib))
    ptr = ct.POINTER(ct.c_double)
    dll.tracker_new.argtypes = [ct.c_int, ptr, ptr, ptr]
    dll.tracker_new.restype = ct.c_void_p
    dll.tracker_append.argtypes = [ct.c_void_p, ct.c_int, ptr, ptr]
    dll.tracker_append.restype = ct.c_int
    dll.tracker_replace.argtypes = dll.tracker_append.argtypes
    dll.tracker_replace.restype = ct.c_int
    dll.tracker_step.argtypes = [ct.c_void_p] + [ct.c_double] * 5 + [ptr]
    dll.tracker_step.restype = ct.c_int
    dll.tracker_free.argtypes = [ct.c_void_p]
    dll.tracker_free.restype = None
    return dll


@dataclass(frozen=True)
class Step:
    command: tuple
    elapsed: float
    reference: tuple
    frozen: bool
    finished: bool


def spline_inputs(q, k):
    n = len(q)
    if not 4 <= n <= 2048 or len(k) != n + 4 or any(len(p) != 3 for p in q):
        raise ValueError("bad B-spline dimensions")
    points = (ct.c_double * (3 * n))(*(x for p in q for x in p))
    return n, points, (ct.c_double * len(k))(*k)


class Tracker:
    def __init__(self, plan):
        if plan["solve"]["status"] != "ok" or plan["degree"] != 3:
            raise ValueError("expected an accepted cubic trajectory")
        self.params = parameters()
        self.dll = library()
        self.handle = None
        for piece in [plan, *plan.get("continuation", [])]:
            n, points, knots = spline_inputs(piece["poles"], piece["knots"])
            if self.handle is None:
                self.handle = self.dll.tracker_new(
                    n,
                    points,
                    knots,
                    (ct.c_double * len(ORDER))(*(self.params[p] for p in ORDER)),
                )
                if not self.handle:
                    raise ValueError("invalid B-spline")
                weakref.finalize(self, self.dll.tracker_free, self.handle)
            elif self.dll.tracker_append(self.handle, n, points, knots):
                raise ValueError("invalid B-spline continuation")

    def replace(self, poles, knots):
        if self.dll.tracker_replace(self.handle, *spline_inputs(poles, knots)):
            raise ValueError("invalid B-spline replacement")

    def step(self, xyz, yaw, dt):
        if (
            len(xyz) != 3
            or not all(math.isfinite(v) for v in (*xyz, yaw, dt))
            or abs(yaw) > math.pi + 1e-6
            or not 0 < dt <= 0.2
        ):
            raise ValueError(
                "expected a finite pose, wrapped yaw in radians and 0 < dt <= .2"
            )
        out = (ct.c_double * 7)()
        state = self.dll.tracker_step(self.handle, dt, *xyz, yaw, out)
        if state < 0 or not all(map(math.isfinite, out)):
            raise RuntimeError("invalid tracking output")
        return Step(tuple(out[:3]), out[3], tuple(out[4:]), state == 1, state == 2)


class ReplanFailed(Exception):
    """The local planner could not extend the tracked reference."""


def make_tracker(plan):
    if plan.get("planner") == "xyz-rolling":
        directory = str(HERE.parent / "Stair-XYZ-Planner")
        if directory not in sys.path:
            sys.path.insert(0, directory)
        from rolling import RollingTracker

        return RollingTracker(plan, Tracker(plan))
    return Tracker(plan)


def encode_command(frame, command):
    for i, (value, scale) in enumerate(zip(command, SCALES)):
        frame[0, 6 + i] = float(value) * scale


def load_flight(plan):
    """Use the original triangle mesh and asset coordinates, including irregular steps."""
    import trimesh

    sys.path.insert(0, str(PLANNER))
    from isaac import scene_profile

    g, meta = scene_profile(plan["scene"], HERE)
    way = plan["direction"]
    if (
        plan["frame"] != "asset_local_z_up_m"
        or meta["sha256"] != plan["obj_sha256"]
        or meta[way][0]["surface_xyz"] != plan["start_surface"]
        or meta["up" if way == "down" else "down"][0]["surface_xyz"]
        != plan["end_surface"]
    ):
        raise ValueError("trajectory and asset do not match")
    assets = HERE / "urban/assets" if "usd" in meta else HERE / "assets"
    mesh = trimesh.load_mesh(assets / meta["obj"], process=False)
    lo, hi = mesh.bounds
    # TerrainGenerator translates a tile by half its configured size.
    # A symmetric bounding box leaves the asset origin invariant.
    a = max(abs(float(lo[0])), abs(float(hi[0])))
    w = 2 * max(abs(float(lo[1])), abs(float(hi[1])))
    edge = g["steps"][-1][0] + g["x_origin"]
    spec = dict(
        id=plan["scene"],
        width=meta["width"],
        height=g["steps"][-1][1],
        first_edge=g["steps"][0][0] + g["x_origin"],
        last_edge=edge,
        rises=len(g["steps"]),
        obj_sha256=meta["sha256"],
    )
    if abs(spec["first_edge"] + edge) > 1e-6 or abs(edge + 1.20 + g["x_origin"]) > 1e-6:
        raise ValueError("unsupported spawn or landing geometry")
    return mesh, spec, a, w
