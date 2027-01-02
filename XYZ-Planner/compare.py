"""Paired offline reference generation and optional isolated Isaac Lab rollouts."""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
from scipy.interpolate import BSpline

from baseline import compile_scan, plan_scan
from planner import fit, measure
from scan_limits import LIMITS, THROUGH_SPEED
from terrain import SCENES, Rejected, Terrain

BENCH = Path(__file__).resolve().parents[1] / "stairs-benchmark"
sys.path.insert(0, str(BENCH))
from scan_tracking import Tracker, make_tracker  # noqa: E402,F401 - Tracker used by test_xyz


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")


def prepare(terrain, guide, direction, method, binary, folder):
    meta = terrain.meta
    start = meta[direction][0]
    goal = meta["down" if direction == "up" else "up"][0]
    plan = dict(
        protocol="urban-v1",
        scene=meta["id"],
        planner=method,
        direction=direction,
        frame="asset_local_z_up_m",
        yaw_deg=start["yaw_deg"],
        obj=meta["obj"],
        obj_sha256=meta["sha256"],
        start_surface=start["surface_xyz"],
        end_surface=goal["surface_xyz"],
        degree=3,
        scan_limits=LIMITS,
    )
    if method == "scan":
        segments, info = plan_scan(terrain, guide, binary, folder)
    elif method == "xyz":
        segments, info = fit(terrain, guide)
    elif method == "xyz-rolling":
        from rolling import prepare_first

        segments, info, plan["rolling"] = prepare_first(terrain, guide)
    else:
        raise ValueError("unknown planner")

    metrics = measure(terrain, segments)
    pieces, samples = [], []
    duration = 0.0
    previous = None
    largest_jump = 0.0
    for i, (q, k) in enumerate(segments):
        curve = BSpline(k, q, 3)
        ts = np.linspace(k[3], k[-4], 1 + math.ceil((k[-4] - k[3]) / 0.02))
        p = curve(ts)
        if previous is not None:
            largest_jump = max(largest_jump, float(np.linalg.norm(p[0] - previous)))
        previous = p[-1]
        samples.append(
            np.column_stack(
                (duration + ts - k[3], p, curve(ts, 1), np.full(len(ts), i))
            )
        )
        duration += float(k[-4] - k[3])
        pieces.append(dict(poles=q.tolist(), knots=k.tolist()))
    metrics["max_join_jump_m"] = largest_jump
    if largest_jump > 0.1:
        metrics["failed"].append("join")
    # Return an honest simulation candidate even if it misses a *diagnostic*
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
    plan.update(
        **pieces[0],
        continuation=pieces[1:],
        duration=duration,
        metrics=metrics,
        solve=dict(status=status, **info),
    )
    np.savetxt(
        folder / "reference.csv",
        np.concatenate(samples),
        delimiter=",",
        comments="",
        header="time,x,y,z,vx,vy,vz,segment",
    )
    save(folder / "plan.json", plan)
    return plan


def simulate(folder, way, seed, lab):
    cmd = [
        sys.executable,
        "-u",
        str(BENCH / "simulate.py"),
        "--viz",
        "none",
        "--navigation-plan",
        str(folder / "plan.json"),
        "--direction",
        way,
        "--out",
        str(folder / "rollout"),
        "--seed",
        str(seed),
    ]
    with (folder / "simulation.log").open("x") as log:
        subprocess.run(cmd, cwd=lab, stdout=log, stderr=subprocess.STDOUT, check=True)
    result = json.loads((folder / "rollout/summary.json").read_text())
    if (
        result["plan_sha256"]
        != hashlib.sha256((folder / "plan.json").read_bytes()).hexdigest()
    ):
        raise ValueError("wrong rollout plan")
    return result


def trial(folder, scene, way, method, seed, binary, lab, inputs):
    row = dict(
        scene=scene,
        direction=way,
        planner=method,
        seed=seed,
        planning="pending",
        simulation="not_run",
        success=None,
    )
    folder.mkdir(parents=True)
    try:
        if isinstance(inputs, Exception):
            raise inputs
        terrain, guide = inputs
        t0 = time.perf_counter()
        plan = prepare(terrain, guide, way, method, binary, folder)
        metrics = plan["metrics"]
        row.update(
            planning=plan["solve"]["status"],
            reference_pass=not metrics["failed"],
            flags=",".join(metrics["failed"]),
            plan_s=time.perf_counter() - t0,
            duration_s=plan["duration"],
            length_xy_m=metrics["length_xy_m"],
            max_height_error_m=metrics["max_height_error_m"],
            min_side_margin_m=metrics["min_side_margin_m"],
            max_grade_deg=metrics["max_grade_deg"],
            min_vertical_margin_m=metrics["min_vertical_margin_m"],
            max_vxy=metrics["max_vxy"],
            max_speed_3d=metrics["max_speed_3d"],
            max_accel_3d=metrics["max_accel_3d"],
            max_accel_axis=metrics["max_accel_axis"],
        )
        if method == "xyz-rolling":
            row["initial_duration_s"] = row.pop("duration_s")
            row["initial_flags"] = row["flags"]
            row["reference_pass"] = None
            row["metrics_scope"] = "first_window"
        if row["planning"] == "ok":
            tracker = make_tracker(plan)
            yaw = math.radians(plan["yaw_deg"])
            tracker.step(
                plan["poles"][0], math.atan2(math.sin(yaw), math.cos(yaw)), 0.02
            )
            if lab is not None:
                row["simulation"] = "running"
                result = simulate(folder, way, seed, lab)
                if method == "xyz-rolling":
                    log = result["rolling"]
                    row.update(
                        windows=log["window_count"],
                        rolling_solve_s=log["solve_s"],
                        duration_s=log["reference_s"],
                        budget_s=log["budget_s"],
                        episode_cap_s=log["episode_cap_s"],
                        replan_failure=log["failure"],
                    )
                    used = log["used_metrics"]
                    if used:
                        row.update(
                            metrics_scope="tracked_prefixes",
                            flags=",".join(used["failed"]),
                        )
                        for key in used.keys() & row.keys():
                            row[key] = used[key]
                        if log["reference_complete"]:
                            row["reference_pass"] = not used["failed"]
                    if log["failure"]:
                        row.update(planning="replan_failed", flags=log["failure"])
                row.update(
                    simulation=result["end"],
                    success=result["success"],
                    xy_error_m=result["xy_error_m"],
                    seconds=result["seconds"],
                    max_tilt_deg=result["max_tilt_deg"],
                    tracking_rmse_xy_m=result["tracking_rmse_xy_m"],
                    tracking_rmse_z_m=result["tracking_rmse_z_m"],
                )
    except Rejected as error:
        row.update(planning="rejected", flags=str(error))
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        if row["simulation"] == "running":
            row["simulation"] = "error"
        else:
            row["planning"] = "error"
        row["error"] = str(error)
    save(folder / "result.json", row)
    print(
        scene,
        way,
        method,
        row["planning"],
        row.get("flags", ""),
        row["simulation"],
        row.get("error", ""),
        flush=True,
    )
    return row


def comparison(rows):
    """Do not count missing plans or infrastructure errors as physical trials."""
    totals = {}
    for planner in sorted({r["planner"] for r in rows}):
        records = [r for r in rows if r["planner"] == planner]
        finished = [r for r in records if r["success"] is not None]
        totals[planner] = dict(
            requested=len(records),
            planned=sum(r["planning"] == "ok" for r in records),
            reference_pass=sum(bool(r.get("reference_pass")) for r in records),
            simulated=len(finished),
            reached=sum(r["success"] for r in finished) if finished else None,
            errors=sum("error" in r for r in records),
        )
        if planner == "xyz-rolling":
            totals[planner].update(
                reference_evaluated=sum(
                    r.get("reference_pass") is not None for r in records
                ),
                replan_failed=sum(r["planning"] == "replan_failed" for r in records),
            )
    pairs = {}
    for row in rows:
        if row["success"] is not None:
            key = (row["scene"], row["direction"], row["seed"])
            pairs.setdefault(key, {})[row["planner"]] = row["success"]
    paired = [v for v in pairs.values() if "xyz" in v and "scan" in v]
    return dict(
        totals=totals,
        paired_simulations=len(paired),
        both_reached=sum(p["scan"] and p["xyz"] for p in paired),
        only_scan=sum(p["scan"] and not p["xyz"] for p in paired),
        only_xyz=sum(p["xyz"] and not p["scan"] for p in paired),
    )


def write_summary(root, rows):
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (root / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    save(root / "comparison.json", comparison(rows))


def revision():
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=BENCH,
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
    except (FileNotFoundError, subprocess.CalledProcessError):
        return None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenes",
        nargs="+",
        choices=SCENES,
        default=SCENES,
        help="scene IDs to run (default: every scene in urban/assets/catalog.json)",
    )
    parser.add_argument("--direction", choices=["up", "down", "both"], default="both")
    parser.add_argument(
        "--planner", choices=["xyz", "xyz-rolling", "scan", "both"], default="both"
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--simulate", action="store_true", help="run Isaac Lab on the GPU"
    )
    mode.add_argument("--prepare-only", action="store_true", help="no physics, default")
    args = parser.parse_args(argv)
    args.scenes = list(dict.fromkeys(args.scenes))
    return args, parser


def main(argv=None):
    args, parser = parse_args(argv)
    methods = ["scan", "xyz"] if args.planner == "both" else [args.planner]
    directions = ["up", "down"] if args.direction == "both" else [args.direction]
    lab = None
    if args.simulate:
        if not os.getenv("GO2_LAB") or not os.getenv("GO2_POLICY"):
            parser.error("source stairs-benchmark/env.sh first")
        lab = Path(os.environ["GO2_LAB"]).resolve()
        if not lab.is_dir() or not Path(os.environ["GO2_POLICY"]).is_file():
            parser.error("GO2_LAB or GO2_POLICY is missing")
    root = args.out.resolve()
    if root.exists():
        parser.error("choose a new output directory")
    root.mkdir(parents=True)
    save(
        root / "config.json",
        dict(
            source_commit=revision(),
            scenes=args.scenes,
            directions=directions,
            methods=methods,
            scan_limits=LIMITS,
            through_speed=THROUGH_SPEED,
            seed=args.seed,
            simulate=args.simulate,
        ),
    )
    rows = []
    with tempfile.TemporaryDirectory() as temp:
        binary = Path(temp) / "scan"
        if "scan" in methods:
            compile_scan(binary)
        for scene in args.scenes:
            try:
                terrain = Terrain(scene)
                guide = terrain.guide()
            except (Rejected, OSError, ValueError) as e:
                # Record shared map failures for both methods, then try the next scene.
                terrain = None
                failure = e
            for direction in directions:
                base = root / scene / direction
                base.mkdir(parents=True)
                if terrain is None:
                    inputs = failure
                else:
                    if direction == "down":
                        guide = guide[::-1].copy()
                        terrain.start, terrain.goal = terrain.goal, terrain.start
                    inputs = terrain, guide
                    np.savetxt(
                        base / "guide.csv",
                        guide,
                        delimiter=",",
                        comments="",
                        header="x,y",
                    )
                for method in methods:
                    rows.append(
                        trial(
                            base / method,
                            scene,
                            direction,
                            method,
                            args.seed,
                            binary,
                            lab,
                            inputs,
                        )
                    )
                    write_summary(root, rows)
    if any("error" in row for row in rows):
        raise SystemExit("infrastructure or solver error, see summary.csv")
    print(json.dumps(comparison(rows), indent=2))
    print(root / "summary.csv")


if __name__ == "__main__":
    main()
