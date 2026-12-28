"""Generate accepted height plans and follow them with SCAN in Isaac Lab."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "Stair-Height-Planner"))
# ruff: noqa: E402
from isaac import SCENES, export_plan, save_plan, scene_profile
from run import build
from scan_tracking import Tracker


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene", choices=SCENES, required=True)
    p.add_argument("--direction", choices=["up", "down", "both"], default="both")
    p.add_argument("--out", type=Path, required=True, help="new output directory")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument(
        "--prepare-only",
        action="store_true",
        help="build and check references without Isaac Lab",
    )
    args = p.parse_args()
    root = args.out.resolve()
    if root.exists():
        p.error("choose a new output directory")
    if not args.prepare_only:
        if not os.getenv("GO2_LAB") or not os.getenv("GO2_POLICY"):
            p.error("source the stairs-benchmark environment first")
        lab = Path(os.environ["GO2_LAB"]).resolve()
    terrain, meta = scene_profile(args.scene, HERE)
    build()
    directions = ["up", "down"] if args.direction == "both" else [args.direction]
    root.mkdir(parents=True, exist_ok=False)
    accepted = True
    for way in directions:
        plan = export_plan(args.scene, way, terrain, meta)
        save_plan(plan, root / "plans" / way)
        print(args.scene, way, plan["solve"]["status"], flush=True)
        if plan["solve"]["status"] != "ok":
            accepted = False
            continue
        tracker = Tracker(plan)
        tracker.step(plan["poles"][0], 0.0 if way == "up" else math.pi, 0.02)
    if not accepted:
        raise SystemExit("planner rejected a direction; no simulation started")
    if args.prepare_only:
        return
    for way in directions:
        cmd = [
            sys.executable,
            "-u",
            str(HERE / "simulate.py"),
            "--viz",
            "none",
            "--height-plan",
            str(root / "plans" / way / "plan.json"),
            "--direction",
            way,
            "--out",
            str(root / way),
            "--seed",
            str(args.seed),
        ]
        with (root / (way + ".log")).open("x") as log:
            subprocess.run(
                cmd, cwd=lab, stdout=log, stderr=subprocess.STDOUT, check=True
            )
        summary = json.loads((root / way / "summary.json").read_text())
        print(way, summary["end"], "success", summary["success"], flush=True)


if __name__ == "__main__":
    main()
