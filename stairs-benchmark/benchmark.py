"""Run Go2 without a planner. Each direction gets its own physics process."""

import argparse
from datetime import datetime, timezone
from dataclasses import asdict
import hashlib
import importlib.metadata as packages
import json
import os
from pathlib import Path
import subprocess
import sys

from scene import DEFAULT, Flight

HERE = Path(__file__).resolve().parent


def run():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene", type=Path, default=DEFAULT)
    p.add_argument(
        "--out", type=Path, required=True, help="new directory; never overwritten"
    )
    p.add_argument("--direction", choices=["up", "down", "both"], default="both")
    p.add_argument("--speed", type=float, default=0.8)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--live", action="store_true", help="stream to loopback Rerun relay")
    args = p.parse_args()
    if not 0 < args.speed <= 2 or not 0 <= args.seed < 2**31:
        p.error("expected 0 < speed <= 2 m/s and a nonnegative 31-bit seed")
    if not os.environ.get("GO2_LAB") or not os.environ.get("GO2_POLICY"):
        p.error("source the Go2 environment first (see README)")
    lab = Path(os.environ["GO2_LAB"]).resolve()
    flight = Flight.load(args.scene)
    dest = args.out.resolve()
    directions = ["up", "down"] if args.direction == "both" else [args.direction]
    metadata = dict(
        created=datetime.now(timezone.utc).isoformat(),
        physics="newton_mjwarp",
        python=sys.version.split()[0],
        versions={
            n: packages.version(n)
            for n in (
                "torch",
                "isaaclab",
                "go2-rl-lab",
                "rsl-rl-lib",
                "newton",
                "warp-lang",
                "trimesh",
                "mujoco",
                "numpy",
            )
        },
        go2_lab_revision=subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=lab, text=True
        ).strip(),
        gpu=subprocess.check_output(
            ["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
            text=True,
        ).splitlines(),
        source_sha256={
            f.name: hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted(HERE.glob("*.py"))
        },
        directions=directions,
        live=args.live,
        seed=args.seed,
        speed=args.speed,
        status="running",
        results={},
    )
    dest.mkdir(parents=True, exist_ok=False)
    scene = dest / "scene.json"
    scene.write_text(json.dumps(asdict(flight), indent=2))

    def save():
        tmp = dest / "manifest.tmp"
        tmp.write_text(json.dumps(metadata, indent=2))
        tmp.replace(dest / "manifest.json")

    save()
    try:
        for way in directions:
            cmd = [
                sys.executable,
                "-u",
                str(HERE / "simulate.py"),
                "--viz",
                "none",
                "--scene",
                str(scene),
                "--direction",
                way,
                "--out",
                str(dest / way),
                "--speed",
                str(args.speed),
                "--seed",
                str(args.seed),
            ]
            if args.live:
                cmd.append("--live")
            print(f"{flight.id}: {way} → {dest / way}", flush=True)
            with (dest / f"{way}.log").open("x") as log:
                subprocess.run(
                    cmd, cwd=lab, stdout=log, stderr=subprocess.STDOUT, check=True
                )
            summary = json.loads((dest / way / "summary.json").read_text())
            result = {
                k: summary[k]
                for k in (
                    "success",
                    "end",
                    "seconds",
                    "ticks",
                    "mesh_sha256",
                    "policy_sha256",
                )
            }
            metadata["results"][way] = result
            save()
            print(way, result, flush=True)
    except BaseException:
        metadata["status"] = "interrupted"
        save()
        raise
    metadata["status"] = "complete"
    save()


if __name__ == "__main__":
    run()
