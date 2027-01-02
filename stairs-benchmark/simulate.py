"""Single isolated Newton rollout. Run via benchmark.py or track.py."""

import argparse
from pathlib import Path
import hashlib
import json
import sys
import os
import math
from scene import Flight
from score import check_goal_xy, score
from isaaclab.app import add_launcher_args, launch_simulation

sys.path.insert(0, str(Path(os.environ["GO2_LAB"]) / "scripts/rsl_rl"))
import runtime_args

parser = argparse.ArgumentParser()
parser.set_defaults(video=False)
source = parser.add_mutually_exclusive_group(required=True)
source.add_argument("--scene", type=Path)
source.add_argument("--height-plan", type=Path)
parser.add_argument("--seed", type=int, required=True)
parser.add_argument("--live", action="store_true")
parser.add_argument("--direction", choices=["up", "down"], required=True)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--speed", type=float, default=0.80)
add_launcher_args(parser)
args = parser.parse_args()
if args.height_plan and args.live:
    parser.error(
        "the procedural straight-flight viewer does not represent Urban meshes"
    )
args.physics = "newton_mjwarp"
args.device = "cuda:0"
runtime_args.bootstrap_runtime(args)
# Task registration must follow runtime selection.
# ruff: noqa: E402
import go2_rl_lab.tasks  # noqa: F401
from go2_rl_lab.utils.parser_cfg import parse_env_cfg
from isaaclab.terrains import TerrainGeneratorCfg, TerrainImporter, SubTerrainBaseCfg
import gymnasium as gym
import numpy as np
import torch
from scipy.spatial.transform import Rotation

plan = None
tracker = None
urban = False
rolling = False
if args.height_plan:
    from scan_tracking import (
        ReplanFailed,
        make_tracker,
        encode_command,
        load_flight,
        SCALES,
    )

    plan = json.loads(args.height_plan.read_text())
    if plan["direction"] != args.direction:
        raise ValueError("direction does not match the reference")
    tracker = make_tracker(plan)
    rolling = plan.get("planner") == "xyz-rolling"
    budget = plan["rolling"]["budget_s"] if rolling else plan["duration"]
    urban = plan.get("protocol") == "urban-v1"
    if urban:
        from urban_tracking import load_urban, outside, score_urban, spawn

        asset_mesh, spec, A, W = load_urban(plan)
    else:
        asset_mesh, spec, A, W = load_flight(plan)
        half = spec["last_edge"]
else:
    flight = Flight.load(args.scene)
    spec = flight.describe()
    W = flight.width
    half = flight.edge
    A = half + flight.landing
way = 1 if args.direction == "up" else -1
start_z = 0 if way == 1 else spec["height"]
initial = (
    spawn(spec)
    if urban
    else dict(
        x=-way * (half + 1.20), y=0.0, z=start_z, yaw=0.0 if way == 1 else math.pi
    )
)
out = args.out
out.mkdir(exist_ok=False, parents=True)


def stairs(difficulty, cfg):
    mesh = asset_mesh.copy() if plan else flight.mesh()
    mesh.export(out / "stairs.obj")
    mesh.apply_translation([A, W / 2, 0.0])
    return [mesh], np.array([A, W / 2, 0.0])


def settings():
    cfg = parse_env_cfg(
        "go2-flat",
        device="cuda:0",
        num_envs=1,
        entry_point_key="play_env_cfg_entry_point",
        physics=args.physics,
    )
    cfg.seed = args.seed
    cfg.scene.terrain.class_type = TerrainImporter
    cfg.scene.terrain.terrain_type = "generator"
    cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(
        size=(2 * A, W),
        num_rows=1,
        num_cols=1,
        border_width=0.0,
        use_cache=False,
        curriculum=True,
        seed=args.seed,
        sub_terrains={"straight": SubTerrainBaseCfg(function=stairs, proportion=1.0)},
    )
    cfg.scene.terrain.visual_material = None
    cfg.scene.height_scanner.mesh_prim_paths = ["/World/ground/terrain/mesh"]
    cfg.scene.sky_light = None
    cfg.sim.physics.solver_cfg.body_com_buckets = None
    for term in vars(cfg.events):
        if term.startswith("randomize_"):
            setattr(cfg.events, term, None)
    cfg.events.reset_robot_joints.params.update(
        position_range=(1.0, 1.0), velocity_range=(0.0, 0.0)
    )
    cfg.events.reset_base.params.update(
        pose_range={k: (v, v) for k, v in initial.items()}, velocity_range={}
    )
    cfg.observations.single_obs.enable_corruption = False
    cfg.observations.policy.enable_corruption = False
    cfg.commands.base_velocity.debug_vis = False
    if plan:
        cfg.episode_length_s = max(cfg.episode_length_s, budget + 14.0)
        obs_scale = cfg.observations.single_obs.velocity_commands.scale
        if tuple(obs_scale) != SCALES:
            raise ValueError(f"unexpected single_obs command scaling: {obs_scale}")
        cfg.commands.base_velocity.ranges.lin_vel_x = (0.0, 0.0)
    else:
        cfg.commands.base_velocity.ranges.lin_vel_x = (args.speed, args.speed)
    return cfg


def arr(x):
    return getattr(x, "torch", x)[0].detach().cpu().numpy().copy()


def drive(env):
    policy_file = Path(os.environ["GO2_POLICY"])
    sha = hashlib.sha256(policy_file.read_bytes()).hexdigest()
    if sha != "bde5210a8114aa08bb0c611e49def1482faa1b2441673e5681374c30b935e32e":
        raise ValueError("Unexpected Go2 policy SHA-256")
    policy = torch.jit.load(str(policy_file), map_location=args.device).eval()
    policy.reset()
    obs, _ = env.reset(seed=args.seed)
    robot = env.unwrapped.scene["robot"]
    contact = env.unwrapped.scene["contact_forces"]
    dt = env.unwrapped.step_dt
    assert abs(dt - 0.02) < 1e-7
    print("body order", robot.body_names, "sensor", contact.sensor_names, flush=True)
    feet = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
    fi = [robot.body_names.index(f) for f in feet]
    ci = [contact.sensor_names.index(f) for f in feet]

    def state():
        r = robot.data
        return dict(
            xyz=arr(r.root_pos_w),
            quat_xyzw=arr(r.root_quat_w),
            q=arr(r.joint_pos),
            feet=arr(r.body_pos_w)[fi],
            forces=arr(contact.data.net_forces_w)[ci],
        )

    rows = [state()]
    viewer = None
    if args.live:
        from viewer import Viewer

        viewer = Viewer(out, flight.describe(), list(robot.joint_names))
        viewer.frame(0.0, rows[0])
    actions = []
    frames = []
    commands = []
    tracking = []
    end = "timeout"
    brake = None
    print("initial", rows[0]["xyz"], rows[0]["quat_xyzw"], flush=True)
    assert np.allclose(
        rows[0]["xyz"], [initial["x"], initial["y"], initial["z"] + 0.4], atol=0.01
    )
    facing = Rotation.from_quat(rows[0]["quat_xyzw"]).as_matrix()[:2, 0]
    assert np.allclose(
        facing, [math.cos(initial["yaw"]), math.sin(initial["yaw"])], atol=0.01
    )
    with torch.inference_mode():
        ticks = math.ceil((budget + 12.0) / dt) if plan else 700
        for tick in range(ticks):
            # Rolling duration is unknown at reset. As in the static protocols,
            # allow at most 12 s beyond advancing reference time, including
            # settling, heading freezes and the terminal hold.
            if rolling and tick and tick * dt - tracking[-1][0] >= 12.0 - 1e-9:
                break
            frame = obs["single_obs"].reshape(1, 45).clone()
            if tracker:
                # Reuse the SCAN tracking law once per policy step. No wall clock,
                # SDK, navigation executor or direct vertical command.
                command = (0.0, 0.0, 0.0)
                if tick < 35:
                    record = (0.0, *plan["poles"][0], False)
                elif brake is None:
                    yaw = Rotation.from_quat(rows[-1]["quat_xyzw"]).as_euler("ZYX")[0]
                    try:
                        result = tracker.step(rows[-1]["xyz"], yaw, dt)
                    except ReplanFailed as error:
                        print("replanning failed", error, flush=True)
                        end = "replan_failed"
                        break
                    command = result.command
                    record = (result.elapsed, *result.reference, result.frozen)
                    if result.finished:
                        brake = tick
                else:
                    record = tracking[-1]
                tracking.append(record)
                encode_command(frame, command)
            else:
                if brake is None and way * rows[-1]["xyz"][0] >= half + 0.95:
                    brake = tick
                vx = 0.0 if tick < 35 or brake is not None else args.speed
                command = (vx, 0.0, 0.0)
                frame[0, 6:9] = 0.0
                frame[0, 6] = vx * 0.5
            a = policy(frame)
            assert (
                a.shape == (1, 12)
                and torch.isfinite(a).all()
                and torch.isfinite(frame).all()
            )
            frames.append(arr(frame))
            actions.append(arr(a))
            commands.append(command)
            obs, reward, terminated, truncated, _ = env.step(a)
            if terminated.any() or truncated.any():
                end = "terminated" if terminated.any() else "truncated"
                print("early stop, dropping post-reset pose", tick, flush=True)
                break
            rows.append(state())
            if viewer is not None:
                viewer.frame((tick + 1) * dt, rows[-1])
            pos = rows[-1]["xyz"]
            if tick % 50 == 49:
                print(f"{(tick + 1) * dt:.2f}s", pos, flush=True)
            escaped = (
                outside(pos, spec)
                if urban
                else (
                    abs(pos[1]) >= spec["width"] / 2
                    or abs(pos[0]) > A
                    or pos[2] < -0.05
                )
            )
            if escaped:
                end = "out_of_bounds"
                break
            if brake is not None and tick + 1 - brake >= 100:
                end = "hold_complete"
                break
    data = {key: np.stack([r[key] for r in rows]) for key in rows[0]}
    data.update(
        obs=np.array(frames),
        action=np.array(actions),
        command=np.array(commands),
        time=np.arange(len(rows)) * dt,
    )
    if tracker:
        track = np.asarray(tracking)
        data.update(
            controller_time=track[:, 0],
            reference_xyz=track[:, 1:4],
            frozen=track[:, 4].astype(bool),
        )
    assert all(np.isfinite(x).all() for x in data.values())
    np.savez_compressed(out / "trajectory.npz", **data)
    evaluate = score_urban if urban else score
    summary = dict(
        direction=args.direction,
        **evaluate(data, args.direction, spec, end),
        end=end,
        ticks=len(rows) - 1,
        seconds=(len(rows) - 1) * dt,
        brake_s=None if brake is None else brake * dt,
        speed=None if plan else args.speed,
        seed=args.seed,
        feet=feet,
        joints=list(robot.joint_names),
        policy_sha256=sha,
        stairs=spec,
        protocol="urban-v1"
        if urban
        else ("straight-scan-height" if plan else "straight-smoke"),
        controller="mixed-82500",
        mesh_sha256=hashlib.sha256((out / "stairs.obj").read_bytes()).hexdigest(),
    )
    if tracker:
        if urban:
            summary["planner"] = plan["planner"]
        if rolling:
            log = tracker.report()
            (out / "rolling.json").write_text(
                json.dumps(log, indent=2, allow_nan=False)
            )
            summary["rolling"] = dict(
                window_count=len(log["windows"]),
                episode_cap_s=budget + 12.0,
                budget_s=min(budget, log["reference_s"]) + 12.0,
                **{k: v for k, v in log.items() if k != "windows"},
            )
        # Both protocols require settling at the requested horizontal endpoint.
        check_goal_xy(
            summary, data["xyz"][-1], plan["end_surface"], tracker.params["finish_dist"]
        )
        summary.update(
            frozen_ticks=int(data["frozen"].sum()),
            tracker=tracker.params,
            plan_sha256=hashlib.sha256(args.height_plan.read_bytes()).hexdigest(),
        )
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print("RESULT", json.dumps(summary), flush=True)
    if viewer is not None:
        viewer.close(summary)


try:
    cfg = settings()
    with launch_simulation(cfg, dict(vars(args), physics=None)):
        env = gym.make("go2-flat", cfg=cfg)
        try:
            drive(env)
        finally:
            env.close()
finally:
    runtime_args.shutdown_runtime()
