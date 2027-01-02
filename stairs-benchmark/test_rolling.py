"""CPU coupling of simulated planar motion, SCAN tracking and live XYZ solves."""

import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from scipy.interpolate import BSpline

from compare_navigation import prepare, parse_args
from planner.rolling import HORIZON, TRIGGER, can_splice
from planner.limits import SPEED, ACCEL_3D
from planner.rolling import ReplanFailed
from mapping.terrain import Rejected
from urban_planning import SCENES, UrbanTerrain, urban_tracker


def seed(scene, way):
    terrain = UrbanTerrain(scene)
    guide = terrain.guide()
    if way == "down":
        terrain.start, terrain.goal = terrain.goal, terrain.start
        guide = guide[::-1].copy()
    with tempfile.TemporaryDirectory() as tmp:
        prepare(terrain, guide, way, "xyz-rolling", None, Path(tmp))
        return json.loads((Path(tmp) / "plan.json").read_text())


def follow(plan):
    tracker = urban_tracker(plan)
    pose = np.array(plan["start_surface"], dtype=float)
    pose[2] += 0.40
    yaw = math.radians(plan["yaw_deg"])
    elapsed = 0.0
    dt = 0.02
    for _ in range(math.ceil((plan["rolling"]["budget_s"] + 12) / dt)):
        step = tracker.step(pose, math.remainder(yaw, math.tau), dt)
        assert elapsed <= step.elapsed <= elapsed + dt + 1e-9
        if step.frozen:
            assert step.elapsed == elapsed
        elapsed = step.elapsed
        if step.finished:
            assert (
                math.dist(pose[:2], plan["end_surface"][:2])
                < tracker.params["finish_dist"]
            )
            return tracker.report()
        vx, vy, omega = step.command
        pose[0] += dt * (vx * math.cos(yaw) - vy * math.sin(yaw))
        pose[1] += dt * (vx * math.sin(yaw) + vy * math.cos(yaw))
        pose[2] = step.reference[2]
        yaw += dt * omega
    raise AssertionError("kinematic time budget exhausted")


class RollingTests(unittest.TestCase):
    def test_splice_checks_both_fixed_velocity_poles(self):
        v = np.array([0.898, 0.0, 0.0])
        a = np.array([0.04, 0.0, 0.0])
        self.assertFalse(can_splice(v, a))
        self.assertFalse(can_splice(v, -a))
        self.assertTrue(can_splice(v, a * 0))

    def test_catalog(self):
        args, _ = parse_args(["--planner", "xyz-rolling", "--out", "unused"])
        self.assertEqual(args.scenes, list(SCENES))

    def test_live_switches(self):
        for scene in ("S02", "L02", "U02"):
            for way in ("up", "down"):
                with self.subTest(scene=scene, way=way):
                    plan = seed(scene, way)
                    self.assertFalse(plan["continuation"])
                    log = follow(plan)
                    windows = log["windows"]
                    self.assertGreater(len(windows), 1)
                    self.assertTrue(log["reference_complete"])
                    self.assertIsNone(log["failure"])
                    self.assertTrue(windows[-1]["final"])
                    self.assertGreater(log["used_metrics"]["max_vxy"], 0.60)
                    for w in windows:
                        self.assertLessEqual(
                            w["metrics"]["max_accel_3d"], ACCEL_3D + 1e-6
                        )
                        curve = BSpline(w["knots"], w["poles"], 3)
                        v = curve.derivative().c
                        self.assertLessEqual(
                            np.linalg.norm(v[:, :2], axis=1).max(), SPEED + 1e-6
                        )
                    for old, new in zip(windows, windows[1:]):
                        self.assertFalse(old["final"])
                        self.assertLessEqual(
                            old["end_m"] - old["progress_m"], HORIZON + 1e-8
                        )
                        self.assertGreater(new["end_m"], old["end_m"])
                        a = BSpline(old["knots"], old["poles"], 3)
                        b = BSpline(new["knots"], new["poles"], 3)
                        t = old["used_s"]
                        self.assertGreaterEqual(
                            np.linalg.norm(a(t) - a(0)), TRIGGER - 1e-8
                        )
                        self.assertGreater(np.linalg.norm(b(0, 1)[:2]), 1e-4)
                        for i in range(3):
                            np.testing.assert_allclose(
                                a(t, i), b(0, i), atol=1e-8, rtol=0
                            )
                    end = windows[-1]
                    curve = BSpline(end["knots"], end["poles"], 3)
                    np.testing.assert_allclose(curve(end["used_s"], 1), 0, atol=1e-8)
                    json.dumps(log, allow_nan=False)

    def test_latch_and_replacement(self):
        plan = seed("S02", "up")
        tracker = urban_tracker(plan).tracker
        pos = plan["poles"][0]
        self.assertTrue(tracker.step(pos, 0.9, 0.02).frozen)
        tracker.replace(plan["poles"], plan["knots"])
        self.assertTrue(tracker.step(pos, 0.30, 0.02).frozen)
        self.assertFalse(tracker.step(pos, 0.25, 0.02).frozen)
        with self.assertRaises(ValueError):
            tracker.replace(plan["poles"], [0.0] * len(plan["knots"]))
        self.assertAlmostEqual(tracker.step(pos, 0.0, 0.02).elapsed, 0.04)

    def test_measured_lag_limits_next_horizon(self):
        plan = seed("S02", "up")
        tracker = urban_tracker(plan)
        # Feed back only half the forward displacement of the reference.
        start = tracker.curve(0)
        pos = start
        for _ in range(400):
            result = tracker.step(pos, 0.0, 0.02)
            if len(tracker.windows) > 1:
                break
            pos = (start + result.reference) / 2
        self.assertEqual(len(tracker.windows), 2)
        new = tracker.windows[1]
        self.assertGreater(new["start_m"] - new["progress_m"], 0.3)
        self.assertAlmostEqual(new["end_m"], new["progress_m"] + HORIZON)

    def test_no_measured_progress(self):
        plan = seed("S02", "up")
        tracker = urban_tracker(plan)
        with self.assertRaisesRegex(ReplanFailed, "expired"):
            for _ in range(math.ceil(plan["duration"] / 0.02) + 2):
                step = tracker.step(plan["poles"][0], 0.0, 0.02)
                self.assertFalse(step.finished)
        self.assertEqual(len(tracker.windows), 1)
        self.assertFalse(tracker.report()["reference_complete"])

    def test_solver_failure_is_terminal(self):
        tracker = urban_tracker(seed("S02", "up"))
        with patch(
            "planner.rolling.solve", side_effect=Rejected("failed extension")
        ) as solve:
            with self.assertRaisesRegex(ReplanFailed, "failed extension"):
                for _ in range(400):
                    pos = (
                        tracker.previous.reference
                        if tracker.previous
                        else tracker.curve(0)
                    )
                    tracker.step(pos, 0.0, 0.02)
            with self.assertRaises(ReplanFailed):
                tracker.step(pos, 0.0, 0.02)
            solve.assert_called_once()
            self.assertEqual(tracker.report()["failure"], "failed extension")
