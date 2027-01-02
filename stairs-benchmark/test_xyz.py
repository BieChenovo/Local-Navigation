"""CPU tests. The kinematic integration checks wiring, not the gait policy."""

import json
from pathlib import Path
import math
import tempfile
import unittest

import numpy as np
from scipy.interpolate import BSpline

from compare_navigation import prepare, write_summary, comparison, main, parse_args
from scan_baseline import compile_scan
from planner.optimizer import initial, objective, retime
from planner.limits import SPEED, ACCEL, LIMITS, SPEED_3D, ACCEL_3D, REFINE_ACCEL
from controller.tracking import Tracker, parameters
from mapping.terrain import Rejected
from urban_planning import ASSETS, UrbanTerrain, asset
from urban_tracking import load_urban, spawn, outside, score_urban


def integrate(plan):
    tracker = Tracker(plan)
    x, y, _ = plan["start_surface"]
    yaw = math.radians(plan["yaw_deg"])
    for _ in range(math.ceil((plan["duration"] + 12) / 0.02)):
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        result = tracker.step((x, y, 0), yaw, 0.02)
        if result.finished:
            return math.dist((x, y), plan["end_surface"][:2])
        vx, vy, omega = result.command
        x += 0.02 * (vx * math.cos(yaw) - vy * math.sin(yaw))
        y += 0.02 * (vx * math.sin(yaw) + vy * math.cos(yaw))
        yaw += 0.02 * omega
    raise AssertionError("kinematic tracker timed out")


class TestPlanner(unittest.TestCase):
    def test_integrated_navigation_limits(self):
        self.assertEqual((SPEED, ACCEL), (0.90, 0.50))
        self.assertEqual((SPEED_3D, ACCEL_3D), (1.90, 1.50))
        self.assertAlmostEqual(REFINE_ACCEL, 0.7501)
        p = parameters()
        self.assertEqual((p["max_vxy"], p["max_vyaw"]), (1.0, 1.0))

    def test_reference_limits_are_not_per_axis_speed_or_vector_acceleration(self):
        knots = np.arange(-3, 5, dtype=float)
        # Straight 0.8 m/s is legal. The same speed on each axis is not.
        q = np.outer(np.arange(4), [0.8, 0.0, 0.0])
        np.testing.assert_allclose(retime(q, knots), knots)
        q[:, 1] = q[:, 0]
        self.assertAlmostEqual(retime(q, knots)[-4], math.hypot(0.8, 0.8) / SPEED)
        # Acceleration (.6, .6, 0) satisfies SCAN's per-axis refinement test.
        q = np.outer([0.0, -0.3, 0.0, 0.3], [1.0, 1.0, 0.0])
        np.testing.assert_allclose(retime(q, knots), knots)
        q[1, 0] = -0.4
        self.assertAlmostEqual(retime(q, knots)[-4], math.sqrt(0.8 / ACCEL))

    def test_geometry_refusals(self):
        with self.assertRaisesRegex(Rejected, "disconnected"):
            UrbanTerrain("I01")
        with self.assertRaisesRegex(Rejected, "corridor"):
            UrbanTerrain("O01").guide()
        with self.assertRaisesRegex(ValueError, "unknown scene"):
            asset("absent-scene")

    def test_catalog_defaults_and_subset(self):
        expected = [r["id"] for r in json.loads((ASSETS / "catalog.json").read_text())]
        args, _ = parse_args(["--out", "unused"])
        self.assertEqual(args.scenes, expected)
        for name in expected:
            with self.subTest(scene=name):
                self.assertEqual(asset(name)[0]["id"], name)
        args, _ = parse_args(["--out", "unused", "--scenes", "R05", "P01", "R05"])
        self.assertEqual(args.scenes, ["R05", "P01"])

    def test_rejected_scene_keeps_next_request(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "results"
            main(
                [
                    "--prepare-only",
                    "--planner",
                    "xyz",
                    "--direction",
                    "up",
                    "--scenes",
                    "C02",
                    "P01",
                    "--out",
                    str(root),
                ]
            )
            rejected = json.loads((root / "C02/up/xyz/result.json").read_text())
            self.assertEqual(rejected["planning"], "rejected")
            self.assertEqual(rejected["flags"], "disconnected_support")
            summary = json.loads((root / "comparison.json").read_text())["totals"][
                "xyz"
            ]
            self.assertEqual(summary["requested"], 2)
            self.assertEqual(summary["planned"], 1)
            self.assertEqual(summary["simulated"], 0)
            self.assertEqual(summary["errors"], 0)

    def test_joint_gradient(self):
        t = UrbanTerrain("O02")
        guide = t.guide()
        q, k = initial(t, guide)
        loss = objective(t, q, k, guide)
        rng = np.random.default_rng(17)
        x = q[3:-3].ravel() + rng.normal(0, 0.005, q[3:-3].size)
        _, grad = loss(x)
        for j in range(3):
            direction = np.zeros_like(x)
            direction[j::3] = rng.normal(size=len(x) // 3)
            eps = 1.0e-7
            fd = (loss(x + eps * direction)[0] - loss(x - eps * direction)[0]) / (
                2 * eps
            )
            self.assertAlmostEqual(float(np.sum(grad * direction)), fd, delta=2e-5)

    def test_turns_and_obstacle(self):
        for name in ["S02", "L02", "U02", "O02"]:
            t = UrbanTerrain(name)
            guide = t.guide()
            for way in ["up", "down"]:
                if way == "down":
                    t.start, t.goal = t.goal, t.start
                    guide = guide[::-1]
                with (
                    self.subTest(name=name, way=way),
                    tempfile.TemporaryDirectory() as tmp,
                ):
                    plan = prepare(t, guide, way, "xyz", None, Path(tmp))
                    self.assertEqual(plan["scan_limits"], LIMITS)
                    self.assertLessEqual(plan["metrics"]["max_vxy"], SPEED + 1e-6)
                    if name == "S02":
                        self.assertGreater(plan["metrics"]["max_vxy"], 0.75)
                    self.assertTrue(plan["solve"]["converged"])
                    self.assertEqual(plan["metrics"]["failed"], [])
                    self.assertLess(integrate(plan), 0.15)
                    curve = BSpline(plan["knots"], plan["poles"], 3)
                    xyz = curve(np.linspace(0, plan["duration"], 1001))
                    np.testing.assert_allclose(
                        xyz[[0, -1], :2], [t.start[:2], t.goal[:2]], atol=1e-7
                    )
                    if name == "U02":
                        self.assertGreater(xyz[:, 0].max() - t.start[0], 4)
                    if name == "O02":
                        self.assertGreater(abs(xyz[:, 1]).max(), 0.5)
                    if name == "L02":
                        self.assertGreater(np.ptp(xyz[:, 0]), 5)
                        self.assertGreater(np.ptp(xyz[:, 1]), 5)
                        self.assertTrue(
                            np.all(np.array(plan["solve"]["max_pole_change"]) > 0.001)
                        )
                    _, spec, _, _ = load_urban(plan)
                    start = spawn(spec)
                    self.assertFalse(
                        outside(np.array([start["x"], start["y"], start["z"]]), spec)
                    )
                    self.assertFalse(outside(t.goal, spec))
                    if name == "L02" and way == "down":
                        self.assertAlmostEqual(start["yaw"], -math.pi / 2)
                    with self.assertRaises(ValueError):
                        load_urban(dict(plan, obj_sha256="bad"))

    def test_scan_continuation(self):
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp) / "planner"
            compile_scan(binary)
            t = UrbanTerrain("S02")
            plan = prepare(t, t.guide(), "up", "scan", binary, Path(tmp))
            self.assertEqual(plan["scan_limits"], LIMITS)
            self.assertGreater(plan["metrics"]["max_vxy"], 0.60)
            self.assertLessEqual(plan["metrics"]["max_vxy"], SPEED + 1e-6)
            self.assertTrue(plan["continuation"])
            self.assertLess(integrate(plan), 0.15)
            # Check the C++ composite reference exactly across the first join.
            tracker = Tracker(plan)
            left = plan["knots"][-4]
            part = plan["continuation"][0]
            curve = BSpline(part["knots"], part["poles"], 3)
            for _ in range(math.ceil((left + 0.1) / 0.02)):
                step = tracker.step([0, 0, 0], 0.0, 0.02)
            self.assertGreater(step.elapsed, left)
            np.testing.assert_allclose(
                step.reference, curve(step.elapsed - left), atol=1e-8
            )

    def test_score_correct_level(self):
        spec = dict(end_surface=[-3.26, 1.51, 3.6])
        pos = np.array([-3.26, 1.51, 4.0])
        data = dict(
            time=0.02 * np.arange(101),
            xyz=np.tile(pos, (101, 1)),
            quat_xyzw=np.tile([0.0, 0.0, 1.0, 0.0], (101, 1)),
            feet=np.tile(spec["end_surface"], (101, 4, 1)),
            forces=np.full((101, 4, 3), 10.0),
            reference_xyz=np.tile(pos, (100, 1)),
        )
        self.assertTrue(score_urban(data, "up", spec, "hold_complete")["success"])
        data["xyz"][:, 2] -= 3.6
        self.assertFalse(score_urban(data, "up", spec, "hold_complete")["success"])

    def test_pairs_exclude_missing_physics(self):
        rows = [
            dict(
                planner=planner,
                scene=name,
                direction="up",
                seed=42,
                planning="ok",
                success=ok,
            )
            for planner, name, ok in [
                ("xyz", "L02", True),
                ("scan", "L02", False),
                ("xyz", "U02", True),
            ]
        ]
        results = comparison(rows)
        self.assertEqual(results["paired_simulations"], 1)
        self.assertEqual(results["only_xyz"], 1)

    def test_summary_keeps_missing_trials(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = [
                dict(planner="scan", planning="rejected", success=None),
                dict(planner="xyz", planning="ok", success=None),
            ]
            write_summary(root, rows)
            self.assertIn("rejected", (root / "summary.csv").read_text())


if __name__ == "__main__":
    unittest.main()
