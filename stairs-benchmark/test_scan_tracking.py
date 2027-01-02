"""CPU-only regression and command sensitivity checks. No Isaac runtime necessary."""

import copy
import json
import math
import unittest

import numpy as np
from scipy.interpolate import BSpline

from urban_planning import ASSETS
from controller.tracking import Tracker
from interfaces.isaac import encode_command
from urban_tracking import load_urban, outside, spawn


def straight_reference(sign):
    """Analytic XY motion with a curved Z profile for tracker tests only."""
    # Exterior knots on each side give exactly 6 s at 0.8 m/s.
    dt = 0.25
    knots = np.arange(-3, 28, dtype=float) * dt
    x = sign * np.arange(-13, 14, dtype=float) * dt * 0.8
    z = 0.4 + 0.3 * np.cos(x)
    return dict(
        degree=3,
        knots=knots.tolist(),
        poles=np.column_stack((x, x * 0, z)).tolist(),
        duration=float(knots[-4]),
        yaw_deg=0 if sign > 0 else 180,
        end_surface=[2.4 * sign, 0.0, 0.0],
        solve=dict(status="ok"),
    )


def reference(plan):
    return BSpline(plan["knots"], plan["poles"], plan["degree"])


class TrackingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.up = straight_reference(1)
        cls.down = straight_reference(-1)

    def test_z_only_vs_lateral_change(self):
        # Replay identical synthetic poses with a small lateral/yaw disturbance.
        # This is a controlled perturbation, not a coupled XYZ optimizer.
        a = copy.deepcopy(self.up)
        for pole in a["poles"]:
            pole[2] = 0.4
        b = copy.deepcopy(self.up)
        for pole in b["poles"]:
            pole[1] = 0.2 * math.sin(math.pi * (pole[0] + 2.4) / 4.8) ** 2
        original, linear, lateral = map(Tracker, (self.up, a, b))
        dz, delta_y, delta_yaw = 0.0, 0.0, 0.0
        ticks = math.ceil(self.up["duration"] / 0.02)
        curve = reference(self.up)
        for i in range(ticks):
            ref = curve(i * 0.02)
            pose = (ref[0], 0.025 * math.sin(i * 0.03), ref[2] + 0.03)
            yaw = 0.04 * math.sin(i * 0.01)
            one, two, three = [
                t.step(pose, yaw, 0.02) for t in (original, linear, lateral)
            ]
            self.assertEqual(
                (one.command, one.elapsed, one.frozen, one.finished),
                (two.command, two.elapsed, two.frozen, two.finished),
            )
            dz = max(dz, abs(one.reference[2] - two.reference[2]))
            delta_y = max(delta_y, abs(one.command[1] - three.command[1]))
            delta_yaw = max(delta_yaw, abs(one.command[2] - three.command[2]))
        print(
            f"Synthetic {ticks} steps | max dz {dz:.6f} m | Z only: identical commands | "
            f"20cm y perturbation: max dvy {delta_y:.6f} m/s, domega {delta_yaw:.6f} rad/s"
        )
        self.assertGreater(dz, 0.2)
        self.assertGreater(delta_y, 0.1)
        self.assertGreater(delta_yaw, 0.1)

    def test_retime_same_geometry(self):
        slower = copy.deepcopy(self.up)
        slower["knots"] = [1.25 * t for t in slower["knots"]]
        slower["duration"] *= 1.25
        # Same pose at the same normalized progress, both cruise speeds.
        outputs = []
        for plan in (self.up, slower):
            t = Tracker(plan)
            curve = reference(plan)
            for i in range(round(plan["duration"] / 0.02 / 2)):
                cmd = t.step(curve((i + 1) * 0.02), 0.0, 0.02)
            outputs.append(cmd.command[0])
        self.assertAlmostEqual(outputs[0], 0.8)
        self.assertAlmostEqual(outputs[1], 0.64)

    def test_turn_latch(self):
        tracker = Tracker(self.up)
        pos = reference(self.up)(0)
        for yaw in (0.9, 0.30):
            out = tracker.step(pos, yaw, 0.02)
            self.assertEqual(out.command[:2], (0.0, 0.0))
            self.assertEqual(out.elapsed, 0.0)
            self.assertTrue(out.frozen)
            self.assertAlmostEqual(out.command[2], max(-1.0, -1.5 * yaw))
        self.assertAlmostEqual(tracker.step(pos, 0.25, 0.02).elapsed, 0.02)
        self.assertFalse(tracker.step(pos, 0.30, 0.02).frozen)

    def test_feedback_and_limits(self):
        a, b = Tracker(self.up), Tracker(self.up)
        u = a.step((-2.4, 0.0, 0.4), 0.0, 0.02)
        v = b.step((-2.5, 0.1, 0.8), 0.0, 0.02)
        self.assertAlmostEqual(v.command[0] - u.command[0], 0.08)
        self.assertAlmostEqual(v.command[1] - u.command[1], -0.08)
        self.assertAlmostEqual(
            math.hypot(*a.step((0, 2, 0), 0.0, 0.02).command[:2]), 1.0
        )
        with self.assertRaises(ValueError):
            a.step((0, math.nan, 0), 0.0, 0.02)
        with self.assertRaises(ValueError):
            Tracker(dict(self.up, solve={"status": "recheck"}))

    def test_rollout_planar_kinematics(self):
        for plan in (self.up, self.down):
            xyz = reference(plan)(0)
            xyz[1] = 0.1
            yaw = math.radians(plan["yaw_deg"])
            t = Tracker(plan)
            for _ in range(400):
                result = t.step(xyz, yaw, 0.02)
                vx, vy, w = result.command
                xyz[0] += 0.02 * (vx * math.cos(yaw) - vy * math.sin(yaw))
                xyz[1] += 0.02 * (vx * math.sin(yaw) + vy * math.cos(yaw))
                yaw = math.remainder(yaw + 0.02 * w, 2 * math.pi)
                if result.finished:
                    break
            self.assertTrue(result.finished)
            self.assertEqual(result.command, (0.0, 0.0, 0.0))
            self.assertLess(math.dist(xyz[:2], plan["end_surface"][:2]), 0.15)

    def test_policy_scaling(self):
        frame = {}
        encode_command(frame, (0.48, -0.2, 0.32))
        self.assertEqual(frame, {(0, 6): 0.24, (0, 7): -0.2, (0, 8): 0.32})

    def test_mesh_alignment(self):
        try:
            import trimesh  # noqa: F401
        except ImportError:
            self.skipTest("trimesh unavailable")
        catalog = json.loads((ASSETS / "catalog.json").read_text())
        for name in ("S02", "I02", "U02"):
            row = next(r for r in catalog if r["id"] == name)
            for way, other in (("up", "down"), ("down", "up")):
                start = row[way][0]
                plan = dict(
                    scene=name,
                    direction=way,
                    obj=row["obj"],
                    obj_sha256=row["sha256"],
                    frame="asset_local_z_up_m",
                    start_surface=start["surface_xyz"],
                    end_surface=row[other][0]["surface_xyz"],
                    yaw_deg=start["yaw_deg"],
                )
                mesh, spec, a, w = load_urban(plan)
                self.assertGreaterEqual(a, np.abs(mesh.bounds[:, 0]).max())
                self.assertGreaterEqual(w / 2, np.abs(mesh.bounds[:, 1]).max())
                origin = spawn(spec)
                point = np.array([origin["x"], origin["y"], origin["z"]])
                self.assertFalse(outside(point, spec))
                np.testing.assert_allclose(point, start["surface_xyz"])


if __name__ == "__main__":
    unittest.main()
