"""CPU-only regression and command sensitivity checks. No Isaac runtime necessary."""

import copy
import math
import sys
import unittest

from scan_tracking import PLANNER, HERE, Tracker, encode_command, load_flight

sys.path.insert(0, str(PLANNER))
# ruff: noqa: E402
from isaac import scene_profile, export_plan, reference
from run import build


class TrackingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build()
        g, m = scene_profile("S02", HERE)
        cls.up = export_plan("S02", "up", g, m)
        cls.down = export_plan("S02", "down", g, m)

    def test_z_only_vs_lateral_change(self):
        # Replay identical synthetic poses with a small lateral/yaw disturbance.
        # This is a controlled perturbation, not a coupled XYZ optimizer.
        a = copy.deepcopy(self.up)
        for pole, h in zip(a["poles"], a["linear_z"]):
            pole[2] = h
        b = copy.deepcopy(self.up)
        for pole in b["poles"]:
            pole[1] = 0.2 * math.sin(math.pi * (pole[0] + 3.92) / 7.84) ** 2
        original, linear, lateral = map(Tracker, (self.up, a, b))
        dz, delta_y, delta_yaw = 0.0, 0.0, 0.0
        ticks = math.ceil(self.up["duration"] / 0.02)
        for i in range(ticks):
            ref = reference(self.up, i * 0.02)
            pose = (ref["x"], 0.025 * math.sin(i * 0.03), ref["z"] + 0.03)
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
            f"S02 {ticks} steps | max dz {dz:.6f} m | Z only: identical commands | "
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
            for i in range(round(plan["duration"] / 0.02 / 2)):
                p = reference(plan, (i + 1) * 0.02)
                cmd = t.step((p["x"], 0, p["z"]), 0.0, 0.02)
            outputs.append(cmd.command[0])
        self.assertAlmostEqual(outputs[0], 0.48)
        self.assertAlmostEqual(outputs[1], 0.384)

    def test_turn_latch(self):
        tracker = Tracker(self.up)
        pos = self.up["poles"][0]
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
        u = a.step((-3.92, 0.0, 0.4), 0.0, 0.02)
        v = b.step((-4.02, 0.1, 0.8), 0.0, 0.02)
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
            xyz = list(plan["poles"][0])
            xyz[1] = 0.1
            yaw = math.radians(plan["yaw_deg"])
            t = Tracker(plan)
            for _ in range(1200):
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
        for scene in ("S02", "I02", "I03", "straight_stairs_001"):
            g, m = scene_profile(scene, HERE)
            plan = export_plan(scene, "up", g, m)
            mesh, spec, a, w = load_flight(plan)
            self.assertGreater(a, abs(plan["start_surface"][0]))
            self.assertAlmostEqual(spec["height"], plan["end_surface"][2])
            self.assertTrue(mesh.is_volume)
            self.assertGreaterEqual(w + 1.0e-6, spec["width"])


if __name__ == "__main__":
    unittest.main()
