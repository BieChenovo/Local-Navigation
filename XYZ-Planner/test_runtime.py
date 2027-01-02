"""Standalone CPU checks with a synthetic grid. No scene assets, ROS or SDK."""

import json
import math
import unittest

import numpy as np

from interfaces.navigation import make_tracker, plan_xyz
from mapping.terrain import BODY, CELL, Rejected, Terrain


def flat():
    # First cell centre (-1, -1), last cell centre (6, 1).
    return Terrain((-1, -1), np.zeros((281, 81)), (0, 0, 0), (5, 0, 0))


class RuntimeTests(unittest.TestCase):
    def test_grid_and_endpoints(self):
        t = flat()
        self.assertEqual(t.cell((0, 0)), (40, 40))
        self.assertAlmostEqual(t.distance[0, 40], CELL)
        for goal in ((-1.1, 0, 0), (6.2, 0, 0)):
            with self.assertRaisesRegex(Rejected, "outside_map"):
                Terrain(t.origin, t.raw, t.start, goal)
        with self.assertRaisesRegex(Rejected, "endpoint_surface"):
            Terrain(t.origin, t.raw, t.start, (5, 0, 0.5))
        with self.assertRaisesRegex(ValueError, "cells"):
            Terrain(t.origin, t.raw, t.start, t.goal, resolution=0.1)
        gap = t.raw.copy()
        gap[100:102, :] = np.nan
        with self.assertRaisesRegex(Rejected, "disconnected"):
            Terrain(t.origin, gap, t.start, t.goal)

    def test_full_and_rolling(self):
        t = flat()
        for rolling in (False, True):
            with self.subTest(rolling=rolling):
                result = plan_xyz(t, rolling=rolling)
                self.assertEqual(result["solve"]["status"], "ok")
                self.assertEqual(result["metrics"]["failed"], [])
                plan = json.loads(json.dumps(result, allow_nan=False))
                tracker = make_tracker(plan, t)
                xyz = np.array([0.0, 0.0, BODY])
                yaw, dt = 0.0, 0.02
                for _ in range(1200):
                    step = tracker.step(xyz, yaw, dt)
                    if step.finished:
                        break
                    vx, vy, omega = step.command
                    self.assertLessEqual(
                        math.hypot(vx, vy), tracker.params["max_vxy"] + 1e-9
                    )
                    xyz[0] += dt * (vx * math.cos(yaw) - vy * math.sin(yaw))
                    xyz[1] += dt * (vx * math.sin(yaw) + vy * math.cos(yaw))
                    yaw += omega * dt
                self.assertTrue(step.finished)
                self.assertLess(
                    math.dist(xyz[:2], t.goal[:2]), tracker.params["finish_dist"]
                )
                if rolling:
                    log = tracker.report()
                    self.assertGreater(len(log["windows"]), 1)
                    self.assertTrue(log["reference_complete"])
                    self.assertIsNone(log["failure"])

    def test_rolling_requires_matching_endpoints(self):
        t = flat()
        plan = plan_xyz(t)
        with self.assertRaisesRegex(ValueError, "original terrain"):
            make_tracker(plan)
        t.start, t.goal = t.goal, t.start
        with self.assertRaisesRegex(ValueError, "endpoints changed"):
            make_tracker(plan, t)


if __name__ == "__main__":
    unittest.main()
