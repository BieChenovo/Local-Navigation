import unittest
from dataclasses import replace
import numpy as np
import trimesh
from scene import Flight, DEFAULT
from score import check_goal_xy, replay_summary, score
from urban_tracking import score_urban


class BenchmarkTests(unittest.TestCase):
    def test_reference(self):
        f = Flight.load()
        mesh = f.mesh()
        self.assertTrue(mesh.is_volume)
        np.testing.assert_allclose(mesh.bounds, [[-4.05, -1, -0.2], [4.05, 1, 1.2]])
        ref = trimesh.load_mesh(
            DEFAULT.parent.parent / "assets/straight_stairs_001.obj", process=False
        )
        np.testing.assert_allclose(mesh.vertices, ref.vertices)
        np.testing.assert_array_equal(mesh.faces, ref.faces)

    def test_dimensions(self):
        f = Flight.load()
        for changes in (
            {"rise": float("nan")},
            {"rises": 0},
            {"landing": 1},
            {"width": -1},
        ):
            with self.assertRaises(ValueError):
                replace(f, **changes)
        for n in (1, 3, 12):
            self.assertTrue(replace(f, rises=n, rise=0.12, tread=0.26).mesh().is_volume)

    def test_score(self):
        s = Flight.load().describe()
        for direction, x, z in [("up", 2, 1.24), ("down", -2, 0.04)]:
            d = dict(
                time=np.arange(101) * 0.02,
                xyz=np.tile([x, 0, z + 0.3], (101, 1)),
                feet=np.tile([x, 0, z], (101, 4, 1)),
                forces=np.tile([0.0, 0.0, 30.0], (101, 4, 1)),
                quat_xyzw=np.tile([0.0, 0.0, 0.0, 1.0], (101, 1)),
            )

            def measure(end="hold_complete"):
                return score(d, direction, s, end)

            self.assertTrue(measure()["success"])
            self.assertFalse(measure("terminated")["success"])
            d["forces"][-50:, 2, 2] = 2
            result = measure()
            self.assertTrue(result["success"])
            self.assertNotIn("each_foot_supported", result["checks"])
            self.assertFalse(result["diagnostics"]["each_foot_supported"])
            self.assertEqual(result["diagnostics"]["peak_last1s_fz_N"], [30, 30, 2, 30])
            d["forces"][-1, 2, 2] = 3
            self.assertTrue(measure()["diagnostics"]["each_foot_supported"])
            d["feet"][-1, 0, 0] = 0
            self.assertFalse(measure()["checks"]["feet_over_edge"])
            d["xyz"][-1, 1] = 0.25
            self.assertFalse(measure()["checks"]["settled"])

    def test_urban_arrival_ignores_only_load(self):
        spec = dict(end_surface=[0, 0, 0])
        d = dict(
            time=np.arange(101) * 0.02,
            xyz=np.tile([0.0, 0.0, 0.4], (101, 1)),
            feet=np.zeros((101, 4, 3)),
            forces=np.tile([0.0, 0.0, 30.0], (101, 4, 1)),
            quat_xyzw=np.tile([0.0, 0.0, 0.0, 1.0], (101, 1)),
        )
        d["reference_xyz"] = d["xyz"][1:].copy()

        def measure(end="hold_complete"):
            result = score_urban(d, "down", spec, end)
            check_goal_xy(result, d["xyz"][-1], spec["end_surface"], 0.15)
            return result

        d["forces"][-50:, 1:3, 2] = 0
        result = measure()
        self.assertTrue(result["success"])
        self.assertFalse(result["diagnostics"]["each_foot_supported"])
        self.assertEqual(result["diagnostics"]["peak_last1s_fz_N"], [30, 0, 0, 30])
        self.assertEqual(set(result["checks"]), {
            "hold_2s", "feet_near_target", "feet_near_landing", "upright",
            "settled", "correct_level", "goal_xy",
        })
        self.assertFalse(measure("timeout")["success"])
        d["xyz"][:, 0] = 0.15
        self.assertFalse(measure()["success"])
        d["xyz"][:, 0] = 0
        d["feet"][-1, 2, 2] = 0.12
        self.assertFalse(measure()["success"])

    def test_legacy_replay_preserves_recording(self):
        forces = np.zeros((50, 4, 3))
        for held in (False, True):
            checks = dict(hold_2s=held, each_foot_supported=False)
            old = dict(success=False, checks=checks)
            updated = replay_summary(old, forces)
            self.assertEqual(updated["success"], held)
            self.assertEqual(updated["checks"], {"hold_2s": held})
            self.assertFalse(updated["diagnostics"]["each_foot_supported"])
            self.assertFalse(old["success"])
            self.assertIn("each_foot_supported", old["checks"])


if __name__ == "__main__":
    unittest.main()
