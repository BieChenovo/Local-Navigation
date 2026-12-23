import unittest
from dataclasses import replace
import numpy as np
import trimesh
from scene import Flight, DEFAULT
from score import score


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
            self.assertFalse(measure()["checks"]["each_foot_supported"])
            d["forces"][-1, 2, 2] = 3
            self.assertTrue(measure()["success"])
            d["feet"][-1, 0, 0] = 0
            self.assertFalse(measure()["checks"]["feet_over_edge"])
            d["xyz"][-1, 1] = 0.25
            self.assertFalse(measure()["checks"]["settled"])


if __name__ == "__main__":
    unittest.main()
