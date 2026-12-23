"""Straight flight, metres, Z up. Standalone generator; no simulator required."""

import argparse
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path

import numpy as np
import trimesh

DEFAULT = Path(__file__).resolve().parent / "scenes/straight_stairs_001.json"


@dataclass(frozen=True)
class Flight:
    id: str
    rises: int
    rise: float
    tread: float
    width: float
    landing: float

    @classmethod
    def load(cls, path=DEFAULT):
        return cls(**json.loads(Path(path).read_text()))

    def __post_init__(self):
        if not isinstance(self.id, str) or not self.id.strip():
            raise ValueError("scene id required")
        if type(self.rises) is not int or not 1 <= self.rises <= 1000:
            raise ValueError("rises must be an integer in [1,1000]")
        for x in (self.rise, self.tread, self.width, self.landing):
            if type(x) not in (float, int) or not math.isfinite(x) or x <= 0:
                raise ValueError("dimensions must be finite positive metres")
        if self.landing < 1.6:
            raise ValueError("need at least 1.6 m of landing for spawn")

    @property
    def edge(self):
        return (self.rises - 1) * self.tread / 2

    def describe(self):
        return dict(
            **asdict(self),
            first_edge=-self.edge,
            last_edge=self.edge,
            height=self.rises * self.rise,
        )

    def mesh(self):
        N, H, D, W, L = self.rises, self.rise, self.tread, self.width, self.landing
        half = self.edge
        A = half + L
        # Single watertight stepped solid. Profile is monotone; a fan from its
        # bottom right vertex sees all upper edges and vertical risers.
        profile = [(-A, -0.20), (-A, 0.0)]
        for k in range(N):
            x = -half + k * D
            profile += [(x, k * H), (x, (k + 1) * H)]
        profile += [(A, N * H), (A, -0.20)]
        n = len(profile)
        verts = [(x, y, z) for y in (-W / 2, W / 2) for x, z in profile]
        faces = []
        for i in range(n):
            j = (i + 1) % n
            faces.extend([(i, j, n + j), (n + j, n + i, i)])
        for i in range(n - 2):
            faces.extend([(n - 1, i + 1, i), (2 * n - 1, n + i, n + i + 1)])
        mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
        mesh.fix_normals()
        assert mesh.is_volume and mesh.is_watertight
        assert np.isclose(mesh.volume, 2 * A * W * (0.20 + N * H / 2))
        return mesh


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    mesh = Flight.load(args.scene).mesh()
    with args.out.open("x") as f:
        f.write(mesh.export(file_type="obj").rstrip() + "\n")
