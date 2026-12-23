"""Deterministic stair solids, SI units, +Z up. No robot or privileged planner paths."""

from pathlib import Path
import json
import math
import numpy as np
import manifold3d as md
import trimesh

M = md.Manifold
CASES = Path(__file__).with_name("cases.json")
X = np.array([1.0, 0.0])
Y = np.array([0.0, 1.0])
L = 2.10
BASE = -0.20


def left(d):
    return np.array([-d[1], d[0]])


def direction(a):
    return np.array([math.cos(a), math.sin(a)]).round(12)


def xyz(p, z):
    return [*p, z]


def prism(x0, x1, y0, y1, z0, z1):
    # z1 can be a pair of elevations for a true sloping top.
    h0, h1 = np.broadcast_to(z1, 2)
    if not (x1 > x0 and y1 > y0 and min(h0, h1) > z0):
        raise ValueError("Invalid prism")
    pts = [
        [x, y, z] for x, h in [(x0, h0), (x1, h1)] for y in (y0, y1) for z in (z0, h)
    ]
    return M.hull_points(np.round(pts, 8))


def slab(corners, low, top):
    # Same grid as adjoining rectangular flights, including at tangent cuts.
    return M.hull_points(np.round([xyz(p, z) for p in corners for z in (low, top)], 8))


def polar(center, a, r):
    return center + r * direction(a)


def beam(p, q, r=0.025):
    return M.hull_points(
        np.array(
            [
                [x + dx, y + dy, z + dz]
                for x, y, z in [p, q]
                for dx in (-r, r)
                for dy in (-r, r)
                for dz in (-r, r)
            ]
        ).round(8)
    )


class Build:
    def __init__(self, s):
        self.s = s
        self.w = s["width"]
        self.h = s["rise"]
        self.d = s["tread"]
        self.ns = s["flights"]
        self.parts = []
        self.tags = {}
        self.probes = []
        self.starts = []
        self.ends = []
        self.bands = []

    def add(self, shape, tag):
        a = shape.as_original()
        if a.is_empty():
            raise ValueError(f"Empty {tag}")
        self.parts.append(a)
        self.tags[a.original_id()] = tag

    def box(self, p, u, len_, width, z, tag="landing", bottom=BASE):
        # All rectangular platforms and straight runs are axis-aligned.
        a, b = p - left(u) * width / 2, p + len_ * u + left(u) * width / 2
        lo, hi = np.minimum(a, b), np.maximum(a, b)
        self.add(prism(lo[0], hi[0], lo[1], hi[1], bottom, z), tag)

    def check(self, p, z, role):
        self.probes.append([*p, z, role])

    def endpoint(self, p, u, z, up, w=None, offset=0.0, make=True):
        if make:
            self.box(p, -u if up else u, L, w or self.w, z)
        a = p + u * (-1.2 if up else 1.2) + left(u) * offset
        facing = u if up else -u
        (self.starts if up else self.ends).append(
            dict(
                surface_xyz=xyz(a, z),
                yaw_deg=round(np.degrees(np.arctan2(facing[1], facing[0])) % 360, 5),
            )
        )
        self.check(a, z, "spawn")

    def rail(self, anchors, high=0.89):
        last = None
        for p, z in anchors:
            pt = xyz(p, z + high)
            self.add(
                M.cylinder(high + 0.045, 0.024, circular_segments=10).translate(
                    xyz(p, z - 0.045)
                ),
                "post",
            )
            if last is not None:
                self.add(beam(last, pt), "rail")
                a, b = np.array(last), np.array(pt)
                self.add(beam(a - [0, 0, 0.42], b - [0, 0, 0.42], 0.014), "rail")
            last = pt

    def side_rails(self, steps, offsets):
        indices = np.unique(
            np.rint(
                np.linspace(0, len(steps) - 1, math.ceil((len(steps) - 1) / 3) + 1)
            ).astype(int)
        )
        for dy in offsets:
            self.rail([(steps[i][0] + steps[i][1] * dy, steps[i][2]) for i in indices])

    def flight(self, p, u, z, n, width=None, rails=True):
        w = width or self.w
        steps = []
        for i in range(1, n):
            lo = p + u * ((i - 1) * self.d)
            self.box(lo, u, self.d, w, z + i * self.h, "step")
            mid = lo + u * self.d / 2
            steps.append((mid, left(u), z + i * self.h))
            self.check(mid, z + i * self.h, "tread")
        if rails:
            self.side_rails(steps, [-w / 2 + 0.055, w / 2 - 0.055])
        return p + u * ((n - 1) * self.d), z + n * self.h

    def folded(self):
        s, w, kind = self.s, self.w, self.s["kind"]
        n, m = self.ns[:2]
        self.endpoint(0 * X, X, 0, True)
        p, z = self.flight(0 * X, X, 0, n)
        ew = s.get("exit_width", w)
        length = s.get("depth", w)
        mid = p + X * length / 2
        self.check(mid, z, "landing")
        if kind == "L":
            self.box(p, X, length, w, z)
            q = p + X * (length - ew / 2) + Y * w / 2
            r, top = self.flight(q, Y, z, m, ew)
            if s.get("pots"):
                for x, y in [(length - 0.38, -0.62), (0.42, 0.60)]:
                    v = p + X * x + Y * y
                    self.add(
                        M.cylinder(0.54, 0.195, 0.285, 24).translate(xyz(v, z - 0.02)),
                        "cargo",
                    )
                    self.check(v, z + 0.52, "obstacle")
            self.endpoint(r, Y, top, False, ew)
        elif kind == "U":
            shift = w + s["gap"]
            self.box(p + Y * shift / 2, X, length, shift + w, z)
            r, top = self.flight(p + shift * Y, -X, z, m)
            if s.get("cabinet"):
                self.box(
                    p + X * (length - 0.36) + Y * shift / 2,
                    X,
                    0.34,
                    1.25,
                    z + 0.88,
                    "cargo",
                    z - 0.02,
                )
                self.check(
                    p + X * (length - 0.19) + Y * shift / 2, z + 0.88, "obstacle"
                )
            self.endpoint(r, -X, top, False)
        elif kind == "court":
            self.box(p, X, w, w, z)
            q, zh = self.flight(p + X * w / 2 + Y * w / 2, Y, z, m)
            self.box(q, Y, w, w, zh)
            self.check(q + Y * w / 2, zh, "landing")
            r, top = self.flight(q - X * w / 2 + Y * w / 2, -X, zh, self.ns[2])
            self.endpoint(r, -X, top, False)
        elif kind == "fork":
            # Both exits are legal endpoints of one connected scene.
            self.box(p, X, ew + 0.8, w + 1.0, z)
            for sign in [-1, 1]:
                u = sign * Y
                r, top = self.flight(
                    p + X * (ew + 0.8) / 2 + u * (w + 1.0) / 2, u, z, m, ew
                )
                self.endpoint(r, u, top, False, ew)
        elif kind == "ramp_break":
            self.add(
                prism(p[0], p[0] + length, -w / 2, w / 2, BASE, [z, z + s["lift"]]),
                "slope",
            )
            self.probes.pop()
            for t in [0.1, 0.5, 0.9]:
                self.check(p + X * (t * length), z + t * s["lift"], "slope")
            r, top = self.flight(p + X * length, X, z + s["lift"], m)
            self.endpoint(r, X, top, False)
        elif kind == "split":
            for count in self.ns[1:]:
                self.box(p, X, length, w, z)
                self.check(p + X * length / 2, z, "landing")
                p, z = self.flight(p + X * length, X, z, count)
            self.endpoint(p, X, z, False)
        else:
            raise ValueError(kind)

    def single(self):
        s, w, h, d, kind = self.s, self.w, self.h, self.d, self.s["kind"]
        n = self.ns[0]
        offset = -0.88 if kind == "rails" else 0
        self.endpoint(0 * X, X, 0, True, offset=offset)
        steps = []
        x = z = 0.0
        items = {
            i: (side, width, height) for i, side, width, height in s.get("items", [])
        }
        for i in range(1, n):
            z += h + s.get("rise_delta", {}).get(str(i), 0)
            dep = s["depths"][i - 1] if "depths" in s else d
            a = i / n
            y = s.get("drift", 0) * a
            wi = w + (s.get("top_width", w) - w) * a
            self.box(X * x + Y * y, X, dep, wi, z, "step")
            center = X * (x + dep / 2) + Y * y
            steps.append((center, Y, z))
            free = 0
            if i in items:
                side, span, size = items[i]
                dy = side * (wi / 2 - span / 2 - 0.095)
                self.box(
                    center + Y * dy - X * dep * 0.4,
                    X,
                    0.8 * dep,
                    span,
                    z + size,
                    "cargo",
                    z - 0.02,
                )
                self.check(center + Y * dy, z + size, "obstacle")
                if not side:
                    free = -0.62
            self.check(center + Y * free, z, "tread")
            x += dep
        if kind != "taper":
            self.side_rails(steps, [-w / 2 + 0.055, w / 2 - 0.055])
        if kind == "rails":
            self.side_rails(steps, [-0.78, 0.78])
        if kind == "bleachers":
            for sign in [-1, 1]:
                for k in range(0, n - 1, 2):
                    height = (k + 2) * h
                    c = X * (k * d) + sign * Y * (w + s["seat"]) / 2
                    self.box(c, X, min(n - 1 - k, 2) * d, s["seat"], height, "seat")
                    self.check(c + X * 0.5 * d, height, "seat")
        self.endpoint(
            X * x + Y * s.get("drift", 0),
            X,
            z + h,
            False,
            s.get("top_width", w),
            offset=offset,
        )

    def ramps(self):
        s, w, h, d = self.s, self.w, self.h, self.d
        n = self.ns[0]
        run = (n - 1) * d
        rise = n * h
        lanes = [("main", 0.0, 0.0)]
        if s.get("divide"):
            offset = (w / 2 + s["bands"][0][1]) / 2
            lanes = [
                ("left", offset, offset),
                ("ramp", 0.0, 0.0),
                ("right", -offset, -offset),
            ]
        elif s["kind"] == "diagonal":
            lanes.append(("ramp", -s["offset"], s["offset"]))
        for i, (name, y0, y1) in enumerate(lanes):
            self.endpoint(0 * X, X, 0, True, offset=y0, make=i == 0)
            self.endpoint(X * run, X, rise, False, offset=y1, make=i == 0)
            self.starts[-1]["channel"] = self.ends[-1]["channel"] = name
        if s["kind"] == "diagonal":
            # Subtract the full diagonal strip, then fill it to z=rise*x/run.
            b = s["band"] / 2
            y0, y1 = -s["offset"], s["offset"]

            def strip(zs):
                return M.hull_points(
                    np.array(
                        [
                            [x, y + t, v]
                            for x, y, z in [(0, y0, zs[0]), (run, y1, zs[1])]
                            for t in (-b, b)
                            for v in (BASE - 0.1, z)
                        ]
                    )
                )

            cut = strip([rise + 1] * 2)
            for i in range(n - 1):
                self.add(
                    prism(i * d, (i + 1) * d, -w / 2, w / 2, BASE, (i + 1) * h) - cut,
                    "step",
                )
                self.check(X * (i + 0.5) * d + Y * (w / 2 - 0.16), (i + 1) * h, "tread")
            slope = strip([0, rise]) ^ prism(-1, run + 1, -w, w, BASE, rise + 1)
            self.add(slope, "slope")
            self.bands.append([0, y0, run, y1, b * 2, rise])
        else:
            lo = -w / 2
            for a, b in s["bands"] + [[w / 2, w / 2]]:
                width = a - lo
                if width > 0:
                    self.flight(Y * (a + lo) / 2, X, 0, n, width, False)
                if b > a:
                    self.add(prism(0, run, a, b, BASE, [0, rise]), "slope")
                    self.bands.append([0, (a + b) / 2, run, (a + b) / 2, b - a, rise])
                lo = b
            if s.get("divide"):
                for y in [-0.59, 0.59]:
                    self.rail(
                        [
                            (X * (i + 0.5) * d + Y * y, (i + 1) * h)
                            for i in range(0, n - 1, 2)
                        ]
                    )
        for _, y0, _, y1, _, _ in self.bands:
            for t in np.linspace(0.015, 0.985, 31):
                self.check(X * run * t + Y * (y0 + t * (y1 - y0)), rise * t, "slope")

    def curved(self):
        s, w, h = self.s, self.w, self.h
        ri = s["inner"]
        ro = ri + w
        radius = (ri + ro) / 2
        fan = s["kind"] == "fan"
        floating = s["kind"] == "spiral"
        a0 = -math.pi / 2
        center = Y * radius
        if fan:
            n, k, m = self.ns
            n += 1  # first fan is the next riser after n rectangular steps
            self.endpoint(0 * X, X, 0, True)
            p, z = self.flight(0 * X, X, 0, n)
            center += p
        else:
            n, k = 1, self.ns[0] - 1
            if floating:
                self.box(-X * L + center, X, L + ro, 2 * ro + 0.22, 0)
            self.endpoint(0 * X, X, 0, True, make=not floating)
        angle = math.radians(s["degrees"]) / k
        ring = []
        for i in range(k):
            a = a0 + i * angle
            b = a0 + (i + 1) * angle
            z = (n + i) * h
            radii = np.linspace(a, b, 5)

            def edge(t):
                if s.get("square"):
                    return ro / max(abs(math.sin(t)), abs(math.cos(t)))
                return ro

            base = z - 0.085 if floating else BASE
            pieces = [
                slab(
                    [polar(center, t, r) for t in (lo, hi) for r in (ri, edge(t))],
                    base,
                    z,
                )
                for lo, hi in zip(radii, radii[1:])
            ]
            self.add(M.batch_boolean(pieces, md.OpType.Add), "fan")
            mid = (a + b) / 2
            self.check(polar(center, mid, radius), z, "tread")
            # Stay inside the rail posts rather than probing through them.
            for r in (ri + 0.075, ro - 0.15):
                self.check(polar(center, mid, r), z, "fan")
            ring.append((polar(center, mid, edge(mid) - 0.064), z))

        end = a0 + k * angle
        u = left(direction(end))
        p = polar(center, end, radius)
        z = (n + k - 1) * h
        if floating or s.get("square"):
            self.add(
                M.cylinder(z + 1.18, ri + 0.017, circular_segments=67).translate(
                    xyz(center, -0.035)
                ),
                "column",
            )
        if not s.get("square"):
            self.rail(ring)
        if fan:
            q, top = self.flight(p, u, z, m)
            self.endpoint(q, u, top, False)
        elif floating:
            # Independent raised deck. No full-height extrusion through lower flights.
            origin = polar(center, end, ri)
            poly = np.array(
                [
                    origin,
                    origin + w * direction(end),
                    origin + w * direction(end) + L * u,
                    origin + L * u,
                ]
            )
            self.add(slab(poly, z + h - 0.105, z + h), "landing")
            self.endpoint(p, u, z + h, False, make=False)
        else:
            corners = np.array(
                [
                    p + v * direction(end) + length * u
                    for v, length in [(-w / 2, 0), (w / 2, 0), (w / 2, L), (-w / 2, L)]
                ]
            )
            self.add(slab(corners, BASE, z + h), "landing")
            self.endpoint(p, u, z + h, False, make=False)

    def finish(self):
        s = self.s
        kind = s["kind"]
        if kind in ["arc", "fan", "spiral"]:
            self.curved()
        elif kind in ["lanes", "diagonal"]:
            self.ramps()
        elif len(self.ns) > 1:
            self.folded()
        else:
            self.single()
        obj = M.batch_boolean(self.parts, md.OpType.Add).simplify(0.000001)
        if obj.status() != md.Error.NoError or obj.is_empty():
            raise ValueError(obj.status())
        raw = obj.to_mesh64()
        tags = np.empty(len(raw.tri_verts), dtype="U12")
        for i, identifier in enumerate(raw.run_original_id):
            tags[raw.run_index[i] // 3 : raw.run_index[i + 1] // 3] = self.tags[
                identifier
            ]
        # Weld at micron precision before converting to float32 in USD and Rerun.
        vertices, inverse = np.unique(
            np.round(raw.vert_properties[:, :3], 6), axis=0, return_inverse=True
        )
        faces = inverse.reshape(-1)[raw.tri_verts]
        keep = np.all(np.diff(np.sort(faces, axis=1), axis=1) > 0, axis=1)
        mesh = trimesh.Trimesh(vertices=vertices, faces=faces[keep], process=False)
        mesh.remove_unreferenced_vertices()
        return mesh, tags[keep]


def cases():
    return json.loads(CASES.read_text())
