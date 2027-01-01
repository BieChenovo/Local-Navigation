"""Web and RRD replay. The simulator can also call Viewer.frame on live states."""

import argparse
import json
from pathlib import Path
import socket
from uuid import uuid4

import mujoco as mj
import numpy as np
import rerun as rr
import rerun.blueprint as bp
from scipy.spatial.transform import Rotation
from playback import Poses
from score import replay_summary

FEET = ("FL", "FR", "RL", "RR")
COLORS = [[60, 212, 193], [249, 178, 66], [200, 141, 255], [87, 159, 253]]


class Viewer:
    def __init__(self, episode, stairs, joints, output=None):
        if output is None:
            with socket.create_connection(("127.0.0.1", 9876), timeout=2):
                pass
        elif output.exists() or output.suffix != ".rrd":
            raise ValueError("--rrd must be a new .rrd file")
        self.poses = Poses(stairs, joints)
        self.history = []
        self.bodies = {}
        self.error = 0.0
        self.rec = rr.RecordingStream("Go2-stairs", recording_id=uuid4())
        if output is None:
            self.rec.connect_grpc("rerun+http://127.0.0.1:9876/proxy")
        else:
            self.rec.save(str(output))
        self.name = f"{episode.parent.name} / {episode.name}"
        self.rec.send_recording_name(self.name)
        d = stairs["last_edge"] + 1.65
        h = stairs["height"] / 2
        self.rec.send_blueprint(
            bp.Blueprint(
                bp.Horizontal(
                    bp.Spatial3DView(
                        origin="/world",
                        name="Go2 | " + episode.name,
                        line_grid=False,
                        eye_controls=bp.EyeControls3D(
                            position=[-d * 0.5, -d * 2.2, h + 2.0],
                            look_target=[0, 0, h + 0.2],
                            eye_up=[0, 0, 1],
                        ),
                    ),
                    bp.Vertical(
                        bp.TimeSeriesView(origin="/load", name="Foot load Fz (N)"),
                        bp.TimeSeriesView(origin="/angle", name="Body angle (deg)"),
                        bp.TimeSeriesView(origin="/base", name="Base position (m)"),
                    ),
                    column_shares=[3, 1.3],
                ),
                bp.TimePanel(timeline="sim_time", expanded=True),
                bp.SelectionPanel(expanded=False),
            )
        )
        self.rec.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        for label, color in zip(FEET, COLORS):
            self.rec.log("load/" + label, rr.SeriesLines(colors=color), static=True)
        self.geometry()

    def geometry(self):
        m = self.poses.model
        for i in range(m.ngeom):
            g = m.geom(i)
            if g.type[0] == mj.mjtGeom.mjGEOM_BOX and g.bodyid[0] == 0:
                self.rec.log(
                    f"world/stairs/{i}",
                    rr.Boxes3D(
                        centers=[g.pos],
                        half_sizes=[g.size],
                        colors=[(g.rgba * 255).astype(np.uint8)],
                        fill_mode=rr.components.FillMode.Solid,
                    ),
                    static=True,
                )
            if g.type[0] != mj.mjtGeom.mjGEOM_MESH:
                continue
            body = int(g.bodyid[0])
            path = "world/Go2/" + m.body(body).name
            self.bodies[body] = path
            mesh = int(g.dataid[0])
            v, f = m.mesh_vertadr[mesh], m.mesh_faceadr[mesh]
            # Bake the fixed visual offset into the vertices. Only the link pose changes.
            vertices = m.mesh_vert[v : v + m.mesh_vertnum[mesh]]
            rot = Rotation.from_quat(g.quat[[1, 2, 3, 0]])
            vertices = rot.apply(vertices) + g.pos
            faces = m.mesh_face[f : f + m.mesh_facenum[mesh]]
            rgba = m.mat_rgba[g.matid[0]] if g.matid[0] >= 0 else g.rgba
            color = (np.clip(rgba, 0.16, 1) * 255).astype(np.uint8)
            self.rec.log(
                f"{path}/{i}",
                rr.Mesh3D(
                    vertex_positions=vertices,
                    triangle_indices=faces,
                    albedo_factor=color,
                ),
                static=True,
            )

    def frame(self, t, row):
        self.rec.set_time("sim_time", duration=float(t))
        self.error = max(self.error, self.poses.update(row))
        st = self.poses.state
        for i, path in self.bodies.items():
            self.rec.log(
                path,
                rr.Transform3D(
                    translation=st.xpos[i],
                    quaternion=rr.Quaternion(xyzw=st.xquat[i, [1, 2, 3, 0]]),
                ),
            )
        self.history.append(row["xyz"])
        if len(self.history) > 1:
            self.rec.log(
                "world/path",
                rr.LineStrips3D([self.history], colors=[89, 228, 194], radii=0.009),
            )
        self.rec.log("world/feet", rr.Points3D(row["feet"], colors=COLORS, radii=0.035))
        for label, val in zip(FEET, row["forces"][:, 2]):
            self.rec.log("load/" + label, rr.Scalars(float(val)))
        roll, pitch, _ = Rotation.from_quat(row["quat_xyzw"]).as_euler(
            "xyz", degrees=True
        )
        for name, val in [
            ("angle/roll", roll),
            ("angle/pitch", -pitch),
            ("base/Y", row["xyz"][1]),
            ("base/Z", row["xyz"][2]),
        ]:
            self.rec.log(name, rr.Scalars(float(val)))

    def close(self, summary):
        failed = ", ".join(k for k, v in summary["checks"].items() if not v)
        self.rec.send_recording_name(
            self.name + (" / PASS" if summary["success"] else " / FAIL: " + failed)
        )
        self.rec.flush(timeout_sec=10.0)
        self.rec.disconnect()
        print(
            f"Rerun {self.name}: {len(self.history)} states; max FK discrepancy {self.error:.6g} m"
        )
        if self.error >= 0.012:
            raise ValueError("Go2 joint reconstruction mismatch")


def replay():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("episode", type=Path)
    p.add_argument(
        "--rrd", type=Path, help="write to a new file instead of the live server"
    )
    a = p.parse_args()
    d = a.episode.resolve()
    m = json.loads((d / "summary.json").read_text())
    with np.load(d / "trajectory.npz", allow_pickle=False) as data:
        states = {k: data[k] for k in ("xyz", "quat_xyzw", "q", "feet", "forces")}
        stream = Viewer(d, m["stairs"], m["joints"], a.rrd)
        for i, t in enumerate(data["time"]):
            stream.frame(t, {k: v[i] for k, v in states.items()})
        stream.close(replay_summary(m, states["forces"]))


if __name__ == "__main__":
    replay()
