"""Export the urban catalog and verify the artifacts, not just the input arrays."""

import argparse
from pathlib import Path
import json
import hashlib
import numpy as np
import trimesh
from geometry import Build, cases
from validate import verify

PALETTE = {
    "landing": [123, 151, 161],
    "step": [171, 192, 198],
    "rail": [52, 71, 89],
    "post": [66, 86, 103],
    "fan": [204, 162, 102],
    "column": [54, 80, 97],
    "cargo": [226, 92, 50],
    "seat": [191, 139, 87],
    "slope": [40, 181, 153],
}


def colors(s, tags, normals):
    c = np.array([PALETTE[t] for t in tags], float)
    if s["id"] in ("S01", "L01", "L03", "U03", "O01", "I01"):
        c[tags == "step"] = [208, 171, 122]
        c[tags == "landing"] = [166, 122, 84]
    if s["id"].startswith("I0") and int(s["id"][1:]) >= 3:
        c[tags == "step"] = [157, 156, 134]
    # Distinguish risers from treads even without shadows.
    c *= np.where(normals[:, 2:3] > 0.65, 1.0, 0.72)
    return c.round().astype(np.uint8)


def write_usd(path, g, rgb):
    from pxr import Usd, UsdGeom, UsdPhysics, Vt

    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/Stairs")
    stage.SetDefaultPrim(root.GetPrim())
    mesh = UsdGeom.Mesh.Define(stage, "/Stairs/Surface")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(g.vertices.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr([3] * len(g.faces))
    mesh.CreateFaceVertexIndicesAttr(
        Vt.IntArray.FromNumpy(g.faces.flatten().astype(np.int32))
    )
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(mesh.GetPointsAttr().Get()))
    color = mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform)
    color.Set(
        Vt.Vec3fArray.FromNumpy(
            np.ascontiguousarray((rgb / 255.0) ** 2.2, dtype=np.float32)
        )
    )
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(True)
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(
        UsdPhysics.Tokens.none
    )
    stage.GetRootLayer().Save()


def read_usd(path):
    from pxr import Usd, UsdGeom, UsdPhysics

    st = Usd.Stage.Open(str(path))
    prim = st.GetPrimAtPath("/Stairs/Surface")
    shape = UsdGeom.Mesh(prim)
    assert (
        UsdGeom.GetStageMetersPerUnit(st) == 1.0 and UsdGeom.GetStageUpAxis(st) == "Z"
    )
    assert UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
    assert UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get() == "none"
    return trimesh.Trimesh(
        vertices=np.array(shape.GetPointsAttr().Get()),
        faces=np.array(shape.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3),
        process=False,
    )


def preview(file):
    import rerun as rr
    import rerun.blueprint as bp

    r = rr.RecordingStream("Go2-urban-v1")
    r.save(str(file))
    r.send_recording_name("Urban stairs | geometry, not episodes")
    r.send_blueprint(
        bp.Blueprint(
            bp.Horizontal(
                bp.Spatial3DView(
                    origin="/world",
                    name="Urban | Z up",
                    line_grid=False,
                    eye_controls=bp.EyeControls3D(
                        position=[-8, -13, 10],
                        look_target=[0, 0, 1.6],
                        eye_up=[0, 0, 1],
                    ),
                ),
                bp.TextDocumentView(origin="/info", name="Asset"),
                column_shares=[3, 1.3],
            ),
            bp.TimePanel(
                timeline="scene_index",
                expanded=True,
                play_state=bp.components.PlayState.Paused,
            ),
            bp.SelectionPanel(expanded=False),
        )
    )
    r.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    return r


def log(r, g, rgb, s, m):
    import rerun as rr

    r.set_time("scene_index", sequence=m["index"])
    xyz = g.triangles.reshape(-1, 3)
    # No persistent child meshes: every index replaces the entire previous scene.
    r.log(
        "world/stairs",
        rr.Mesh3D(
            vertex_positions=xyz,
            triangle_indices=np.arange(len(xyz)).reshape(-1, 3),
            vertex_colors=np.repeat(rgb, 3, axis=0),
        ),
    )
    marks = m["up"] + m["down"]
    r.log(
        "world/starts",
        rr.Points3D(
            np.array([x["surface_xyz"] for x in marks]) + [0, 0, 0.09],
            labels=[
                d.upper() + " " + str(i + 1)
                for d in ("up", "down")
                for i in range(len(m[d]))
            ],
            colors=[[0, 225, 222]] * len(m["up"]) + [[225, 135, 243]] * len(m["down"]),
            radii=0.09,
            show_labels=True,
        ),
    )
    text = f"""# {s["id"]} · {s["title"]}

**{s["slug"]}**

级数：{" + ".join(str(x) for x in s["flights"])} = {sum(s["flights"])}

总抬升：{m["height_m"]:.3f} m

入口梯宽：{s["width"]} m

名义级高：{s["rise"] * 100:.1f} cm

{s.get("degrees", "")} {"度转角，内窄外宽" if "degrees" in s else ""}

绿色为连续坡面，橙红色为障碍。UP / DOWN 是上下楼的出发位置。

拖动 scene_index 查看资产。此处没有运行机器人，也不代表通过率。"""
    r.log("info", rr.TextDocument(text, media_type=rr.MediaType.MARKDOWN))


def export(out):
    out.mkdir(exist_ok=False, parents=True)
    recorder = preview(out / "urban-v1.rrd")
    records = []
    fingerprints = set()
    for idx, s in enumerate(cases(), 1):
        b = Build(s)
        g, t = b.finish()
        check = verify(s, b, g)
        rgb = colors(s, t, g.face_normals)
        shift = g.bounds.mean(0) * [1.0, 1.0, 0.0]
        g.apply_translation(-shift)
        for a in b.starts + b.ends:
            a["surface_xyz"] = (a["surface_xyz"] - shift).round(7).tolist()
        for p in b.probes:
            p[:3] = (p[:3] - shift).tolist()
        name = s["id"] + "_" + s["slug"]
        obj = out / (name + ".obj")
        usd = out / (name + ".usdc")
        obj.write_text(g.export(file_type="obj", digits=9))
        write_usd(usd, g, rgb)
        for fmt, asset in [
            ("obj", trimesh.load_mesh(obj, process=False)),
            ("usd", read_usd(usd)),
        ]:
            check[fmt + "_max_error_mm"] = verify(s, b, asset)["max_error_mm"]
            assert np.array_equal(asset.faces, g.faces) and np.allclose(
                asset.vertices, g.vertices, atol=1e-6
            )
        digest = hashlib.sha256(obj.read_bytes()).hexdigest()
        assert digest not in fingerprints
        fingerprints.add(digest)
        m = dict(
            index=idx,
            **s,
            obj=obj.name,
            usd=usd.name,
            sha256=digest,
            usd_sha256=hashlib.sha256(usd.read_bytes()).hexdigest(),
            height_m=round(b.ends[0]["surface_xyz"][2], 6),
            up=b.starts,
            down=b.ends,
            checks=check,
        )
        log(recorder, g, rgb, s, m)
        records.append(m)
        print(name, check["probes"], flush=True)
    recorder.flush(timeout_sec=15)
    recorder.disconnect()
    (out / "catalog.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2) + "\n"
    )
    print("TOTAL", len(records), sum(m["checks"]["probes"] for m in records))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    export(parser.parse_args().out)
