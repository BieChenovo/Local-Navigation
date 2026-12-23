"""Render an offline browser index from the *exported* USD triangles, no image downloads."""

import base64
import html
import io
import sys
from pathlib import Path
import json
import numpy as np
import open3d as o3d
from pxr import Usd, UsdGeom
from PIL import Image


def norm(v):
    return v / np.linalg.norm(v)


def render(path, key):
    st = Usd.Stage.Open(str(path))
    surface = UsdGeom.Mesh(st.GetPrimAtPath("/Stairs/Surface"))
    v = np.asarray(surface.GetPointsAttr().Get(), dtype=np.float32)
    f = np.asarray(surface.GetFaceVertexIndicesAttr().Get(), dtype=np.uint32).reshape(
        -1, 3
    )
    cols = np.asarray(surface.GetDisplayColorPrimvar().Get()) ** (1 / 2.2)
    scene = o3d.t.geometry.RaycastingScene(nthreads=4)
    scene.add_triangles(o3d.core.Tensor(v), o3d.core.Tensor(f))
    # Orthographic cameras, fitted per asset. Look into the turn, not through the higher flight.
    eye = [-0.53, -1.0, 0.83]
    if key[0] == "U" or key == "O03":
        eye = [-0.65, -1.0, 1.15]
    if key[0] == "C":
        eye = [-0.40, -1.0, 0.76]
    if key == "P03":
        eye = [-1.0, 0.40, 0.86]
    if key == "R04":
        eye = [-0.95, 0.42, 1.12]
    front = norm(-np.array(eye))
    side = norm(np.cross(front, [0, 0, 1]))
    up = norm(np.cross(side, front))
    w, h = 800, 510
    m = v @ np.array([side, up, front]).T
    step = max(np.ptp(m[:, 0]) / w, np.ptp(m[:, 1]) / h) * 1.12
    center = (m.max(0) + m.min(0)) / 2
    grid = (
        side * (center[0] + (np.arange(w) - w / 2) * step)[:, None]
        + up * (center[1] + (h / 2 - np.arange(h)) * step)[:, None, None]
    )
    rays = np.empty((h, w, 6), np.float32)
    rays[:, :, :3] = grid - 30 * front
    rays[:, :, 3:] = front
    cast = scene.cast_rays(o3d.core.Tensor(rays), nthreads=4)
    t = cast["t_hit"].numpy()
    ids = cast["primitive_ids"].numpy()
    valid = np.isfinite(t)
    floor = (-0.205 - rays[:, :, 2]) / front[2]
    pos = rays[:, :, :3] + np.where(valid, t, floor)[:, :, None] * front
    normals = cast["primitive_normals"].numpy()
    normals[~valid] = [0.0, 0.0, 1.0]
    rgb = np.full_like(pos, [241.0, 244.0, 245.0])
    rgb[valid] = cols[ids[valid]] * 255
    direct = np.zeros((h, w))
    for vec in [
        [-0.68, -0.58, 1.0],
        [-0.77, -0.61, 1.0],
        [-0.83, -0.45, 1.0],
        [-0.65, -0.39, 1.0],
    ]:
        light = norm(np.array(vec))
        rays[:, :, :3] = pos + 0.0008 * normals
        rays[:, :, 3:] = light
        shadow = scene.test_occlusions(o3d.core.Tensor(rays), nthreads=4).numpy()
        direct += np.where(shadow, 0.0, np.clip(normals @ light, 0, 1)) / 4
    rgb[valid] *= 0.62 + 0.62 * direct[valid, None] + 0.10 * normals[valid, 2, None]
    rgb[~valid] *= 0.86 + 0.18 * direct[~valid, None]
    im = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8))
    buf = io.BytesIO()
    im.save(buf, "WEBP", quality=89)
    return buf.getvalue()


def card(m, src, picture):
    title = html.escape(m["title"])
    id = m["id"]
    photo = base64.b64encode(picture).decode()
    refs = "　".join(
        f'<a href="{html.escape(src[k]["url"])}" target="_blank" rel="noreferrer">{html.escape(src[k]["label"])}</a>'
        for k in m["refs"]
    )
    rise = [
        round((m["rise"] + m.get("rise_delta", {}).get(str(i), 0)) * 1000)
        for i in range(1, sum(m["flights"]) + 1)
    ]
    h = str(min(rise)) if min(rise) == max(rise) else f"{min(rise)}–{max(rise)}"
    d = f"踏深 {m['tread'] * 1000:.0f} mm" if m["tread"] else ""
    if "depths" in m:
        d = "踏深 270–490 mm"
    if "degrees" in m:
        d = f"转角 {m['degrees']}° · 内半径 {m['inner']} m"
    count = " + ".join(str(i) for i in m["flights"])
    if len(m["flights"]) > 1:
        count += " = " + str(sum(m["flights"]))
    return f"""<article id="{id}"><img src="data:image/webp;base64,{photo}" tabindex="0" alt="{id} · {title}">
<section><small>{m["index"]:02d}  /  {id}　{m["slug"]}</small>
<h2>{title}</h2>
<p>{count} 级 · 总抬升 {m["height_m"]:g} m · 入口宽 {m["width"]:g} m</p>
<p>级高 {h} mm · {d}</p>
<aside>{refs}</aside></section></article>"""


if __name__ == "__main__":
    root = Path(sys.argv[1])
    here = Path(__file__).parent
    src = json.loads((here / "sources.json").read_text())
    cards = []
    (root / "views").mkdir(exist_ok=True)
    for m in json.loads((root / "catalog.json").read_text()):
        out = root / "views" / (m["id"] + ".webp")
        if not out.exists():
            out.write_bytes(render(root / m["usd"], m["id"]))
        cards.append(card(m, src, out.read_bytes()))
    (root / "index.html").write_text(
        (here / "atlas.html").read_text().replace("<!-- CARDS -->", "\n".join(cards))
    )
    print(len(cards), "cards")
