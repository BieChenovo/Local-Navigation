"""Optional offline MP4 from one direction. No new simulation."""

import argparse
import json
import os
from pathlib import Path
from playback import Poses
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import imageio_ffmpeg as ffmpeg
import mujoco as mj
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation


ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("episode", type=Path)
ap.add_argument("--out", type=Path, required=True)
args = ap.parse_args()
if args.out.exists() or args.out.suffix != ".mp4":
    ap.error("--out must be a new .mp4 file")
fonts = (
    Path(os.environ.get("GO2_STAIRS_ROOT", "."))
    / "runtime/usr/share/fonts/truetype/dejavu"
)
if not fonts.exists():
    fonts = Path("/usr/share/fonts/truetype/dejavu")
w, h = 1280, 720
vw, vh = 914, 636


def fnt(size, variant=""):
    return ImageFont.truetype(str(fonts / ("DejaVuSans" + variant + ".ttf")), size)


bg = "#101e2a"
muted = "#a8bece"
ink = "#edf5fa"
accent = "#58e1bd"
gold = "#f7bd58"
line = "#314654"
bold = fnt(21, "-Bold")
small = fnt(15, "-Bold")
mono = fnt(17, "Mono")
measure = fnt(25, "Mono-Bold")


def draw_panel(rgb, i, d, m, pitch, roll):
    im = Image.new("RGB", (w, h), bg)
    im.paste(Image.fromarray(rgb), (0, 84))
    dr = ImageDraw.Draw(im)

    def tx(x, y, t, ft=small, c=ink, an="lm"):
        dr.text((x, y), t, font=ft, fill=c, anchor=an)

    t = d["time"][i]
    up = m["direction"] == "up"
    state = (
        "SETTLE"
        if t < 0.70
        else "STAND"
        if m["brake_s"] is not None and t >= m["brake_s"]
        else "WALK"
    )
    dr.rectangle((0, 0, w, 83), fill="#0c1720")
    tx(28, 42, "GO2", fnt(32, "-Bold"), accent)
    tx(127, 42, "/   STRAIGHT STAIRS    /    " + ("ASCENT" if up else "DESCENT"), bold)
    tx(
        884,
        42,
        f"{m['stairs']['rises']} RISERS   {m['stairs']['rise'] * 1000:.0f} × {m['stairs']['tread'] * 1000:.0f} mm",
        small,
        muted,
        "rm",
    )
    tx(947, 42, state, small, accent)
    tx(1248, 42, f"{t:04.2f} / {m['seconds']:.2f} s", mono, ink, "rm")
    dr.rectangle((0, 80, w, 83), fill=line)
    dr.rectangle((0, 80, round(w * t / max(0.02, m["seconds"])), 83), fill=accent)
    tx(947, 120, "SIDE PROFILE", small, muted)
    tx(1248, 120, "BASE", small, accent, "rm")
    s = m["stairs"]
    extent = s["last_edge"] + s["landing"]

    def pp(x, z):
        return (int(1096 + 150 * x / extent), int(285 - 140 * z / (s["height"] + 0.6)))

    path = [pp(-extent, 0)]
    for j in range(s["rises"]):
        x = s["first_edge"] + j * s["tread"]
        path.extend([pp(x, j * s["rise"]), pp(x, (j + 1) * s["rise"])])
    path.append(pp(extent, s["height"]))
    dr.polygon(path + [(1247, 292), (945, 292)], fill="#243b4a")
    dr.line(path, fill=muted, width=2)
    if i:
        dr.line([pp(x, z) for x, y, z in d["xyz"][: i + 1]], fill=accent, width=3)
    x, y, z = d["xyz"][i]
    px, py = pp(x, z)
    dr.ellipse((px - 5, py - 5, px + 5, py + 5), fill=accent)
    for idx, (name, val) in enumerate(
        [
            ("Body height Z", f"{z:.2f} m"),
            ("Lateral Y", f"{y * 100:+.1f} cm"),
            ("Pitch", f"{pitch[i]:+.1f}°"),
            ("Roll", f"{roll[i]:+.1f}°"),
        ]
    ):
        yy = 328 + idx * 49
        tx(947, yy, name, mono, muted)
        tx(1248, yy, val, measure, ink, "rm")
    dr.line((947, 513, 1248, 513), fill=line)
    tx(947, 544, "FOOT LOAD", small, muted)
    tx(1248, 544, "Fz  /  N", mono, muted, "rm")
    for j, label in enumerate(("FL", "FR", "RL", "RR")):
        force = max(0.0, float(d["forces"][i, j, 2]))
        left = 946 + 78 * j
        tx(left + 32, 586, label, mono, ink, "mm")
        dr.rounded_rectangle(
            (left, 605, left + 65, 642), radius=6, fill=gold if force > 2 else line
        )
        tx(left + 32, 624, str(round(force)), mono, bg if force > 2 else muted, "mm")
    tx(947, 686, "Newton  /  MoE-CTS  /  50 Hz", mono, muted)
    return np.asarray(im)


folder = args.episode
m = json.loads((folder / "summary.json").read_text())
d = dict(np.load(folder / "trajectory.npz"))
poses = Poses(m["stairs"], m["joints"])
model1, state = poses.model, poses.state
opt = mj.MjvOption()
opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = 0
pos = gaussian_filter1d(d["xyz"], sigma=6, axis=0, mode="nearest")
rot = Rotation.from_quat(d["quat_xyzw"])
roll, pitch, yaw = rot.as_euler("xyz", degrees=True).T
pitch = -pitch
cam = mj.MjvCamera()
cam.type = mj.mjtCamera.mjCAMERA_FREE
cam.azimuth = 67
cam.elevation = -16
cam.distance = 1.88
indices = [int(i) for i in range(0, len(pos), 2)]
writer = ffmpeg.write_frames(
    str(args.out),
    (w, h),
    fps=25,
    codec="libx264",
    pix_fmt_out="yuv420p",
    quality=None,
    output_params=["-crf", "17", "-preset", "fast", "-movflags", "+faststart"],
)
writer.send(None)
errs = []
with mj.Renderer(model1, height=vh, width=vw) as ren:
    for i in indices:
        errs.append(
            poses.update({k: d[k][i] for k in ("xyz", "quat_xyzw", "q", "feet")})
        )
        cam.lookat[:] = pos[i] + np.array([0.0, 0.0, -0.12])
        ren.update_scene(state, camera=cam, scene_option=opt)
        frame = draw_panel(ren.render(), i, d, m, pitch, roll)
        writer.send(frame.tobytes())
writer.close()
print(m["direction"], len(indices), "max foot discrepancy (m)", max(errs), flush=True)
assert max(errs) < 0.012
