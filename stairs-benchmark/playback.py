"""Kinematics only: apply recorded per-joint states by name. No dynamics step."""

from pathlib import Path
import os
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np

assets = Path(os.environ["GO2_LAB"]) / "deploy/deploy_mujoco/assets"


def model(s, vw=914, vh=636):
    root = ET.parse(assets / "go2.xml").getroot()
    root.find("compiler").set("meshdir", str(assets / "go2"))
    for body in root.find("worldbody").iter("body"):
        for g in list(body.findall("geom")):
            if g.get("class") != "visual":
                body.remove(g)
    for node in ["actuator", "keyframe", "sensor", "contact"]:
        for el in root.findall(node):
            root.remove(el)
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth=str(vw), offheight=str(vh), fovy="37")
    ET.SubElement(vis, "quality", offsamples="4", shadowsize="2048")
    ET.SubElement(
        vis,
        "headlight",
        ambient=".48 .48 .51",
        diffuse=".52 .53 .56",
        specular=".18 .18 .18",
    )
    ET.SubElement(vis, "map", znear=".003", zfar="60", shadowscale="1.6")
    world = root.find("worldbody")
    ET.SubElement(
        world,
        "light",
        pos="-1 -2 5",
        dir=".3 .45 -1",
        type="directional",
        castshadow="true",
        diffuse=".57 .56 .53",
    )
    ET.SubElement(
        root.find("asset"),
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".29 .39 .49",
        rgb2=".07 .12 .17",
        width="256",
        height="1536",
    )

    def block(x, y, z, length, width, height, rgb):
        ET.SubElement(
            world,
            "geom",
            type="box",
            size=f"{length / 2} {width / 2} {height / 2}",
            pos=f"{x} {y} {z}",
            rgba=rgb + " 1",
            contype="0",
            conaffinity="0",
        )

    a = s["last_edge"] + s["landing"]
    edges = [-a] + [s["first_edge"] + i * s["tread"] for i in range(s["rises"])] + [a]
    for j, (left, right) in enumerate(zip(edges, edges[1:])):
        z = j * s["rise"]
        col = ".44 .52 .60" if j % 2 else ".49 .57 .64"
        if j in [0, s["rises"]]:
            col = ".29 .43 .51"
        block(
            (right + left) / 2,
            0,
            (z - 0.20) / 2,
            right - left,
            s["width"],
            z + 0.20,
            col,
        )
        if j:
            block(left + 0.012, 0, z + 0.001, 0.024, s["width"], 0.002, ".96 .65 .18")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Poses:
    def __init__(self, stairs, names):
        self.model = model(stairs)
        self.state = mj.MjData(self.model)
        self.joint_idx = [
            int(self.model.jnt_qposadr[self.model.joint(n).id]) for n in names
        ]
        if sorted(self.joint_idx) != list(range(7, 19)):
            raise ValueError("unexpected Go2 joint mapping")
        self.foot_ids = [
            self.model.body(x + "_calf").id for x in ("FL", "FR", "RL", "RR")
        ]

    def update(self, frame):
        state = self.state
        state.qpos[:3] = frame["xyz"]
        state.qpos[3:7] = frame["quat_xyzw"][[3, 0, 1, 2]]
        state.qpos[self.joint_idx] = frame["q"]
        mj.mj_forward(self.model, state)
        tips = (
            state.xpos[self.foot_ids]
            - 0.213 * state.xmat[self.foot_ids].reshape(4, 3, 3)[:, :, 2]
        )
        return np.linalg.norm(tips - frame["feet"], axis=1).max()
