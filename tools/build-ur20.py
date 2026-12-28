#!/usr/bin/env python3
"""The UR20 with a Robotiq 2F-140 for the browser: public/sim/models/ur20.xml and its meshes.

  python3 tools/build-ur20.py [--publish]          needs trimesh, pycollada and the arm's description in .cache/ur_description:
  git clone https://github.com/UniversalRobots/Universal_Robots_ROS2_Description .cache/ur_description

Arm: meshes, kinematics, masses and limits of Universal Robots' own description of the UR20. The meshes are (c) Universal Robots A/S and
under its Terms and Conditions for Use of Graphical Documentation, which are published next to them; their one texture is replaced by
three plain colours (it has shadows painted in). Gripper: the one the ANYmal of this page carries (anymal.xml), the same 2F-140.
"""
import gzip, json, shutil, sys, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image
import trimesh
from scipy.spatial.transform import Rotation as R

HERE = Path(__file__).resolve().parent.parent
MODELS, SOURCE = HERE / "public/sim/models", HERE / ".cache/ur_description/meshes/ur20"
OUT = MODELS / "assets/ur20"
BASE = 0.30          # the arm's foot above the floor; the table it works on is higher
fmt = lambda v: " ".join(f"{float(x):.7g}" for x in np.ravel(v))
quat = lambda *rpy: fmt(R.from_euler("xyz", rpy).as_quat()[[3, 0, 1, 2]])
P = np.pi / 2
# link: mesh, joint, origin and turn from the link before, mass, inertia, centre of mass, torque limit, range, armature, mesh offset and turn
LINKS = [
    ("ur_shoulder", "shoulder", "shoulder_pan", (0, 0, .2363), (0, 0, 0), 16.343, (.08866, .07632, .08418), (0, 0, 0), 738, (-3.1, 3.1), 2.0, (0, 0, 0), (0, 0, np.pi)),
    ("ur_upperarm", "upperarm", "shoulder_lift", (0, 0, 0), (P, 0, 0), 29.632, (.1467, 4.6659, 4.6348), (-.43, 0, .2), 738, (-3.1, .1), 2.0, (0, 0, .260), (P, 0, -P)),
    ("ur_forearm", "forearm", "elbow", (-.862, 0, 0), (0, 0, 0), 7.879, (.02612, .75763, .75327), (-.33, 0, .05), 433, (-2.9, 2.9), 1.0, (0, 0, .043), (P, 0, -P)),
    ("ur_wrist_1", "wrist1", "wrist_1", (-.7287, 0, .2010), (0, 0, 0), 3.054, (.00555, .00537, .00402), (0, 0, 0), 107, (-4.7, 4.7), .3, (0, 0, -.0775), (P, 0, 0)),
    ("ur_wrist_2", "wrist2", "wrist_2", (0, -.1593, 0), (P, 0, 0), 3.126, (.00586, .00578, .00427), (0, 0, 0), 107, (-3.1, 3.1), .3, (0, 0, -.0749), (0, 0, 0)),
    ("ur_wrist_3", "wrist3", "wrist_3", (0, .1543, 0), (P, np.pi, np.pi), .926, (.00092, .00091, .00117), (0, 0, -.02), 107, (-3.7, 3.7), .2, (0, 0, -.07), (P, 0, 0)),
]
COLOURS = {"ur_silver": "0.82 0.83 0.84 1", "ur_black": "0.09 0.09 0.10 1", "ur_blue": "0.45 0.68 0.82 1"}


def save(name, V, F):
    V, i = np.unique(np.round(V, 6), axis=0, return_inverse=True); F = i.ravel()[F]; F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    data = (f"o {name}\n" + "".join("v %.6f %.6f %.6f\n" % tuple(v) for v in V) + "".join("f %d %d %d\n" % tuple(t + 1) for t in F)).encode()
    (OUT / f"{name}.obj").write_bytes(data); (OUT / f"{name}.obj.gz").write_bytes(gzip.compress(data, 9, mtime=0)); return name


def painted(name, texture):
    """The mesh, one piece for each colour its texture gives it."""
    parts = {c: [] for c in COLOURS}
    for g in trimesh.load(SOURCE / f"visual/{name}.dae").dump():
        uv = np.asarray(g.visual.uv)[g.faces].mean(1) % 1; h, w = texture.shape[:2]; c = texture[np.clip(((1 - uv[:, 1]) * h).astype(int), 0, h - 1), np.clip((uv[:, 0] * w).astype(int), 0, w - 1)].astype(int)
        kind = np.where(c[:, 2] - c[:, 0] > 18, "ur_blue", np.where(c.mean(1) < 75, "ur_black", "ur_silver"))
        for k in parts: parts[k].append(np.asarray(g.vertices)[g.faces[kind == k]])
    return {k: np.concatenate(v) for k, v in parts.items() if sum(map(len, v)) > 3}


def main():
    OUT.mkdir(exist_ok=True); texture = np.asarray(Image.open(SOURCE / "visual/UR20_DIFF_8bit_2K.png").convert("RGB")); shutil.copy(SOURCE / "LICENSE.txt", OUT / "LICENSE.txt")
    donor = ET.parse(MODELS / "anymal.xml").getroot(); names = []; body = lambda r, n: next(b for b in r.iter("body") if b.get("name") == n)
    root = ET.fromstring(f'''<mujoco model="hiveboard ur20">
  <compiler angle="radian" meshdir="assets" autolimits="true"/><option integrator="implicitfast" timestep="0.002"/><size memory="24M"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <asset>{"".join(f'<material name="{n}" rgba="{c}" specular="0.25" shininess="0.15"/>' for n, c in COLOURS.items())}<material name="robotiq_dark_metal" rgba="0.09 0.09 0.10 1"/>
    <material name="hb_shell" rgba="0.925 0.933 0.945 1" specular="0.3" shininess="0.2"/><material name="hb_panel" rgba="0.76 0.79 0.83 1" specular="0.25" shininess="0.15"/><material name="hb_accent" rgba="0.929 0.686 0.098 1" specular="0.4" shininess="0.3"/></asset>
  <worldbody><light pos="0 0 2.6" dir="0 0 -1" directional="true"/></worldbody><actuator/><equality/><contact/><keyframe><key name="home"/></keyframe></mujoco>''')
    root.insert(0, ET.Comment(" UR20: (c) 2023 Universal Robots A/S, use subject to its Terms and Conditions for Use of Graphical Documentation (assets/ur20/LICENSE.txt). Made by tools/build-ur20.py "))
    asset, act = root.find("asset"), root.find("actuator")

    def dress(b, mesh, pos, rpy):
        for colour, T in painted(mesh, texture).items():
            n = save(f"ur20_{mesh}_{colour[3:]}", T.reshape(-1, 3), np.arange(len(T) * 3).reshape(-1, 3)); names.append(n); ET.SubElement(asset, "mesh", name=n, file=f"ur20/{n}.obj", inertia="shell")
            ET.SubElement(b, "geom", type="mesh", mesh=n, material=colour, group="2", contype="0", conaffinity="0", mass="0", pos=fmt(pos), quat=quat(*rpy))
        c = trimesh.load(SOURCE / f"collision/{mesh}.stl").convex_hull; n = save(f"ur20_{mesh}_hull", np.asarray(c.vertices), np.asarray(c.faces)); names.append(n); ET.SubElement(asset, "mesh", name=n, file=f"ur20/{n}.obj", inertia="shell")
        ET.SubElement(b, "geom", type="mesh", mesh=n, group="3", contype="0", conaffinity="0", mass="0", pos=fmt(pos), quat=quat(*rpy))

    base = ET.SubElement(root.find("worldbody"), "body", name="base", pos=fmt((0, 0, BASE))); ET.SubElement(base, "geom", name="ur_stand", type="box", size=fmt((.16, .16, BASE / 2)), pos=fmt((0, 0, -BASE / 2)), rgba="0.62 0.66 0.72 1", group="2", contype="0", conaffinity="0", mass="0")
    b = ET.SubElement(base, "body", name="arm_mount", quat=quat(0, 0, np.pi)); dress(b, "base", (0, 0, 0), (0, 0, np.pi))
    for link, mesh, joint, pos, rpy, mass, I, com, torque, span, arm, off, turn in LINKS:
        b = ET.SubElement(b, "body", name=link, pos=fmt(pos), quat=quat(*rpy), gravcomp="1"); ET.SubElement(b, "inertial", pos=fmt(com), mass=str(mass), diaginertia=fmt(I))
        ET.SubElement(b, "joint", name=joint, type="hinge", axis="0 0 1", range=fmt(span), damping="1", armature=str(arm)); ET.SubElement(act, "position", name=joint, joint=joint, kp="4000", kv="400", ctrlrange=fmt(span), forcerange=fmt((-torque, torque))); dress(b, mesh, off, turn)
    hand = body(donor, "robotiq_base_link"); b.append(hand); used = {g.get("mesh") for g in hand.iter("geom")} | {None}
    for m in donor.find("asset").findall("mesh"):
        n = m.get("name", Path(m.get("file")).stem)
        if n in used: asset.append(m)
    joints = {j.get("name") for j in hand.iter("joint")}
    act.append(next(a for a in donor.find("actuator") if a.get("name") == "finger_joint"))
    for e in donor.find("equality"):
        if e.tag == "connect" or e.get("joint1") in joints: root.find("equality").append(e)
    ET.indent(root); ET.ElementTree(root).write(MODELS / "ur20.xml")
    if "--publish" not in sys.argv: return
    for f in OUT.glob("*.obj*"):          # pieces of an earlier build
        if f.name.split(".")[0] not in names: f.unlink()
    robots = [r for r in json.loads((MODELS / "robots.json").read_text()) if r["name"] != "ur20"]
    robots.append({"name": "ur20", "label": "UR20", "scene": "ur20.xml", "traj": "ur20.traj.json", "arm": 6, "grip": {"actuator": "finger_joint", "open": 0.0, "grasp": 0.65, "fist": 0.7}, "home": [0.0] * 6,
                   "gripIndex": 6, "spinIndex": -1, "board": [0.8, 0.0, 0.79], "view": {"centre": [0.55, 0.0, 1.0], "span": 1.5}, "framing": "over", "boardNormal": [0.0, 0.0, 1.0]})
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    listed = {f for f in json.loads((MODELS / "manifest.json").read_text()) if not f.startswith("assets/ur20/")} | {"ur20.xml", "ur20.traj.json"} | {f"assets/ur20/{n}.obj" for n in names}
    (MODELS / "manifest.json").write_text(json.dumps(sorted(listed), indent=2))


if __name__ == "__main__":
    main()
