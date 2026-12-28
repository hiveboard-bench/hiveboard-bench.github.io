#!/usr/bin/env python3
"""Make the floating SoftHand Pro for the simulation from the open Pisa/IIT SoftHand model.

  git clone --depth 1 https://github.com/CentroEPiaggio/pisa-iit-soft-hand DIR
  python3 -I tools/build-softhand.py DIR      then record, build and check with --robot softhand

Writes public/sim/models/assets/softhand/*.obj, softhand.xml and its entries in robots.json and manifest.json. The hand is the
open model as published; the forearm socket is a plain shape drawn here, after the photographs of the prosthesis.
"""
import gzip, json, math, sys, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import softhand as H

MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"
OUT = MODELS / "assets/softhand"
COLOURS = {"sh_shell": "0.80 0.82 0.85 1", "sh_finger": "0.72 0.75 0.79 1", "sh_tip": "0.60 0.64 0.69 1", "sh_carbon": "0.13 0.14 0.16 1", "sh_gold": "0.80 0.62 0.24 1", "sh_cuff": "0.88 0.89 0.90 1"}
# along the forearm (behind the palm, m): radius across the palm's width and through its thickness
CUFF = [(-.004, .031, .021), (-.016, .032, .024), (-.030, .031, .026)]
RING = [(-.030, .033, .028), (-.038, .033, .028)]
SOCKET = [(-.038, .031, .027), (-.055, .032, .029), (-.08, .035, .032), (-.11, .038, .035), (-.135, .038, .036), (-.147, .034, .032), (-.150, .028, .026)]


def stl(path):
    b = Path(path).read_bytes(); n = int(np.frombuffer(b[80:84], "<u4")[0])
    V = np.frombuffer(b[84:84 + 50 * n], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].reshape(-1, 3).astype(float)
    V, i = np.unique(V.round(4), axis=0, return_inverse=True); F = i.reshape(-1, 3); return V / 1000, F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]


def tube(rings, n=48):
    """A closed oval tube through (z, half width, half thickness) stations, centred behind the palm."""
    a = np.linspace(0, 2 * math.pi, n, endpoint=False); V = [np.c_[-.006 + t * np.cos(a), w * np.sin(a), np.full(n, z)] for z, w, t in rings]; F = []
    for k in range(len(rings) - 1):
        for i in range(n): j = (i + 1) % n; F += [(k * n + i, (k + 1) * n + i, k * n + j), (k * n + j, (k + 1) * n + i, (k + 1) * n + j)]
    V = np.concatenate(V + [[[-.006, 0, rings[0][0]], [-.006, 0, rings[-1][0]]]]); c, e = len(V) - 2, len(V) - 1; last = (len(rings) - 1) * n
    for i in range(n): j = (i + 1) % n; F += [(c, i, j), (e, last + j, last + i)]
    return V, np.array(F)


def write(name, V, F):
    data = (f"o {name}\n" + "".join("v %.6f %.6f %.6f\n" % tuple(v) for v in V) + "".join("f %d %d %d\n" % tuple(t + 1) for t in F)).encode()
    (OUT / f"{name}.obj").write_bytes(data); (OUT / f"{name}.obj.gz").write_bytes(gzip.compress(data, 9, mtime=0)); print(f"{name:20} {len(V)} vertices")


def hand(prefix="", **k):
    return H.bodies(ET.Element("body"), prefix=prefix, **k)


def main():
    OUT.mkdir(exist_ok=True); src = Path(sys.argv[1]) / "soft_hand_description/meshes"
    for n in H.MESHES: write(n, *stl(src / f"{n}.stl"))
    drawn = {"cuff": (CUFF, "sh_cuff"), "ring": (RING, "sh_gold"), "socket": (SOCKET, "sh_carbon")}
    for n, (rings, _) in drawn.items(): write(n, *tube(rings))
    meshes = [f"sh_{n}" for n in (*H.MESHES, *drawn)]
    root = ET.fromstring(f'''<mujoco model="hiveboard softhand">
  <compiler angle="radian" meshdir="assets" autolimits="true"/><option integrator="implicitfast" timestep="0.002"/><size memory="24M"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <asset>{"".join(f'<material name="{n}" rgba="{c}" specular="0.3" shininess="0.3"/>' for n, c in COLOURS.items())}
    <material name="hb_shell" rgba="0.925 0.933 0.945 1" specular="0.3" shininess="0.2"/><material name="hb_panel" rgba="0.76 0.79 0.83 1" specular="0.25" shininess="0.15"/><material name="hb_accent" rgba="0.929 0.686 0.098 1" specular="0.4" shininess="0.3"/>
    {"".join(f'<mesh name="{m}" file="softhand/{m[3:]}.obj" inertia="shell"/>' for m in meshes)}</asset>
  <worldbody><light pos="0 0 2.4" dir="0 0 -1" directional="true"/></worldbody><actuator/><equality/><keyframe><key name="home"/></keyframe></mujoco>''')
    root.insert(0, ET.Comment(" Pisa/IIT SoftHand: BSD-3-Clause, https://github.com/CentroEPiaggio/pisa-iit-soft-hand; meshes CC BY 4.0, M. G. Catalano, G. Grioli, E. Farnioli, A. Serio, C. Piazza, A. Bicchi, simplified by C. Rosales. Forearm drawn for this page. Made by tools/build-softhand.py "))
    axes = (("hand_x", "slide", "1 0 0", "-1 1"), ("hand_y", "slide", "0 -1 0", "-1 1"), ("hand_z", "slide", "0 0 -1", "-0.1 1"), ("hand_turn", "hinge", "0 0 1", "-3.7 3.7"), ("hand_tilt", "hinge", "0 1 0", "-2.6 2.6"), ("hand_lean", "hinge", "1 0 0", "-1.45 1.45"))
    base = ET.SubElement(root.find("worldbody"), "body", name="base", quat="0 1 0 0", gravcomp="1"); ET.SubElement(base, "inertial", pos="0 0 0", mass="0.45", diaginertia="9e-4 9e-4 6e-4")
    for n, t, a, r in axes: ET.SubElement(base, "joint", name=n, type=t, axis=a, range=r); ET.SubElement(root.find("actuator"), "position", name=n, joint=n, kp="2000" if t == "slide" else "50", ctrlrange=r)
    palm, pulls = H.bodies(base); G = H.MOUNT; palm.set("pos", H.fmt(G[:3, 3])); palm.set("quat", H.fmt(H.R.from_matrix(G[:3, :3]).as_quat()[[3, 0, 1, 2]]))
    for b in palm.iter("body"): b.set("gravcomp", "1")
    ET.SubElement(base, "site", name="tcp", pos=H.fmt(G[:3, :3] @ (.042, .037, .113)), size="0.005", group="4")          # near the pinch, for steering
    for n, (_, c) in drawn.items(): ET.SubElement(palm, "geom", type="mesh", mesh=f"sh_{n}", material=c, group="2", contype="0", conaffinity="0", mass="0")
    H.twins(root.find("equality"), pulls); H.motor(root, pulls); ET.indent(root); ET.ElementTree(root).write(MODELS / "softhand.xml")
    if "--publish" not in sys.argv: return          # the page lists the hand once its clips exist
    robots = [r for r in json.loads((MODELS / "robots.json").read_text()) if r["name"] != "softhand"]
    robots.append({"name": "softhand", "label": "SoftHand Pro", "scene": "softhand.xml", "traj": "softhand.traj.json", "arm": 6, "grip": {"actuator": "tendon", "open": 0.0, "grasp": 3.0, "fist": 5.0}, "home": [0.0] * 6,
                   "gripIndex": 6, "spinIndex": -1, "board": [0.3, 0.0, 0.03], "view": {"centre": [0.3, 0.0, 0.17], "span": 0.62}, "framing": "over", "boardNormal": [0.0, 0.0, 1.0]})
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    listed = set(json.loads((MODELS / "manifest.json").read_text())) | {"softhand.xml", "softhand.traj.json"} | {f"assets/softhand/{m[3:]}.obj" for m in meshes}
    (MODELS / "manifest.json").write_text(json.dumps(sorted(listed), indent=2))


if __name__ == "__main__":
    main()
