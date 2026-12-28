#!/usr/bin/env python3
"""Make the floating Macao hand for the simulation.

  python3 tools/build-macao.py [--publish]      then record, build and check with --robot macao

The meshes in public/sim/models/assets/macao were first committed on 2026-08-31 (cd5fffb) and are taken from commit 10e5970: the printed
parts of tools/assets/macao, simplified, in millimetres. Here they are turned into the hand's own frame, mirrored to a right hand and written in metres.
"""
import gzip, json, subprocess, sys, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import macao as H

HERE = Path(__file__).resolve().parent.parent
MODELS = HERE / "public/sim/models"
OUT = MODELS / "assets/macao"
FINGER = ["finger_base"] + [f"finger_{b}{e}" for b in H.BONES for e in ("", "_pad")]
SOURCE = "10e5970"


def main():
    OUT.mkdir(exist_ok=True); meshes = [*H.PALM, *H.ARM, *FINGER]
    for n in meshes:
        L = subprocess.run(["git", "-C", str(HERE), "show", f"{SOURCE}:public/sim/models/assets/macao/{n}.obj"], check=True, capture_output=True, text=True).stdout.splitlines(); V = np.array([l.split()[1:4] for l in L if l.startswith("v ")], float) / 1000; F = np.array([[int(k.split("/")[0]) for k in l.split()[1:4]] for l in L if l.startswith("f ")])
        V = np.c_[V[:, 1], V[:, 0], V[:, 2]] if n in FINGER else np.c_[-V[:, 1], -V[:, 0], V[:, 2]]; F = F[:, ::-1]          # both swap the hand's side
        data = (f"o {n}\n" + "".join("v %.6f %.6f %.6f\n" % tuple(v) for v in V) + "".join("f %d %d %d\n" % tuple(t) for t in F)).encode(); (OUT / f"{n}.obj").write_bytes(data); (OUT / f"{n}.obj.gz").write_bytes(gzip.compress(data, 9, mtime=0))
    root = ET.fromstring(f'''<mujoco model="hiveboard macao">
  <compiler angle="radian" meshdir="assets" autolimits="true"/><option integrator="implicitfast" timestep="0.002"/><size memory="24M"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <asset>{"".join(f'<material name="{n}" rgba="{c}" specular="0.3" shininess="0.3"/>' for n, c in H.COLOURS.items())}
    <material name="hb_shell" rgba="0.925 0.933 0.945 1" specular="0.3" shininess="0.2"/><material name="hb_panel" rgba="0.76 0.79 0.83 1" specular="0.25" shininess="0.15"/><material name="hb_accent" rgba="0.929 0.686 0.098 1" specular="0.4" shininess="0.3"/>
    {"".join(f'<mesh name="mc_{m}" file="macao/{m}.obj" inertia="shell"/>' for m in meshes)}</asset>
  <worldbody><light pos="0 0 2.4" dir="0 0 -1" directional="true"/></worldbody><actuator/><equality/><keyframe><key name="home"/></keyframe></mujoco>''')
    root.insert(0, ET.Comment(" Macao prosthetic hand: R. D. X. de Lange, A. Japes, L. Ferrari Gerez 2026. Made by tools/build-macao.py "))
    axes = (("hand_x", "slide", "1 0 0", "-1 1"), ("hand_y", "slide", "0 -1 0", "-1 1"), ("hand_z", "slide", "0 0 -1", "-0.1 1"), ("hand_turn", "hinge", "0 0 1", "-3.7 3.7"), ("hand_tilt", "hinge", "0 1 0", "-2.6 2.6"), ("hand_lean", "hinge", "1 0 0", "-1.45 1.45"))
    base = ET.SubElement(root.find("worldbody"), "body", name="base", quat="0 1 0 0", gravcomp="1"); ET.SubElement(base, "inertial", pos="0 0 0", mass="0.45", diaginertia="9e-4 9e-4 6e-4")
    for n, t, a, r in axes: ET.SubElement(base, "joint", name=n, type=t, axis=a, range=r); ET.SubElement(root.find("actuator"), "position", name=n, joint=n, kp="2000" if t == "slide" else "50", ctrlrange=r)
    palm = H.bodies(base); G = H.mount((-.5, 0, .87), .35); palm.set("pos", H.fmt(G[:3, 3])); palm.set("quat", H.fmt(H.R.from_matrix(G[:3, :3]).as_quat()[[3, 0, 1, 2]]))
    for b in palm.iter("body"): b.set("gravcomp", "1")
    ET.SubElement(base, "site", name="tcp", pos=H.fmt(G[:3, :3] @ (.075, .02, .07)), size="0.005", group="4")          # near the pinch, for steering
    H.motors(root); ET.indent(root); ET.ElementTree(root).write(MODELS / "macao.xml")
    if "--publish" not in sys.argv: return          # the page lists the hand once its clips exist
    robots = [r for r in json.loads((MODELS / "robots.json").read_text()) if r["name"] != "macao"]
    robots.append({"name": "macao", "label": "Macao hand", "scene": "macao.xml", "traj": "macao.traj.json", "arm": 6, "grip": {"actuator": "index_tendon", "open": 0.0, "grasp": 2.4, "fist": 4.2}, "home": [0.0] * 6,
                   "gripIndex": 6, "spinIndex": -1, "board": [0.3, 0.0, 0.03], "view": {"centre": [0.3, 0.0, 0.17], "span": 0.62}, "framing": "over", "boardNormal": [0.0, 0.0, 1.0]})
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    listed = set(json.loads((MODELS / "manifest.json").read_text())) | {"macao.xml", "macao.traj.json"} | {f"assets/macao/{m}.obj" for m in meshes}
    (MODELS / "manifest.json").write_text(json.dumps(sorted(listed), indent=2))


if __name__ == "__main__":
    main()
