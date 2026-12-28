#!/usr/bin/env python3
"""Turn Toyota's CAD of the hand-held YUBI gripper into the simulator's meshes and scene skeleton.

  python3 tools/build-yubi.py "<yubi-hw>/STEP/glove/YUBI Glove Assy_ver2_R.STEP"        needs cadquery-ocp

Source: https://github.com/toyota/yubi-hw, (c) 2026 Toyota Motor Corporation, CERN-OHL-W-2.0. The tracking controller, its holder and
the wiring are left out. Hand frame: z the way the fingers point, y the way they close, x towards the handle; origin between the pins.
"""
import gzip, json, sys
from pathlib import Path
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_ChildIterator, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool

MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"
ORIGIN = np.array([3.4, 4.9, 1020.0])          # mm in the assembly: midway between the finger pins, level with the fingertips' middle
PIN = 0.0151                                   # each finger's pin, to either side
# mesh: (body, colour, which parts)
GROUPS = {
    "case": ("hand", "yubi_case", ("UNDER PLATE", "UPPER PLATE", "GRIP")),
    "metal": ("hand", "yubi_metal", ("HNTT5", "AJKTNS5", "CBSTNR3", "MAGNET", "CB2.5", "JZF8", "SB-2640")),
    "camera": ("hand", "yubi_camera", ("USB CAMERA", "AS5601")),
    "finger_r": ("finger_r", "yubi_finger", ("FINGER with Gear_Glove_t30",)), "rubber_r": ("finger_r", "yubi_rubber", ("RUBBER SHEET_t30",)), "flap_r": ("finger_r", "yubi_case", ("FLAP_R",)),
    "finger_l": ("finger_l", "yubi_finger", ("FINGER with Gear_Glove_t20",)), "rubber_l": ("finger_l", "yubi_rubber", ("RUBBER SHEET_t20",)), "flap_l": ("finger_l", "yubi_case", ("FLAP_L",)),
}
COLOURS = {"yubi_case": "0.23 0.25 0.28 1", "yubi_metal": "0.68 0.7 0.73 1", "yubi_camera": "0.12 0.34 0.3 1", "yubi_finger": "0.33 0.35 0.39 1", "yubi_rubber": "0.1 0.1 0.11 1"}


def parts(src):
    """(name, vertices in mm, triangles) of every solid, where the assembly puts it."""
    doc = TDocStd_Document(TCollection_ExtendedString("d")); r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(str(src)); r.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); out = []

    def name(label):
        a = TDataStd_Name(); return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else ""

    def children(label):
        it = TDF_ChildIterator(label, False)
        while it.More(): yield it.Value(); it.Next()

    def walk(label, loc):
        if tool.IsReference_s(label):
            to = TDF_Label(); tool.GetReferredShape_s(label, to); return walk(to, loc.Multiplied(tool.GetLocation_s(label)))
        if tool.IsAssembly_s(label):
            for c in children(label):
                if tool.IsComponent_s(c): walk(c, loc)
            return
        shape = tool.GetShape_s(label); BRepMesh_IncrementalMesh(shape, .15, False, .3, True); V, F, faces = [], [], TopExp_Explorer(shape, TopAbs_FACE)
        while faces.More():
            face = TopoDS.Face(faces.Current()); at = TopLoc_Location(); t = BRep_Tool.Triangulation_s(face, at)
            if t:
                X = loc.Transformation().Multiplied(at.Transformation()); n = len(V); back = face.Orientation() == TopAbs_REVERSED
                V += [(p.X(), p.Y(), p.Z()) for p in (t.Node(i).Transformed(X) for i in range(1, t.NbNodes() + 1))]
                for a, b, c in (t.Triangle(i).Get() for i in range(1, t.NbTriangles() + 1)): F.append((a + n, c + n, b + n) if back else (a + n, b + n, c + n))
            faces.Next()
        if V: out.append((name(label), np.array(V), F))

    for c in children(tool.Label()):
        if tool.IsFree_s(c): walk(c, TopLoc_Location())
    return out


def main():
    out = MODELS / "assets/yubi"; out.mkdir(exist_ok=True); found = parts(sys.argv[1]); used = set()
    turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])          # assembly axes to hand axes
    for mesh, (body, _, names) in GROUPS.items():
        lines, n = [f"o {mesh}"], 0; pin = {"finger_r": [0, -PIN, 0], "finger_l": [0, PIN, 0]}.get(body, [0, 0, 0])
        for k, (name, V, F) in enumerate(found):
            if not name.startswith(names): continue
            used.add(k); P = (V - ORIGIN) @ turn.T / 1000 - pin
            lines += ["v %.6f %.6f %.6f" % tuple(p) for p in P] + ["f %d %d %d" % tuple(i + n for i in f) for f in F]; n += len(P)
        data = ("\n".join(lines) + "\n").encode(); (out / f"{mesh}.obj").write_bytes(data); (out / f"{mesh}.obj.gz").write_bytes(gzip.compress(data, 9, mtime=0)); print(f"{mesh:9} {n} vertices")
    print("left out:", ", ".join(found[k][0] for k in range(len(found)) if k not in used))
    geoms = lambda b: "".join(f'<geom type="mesh" mesh="{m}" material="{c}" group="2" contype="0" conaffinity="0" mass="0"/>' for m, (at, c, _) in GROUPS.items() if at == b)
    finger = lambda s, y, sign: f'''<body name="finger_{s}" pos="0 {y} 0"><inertial pos="0 0 0.05" mass="0.04" diaginertia="4e-5 4e-5 1e-5"/><joint name="finger_{s}" type="hinge" axis="{sign} 0 0" range="-0.2 0.6"/>{geoms('finger_' + s)}</body>'''
    hinges = "".join(f'<joint name="{n}" type="{t}" axis="{a}" range="{r}"/>' for n, t, a, r in (
        ("hand_x", "slide", "1 0 0", "-1 1"), ("hand_y", "slide", "0 -1 0", "-1 1"), ("hand_z", "slide", "0 0 -1", "-0.1 1"),
        ("hand_tilt", "hinge", "0 1 0", "-1.9 1.9"), ("hand_lean", "hinge", "1 0 0", "-1.3 1.3"), ("hand_turn", "hinge", "0 0 1", "-3.3 3.3")))
    servo = "".join(f'<position name="{n}" joint="{n}" kp="{k}" ctrlrange="{r}"/>' for n, k, r in (
        ("hand_x", 2000, "-1 1"), ("hand_y", 2000, "-1 1"), ("hand_z", 2000, "-0.1 1"), ("hand_tilt", 50, "-1.9 1.9"), ("hand_lean", 50, "-1.3 1.3"), ("hand_turn", 50, "-3.3 3.3"), ("finger_r", 40, "-0.2 0.6")))
    (MODELS / "yubi.xml").write_text(f'''<mujoco model="hiveboard yubi">
  <!-- YUBI gripper: (c) 2026 Toyota Motor Corporation, CERN-OHL-W-2.0, https://github.com/toyota/yubi-hw; meshed and simplified by tools/build-yubi.py -->
  <compiler angle="radian" meshdir="assets" autolimits="true"/><option integrator="implicitfast" timestep="0.002"/><size memory="24M"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <asset>{"".join(f'<material name="{n}" rgba="{c}"/>' for n, c in COLOURS.items())}
    <material name="hb_shell" rgba="0.925 0.933 0.945 1" specular="0.3" shininess="0.2"/><material name="hb_panel" rgba="0.76 0.79 0.83 1" specular="0.25" shininess="0.15"/><material name="hb_accent" rgba="0.929 0.686 0.098 1" specular="0.4" shininess="0.3"/>
    {"".join(f'<mesh name="{m}" file="yubi/{m}.obj" inertia="shell"/>' for m in GROUPS)}</asset>
  <worldbody><light pos="0 0 2.4" dir="0 0 -1" directional="true"/>
    <body name="base" quat="0 1 0 0" gravcomp="1"><inertial pos="0 0 -0.01" mass="0.4" diaginertia="6e-4 6e-4 6e-4"/>{hinges}{geoms('hand')}
      <site name="tcp" pos="0 0 0.105" size="0.005" group="4"/>{finger('r', -PIN, 1)}{finger('l', PIN, -1)}</body></worldbody>
  <actuator>{servo}</actuator>
  <equality><joint name="gears" joint1="finger_l" joint2="finger_r" polycoef="0 1 0 0 0" solref="0.003 1"/></equality>
  <keyframe><key name="home" qpos="0 0 0 0 0 0 0 0"/></keyframe>
</mujoco>
''')
    robots = [r for r in json.loads((MODELS / "robots.json").read_text()) if r["name"] != "yubi"]
    robots.append({"name": "yubi", "label": "YUBI", "scene": "yubi.xml", "traj": "yubi.traj.json", "arm": 6, "grip": {"actuator": "finger_r", "open": 0.3, "grasp": -0.1, "fist": -0.12}, "home": [0.0] * 6,
                   "gripIndex": 6, "spinIndex": -1, "board": [0.3, 0.0, 0.03], "view": {"centre": [0.3, 0.0, 0.17], "span": 0.62}, "framing": "over", "boardNormal": [0.0, 0.0, 1.0]})
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    listed = set(json.loads((MODELS / "manifest.json").read_text())) | {"yubi.xml", "yubi.traj.json"} | {f"assets/yubi/{m}.obj" for m in GROUPS}
    (MODELS / "manifest.json").write_text(json.dumps(sorted(listed), indent=2))


if __name__ == "__main__":
    main()
