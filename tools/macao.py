"""The Macao prosthetic hand as MuJoCo bodies: 15 joints, four motors.

Shapes: the printed parts in tools/assets/macao (de Lange, Japes and Ferrari Gerez 2026, Open-source prosthetic hands for STEM education
and community use). They come as a left hand; the trials used a right one, so they are mirrored. Joints sit in the parts' own pin holes,
fingers and thumb on the palm's own screw holes. As the paper has it: linear actuators (20 mm, 50 N) bend the fingers through tendons,
thumb, index and middle each on its own, ring and little together; torsion springs straighten them.
Hand frame, as for the SoftHand: z along the fingers, y towards the index, the palm facing x.
"""
import math, xml.etree.ElementTree as ET
import numpy as np
from softhand import R, fmt

DIGITS = ("thumb", "index", "middle", "ring", "little")
ROOT = {"index": (.011, .033, .028), "middle": (.011, .011, .043), "ring": (.011, -.011, .033), "little": (.011, -.033, .018), "thumb": (.0531, .02025, -.0086)}
TURN = {"thumb": np.c_[[-.5, 0, .8660254], [0, -1, 0], [.8660254, 0, .5]]}          # the thumb's socket stands 60 deg off the palm's length
PINS = (.0225, .0525, .0770)          # along a finger, from its root
BONES = ("first", "medial", "distal")
MOTORS = {"thumb": ("thumb",), "index": ("index",), "middle": ("middle",), "outer": ("ring", "little")}
STIFF = .05          # the springs, N m/rad
FULL = 1.4           # what each joint of a free finger bends when shut, rad
PALM = ("palm_middle", "palm_outer", "palm_cover"); ARM = ("forearm", "forearm_base", "forearm_lid")
LOOK = {"palm_middle": "mc_black", "palm_outer": "mc_black", "palm_cover": "mc_black", "forearm": "mc_orange", "forearm_base": "mc_green", "forearm_lid": "mc_black"}
COLOURS = {"mc_black": "0.13 0.14 0.16 1", "mc_orange": "0.93 0.47 0.11 1", "mc_green": "0.66 0.80 0.36 1", "mc_pad": "0.90 0.91 0.92 1"}


def mount(close, lean=.35):
    """How the palm sits on the wrist: at rest the pinch points down."""
    y = np.array(close, float); y /= np.linalg.norm(y); x = np.array([1.0, 0, 0]); x -= y * (x @ y); x /= np.linalg.norm(x); up = np.cross(x, y); up *= np.sign(up[2])
    z = math.cos(lean) * x + math.sin(lean) * up; T = np.eye(4); T[:3, :3] = np.array([np.cross(y, z), y, z]); return T


def bodies(parent):
    palm = ET.SubElement(parent, "body", name="palm"); ET.SubElement(palm, "inertial", pos="0.01 0 -0.03", mass="0.20", diaginertia="2.5e-4 2.5e-4 1.5e-4")
    draw = lambda b, mesh, look, z=0.0: ET.SubElement(b, "geom", type="mesh", mesh=f"mc_{mesh}", material=look, pos=f"0 0 {-z:g}", group="2", contype="0", conaffinity="0", mass="0")
    for n in PALM + ARM: draw(palm, n, LOOK[n])
    for f in DIGITS:
        q = R.from_matrix(TURN.get(f, np.eye(3))).as_quat()[[3, 0, 1, 2]]; b = ET.SubElement(palm, "body", name=f"{f}_root", pos=fmt(ROOT[f]), quat=fmt(q)); ET.SubElement(b, "inertial", pos="0 0 0.01", mass="0.004", diaginertia="4e-7 4e-7 4e-7"); draw(b, "finger_base", "mc_black"); z = 0.0
        for n, pin in zip(BONES, PINS):
            b = ET.SubElement(b, "body", name=f"{f}_{n}_link", pos=f"0 0 {pin - z:g}"); z = pin; ET.SubElement(b, "inertial", pos="0 0 0.014", mass="0.007", diaginertia="1.2e-6 1.2e-6 6e-7")
            ET.SubElement(b, "joint", name=f"{f}_{n}", type="hinge", axis="0 1 0", range="0 1.5", armature="6e-5", damping="0.006", stiffness=str(STIFF)); draw(b, f"finger_{n}", "mc_black", pin); draw(b, f"finger_{n}_pad", "mc_pad", pin)
    return palm


def motors(root, gain=6.0):
    t = ET.SubElement(root, "tendon")
    for n, digits in MOTORS.items():
        e = ET.SubElement(t, "fixed", name=f"{n}_tendon")
        for f in digits:
            for b in BONES: ET.SubElement(e, "joint", joint=f"{f}_{b}", coef="1")
        ET.SubElement(root.find("actuator"), "position", name=f"{n}_tendon", tendon=f"{n}_tendon", kp=str(gain / len(digits)), ctrlrange="0 24")
