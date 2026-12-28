"""The Pisa/IIT SoftHand as MuJoCo bodies: 19 joints, one motor.

Shapes and dimensions: https://github.com/CentroEPiaggio/pisa-iit-soft-hand (BSD-3-Clause; meshes CC BY 4.0, M. G. Catalano, G. Grioli,
E. Farnioli, A. Serio, C. Piazza, A. Bicchi, simplified by C. Rosales). Each finger joint rolls, so it is two equal hinges.
Hand frame: that of the source's right palm: z along the fingers, y towards the thumb's side, the palm facing x.
"""
import math, xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R

fmt = lambda v: " ".join(f"{x:.7g}" for x in np.ravel(v))
quat = lambda rpy: fmt(R.from_euler("xyz", rpy).as_quat()[[3, 0, 1, 2]])
H = math.pi / 2
# name: where it sits on the palm, turned how, and how hard the tendon spreads it
FINGERS = {
    "index": ((-.0033, .0195, .0936994), (H, -1.48353, H), -.2), "middle": ((-.0033, 0, .100699), (math.pi, -H, 0), 0.0),
    "ring": ((-.0033, -.0195, .0936994), (-H, -1.518436, -H), .2), "little": ((-.0033, -.039, .0836994), (-H, -1.48353, -H), .4),
}
THUMB = ((.00566972, .029616, .055314), (0, -.383973, H))
MESHES = ("palm_right", "knuckle", "phalanx", "fingertip", "thumb_knuckle_right")
# how the palm sits on the wrist's six axes: at rest the hand points down (its z), the palm facing that way, the forearm rising behind
def _mount(close=(.1, -.8, .58), lean=.35):
    y = np.array(close) / np.linalg.norm(close); x = np.array([1.0, 0, 0]); x -= y * (x @ y); x /= np.linalg.norm(x); up = np.cross(x, y); up *= np.sign(up[2])
    z = math.cos(lean) * x + math.sin(lean) * up; T = np.eye(4); T[:3, :3] = np.array([np.cross(y, z), y, z]); return T


MOUNT = _mount()
STIFF, SPREAD = .16, 1.6        # springs that open the joints again, N m/rad: bending, and sideways
MASS = {"palm": .228, "knuckle": .009, "phalanx": .007, "fingertip": .010}


def bodies(parent, look=("sh_shell", "sh_finger", "sh_tip"), prefix=""):
    """Adds palm and fingers under `parent`; returns [(joint, its rolling twin or None, pull of the tendon)]."""
    pulls = []

    def part(b, mesh, material, mass, size=.012):
        ET.SubElement(b, "inertial", pos=fmt((.008 if size < .02 else 0, 0, 0 if size < .02 else .05)), mass=str(mass), diaginertia=fmt([mass * size ** 2] * 3))
        ET.SubElement(b, "geom", type="mesh", mesh=f"sh_{mesh}", material=material, group="2", contype="0", conaffinity="0", mass="0")

    def roll(b, name, pull, first, turn=(0, 0, 0)):
        """A rolling joint: two hinges 13 mm apart that always turn by the same angle."""
        a = ET.SubElement(b, "body", name=f"{prefix}{name}_roll", pos=fmt(first), quat=quat(turn)); ET.SubElement(a, "inertial", pos="0 0 0", mass="0.001", diaginertia="2e-7 2e-7 2e-7")
        ET.SubElement(a, "joint", name=f"{prefix}{name}", type="hinge", axis="0 -1 0", range="0 0.7854")
        c = ET.SubElement(a, "body", name=f"{prefix}{name}_link", pos="0.013 0 0"); ET.SubElement(c, "joint", name=f"{prefix}{name}_twin", type="hinge", axis="0 -1 0", range="0 0.7854")
        pulls.append((f"{prefix}{name}", f"{prefix}{name}_twin", pull)); return c

    palm = ET.SubElement(parent, "body", name=f"{prefix}palm"); part(palm, "palm_right", look[0], MASS["palm"], .05)
    for f, (at, rpy, spread) in FINGERS.items():
        k = ET.SubElement(palm, "body", name=f"{prefix}{f}_knuckle", pos=fmt(at), quat=quat(rpy)); part(k, "knuckle", look[1], MASS["knuckle"])
        ET.SubElement(k, "joint", name=f"{prefix}{f}_abd", type="hinge", axis="0 0 1", range="-0.5236 0.5236"); pulls.append((f"{prefix}{f}_abd", None, spread)); b, first = k, (.009, 0, 0)
        for j, mesh in (("inner", "phalanx"), ("middle", "phalanx"), ("outer", "fingertip")):
            b = roll(b, f"{f}_{j}", 1.0, first); part(b, mesh, look[2] if j == "outer" else look[1], MASS[mesh])
    k = ET.SubElement(palm, "body", name=f"{prefix}thumb_knuckle", pos=fmt(THUMB[0]), quat=quat(THUMB[1])); part(k, "thumb_knuckle_right", look[1], MASS["knuckle"])
    ET.SubElement(k, "joint", name=f"{prefix}thumb_abd", type="hinge", axis="0 0 -1", range="0 1.5708"); pulls.append((f"{prefix}thumb_abd", None, 1.3))
    b = roll(k, "thumb_inner", 1.3, (.0225, -.0033, 0), (.4266276, 0, 0)); part(b, "phalanx", look[1], MASS["phalanx"])
    b = roll(b, "thumb_outer", 1.0, (.009, 0, 0)); part(b, "fingertip", look[2], MASS["fingertip"])
    return palm, pulls


def twins(equality, pulls):
    for j, twin, _ in pulls:
        if twin: ET.SubElement(equality, "joint", joint1=twin, joint2=j, polycoef="0 1 0 0 0", solref="0.004 1")


def motor(root, pulls, prefix="", gain=6.0):
    """One tendon over every joint, pulled by one motor; springs open the hand, so whichever finger is stopped, the others go on."""
    t = ET.SubElement(ET.SubElement(root, "tendon") if root.find("tendon") is None else root.find("tendon"), "fixed", name=f"{prefix}tendon")
    for j, _, pull in pulls:
        if pull: ET.SubElement(t, "joint", joint=j, coef=f"{pull:g}")
    ET.SubElement(root.find("actuator"), "position", name=f"{prefix}tendon", tendon=f"{prefix}tendon", kp=str(gain), ctrlrange="0 14")
    for b in root.iter("joint"):
        if b.get("type") == "hinge" and b.get("name", "").startswith(tuple(prefix + f for f in ("index", "middle", "ring", "little", "thumb"))):
            side = b.get("name").endswith("_abd") and "thumb" not in b.get("name"); twin = b.get("name").endswith("_twin")
            b.set("armature", "2e-5" if twin else "6e-5"); b.set("damping", "0.004" if twin else ".03" if side else ".012")
            if not twin: b.set("stiffness", str(SPREAD if side else STIFF))
