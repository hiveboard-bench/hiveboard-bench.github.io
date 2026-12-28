#!/usr/bin/env python3
"""Make the Alter-Ego's model and meshes for public/sim from its published description.

  python3 tools/build-alterego.py ALTEREGO_CHECKOUT [--publish]          https://github.com/IIT-SoftBots/AlterEGO_v2 (BSD-3-Clause)

Joint frames, limits and masses are those of alterego_description (version 3). Its own hand is one rigid mesh, so the arm that works
carries the jointed SoftHand of tools/softhand.py, put where that mesh has it; the other arm hangs at the robot's side.
"""
import json, math, sys, xml.etree.ElementTree as ET
from pathlib import Path
import fast_simplification, numpy as np
import softhand as H
from importlib import import_module
from concurrent.futures import ProcessPoolExecutor
from scipy import ndimage as ndi
S = import_module("build-softhand"); R, fmt = H.R, H.fmt
MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"; OUT = MODELS / "assets/alterego"

V3, COMMON = "alterego_v3/collision", "common/collision"
FILES = {     # mesh: file, triangles kept
    "body": (f"{V3}/aego_base", 26000), "flange_flat": (f"{COMMON}/la_flg_asm_flat_blu", 1500), "cube_add": (f"{V3}/qb_mate_advanced_plus_add", 5000), "flange_large": (f"{V3}/la_flg_c_wb_large", 2500),
    "sensor": (f"{V3}/fsens_hinge_001", 1500), "flange_c": (f"{COMMON}/la_flg_asm_c_wb_blu", 2500), "wrist": (f"{V3}/right_wrist_v2_1_urdf", 5000), "head": (f"{V3}/mteg102_head_201", 5000), "neck": (f"{V3}/flange_c_long_new", 2500), "wheel": (f"{COMMON}/mteg100_varvel_gearbox", 2500),
}
P = math.pi / 2
# link: parent, xyz (m), rpy, joint limits or None if fixed, axis sign, mesh, colour, mass, centre of mass
ARM = [
    ("shoulder", (28.6482e-3, -220.259e-3, 901.246e-3), (.1745345, -1.3962633, 1.5707948), (0, 1.75), "flange_flat", "blue", .0419, (0, 0, .0006)),
    ("shoulder_cube", (0, .5e-3, 37e-3), (-P, 0, math.pi), None, "cube_add", "dark", .6613, (0, 0, .0033)),
    ("upper", (0, 0, .5e-3), (0, 0, math.pi), (-1.57, 0), "flange_large", "blue", .1252, (.0064, .0147, 0)),
    ("upper_cube", (-90e-3, 0, 0), (0, P, math.pi), None, "cube", "dark", .4542, (0, 0, .0014)),
    ("elbow", (0, 0, 66.5e-3), (0, 0, P), (-1.57, 1.57), "sensor", "dark", .1024, (0, -.0007, -.0022)),
    ("elbow_flange", (0, 0, 18e-3), (0, 0, -P), None, "flange_flat", "blue", .0419, (0, 0, .0006)),
    ("elbow_cube", (0, 0, 37e-3), (P, 0, 0), None, "cube", "dark", .4542, (0, 0, .0014)),
    ("forearm", (0, 0, -.5e-3), (0, 0, -P), (-.2, 1.57), "flange_c", "blue", .0866, (-.0073, .0230, 0)),
    ("forearm_cube", (-90e-3, 0, 0), (-P, 0, P), None, "cube", "dark", .4542, (0, 0, .0014)),
    ("wrist_roll", (0, 0, 40.5e-3), (0, 0, -P), (-1.57, 1.57), "flange_flat", "blue", .0419, (0, 0, .0006)),
    ("wrist", (-11.9e-3, 0, 99.8636e-3), (-P, 0, math.pi), None, "wrist", "dark", .7136, (-.0100, -.0480, .0071)),
    ("hand", (0, 0, 0), (0, 0, 0), (-1.57, 1.57), None, None, .02, (0, -.02, 0)),
]
JOINTS = [f"arm_{n}" for n, _, _, lim, *_ in ARM if lim]
PALM = ((.0, -.020, .0), (P, 0, 0))          # the palm on the hand's flange, over the source's own hand mesh
COLOURS = {"ego_white": ".93 .94 .95 1", "ego_blue": ".10 .42 .78 1", "ego_dark": ".17 .18 .20 1", "ego_wheel": ".30 .31 .33 1", "sh_shell": ".80 .81 .83 1", "sh_finger": ".72 .75 .79 1", "sh_tip": ".62 .69 .77 1"}


def joints(names, tree):
    return [j for j in tree.iter("joint") if j.get("name") in names]


def arm(base, side, work):
    """The right arm as published; the left one is its mirror image and only hangs there."""
    b = base; F = np.diag([1, 1 if side == "right" else -1, 1.0]); left = "" if side == "right" else "_l"
    for n, xyz, rpy, lim, mesh, colour, mass, com in ARM:
        M = R.from_euler("xyz", rpy).as_matrix()
        b = ET.SubElement(b, "body", name=f"{'arm' if work else side}_{n}", pos=fmt(F @ xyz), quat=fmt(R.from_matrix(F @ M @ F).as_quat()[[3, 0, 1, 2]]), gravcomp="0")
        ET.SubElement(b, "inertial", pos=fmt(F @ com), mass=str(mass), diaginertia=fmt([max(mass * 5e-4, 1e-5)] * 3))
        if lim and work: ET.SubElement(b, "joint", name=f"arm_{n}", type="hinge", axis="0 0 1", range=fmt(lim))
        if mesh: ET.SubElement(b, "geom", type="mesh", mesh=f"ego_{mesh}{left}", material=f"ego_{colour}", group="2", contype="0", conaffinity="0", mass="0")
    return b


# mesh: voxel (m), widest gap closed on each side (m), triangles kept
HOW = {"body": (.0025, .0075, 24000), "cube_add": (.0010, .0035, 5000), "wrist": (.0012, .0035, 6000), "head": (.0020, .0050, 6000), "wheel": (.0020, .0040, 4000)}


def skin(job):
    """One closed, clean surface round a part. The source meshes are CAD exports full of screws and loose inner faces, which tear when
    simplified: fill the part on a grid, close its small holes, and draw the outside again."""
    n, path, h, gap, keep = job; V, F = S.stl(path); T = V[F]
    if n == "cube": T = T[np.abs(T.mean(1)[:, 2]) < .0345]          # the plain motor cube has no file of its own: the same without the extra battery
    rng = np.random.default_rng(0); area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2; k = np.repeat(np.arange(len(T)), np.ceil(area / h ** 2 * 5 + 3).astype(int)); w = rng.dirichlet([1, 1, 1], len(k)); X = np.einsum("nij,ni->nj", T[k], w)
    pad = math.ceil(gap / h) + 4; lo = X.min(0) - pad * h; I = np.round((X - lo) / h).astype(int); G = np.zeros(I.max(0) + pad + 1, bool); G[tuple(I.T)] = True
    solid = ndi.binary_fill_holes(ndi.distance_transform_edt(~G) * h <= gap); deep = ndi.distance_transform_edt(solid) * h; full = (deep > gap) | G; full = ndi.binary_fill_holes(full)
    lab, c = ndi.label(full); full = lab == 1 + np.argmax(ndi.sum(full, lab, range(1, c + 1)))
    f = ndi.gaussian_filter(full.astype(np.float32), .9) - .5; V, F = nets(f); V = lo + V * h; V, F = fast_simplification.simplify(V.astype(np.float32), F.astype(np.int32), target_count=min(keep, len(F))); return n, *creased(V, F)


def nets(f):
    """The zero surface of a field on a grid, one point in each cell it passes through."""
    s = f > 0; at = [np.s_[:-1], np.s_[1:]]; C = [(a, b, c) for a in (0, 1) for b in (0, 1) for c in (0, 1)]; shape = np.array(f.shape) - 1; total = np.zeros((*shape, 3), np.float32); count = np.zeros(shape, np.float32)
    for p in C:
        for ax in range(3):
            if p[ax]: continue
            q = list(p); q[ax] = 1; A, B = f[tuple(at[i] for i in p)], f[tuple(at[i] for i in q)]; cut = (A > 0) != (B > 0); t = np.where(cut, A / np.where(cut, A - B, 1), 0); count += cut
            for d in range(3): total[..., d] += cut * (t if d == ax else p[d])
    on = count > 0; idx = np.full(shape, -1); idx[on] = np.arange(on.sum()); V = np.argwhere(on) + total[on] / count[on][:, None]; F = []
    for ax in range(3):
        u, v = (ax + 1) % 3, (ax + 2) % 3; a = [slice(1, -1)] * 3; b = list(a); a[ax], b[ax] = slice(0, -1), slice(1, None); A, B = s[tuple(a)], s[tuple(b)]
        for sign, hit in ((1, A & ~B), (-1, ~A & B)):
            e = np.argwhere(hit); e += [0 if i == ax else 1 for i in range(3)]; g = lambda du, dv: idx[tuple((e - (np.eye(3, dtype=int)[u] * du + np.eye(3, dtype=int)[v] * dv)).T)]
            q = np.stack([g(1, 1), g(0, 1), g(0, 0), g(1, 0)], 1)[:, ::sign]; F += [q[:, [0, 1, 2]], q[:, [0, 2, 3]]]
    return V, np.concatenate(F)


def creased(V, F, angle=38):
    """Split the points along sharp edges, so that the page shades flat faces flat."""
    N = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12; near = [[] for _ in V]; c = math.cos(math.radians(angle)); out, F2 = [], F.copy()
    for i, t in enumerate(F):
        for j, v in enumerate(t): near[v].append((i, j))
    for v, use in enumerate(near):
        groups = []
        for i, j in use:
            for g in groups:
                if N[i] @ g[0] > c * np.linalg.norm(g[0]): g[0] = g[0] + N[i]; g[1].append((i, j)); break
            else: groups.append([N[i].copy(), [(i, j)]])
        for _, members in groups:
            for i, j in members: F2[i, j] = len(out)
            out.append(V[v])
    return np.array(out), F2


def main():
    src = Path(sys.argv[1]) / "alterego_description/meshes"; OUT.mkdir(parents=True, exist_ok=True); S.OUT = OUT
    jobs = [(n, src / f"{f}.stl", *HOW.get(n, (.0010, .0025, 5000))) for n, (f, _) in FILES.items()] + [("cube", src / f"{V3}/qb_mate_advanced_plus_add.stl", *HOW["cube_add"])]
    with ProcessPoolExecutor(6) as pool:
        for n, V, F in pool.map(skin, jobs): S.write(n, V, F)
    meshes = [f"ego_{n}" for n in (*FILES, "cube")] ; hand = [f"sh_{n}" for n in H.MESHES]
    root = ET.fromstring(f'''<mujoco model="hiveboard alterego">
  <compiler angle="radian" meshdir="assets" autolimits="true"/><option integrator="implicitfast" timestep="0.002"/><size memory="24M"/>
  <visual><global offwidth="1920" offheight="1080"/><headlight diffuse="0.6 0.6 0.6" ambient="0.35 0.35 0.35" specular="0 0 0"/></visual>
  <asset>{"".join(f'<material name="{n}" rgba="{c}" specular="0.3" shininess="0.3"/>' for n, c in COLOURS.items())}
    <material name="hb_shell" rgba="0.925 0.933 0.945 1" specular="0.3" shininess="0.2"/><material name="hb_panel" rgba="0.76 0.79 0.83 1" specular="0.25" shininess="0.15"/><material name="hb_accent" rgba="0.929 0.686 0.098 1" specular="0.4" shininess="0.3"/>
    {"".join(f'<mesh name="{m}" file="alterego/{m[4:]}.obj" inertia="shell"/>' for m in meshes)}{"".join(f'<mesh name="{m}_l" file="{d}/{m[c:]}.obj" scale="1 -1 1" inertia="shell"/>' for d, c, L in (("alterego", 4, [x for x in meshes if x[4:] not in ("body", "head", "neck", "wheel")]), ("softhand", 3, hand)) for m in L)}{"".join(f'<mesh name="{m}" file="softhand/{m[3:]}.obj" inertia="shell"/>' for m in hand)}</asset>
  <worldbody><light pos="0 0 2.4" dir="0 0 -1" directional="true"/></worldbody><actuator/><equality/><keyframe><key name="home"/></keyframe></mujoco>''')
    root.insert(0, ET.Comment(" Alter-Ego: BSD-3-Clause, https://github.com/IIT-SoftBots/AlterEGO_v2; hand: Pisa/IIT SoftHand, BSD-3-Clause, meshes CC BY 4.0, see softhand.xml. Made by tools/build-alterego.py "))
    solid = dict(group="2", contype="0", conaffinity="0", mass="0"); base = ET.SubElement(root.find("worldbody"), "body", name="base", pos="0 0 0.13"); ET.SubElement(base, "inertial", pos="0 0 .33", mass="23.7", diaginertia="3 3 .3")
    ET.SubElement(base, "geom", type="mesh", mesh="ego_body", material="ego_white", **solid)
    for y, r in ((.277, -P), (-.277, P)): ET.SubElement(base, "geom", type="mesh", mesh="ego_wheel", material="ego_wheel", pos=f"0 {y} 0", quat=H.quat((0, -P, r)), **solid)
    neck = ET.SubElement(base, "body", name="neck", pos="0 0 .9215"); ET.SubElement(neck, "geom", type="mesh", mesh="ego_neck", material="ego_blue", **solid)
    head = ET.SubElement(neck, "body", name="head", pos=".018 -.0005 .085", quat=H.quat((-P, .7853983, -math.pi)))
    for m in ("cube", "head"): ET.SubElement(head, "geom", type="mesh", mesh=f"ego_{m}", material="ego_dark", **solid)
    flange = arm(base, "right", True); other = arm(base, "left", False); rest = {"left_elbow": .5, "left_shoulder": .12}          # the idle arm hangs, a little bent
    for b in base.iter("body"):
        if b.get("name") in rest: q = np.array(b.get("quat").split(), float); b.set("quat", fmt((R.from_quat(q[[1, 2, 3, 0]]) * R.from_euler("z", -rest[b.get("name")])).as_quat()[[3, 0, 1, 2]]))
    palm_l = H.bodies(other)[0]; Q = np.diag([1, -1, 1.0]); MR = Q @ R.from_euler("xyz", PALM[1]).as_matrix() @ Q; palm_l.set("pos", fmt(Q @ PALM[0])); palm_l.set("quat", fmt(R.from_matrix(MR).as_quat()[[3, 0, 1, 2]]))
    for b in list(palm_l.iter()):          # the left hand is the right one mirrored, drawn but not jointed
        if b.tag == "body" and b is not palm_l:
            q = np.array(b.get("quat", "1 0 0 0").split(), float); M = Q @ R.from_quat(q[[1, 2, 3, 0]]).as_matrix() @ Q; b.set("pos", fmt(Q @ np.array(b.get("pos").split(), float))); b.set("quat", fmt(R.from_matrix(M).as_quat()[[3, 0, 1, 2]]))
        if b.tag == "body": b.set("name", "left_" + b.get("name")); [b.remove(j) for j in b.findall("joint")]
        if b.tag == "geom": b.set("mesh", b.get("mesh") + "_l")
    for n, *_ in [(j,) for j in JOINTS]: ET.SubElement(root.find("actuator"), "position", name=n, joint=n, kp="100", ctrlrange=fmt(next(l for m, _, _, l, *_ in ARM if f"arm_{m}" == n)))
    palm, pulls = H.bodies(flange); palm.set("pos", fmt(PALM[0])); palm.set("quat", H.quat(PALM[1]))
    ET.SubElement(flange, "site", name="tcp", pos=fmt(np.array(PALM[0]) + R.from_euler("xyz", PALM[1]).apply((.042, .037, .113))), size="0.005", group="4")
    H.twins(root.find("equality"), pulls); H.motor(root, pulls); ET.indent(root); ET.ElementTree(root).write(MODELS / "alterego.xml")
    if "--publish" not in sys.argv: return          # the page lists the robot once its clips exist
    robots = [r for r in json.loads((MODELS / "robots.json").read_text()) if r["name"] != "alterego"]
    robots.append({"name": "alterego", "label": "Alter-Ego", "scene": "alterego.xml", "traj": "alterego.traj.json", "arm": 6, "grip": {"actuator": "tendon", "open": 0.0, "grasp": 3.0, "fist": 5.0}, "home": [0.0] * 6,
                   "gripIndex": 6, "spinIndex": -1, "board": [0.3, 0.0, 0.7], "view": {"centre": [0.3, 0.0, 0.85], "span": 0.9}, "framing": "over", "boardNormal": [0.0, 0.0, 1.0]})
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    listed = set(json.loads((MODELS / "manifest.json").read_text())) | {"alterego.xml", "alterego.traj.json"} | {f"assets/alterego/{m[4:]}.obj" for m in meshes}
    (MODELS / "manifest.json").write_text(json.dumps(sorted(listed), indent=2))


if __name__ == "__main__":
    main()
