#!/usr/bin/env python3
"""Rebuild the FR3, SO-101, ANYmal, Spot or YUBI scene and its clips from recorded rollouts.

FR3, recorded in maniskill-hiveboard:
  1. record:  <maniskill-hiveboard>/.venv/bin/python tools/record-fr3-maniskill.py TASK 0 6 200 OUTDIR   (every task)
  2. build:   python3 tools/build-fr3-maniskill.py OUTDIR [--source ~/maniskill-hiveboard]
  3. check:   python3 tools/check-fr3.py

SO-101, simulated here in MuJoCo (tools/so101_world.py, tools/so101_tasks.py):
  1. record:  python3 tools/record-so101.py OUTDIR
  2. build:   python3 tools/build-fr3-maniskill.py OUTDIR --robot so101
  3. check:   python3 tools/check-fr3.py --robot so101

ANYmal, simulated here too (tools/anymal_world.py, tools/anymal_tasks.py): the same three steps with --robot anymal.
Spot (tools/spot_world.py, tools/spot_tasks.py): again with --robot spot.
The hand-held YUBI gripper (tools/yubi_world.py, tools/yubi_tasks.py; its model comes from tools/build-yubi.py): --robot yubi.
The SoftHand Pro (tools/softhand_world.py, tools/softhand_tasks.py; its model comes from tools/build-softhand.py): --robot softhand.
The Alter-Ego (tools/alterego_world.py, tools/alterego_tasks.py; its model comes from tools/build-alterego.py): --robot alterego. It parks
somewhere else for each task, so its clips also say where its base stands.

Only motion crosses over: joint angles, finger travel and the pose of every moving part, each control step. The browser
poses the arm and the parts from those numbers, so none of the contact or thread models are needed there.
"""
import argparse, gzip, json, shutil, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from joint_torque import from_motion
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation, Slerp

REPO = Path(__file__).resolve().parent.parent
MODELS = REPO / "public/sim/models"
VIEWS = Path(__file__).with_name("clip_views.json")
RATE = 50        # samples per second in the published clip
SETTLE = 5       # recorded steps skipped while the parts come to rest
HOLD = 1.5       # seconds the finished pose stays on screen
# One pace for the robot in every clip: whichever of these is reached first sets the clock.
HAND = 0.15      # m/s, the fingertips or a moving part
JOINT = 1.8      # rad/s, the fastest arm joint
FINGER = 0.05    # m/s, each finger
TABLE = 0.03     # height of the bench top; the board itself is 2 cm thick

# site key: (recording, mesh prefix, label, caption, measured part, how it is measured, unit, goal)
TASKS = {
    "valve": ("ball_valve", "valve", "Ball valve", "Hook the lever with the closed gripper and pull it through a quarter turn.", "ball_valve_lever", "turn", "°", 85),
    "high-valve": ("gate_valve_large", "high-valve", "Gate valve (large)", "Grip the handwheel by its rim and wind it one full turn, regrasping on the way.", "gate_valve_wheel", "turn", "°", 350),
    "small-valve": ("gate_valve_small", "small-valve", "Gate valve (small)", "Grip the small handwheel and wind it one full turn, regrasping on the way.", "gate_valve_wheel", "turn", "°", 350),
    "breaker": ("circuit_breaker", "breaker", "Circuit breaker", "Close the gripper and sweep the toggle across to its other stop.", "circuit_breaker_toggle", "turn", "°", 50),
    "lamp": ("light_bulb", "lamp", "Light bulb", "Pick up the bulb lying on the bench, stand it upright, and screw it into the socket.", "light_bulb_part", "seat", " mm from its seat", 0.6),
    "thread-m8": ("thread_m8", "thread-m8", "Thread (M8)", "Pick up the loose nut, start it on the screw, and thread it down to the plate.", "thread_m8_part", "seat", " mm from its seat", 0.6),
    "thread-m30": ("thread_m30", "thread-m30", "Thread (M30)", "Pick up the loose nut, start it on the stud, and thread it down to the plate.", "thread_m30_part", "seat", " mm from its seat", 0.6),
    "peg-insertion": ("peg_insertion", "peg-insertion", "Peg insertion", "Pick up the loose peg, start it in the empty socket, and thread it in until it seats.", "peg_insertion_part", "seat", " mm from its seat", 0.6),
    "button-cover": ("button_cover", "button-cover", "Button", "Swing the cover open, then press the button and hold it.", "button_cover_lid", "turn", "°", 70),
    "key-lock": ("key_lock", "key-lock", "Lock and key", "Pick up the key, insert it upright into the lock, and turn it.", "key", "key", "°", 80),
    "drawer": ("drawer", "drawer", "Drawer", "Pick up the drawer, line it up with its housing, and slide it fully in.", "drawer_part", "seat", " mm from its seat", 2.5),
    "shock-absorber": ("shock_absorber", "shock-absorber", "Shock absorber", "Lift the free end of the spring, swing it over the pin, and push it down.", "shock_absorber_segment4", "seat", " mm from its seat", 3.0),
}
# What the SO-101 does differently from the FR3
SO101 = {
    "high-valve": "Grip the bolt at the centre of the handwheel and wind it one full turn, regrasping on the way.",
    "small-valve": "Grip the small handwheel and wind it one full turn, regrasping on the way.",
    "lamp": "Pick up the bulb lying on the bench, stand it upright, set it in the socket, and screw it in from above.",
}
# and the ANYmal, whose board stands upright
ANYMAL = {
    "valve": "Grip the lever by its end and turn it through a quarter turn.",
    "lamp": "Pick up the bulb lying on the bench, slide it into the socket, then come round behind it and screw it in.",
    "key-lock": "Pick up the key, swing it round to face the board, push it into the lock, and turn it.",
    "breaker": "Close the gripper and push the toggle across to its other stop.",
    "shock-absorber": "Take the free end of the spring, swing it across to the pin, and push it on.",
}
SPOT = dict(ANYMAL, **{
    "key-lock": "Pick up the key by its bow, swing it round to face the board, push it into the lock, and turn it.",
    "button-cover": "Swing the cover open, then press the button with the shut gripper and hold it.",
    "drawer": "Pick up the drawer by its sides, start it in its housing, then push it home with the shut gripper.",
    "shock-absorber": "Take the spring near its free end, swing it across to the pin, and press it home.",
    "breaker": "Close the gripper and push the toggle across to its other stop.",
})
YUBI = {
    "valve": ANYMAL["valve"], "breaker": ANYMAL["breaker"], "shock-absorber": ANYMAL["shock-absorber"],
    "high-valve": "Grip the handwheel across its rim and wind it one full turn.", "small-valve": "Grip the small handwheel and wind it one full turn.",
    "lamp": "Pick up the bulb lying on the bench, stand it in the socket, then screw it in from above.",
}
# bench height, its near edge and the board's x; they match tools/anymal_world.py and tools/spot_world.py
UPRIGHT = {"anymal": (0.76, 0.57, 0.92), "spot": (0.51, 0.73, 1.08)}
LINKAGE = ["left_outer_finger_joint", "left_inner_finger_joint", "left_inner_finger_pad_joint", "right_outer_knuckle_joint",
           "right_outer_finger_joint", "right_inner_finger_joint", "right_inner_finger_pad_joint"]
# the Alter-Ego's table: height, reach round the board and the board's place; they match tools/alterego_world.py
EGO_TOP, EGO_X, EGO_Y, EGO_AT = 0.70, (-0.21, 0.21), (-0.21, 0.30), (0.3, 0.0)
UR_TOP, UR_FRONT = 0.76, 0.64     # the UR20's table: height and near edge; they match tools/ur20_world.py
RISER = 0.10     # the block the SO-101 is bolted to; it matches tools/so101_world.py
fmt = lambda v: " ".join(f"{x:.6g}" for x in v)
rot = lambda q: Rotation.from_quat(np.asarray(q)[..., [1, 2, 3, 0]])


def pick(folder, name):
    """The shortest successful rollout of a task."""
    runs = [json.loads(f.read_text()) for f in sorted(folder.glob(f"{name}_[0-9]*.json"))]
    if not runs:
        raise SystemExit(f"no successful recording of {name}")
    return min(runs, key=lambda r: len(r["frames"]))


def clock(run, F):
    """When each recorded step plays, so the robot keeps the shared pace whatever speed it was recorded at."""
    q = np.array([f["q"] for f in F]); tcp = np.array([f["tcp"][:3] for f in F])
    step = lambda a: np.abs(np.diff(a, axis=0))
    need = np.maximum.reduce([step(q[:, :7]).max(1) / JOINT, step(q[:, 7:8])[:, 0] / FINGER, np.linalg.norm(np.diff(tcp, axis=0), axis=1) / HAND]
                             + [np.linalg.norm(np.diff([f["b"][n][:3] for f in F], axis=0), axis=1) / HAND for n in F[0]["b"]])
    need = np.maximum(need, 0.2 / run["hz"])                       # pauses shrink but do not vanish
    return np.r_[0, np.cumsum(gaussian_filter1d(need, 3))]         # ease in and out of each move


def resample(run):
    """Recording at its control rate -> clip at RATE, retimed to the shared pace."""
    F = run["frames"][SETTLE:]
    t = clock(run, F)
    u = np.append(np.arange(0, t[-1], 1 / RATE), t[-1])
    q = np.array([f["q"] for f in F])
    q = np.stack([np.interp(u, t, q[:, j]) for j in range(q.shape[1])], 1)
    tcp = np.array([f["tcp"][:3] for f in F])
    tcp = np.stack([np.interp(u, t, tcp[:, j]) for j in range(3)], 1)
    body = {}
    for n in F[0]["b"]:
        P = np.array([f["b"][n] for f in F])
        p = np.stack([np.interp(u, t, P[:, j]) for j in range(3)], 1)
        body[n] = np.c_[p, Slerp(t, rot(P[:, 3:]))(u).as_quat()[:, [3, 0, 1, 2]]]
    pad = lambda a: np.r_[a, np.repeat(a[-1:], int(HOLD * RATE), 0)]
    return pad(q), pad(tcp), {n: pad(b) for n, b in body.items()}


def as_played(run, up=TABLE):
    """Simulated at the shared pace already: keep every sample, only set it on the bench top."""
    up = np.array([0, 0, up]); F = run["frames"]
    pad = lambda a: np.r_[a, np.repeat(a[-1:], int(HOLD * RATE), 0)]
    if run["hz"] != RATE:
        raise SystemExit("simulated recordings must be at the published rate")
    body = {n: np.array([f["b"][n] for f in F]) for n in F[0]["b"]}
    for b in body.values():
        b[:, :3] += up
    return pad(np.array([f["q"] for f in F])), pad(np.array([f["tcp"] for f in F]) + up), {n: pad(b) for n, b in body.items()}


def effort(run, n):
    """What each arm motor supplied in the simulation, contact included, N m."""
    t = gaussian_filter1d(np.array([f["tau"] for f in run["frames"]]), 1.5, axis=0)
    return np.round(np.r_[t, np.repeat(t[-1:], n - len(t), 0)], 3).tolist()


def centre_spring(body):
    """Keep the spring's free eye round the pin, inside the real 0.85 mm clearance.

    Let go of, the recorded spring rests 2.4 mm off centre against a simplified collision ring, which would draw
    its wall inside the pin. The correction (under 2 mm) is shared along the spring.
    """
    seg = [body[f"shock_absorber/shock_absorber_segment{k}"] for k in range(5)]
    pin = body["shock_absorber_peg"]
    eye = rot(seg[4][:, 3:]).apply([0.08232, 0, -0.002]) + seg[4][:, :3] - pin[:, :3]
    out = np.linalg.norm(eye[:, :2], axis=1)
    near = np.clip((0.047 - eye[:, 2]) / 0.005, 0, 1) * (out < 0.01)     # 1 once the ring reaches the pin's tip
    shift = -eye[:, :2] * (near * np.clip(1 - 0.0006 / np.maximum(out, 1e-9), 0, 1))[:, None]
    for k in range(5):
        seg[k][:, :2] += shift * k / 4
    return np.linalg.norm(shift, axis=1).max()


def measure(kind, track, up=(0, 0, 1)):
    """The number shown while the clip runs, taken from the part's own motion."""
    if kind in ("turn", "key"):
        step = (rot(track[1:, 3:]) * rot(track[:-1, 3:]).inv()).as_rotvec()
        if kind == "key":      # only the turn about the lock's axis once the key is in the lock
            away = np.flatnonzero(np.linalg.norm(track[:, :3] - track[-1, :3], axis=1) > 0.008)      # its play in the lock is 6 mm
            step[:away[-1] + 1] = 0
            total = np.r_[0, np.cumsum(step @ np.array(up, float))]
        else:
            r = (rot(track[:, 3:]) * rot(track[0, 3:]).inv()).as_rotvec()
            axis = step[np.argmax(np.linalg.norm(step, axis=1))]
            total = np.r_[0, np.cumsum(step @ (axis / np.linalg.norm(axis)))]
        total = np.degrees(total)
        return np.round(total * np.sign(total[-1]), 1)
    return None  # "seat": filled in from the seated pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recordings", type=Path)
    ap.add_argument("--robot", choices=("fr3", "so101", "anymal", "spot", "yubi", "softhand", "alterego", "macao", "ur20"), default="fr3")
    ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard")
    args = ap.parse_args()

    ur = args.robot == "ur20"; ego = args.robot == "alterego"; so101, soft, yubi, anymal, upright, arm = args.robot == "so101", args.robot in ("softhand", "macao"), args.robot in ("yubi", "softhand", "macao"), args.robot in ("anymal", "ur20"), args.robot in UPRIGHT, {"so101": 5, "anymal": 6, "spot": 6, "yubi": 6, "softhand": 6, "macao": 6, "ur20": 6, "alterego": 6, "fr3": 7}[args.robot]
    BENCH, FRONT, WALL = UPRIGHT.get(args.robot, (0, 0, 0)); jobs = {k: v for k, v in TASKS.items() if args.robot not in ("spot", "alterego") or list(args.recordings.glob(f"{v[0]}_[0-9]*.json"))}
    tree = ET.parse(MODELS / f"{args.robot}.xml")
    root, world, asset = tree.getroot(), tree.getroot().find("worldbody"), tree.getroot().find("asset")
    for e in list(world):
        if e.get("name", "").startswith(("hiveboard", "panel_board", *(f"{k}_" for k in TASKS))) or (e.tag == "geom" and e.get("name", "").startswith(("bench_", "stand_"))):
            world.remove(e)
        elif so101 and e.tag == "body" and e.get("name") == "base":
            e.set("pos", f"0 0 {TABLE + RISER}")
    bones = [j.get("name") for b in world if b.get("name") == "base" for j in b.iter("joint")][7:] if soft or ego else ["finger_l"]        # every joint of the hand but the first, which is the clip's "grip"
    known = {m.get("name", Path(m.get("file", "x")).stem): m for m in asset.findall("mesh")}
    for name, m in known.items():
        if m.get("file", "").startswith("hb/"):
            asset.remove(m)
    # one low bench, deep enough for the board and the loose parts beside it
    size, at = ((0.26, 0.29), 0.17) if so101 else ((0.24, 0.32), 0.3) if yubi else ((0.36, 0.4), 0.56)
    box = lambda name, size, pos, rgba: ET.SubElement(world, "geom", name=name, type="box", rgba=rgba, size=fmt(size), pos=fmt(pos), contype="0", conaffinity="0", group="2")
    if ego:             # a table of its working height
        box("bench_top", ((EGO_X[1] - EGO_X[0]) / 2, (EGO_Y[1] - EGO_Y[0]) / 2, 0.02), (EGO_AT[0] + sum(EGO_X) / 2, EGO_AT[1] + sum(EGO_Y) / 2, EGO_TOP - 0.02), "0.86 0.88 0.91 1")
        for i, (x, y) in enumerate([(a, b) for a in (EGO_X[0] + 0.03, EGO_X[1] - 0.03) for b in (EGO_Y[0] + 0.03, EGO_Y[1] - 0.03)]):
            box(f"bench_leg{i}", (0.015, 0.015, EGO_TOP / 2 - 0.02), (EGO_AT[0] + x, EGO_AT[1] + y, EGO_TOP / 2 - 0.02), "0.62 0.66 0.72 1")
    elif ur:            # its table
        box("bench_top", (0.36, 0.5, 0.02), (UR_FRONT + 0.36, 0, UR_TOP - 0.02), "0.86 0.88 0.91 1")
        for i, (x, y) in enumerate([(a, b) for a in (0.04, 0.68) for b in (-0.46, 0.46)]):
            box(f"bench_leg{i}", (0.02, 0.02, UR_TOP / 2 - 0.02), (UR_FRONT + x, y, UR_TOP / 2 - 0.02), "0.62 0.66 0.72 1")
    elif upright:       # a table as high as the real one, with a post holding the board upright
        box("bench_top", (0.36, 0.5, 0.02), (FRONT + 0.36, 0, BENCH - 0.02), "0.86 0.88 0.91 1")
        for i, (x, y) in enumerate([(a, b) for a in (0.04, 0.68) for b in (-0.46, 0.46)]):
            box(f"bench_leg{i}", (0.02, 0.02, BENCH / 2 - 0.02), (FRONT + x, y, BENCH / 2 - 0.02), "0.62 0.66 0.72 1")
        box("bench_post", (0.012, 0.05, 0.1), (WALL + 0.014, 0, BENCH + 0.1), "0.62 0.66 0.72 1")
        box("bench_foot", (0.07, 0.09, 0.006), (WALL + 0.055, 0, BENCH + 0.006), "0.62 0.66 0.72 1")
    else:
        ET.SubElement(world, "geom", name="bench_top", type="box", rgba="0.86 0.88 0.91 1", size=f"{fmt(size)} {TABLE / 2}",
                      pos=f"{at} 0 {TABLE / 2}", contype="0", conaffinity="0", group="2")
    if so101:
        ET.SubElement(world, "geom", name="bench_block", type="box", rgba="0.62 0.66 0.72 1", size=f"0.055 0.05 {RISER / 2}",
                      pos=f"0.02 0 {TABLE + RISER / 2}", contype="0", conaffinity="0", group="2")
    used = {}

    def mesh_for(shape, prefix):
        """The site's copy of a mesh; the few it lacks are copied over."""
        src = args.source / shape["filename"] if not shape["filename"].startswith("/") else Path(shape["filename"])
        alt = {"thread_m8": "thread-m8", "peg_insertion": "peg-insertion"}.get(src.parent.name, prefix)
        name = src.stem if src.stem.startswith((alt or "panel") + "_") else f"{alt}_{src.stem}"
        scale = fmt(np.round(shape["scale"], 6))
        if name in used:
            if used[name].get("scale", "1 1 1") != scale:
                raise SystemExit(f"{name} is needed at two scales")
            return name
        target = MODELS / "assets/hb" / f"{name}.obj"
        if not target.exists():
            shutil.copy(src, target)
            print("  new mesh", target.name)
        verts = lambda p: np.array([l.split()[1:4] for l in p.read_text().splitlines() if l.startswith("v ")], float)
        a, b = verts(src), verts(target)
        if max(np.abs(a.min(0) - b.min(0)).max(), np.abs(a.max(0) - b.max(0)).max()) > 5e-3 * np.ptp(a, 0).max():  # some site copies are decimated
            raise SystemExit(f"{target.name} differs from {src}")
        extra = {k: v for k, v in (known[name].attrib.items() if name in known else ()) if k == "inertia"}
        used[name] = ET.SubElement(asset, "mesh", name=name, file=f"hb/{name}.obj", scale=scale, **(extra or {"inertia": "shell"}))
        return name

    def add_shapes(parent, shapes, prefix, material):
        for s in shapes:
            base = dict(pos=fmt(s["pose"][:3]), quat=fmt(s["pose"][3:]), material=material, group="2", contype="0", conaffinity="0", mass="0")
            if "TriangleMesh" in s["kind"]:
                ET.SubElement(parent, "geom", type="mesh", mesh=mesh_for(s, prefix), **base)
            elif "Cylinder" in s["kind"]:    # SAPIEN cylinders run along x, MuJoCo's along z
                q = (rot(s["pose"][3:]) * Rotation.from_euler("y", 90, degrees=True)).as_quat()[[3, 0, 1, 2]]
                ET.SubElement(parent, "geom", type="cylinder", size=fmt([float(np.ravel(s["radius"])[0]), float(np.ravel(s["half_length"])[0])]), **dict(base, quat=fmt(q)))
            else:
                raise SystemExit(f"unhandled shape {s['kind']}")

    clips, key_parts, board_pose = {}, [], None
    for key, (rec, prefix, label, caption, part, kind, unit, goal) in jobs.items():
        run = pick(args.recordings, rec)
        seconds = len(run["frames"]) / run["hz"]
        q, tcp, body = as_played(run, 0 if upright or ur else EGO_TOP if ego else TABLE) if so101 or yubi or upright or ego or ur else resample(run)
        if yubi: q[:, 2] += TABLE          # its height is a joint of its own
        caption = {"so101": SO101, "anymal": ANYMAL, "spot": SPOT, "yubi": YUBI}.get(args.robot, {}).get(key, "" if soft or ego or ur else caption)
        if key == "shock-absorber" and args.robot == "fr3":
            print(f"  spring eye centred by at most {centre_spring(body) * 1000:.1f} mm")
        spec = {n: s for n, s in run["spec"].items() if n in body and "threaded_nut" not in n
                and n not in ("gray_floor", "front_camera_marker", "gripper_camera_marker")}
        if board_pose is None:
            board_pose = body["hiveboard"][0]
            holder = ET.SubElement(world, "body", name="panel_board", pos=fmt(board_pose[:3]), quat=fmt(board_pose[3:]))
            add_shapes(holder, spec["hiveboard"], "panel", "hb_panel")
        if np.abs(board_pose - body["hiveboard"]).max() > 1e-5:
            raise SystemExit(f"{key}: the board is not where the other tasks have it")
        joints, tracks = ([], []) if so101 or args.robot == "spot" else (list(LINKAGE), [q[:, 7:14]]) if anymal else (list(bones), [np.round(q[:, 7:7 + len(bones)], 3)]) if yubi or ego else (["finger_joint2"], [q[:, 8:9]])
        for n, shapes in spec.items():
            if n == "hiveboard":
                continue
            short = n.split("/")[-1]
            track = body[n]
            moves = np.abs(track - track[0]).max() > 1e-4
            b = ET.SubElement(world, "body", name=f"{key}_{short}", pos=fmt(track[0, :3]), quat=fmt(track[0, 3:]), gravcomp="1")
            if moves:
                ET.SubElement(b, "inertial", pos="0 0 0", mass="0.02", diaginertia="1e-5 1e-5 1e-5")
                ET.SubElement(b, "freejoint", name=f"{key}_{short}_free")
                joints.append(f"{key}_{short}_free"); tracks.append(track); key_parts.append(track[0])
            add_shapes(b, shapes, prefix, "hb_accent" if moves or short.endswith(("_nut", "_peg")) else "hb_shell")
        track = body[next(n for n in body if n.split("/")[-1] == part)]
        values = measure(kind, track, (-1, 0, 0) if upright else (0, 0, 1))
        if values is None:
            at = [0.08232, 0, -0.002] if key == "shock-absorber" else [0, 0, 0]
            if key == "lamp":      # the bulb's own origin is off its screw axis and would swing as it turns: follow a point on the axis
                socket = body[next(n for n in body if n.endswith("light_bulb_support"))][-1]
                at = rot(track[-1, 3:]).inv().apply(socket[:3] - track[-1, :3])
            tip = rot(track[:, 3:]).apply(at) + track[:, :3]
            values = np.round((np.linalg.norm(tip - tip[-1], axis=1) + seat_gap(rec, run)) * 1000, 1)
        view = side_on(track, board_pose) if upright else camera(track, board_pose, (tcp[:, 2].max() - TABLE + 0.06 * yubi) if so101 or yubi or ego or ur else None, 1.32 if yubi else 1.15)
        found = json.loads(VIEWS.read_text()).get(args.robot, {}) if VIEWS.exists() else {}
        view = found.get(key, view)          # chosen by tools/frame-views.py
        clips[key] = {
            "label": label, "caption": caption, "rate": RATE, "watch": f"{key}_RevoluteJoint", "goal": goal, "ok": True,
            "spin": 0.0, "demo": True, "seed": run["seed"],
            "measure": {"unit": unit, "values": [float(v) for v in values]},
            "qpos": np.round(q[:, :arm], 5).tolist(), "grip": np.round(q[:, arm], 5).tolist(),
            "torque": None if args.robot == "fr3" else effort(run, len(q)), "torqueFrom": "motion" if args.robot == "fr3" else "simulation",
            "joints": joints, "parts": np.round(np.hstack(tracks), 5).tolist(),
            "tcp": np.round(tcp, 4).tolist(), "view": view,
        }
        if ego: clips[key]["base"] = [round(v, 5) for v in (*run["base"][:2], run["base"][2] + EGO_TOP, *run["base"][3:])]
        print(f"{key:15} seed {run['seed']:2d}  {seconds:6.1f} s recorded  {len(q) / RATE:5.1f} s clip  ends at {values[-1]}{unit}")

    keyframe = next(root.iter("key"))
    first = clips["valve"]
    keyframe.set("qpos", fmt(np.r_[first["qpos"][0], first["grip"][0], [] if so101 or args.robot == "spot" else first["parts"][0][:len(LINKAGE)] if anymal else first["parts"][0][:len(bones)] if yubi or ego else first["parts"][0][0], np.concatenate(key_parts)]))
    joints = {j.get("name") for j in root.iter("joint")} | {None}
    for block in ("equality", "actuator"):
        for e in list(root.find(block)):
            if e.get("joint", e.get("joint1")) not in joints or e.get("joint2") not in joints:
                root.find(block).remove(e)
    ET.indent(tree, "  ")
    tree.write(MODELS / f"{args.robot}.xml")
    if args.robot == "fr3":
        for c in clips.values():
            c["torque"] = np.round(from_motion("fr3", c["qpos"], RATE, c["grip"]), 2).tolist()
    text = json.dumps(clips, separators=(",", ":"))
    (MODELS / f"{args.robot}.traj.json").write_text(text)

    robots = json.loads((MODELS / "robots.json").read_text())
    entry = next(r for r in robots if r["name"] == args.robot)
    entry.update(home=first["qpos"][0], tasks=list(jobs), board=[round(float(v), 4) for v in board_pose[:3]],
                 view=entry["view"] if upright or yubi or ego or ur else {"centre": [0.15, 0.0, 0.17], "span": 0.62} if so101 else {"centre": [0.34, 0.0, 0.3], "span": 1.05})
    if so101:
        entry["spinIndex"] = -1
    (MODELS / "robots.json").write_text(json.dumps(robots, indent=1))
    manifest = json.loads((MODELS / "manifest.json").read_text())
    manifest = sorted(set(manifest) | {f"assets/hb/{n}.obj" for n in used})
    (MODELS / "manifest.json").write_text(json.dumps(manifest, indent=2))
    for f in [MODELS / n for n in (f"{args.robot}.xml", f"{args.robot}.traj.json", "robots.json", "manifest.json")] + [MODELS / f"assets/hb/{n}.obj" for n in used]:
        Path(f"{f}.gz").write_bytes(gzip.compress(f.read_bytes(), 9, mtime=0))


def seat_gap(rec, run):
    """How far above its seat the part stops, as the task itself measures it (metres)."""
    info = run["frames"][-1]["i"]
    if "thread_depth" in info:
        travel = {"light_bulb": 0.024, "peg_insertion": 0.015, "thread_m8": 0.019, "thread_m30": 0.0485}[rec]
        return max(0.0, travel - info["thread_depth"])
    return max(0.0, info.get("insert_height", info.get("eye_height_above_rest", 0.0)))


def side_on(track, board):
    """The ANYmal's and Spot's board stands upright, so watch from beside the arm, over the bench."""
    focus = 0.7 * board[:3] + 0.3 * track[0, :3]
    three = lambda p: [round(float(v), 4) for v in (p[0], p[2], -p[1])]
    return {"position": three(focus + np.array([-0.52, 0.78, 0.42]) * (1.12 + 0.5 * np.linalg.norm(track[0, 1:3] - board[1:3]))), "target": three(focus + np.array([-0.1, 0, 0.06]))}


def camera(track, board, tall=None, back=1.15):
    """Look across the bench at the board and wherever the part starts. three.js axes: x, z, -y.

    `tall`, given for the small SO-101, is how high its hand goes: the whole hand has to stay in the frame.
    """
    focus = 0.62 * board[:3] + 0.38 * track[0, :3]
    side = -1.0 if track[0, 1] < -0.05 else 1.0
    reach = (0.5 if tall is None else 0.42) + 0.6 * np.linalg.norm(track[0, :2] - board[:2])
    eye = focus + np.array([0.72, side * 0.62, 0.52]) * reach * back
    three = lambda p: [round(float(v), 4) for v in (p[0], p[2], -p[1])]
    if tall is not None:
        focus = np.r_[focus[:2], TABLE + 0.6 * tall]
    return {"position": three(eye), "target": three(focus if tall is not None else focus + [0, 0, 0.13])}


if __name__ == "__main__":
    main()
