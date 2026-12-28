#!/usr/bin/env python3
"""Replay every published FR3 (or, with --robot so101, anymal, spot or yubi, that robot's) clip in MuJoCo and check it against the site's own meshes.

Nothing here reads the recording's own success flag: the numbers come from the parts' poses in public/sim/models.
  arm      the model's fingertips land where the recording had them; joints inside limits, no jumps
  finish   the part ends where the finished mechanism has it
  causal   parts only move while the gripper touches them (or while dropping into their seat)
  grip     between the fingers, a carried part stays put relative to the hand; one that is rolled along the open hand turns with it instead of skidding
  clear    fingers do not sink into the part, and the arm stays out of bench and board
"""
import json, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import mujoco, numpy as np

MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"
ROBOT = sys.argv[sys.argv.index("--robot") + 1] if "--robot" in sys.argv else "fr3"
SO101 = ROBOT == "so101"
SPOT = ROBOT == "spot"
UR = ROBOT == "ur20"
EGO = ROBOT == "alterego"          # an arm of its own carries the SoftHand
SOFT = ROBOT in ("softhand", "macao") or EGO
YUBI = ROBOT in ("yubi", "softhand", "macao")          # those that float
ANYMAL = ROBOT == "anymal" or SPOT          # the two whose board stands upright
ARM, HAND, FINGERS = (6, "", []) if EGO else (6, "base", ["finger_l", "finger_r"]) if YUBI else (6, "", ["arm_link_fngr"]) if SPOT else (5, "gripper", ["moving_jaw_so101_v1"]) if SO101 else (6, "", ["left_inner_finger", "right_inner_finger"]) if ANYMAL or UR else (7, "hand", ["left_finger", "right_finger"])
ROLLED = ("lamp", "thread-m8", "thread-m30", "peg-insertion") if SOFT else ()          # wound by drawing the open hand along them, never held
CLIPS = json.loads((MODELS / f"{ROBOT}.traj.json").read_text())


def turned(R):
    """Angle of a part about its own axis of rotation, unwrapped, in degrees."""
    d = np.einsum("nji,njk->nik", R[:-1], R[1:])
    v = np.stack([d[:, 2, 1] - d[:, 1, 2], d[:, 0, 2] - d[:, 2, 0], d[:, 1, 0] - d[:, 0, 1]], 1) / 2
    axis = v[np.argmax(np.linalg.norm(v, axis=1))] + 1e-12
    return np.degrees(np.r_[0, np.cumsum(np.arcsin(np.clip(v @ (axis / np.linalg.norm(axis)), -1, 1)))])


def wound(R):
    """Turns about the vertical, unwrapped, in degrees."""
    d = np.einsum("nij,nkj->nik", R[1:], R[:-1])
    return np.degrees(np.r_[0, np.cumsum(np.arcsin(np.clip((d[:, 1, 0] - d[:, 0, 1]) / 2, -1, 1)))])


def check(key):
    from scipy.spatial import cKDTree
    m = mujoco.MjModel.from_xml_path(str(MODELS / f"{ROBOT}.xml")); d = mujoco.MjData(m)
    clip = CLIPS[key]
    if EGO: b = m.body("base").id; m.body_pos[b], m.body_quat[b] = clip["base"][:3], clip["base"][3:]          # where it parks for this task
    n = len(clip["qpos"]); hand = m.site("tcp").bodyid[0] if ANYMAL or EGO or UR else m.body(HAND).id
    adr = np.concatenate([np.arange(m.joint(j).qposadr[0], m.joint(j).qposadr[0] + (7 if m.joint(j).type[0] == 0 else 1)) for j in clip["joints"]])
    names = [m.body(b).name for b in range(m.nbody)]
    own = [b for b in range(m.nbody) if names[b].startswith(key + "_")]
    movers = [b for b in own if m.body(b).jntnum[0]]

    def cloud(b, count=1500, group=None):
        """Points spread over a body's drawn surface, in the body frame."""
        out, rng = [], np.random.default_rng(0)
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b or m.geom_group[g] >= 3 or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH: continue
            k = m.geom_dataid[g]
            V = m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]]; T = V[m.mesh_face[m.mesh_faceadr[k]:][:m.mesh_facenum[k]]]
            a = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
            T = T[rng.choice(len(T), count, p=a / a.sum())]; w = rng.dirichlet([1, 1, 1], count)
            M = np.zeros(9); mujoco.mju_quat2Mat(M, m.geom_quat[g])
            out.append(np.einsum("nij,ni->nj", T, w) @ M.reshape(3, 3).T + m.geom_pos[g])
        return np.concatenate(out) if out else np.zeros((0, 3))

    inside = lambda b: b and (names[b] == ("palm" if EGO else "base") or inside(m.body_parentid[b])); fingers = [b for b in range(m.nbody) if (inside(b) if SOFT else names[b] in FINGERS)]
    F = {b: cloud(b, 900 if SOFT else 5000) for b in fingers + [hand]}; F = {b: c for b, c in F.items() if len(c)}; P = {b: cloud(b, 5000) for b in movers}
    tip = m.site("tcp").pos if SO101 or YUBI or ANYMAL or EGO or UR else np.array([0, 0, 0.1034])
    pos, mat = np.zeros((n, m.nbody, 3)), np.zeros((n, m.nbody, 3, 3))
    for i in range(n):
        d.qpos[:ARM] = clip["qpos"][i]; d.qpos[ARM] = clip["grip"][i]; d.qpos[adr] = clip["parts"][i]
        mujoco.mj_kinematics(m, d); pos[i], mat[i] = d.xpos, d.xmat.reshape(-1, 3, 3)
    q = np.array(clip["qpos"]); rate = clip["rate"]; bad = []
    tcp = pos[:, hand] + mat[:, hand] @ tip
    off = np.linalg.norm(tcp - np.array(clip["tcp"]), axis=1).max() * 1000
    # an upright board is judged lying down: turn everything so that away from the board is up
    G = mat[0, m.body("panel_board").id].T if ANYMAL else np.eye(3); pos, mat = pos @ G.T, G @ mat
    lim = m.jnt_range[:ARM]; speed = np.abs(np.diff(q, axis=0)).max() * rate
    if off > 1: bad.append(f"arm {off:.1f} mm off")
    if (q < lim[:, 0] - 1e-3).any() or (q > lim[:, 1] + 1e-3).any(): bad.append("joint limit")
    if speed > 3: bad.append(f"joint jump {speed:.1f} rad/s")

    # finish: judged on where the part is, not on the recording's verdict
    body = lambda s: next(b for b in own if names[b].endswith(s))
    end = lambda b: (pos[-1, b], mat[-1, b])
    if key in ("valve", "breaker", "high-valve", "small-valve", "button-cover"):
        b = body({"valve": "lever", "breaker": "toggle", "button-cover": "lid"}.get(key, "wheel")); a = turned(mat[:, b])
        lo, hi = {"valve": (81, 91), "breaker": (50, 60.5), "button-cover": (70, 111)}.get(key, (350, 370))
        done = lo <= abs(a[-1]) <= hi; what = f"{abs(a[-1]):.0f} deg"
        if key == "button-cover":
            c = body("button"); press = (pos[:, c, 2].max() - pos[-1, c, 2]) * 1000  
            done &= 4 <= press <= 6; what += f", pressed {press:.1f} mm"  # from its highest: the shut lid already rests on it
    elif key == "shock-absorber":
        world = lambda b: cloud(b, 20000) @ mat[-1, b].T + pos[-1, b]
        ring, pin = world(body("segment4")), world(body("_peg"))
        lo, hi = pin.min(0), pin.max(0); axis = (lo + hi)[:2] / 2; r = (hi - lo)[:2].max() / 2
        ring = ring[(np.linalg.norm(ring[:, :2] - axis, axis=1) < 3 * r) & (ring[:, 2] < hi[2])]
        a = np.sort(np.degrees(np.arctan2(*(ring[:, :2] - axis).T))) if len(ring) else np.zeros(1)
        gap = np.diff(np.r_[a, a[0] + 360]).max(); room = np.linalg.norm(ring[:, :2] - axis, axis=1).min() * 1000 if len(ring) else 0
        above = (pin.max(0)[2] - ring[:, 2].max()) * 1000 if len(ring) else 0
        done = gap < 30 and room > r * 1000 - 1
        what = f"spring closes round the pin (largest opening {gap:.0f} deg), hole {room:.1f} mm vs pin {r * 1000:.1f} mm radius"
    else:
        part = movers[0]; base = body({"key-lock": "lock_base"}.get(key, "support"))
        at, up_axis = pos[:, part], np.array([0, 0, 1.0])
        if key == "lamp":     # the bulb's own frame is tilted: use its axis of symmetry
            c = P[part].mean(0); up_axis = np.linalg.eigh(np.cov((P[part] - c).T))[1][:, 2]; at = at + mat[:, part] @ c
        rel = mat[-1, base].T @ (at[-1] - pos[-1, base]); side = np.linalg.norm(rel[:2]) * 1000
        up = np.degrees(np.arccos(np.clip(abs((mat[-1, part] @ up_axis)[2]), -1, 1))); done = side <= 3 and up <= 5 or (ANYMAL and key == "key-lock" and side <= 4 and up <= 7)      # let go of in an upright lock, the key droops by its play
        what = f"{side:.1f} mm off axis, tilt {up:.1f} deg, travelled {np.linalg.norm(pos[-1, part] - pos[0, part]) * 100:.0f} cm"
        if key == "key-lock":
            near = np.flatnonzero(np.linalg.norm(pos[:, part] - pos[-1, part], axis=1) > 0.008)[-1] + 1
            a = abs(wound(mat[near:, part])[-1]); done &= a >= 80; what += f", turned {a:.0f} deg in the lock"
        elif key != "drawer":
            z = at[:, 2]; inside = np.flatnonzero(np.linalg.norm(at[:, :2] - at[-1, :2], axis=1) > 0.004); inside = inside[-1] + 1 if len(inside) else 0          # some start on the thread
            a = abs(wound(mat[inside:, part])[-1]) / 360; sink = (z[inside:].max() - z[-1]) * 1000
            pitch, length = {"thread-m8": (1.25, 19), "thread-m30": (2, 48.5), "peg-insertion": (1.25, 15), "lamp": (6, 24)}[key]
            left = (z - z[-1]) * 1000; turned_left = wound(mat[:, part]); turned_left = np.abs(turned_left - turned_left[-1]) / 360 * pitch
            meshed = np.flatnonzero(left > length - 0.6); meshed = meshed[-1] + 1 if len(meshed) else 0; free = np.abs(left - turned_left)[meshed:].max()     # a thread only advances by turning
            if free > 1: bad.append(f"slides {free:.1f} mm along the thread")
            done &= sink > 10 and a > 2; what += f", {a:.1f} turns down {sink:.0f} mm"
    if clip["measure"]["unit"] == "°" and key != "key-lock":      # a mechanism never goes past its stops
        a = np.array(clip["measure"]["values"])
        stop = 110 if key == "button-cover" else a[-1]          # the lid is let go short of its stop; the others end against theirs
        if a.min() < -2 or a.max() > stop + 3: bad.append(f"past its stop ({a.min():.0f}..{a.max():.0f} deg)")
    if not done: bad.append("NOT FINISHED")

    # contact, sampled ten times a second of recording
    every = max(1, round(rate / 10)); idx = np.arange(0, n, every)
    touch, sink = np.zeros((len(idx), len(movers))), np.zeros(len(idx)); trees = {b: cKDTree(P[b]) for b in movers}
    for k, i in enumerate(idx):
        for c, b in enumerate(movers):
            gap = []
            for f in F:
                w = F[f] @ mat[i, f].T + pos[i, f]; gap.append(trees[b].query((w - pos[i, b]) @ mat[i, b], distance_upper_bound=0.02)[0].min())
            touch[k, c] = min(min(gap), 0.02) * 1000
    drift = np.linalg.norm(np.diff(pos[idx][:, movers], axis=0), axis=2) * 1000
    spin = np.stack([np.r_[np.abs(np.diff(turned(mat[idx][:, b])))] for b in movers], 1) if len(movers) else 0
    linked = touch.min(1, keepdims=True) if key == "shock-absorber" else touch     # a spring moves as one
    alone = ((drift > 1) | (spin > 2)) & (np.minimum(linked[1:], linked[:-1]) > 4)
    fine = {}
    for k, c in zip(*np.nonzero(alone)):          # the clouds are coarse for something as broad as a palm: look again, closely, before calling it untouched
        def close(i, b):
            best = .02
            for f in F:
                if f not in fine: fine[f] = cloud(f, 40000)
                w = (fine[f] @ mat[i, f].T + pos[i, f] - pos[i, b]) @ mat[i, b]; w = w[(w > P[b].min(0) - .01).all(1) & (w < P[b].max(0) + .01).all(1)]
                if len(w): best = min(best, trees[b].query(w, distance_upper_bound=.02)[0].min())
            return best * 1000
        touch[k, c], touch[k + 1, c] = close(idx[k], movers[c]), close(idx[k + 1], movers[c]); alone[k, c] = min(touch[k, c], touch[k + 1, c]) > 4
    if key == "drawer":            # let go inside its housing, it drops straight down onto the runners
        c = pos[idx][:, movers[0]]; step = np.diff(c, axis=0); home = c - c[-1]; alone[:, 0] &= ~((np.linalg.norm(home[1:, :2], axis=1) < .004) & (home[:-1, 2] < .02) & (step[:, 2] < 0) & (np.linalg.norm(step[:, :2], axis=1) < .002) & (spin[:, 0] < 5))
    if key == "button-cover":      # its weight sits 22 deg ahead of the plate, so past 68 deg it falls open by itself
        c = movers.index(body("lid")); alone[:, c] &= np.abs(turned(mat[:, body("lid")]))[idx][1:] < 68
    # carried: both fingers on it and moving
    b = movers[-1] if key == "shock-absorber" else movers[0]
    slips = []
    if clip["measure"]["unit"] != "°" or key == "key-lock":
        c = movers.index(b); shut = np.array(clip["grip"])[idx]
        if SOFT: P_ = np.array(clip["parts"])[idx][:, :sum(not j.endswith("_free") for j in clip["joints"])]; shut = np.r_[0, np.cumsum(np.abs(np.diff(P_, axis=0)).max(1) > .01)]          # closing shows in any of its joints
        eye = [0.08232, 0, -0.002] if key == "shock-absorber" else [0, 0, 0]        # what the hand holds: the spring's free end
        rel = np.einsum("nji,nj->ni", mat[idx][:, hand], pos[idx][:, b] + mat[idx][:, b] @ eye - pos[idx][:, hand])
        held = (touch[1:, c] < 3) & (touch[:-1, c] < 3) & (np.abs(np.diff(shut)) < 2e-4) & (drift[:, c] > 1)
        slips = np.linalg.norm(np.diff(rel, axis=0), axis=1)[held] * 1000
    if key in ROLLED:          # where they touch, how far does the part's skin go along with the hand's?
        slips = []; went = came = 0.0; part = movers[0]
        for k, i in enumerate(idx[:-1]):
            if touch[k, 0] > 8: continue
            for f in F:
                if f not in fine: fine[f] = cloud(f, 40000)
            near = min(((*(lambda t: (t[0].min(), int(t[0].argmin())))(trees[part].query((fine[f] @ mat[i, f].T + pos[i, f] - pos[i, part]) @ mat[i, part], distance_upper_bound=.02)), f) for f in F)); f = near[2]; x = fine[f][near[1]] @ mat[i, f].T + pos[i, f]
            touch[k, 0] = near[0] * 1000
            if near[0] > .0015: continue
            move = lambda b: mat[i + 1, b] @ mat[i, b].T @ (x - pos[i, b]) + pos[i + 1, b] - x
            h, g = move(f), move(part); u = (x - pos[i, part])[:2]; u = np.array([-u[1], u[0]]) / max(np.linalg.norm(u), 1e-9); v = h[:2] @ u          # along the skin: pressing in or drawing away is no skid
            if abs(v) * rate > .02: went += abs(v); came += g[:2] @ u * np.sign(v)
        what += f", its skin goes {100 * came / max(went, 1e-9):.0f}% of the way with the hand"
        if went < .02: bad.append("turns without being touched")
        if came < .5 * went: bad.append("skids along the hand")
    # arm against bench top and board: lowest drawn point of the hand and fingers
    top = m.geom("bench_top").pos[2] + m.geom("bench_top").size[2]
    low = min((((F[f] @ mat[i, f].T + pos[i, f]) @ G)[:, 2].min() for i in idx for f in F)) - top
    part_low = min(((P[b] @ mat[0, b].T + pos[0, b]) @ G)[:, 2].min() for b in movers) - top
    if low < -0.001: bad.append(f"hand {-low * 1000:.1f} mm into the bench")
    for k, c in zip(*np.nonzero(alone)): print(f"       {key} {names[movers[c]]} moves {drift[k, c]:.1f} mm, {spin[k, c]:.1f} deg at {idx[k] / rate:.1f} s, touch {touch[k, c]:.1f} -> {touch[k + 1, c]:.1f} mm")
    if alone.sum(): bad.append(f"{int(alone.sum())} moves without contact")
    if len(slips) and np.percentile(slips, 95) > 3: bad.append("slips in the grip")
    print(f"{'ok  ' if not bad else 'FAIL'} {key:15} {what}\n       arm {off:.2f} mm | {speed:.1f} rad/s | closest touch {touch.min():.1f} mm | unexplained {int(alone.sum())}"
          f" (worst {drift[alone].max() if alone.any() else 0:.1f} mm) | slip p95 {np.percentile(slips, 95) if len(slips) else 0:.1f} mm/step"
          f" | hand above bench {low * 1000:.1f} mm | part rests {part_low * 1000:+.1f} mm" + (f"\n       >> {'; '.join(bad)}" if bad else ""), flush=True)
    return not bad


if __name__ == "__main__":
    keys = [a for a in sys.argv[1:] if a in CLIPS] or list(CLIPS)
    with ProcessPoolExecutor(10) as pool:
        ok = list(pool.map(check, keys))
    fast = {}
    for k in keys:       # the robot must look equally quick everywhere: peak pace over any 0.2 s
        c = CLIPS[k]; w = round(c["rate"] / 5); rate = lambda a: (np.array(a)[w:] - np.array(a)[:-w]) * c["rate"] / w
        fast[k] = np.percentile(np.maximum(np.abs(rate(c["qpos"])).max(1) / 1.8, np.linalg.norm(rate(c["tcp"]), axis=1) / 0.15), 90)
    print("pace (1 = shared limit):", ", ".join(f"{k} {v:.2f}" for k, v in fast.items()))
    ok.append(max(fast.values()) < 1.25 and min(fast.values()) > 0.75)
    print(f"{sum(ok[:-1])}/{len(keys)} tasks pass, pace {'even' if ok[-1] else 'UNEVEN'}"); sys.exit(not all(ok))
