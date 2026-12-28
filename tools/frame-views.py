#!/usr/bin/env python3
"""Find the camera for every published clip: try views all round it, keep the one that shows the part and the gripper best.

  python3 tools/frame-views.py [ROBOT ...] [--sheet OUT.png]        writes tools/clip_views.json and folds it into the clips

A view is judged on the clip itself, at moments spread over it: how much of the moving part and of the hand is really seen (other
things may stand in front), how large they are, and that neither the board nor the part leaves the frame or hides under the task menu.
"""
import argparse, gzip, json, math, os
os.environ.setdefault("MUJOCO_GL", "egl")
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import mujoco, numpy as np

MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"
FILE = Path(__file__).with_name("clip_views.json")
ASPECT, TAN = 910 / 509, math.tan(math.radians(21))         # the player's stage on a desktop, and its lens
W, H = 320, 180
# first link that must stay in the frame: the hand and enough of the arm to tell whose it is
SHOW = {"fr3": "fr3_link5", "spot": "arm_link_el1", "anymal": "dynaarm_forearm", "so101": "base", "yubi": "base", "softhand": "base", "macao": "base", "alterego": "palm", "ur20": "ur_wrist_1"}

NEAR = {"fr3": .26, "spot": .42, "anymal": .40, "so101": .26, "yubi": .15, "softhand": .20, "macao": .20, "alterego": .50, "ur20": .34}         # how much of the hand has to stay in the frame, metres from its fingertips
CLOSER = {("alterego", "peg-insertion"): .24}          # parked so near that its body would push the camera away from a small part

OPEN = ("macao", "softhand")          # a whole hand comes between the camera and a small part: seeing the part counts for more, and more views are tried

CHOSEN = {("macao", "thread-m8"): (40, 100), ("macao", "key-lock"): (28, 50)}          # picked by eye: elevation, azimuth


def load(robot, key):
    m = mujoco.MjModel.from_xml_path(str(MODELS / f"{robot}.xml")); clips = json.loads((MODELS / f"{robot}.traj.json").read_text()); c = clips[key]
    if "base" in c: b = m.body("base").id; m.body_pos[b], m.body_quat[b] = c["base"][:3], c["base"][3:]
    name = [m.body(b).name for b in range(m.nbody)]; other = [k for k in clips if k != key]
    show = next(b for b in range(m.nbody) if SHOW[robot] in name[b]); family = set()
    for b in range(m.nbody):
        up = b
        while up and up != show: up = m.body_parentid[up]
        if up == show: family.add(b)
    kind = np.zeros(m.ngeom, int)                            # 1 moving part, 2 hand and forearm, 3 rest of its module
    moving = {m.jnt_bodyid[m.joint(j).id] for j in c["joints"] if j.startswith(key)}
    for g in range(m.ngeom):
        b = m.geom_bodyid[g]
        if any(name[b].startswith(k + "_") for k in other) or m.geom_group[g] >= 3: m.geom_group[g] = 5
        elif b in moving: kind[g] = 3 if name[b].endswith("_lid") else 1          # it is the button under the lid that must be seen
        elif name[b].startswith(key + "_"): kind[g] = 3
        elif b in family: kind[g] = 2
        elif robot == "alterego" and m.body_rootid[b] == m.body("base").id: kind[g] = 4          # its body and arm: they may show, not stand in front
    adr = np.concatenate([np.arange(m.joint(j).qposadr[0], m.joint(j).qposadr[0] + (7 if m.joint(j).type[0] == 0 else 1)) for j in c["joints"]])
    return m, mujoco.MjData(m), c, kind, adr


def corners(m, d, geoms):
    out = []
    for g in geoms:
        a = m.geom_aabb[g]; s = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]); out.append((a[:3] + s * a[3:]) @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return np.concatenate(out)


def fit(P, look):
    """Nearest camera along `look` that holds all points, off to the right of the task menu."""
    z = -look; r = np.cross(look, [0, 0, 1.0]); r /= np.linalg.norm(r); u = np.cross(r, look); at = P.mean(0); far = 1.0
    X, Y, Z = P @ r, P @ u, P @ look; left, right, low, high = -.80 * ASPECT * TAN, .93 * ASPECT * TAN, -.90 * TAN, .90 * TAN
    # eye (x, y, -t): left <= (X-x)/(Z+t) <= right for all points; the smallest t with room for both
    a, b = 0.0, 20.0
    for _ in range(50):
        t = (a + b) / 2; D = Z + t
        ok = D.min() > .05 and (X - right * D).max() <= (X - left * D).min() and (Y - high * D).max() <= (Y - low * D).min(); a, b = (a, t) if ok else (t, b)
    D = Z + b; x = ((X - right * D).max() + (X - left * D).min()) / 2; y = ((Y - high * D).max() + (Y - low * D).min()) / 2
    eye = r * x + u * y - look * b; reach = float(np.median(D)); return eye, eye + look * reach, reach, float(np.abs((X - x) / D).max())


def shoot(m, d, r, eye, target, seg, hide=None):
    cam = mujoco.MjvCamera(); v = target - eye; cam.distance = np.linalg.norm(v); cam.lookat[:] = target
    cam.azimuth = math.degrees(math.atan2(v[1], v[0])); cam.elevation = math.degrees(math.asin(v[2] / cam.distance))
    o = mujoco.MjvOption(); o.geomgroup[:] = 1; o.geomgroup[3:] = 0; r.update_scene(d, cam, o)
    if hide is not None:
        for i in range(r.scene.ngeom):
            g = r.scene.geoms[i]
            if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and hide[g.objid]: g.rgba[3] = 0; g.size[:] = 0; g.pos[:] = 1e3
    return r.render()


def judge(job):
    robot, key = job; m, d, c, kind, adr = load(robot, key); m.vis.global_.fovy = 42; m.vis.map.znear = .002; n = len(c["qpos"]); arm = len(c["qpos"][0])
    # moments spread over the time something moves; the held last pose counts once
    parts = np.array(c["parts"]); live = np.flatnonzero(np.abs(np.diff(parts, axis=0)).max(1) > 1e-5); first = live[0] if len(live) else 0; last = live[-1] if len(live) else n - 1
    when = np.unique(np.r_[0, np.linspace(max(0, first - 5), last, 8).astype(int), n - 1]); poses, P = [], []
    for i in when:
        d.qpos[:arm] = c["qpos"][i]; d.qpos[arm] = c["grip"][i]; d.qpos[adr] = parts[i]; poses.append(d.qpos.copy()); mujoco.mj_forward(m, d)
        P.append(corners(m, d, np.flatnonzero(np.isin(kind, (1, 3)) & (m.geom_group < 3))))
        if i or robot in ("yubi", "softhand", "macao"): Q = corners(m, d, np.flatnonzero(np.isin(kind, (2, 4)) & (m.geom_group < 3))); P.append(Q[np.linalg.norm(Q - d.site("tcp").xpos, axis=1) < CLOSER.get(job, NEAR[robot])])
    b = m.body("panel_board").id                            # and the whole board, always
    for g in np.flatnonzero((m.geom_bodyid == b) & (m.geom_dataid >= 0)):
        i = m.geom_dataid[g]; P.append(m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    P = np.concatenate(P); r = mujoco.Renderer(m, H, W); r.enable_segmentation_rendering(); tries = []
    normal = np.array(next(x for x in json.loads((MODELS / "robots.json").read_text()) if x["name"] == robot)["boardNormal"])
    done = set()

    def look_from(el, az):
        az %= 360; e, a = math.radians(el), math.radians(az); look = -np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
        if (el, az) in done or look @ normal > -.12: return      # never from behind the board
        done.add((el, az)); eye, target, reach, side = fit(P, look); seen = []
        if eye[2] < .06: return
        for q in poses:
            d.qpos[:] = q; mujoco.mj_forward(m, d); full = shoot(m, d, r, eye, target, True); ids = np.where(full[..., 1] == mujoco.mjtObj.mjOBJ_GEOM, full[..., 0], -1); k = np.where(ids >= 0, kind[ids], 0)
            bare = shoot(m, d, r, eye, target, True, hide=kind != 1); all1 = (bare[..., 1] == mujoco.mjtObj.mjOBJ_GEOM) & (bare[..., 0] >= 0) & (np.where(bare[..., 0] >= 0, kind[bare[..., 0]], 0) == 1)
            menu = np.isin(k[:int(.32 * H), :int(.24 * W)], (1, 2)).mean(); seen.append(((k == 1).sum(), all1.sum(), (k == 2).sum(), (k == 3).sum(), menu, (k == 4).mean(), (k == 4)[int(.25 * H):, int(.2 * W):int(.8 * W)].mean()))
        tries.append((el, az, eye, target, side, np.array(seen, float)))

    def ranked():
        big, hand, base = (max(np.sqrt(t[5][:, c]).mean() for t in tries) or 1 for c in (0, 2, 3)); out = []
        for el, az, eye, target, side, s in tries:
            share = s[:, 0] / np.maximum(s[:, 1], 1)
            seenw, worst = (.55, .45) if robot in OPEN else (.26, .12)
            score = .34 * np.sqrt(s[:, 0]).mean() / big + seenw * share.mean() + worst * share.min() + .16 * np.sqrt(s[:, 2]).mean() / hand + .12 * np.sqrt(s[:, 3]).mean() / base - .5 * s[:, 4].mean() - .9 * max(0, s[:, 5].mean() - .16) - .5 * max(0, s[:, 6].max() - .2) - (.10 if el >= 50 else .02 if el >= 40 else .03 if el <= 14 else 0) \
                - .35 * max(0, -math.cos(math.radians(az)) - .3) * (robot not in ("yubi", "softhand", "macao"))          # over the robot's shoulder its arm fills the picture
            out.append((score, el, az, eye, target, side, share))
        return sorted(out, key=lambda x: -x[0])

    # coarse all the way round, then finer about the three best
    if job in CHOSEN: look_from(*CHOSEN[job])
    for el in () if job in CHOSEN else (26, 42):
        for az in range(0, 360, 20 if robot in OPEN else 40): look_from(el, az)
    for _, el, az, *_ in [] if job in CHOSEN else ranked()[:3]:
        for de, da in ((0, -20), (0, 20), (-12, 0), (10, 0)): look_from(el + de, az + da)
    best = ranked()[0]
    score, el, az, eye, target, side, share = best; three = lambda p: [round(float(v), 4) for v in (p[0], p[2], -p[1])]
    view = {"position": three(eye), "target": three(target), "side": round(side, 4)}
    print(f"{robot:7} {key:15} from {az:3d} deg, {el} up: part {100 * share.mean():.0f}% in view (worst moment {100 * share.min():.0f}%), score {score:.2f}", flush=True)
    return robot, key, view


def picture(job):
    """Three moments of a clip through its published view."""
    robot, key = job; m, d, c, kind, adr = load(robot, key); m.vis.global_.fovy = 42; m.vis.map.znear = .002; v = c["view"]; back = lambda p: np.array([p[0], -p[2], p[1]]); r = mujoco.Renderer(m, 214, 382); out = []
    parts = np.array(c["parts"]); live = np.flatnonzero(np.abs(np.diff(parts, axis=0)).max(1) > 1e-5); arm = len(c["qpos"][0])
    for i in (live[0] + (live[-1] - live[0]) * np.array([.08, .5, .95])).astype(int):
        d.qpos[:arm] = c["qpos"][i]; d.qpos[arm] = c["grip"][i]; d.qpos[adr] = parts[i]; mujoco.mj_forward(m, d); out.append(shoot(m, d, r, back(v["position"]), back(v["target"]), False))
    return np.hstack(out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("robots", nargs="*"); ap.add_argument("--sheet", type=Path); ap.add_argument("--only-sheet", action="store_true"); ap.add_argument("--tasks", nargs="*"); a = ap.parse_args()
    robots = a.robots or list(SHOW); jobs = [(r, k) for r in robots for k in json.loads((MODELS / f"{r}.traj.json").read_text()) if not a.tasks or k in a.tasks]
    with ProcessPoolExecutor(16) as pool:
        if not a.only_sheet:
            views = json.loads(FILE.read_text()) if FILE.exists() else {}
            for robot, key, view in pool.map(judge, jobs): views.setdefault(robot, {})[key] = view
            FILE.write_text(json.dumps(views, indent=1) + "\n")
            for robot in robots:
                f = MODELS / f"{robot}.traj.json"; clips = json.loads(f.read_text())
                for key, view in views[robot].items(): clips[key]["view"] = view
                f.write_text(json.dumps(clips, separators=(",", ":"))); Path(f"{f}.gz").write_bytes(gzip.compress(f.read_bytes(), 9, mtime=0))
        if a.sheet:
            from PIL import Image, ImageDraw
            rows = list(pool.map(picture, jobs)); two = [np.hstack(rows[i:i + 2]) if i + 1 < len(rows) else np.hstack([rows[i], np.zeros_like(rows[i])]) for i in range(0, len(rows), 2)]; im = Image.fromarray(np.vstack(two)); pen = ImageDraw.Draw(im)
            for i, (r, k) in enumerate(jobs): pen.text((6 + (i % 2) * 1146, 6 + i // 2 * 214), f"{r} {k}", fill=(255, 60, 60))
            im.save(a.sheet)
