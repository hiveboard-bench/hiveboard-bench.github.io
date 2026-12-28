#!/usr/bin/env python3
"""Look for the way a SoftHand (or, with --robot macao, the Macao hand) best takes each loose part off the bench.

  python3 tools/find-grasps.py TASK ... --reference FR3_RECORDINGS [--seconds 50]

Each trial closes the hand, physics and all, on the part lying on the bench; then the bench drops away and the part is pushed and
twisted every way. A cross-entropy search keeps the hand poses that move it least and writes them to tools/softhand_grasps.json.
"""
import argparse, json, math, os, re, sys, time, xml.etree.ElementTree as ET
os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import mujoco, numpy as np
import anymal_tasks as A
from importlib import import_module
from softhand_world import SoftHand
MACAO = "macao" in sys.argv; T = import_module("macao_tasks" if MACAO else "softhand_tasks")          # --robot macao
if MACAO: from macao_world import shape
from anymal_world import down
from so101_world import R, mat, fmt, quat, FIXED, HINGED, ROBOT

BOOK = Path(__file__).with_name("macao_grasps.json" if MACAO else "softhand_grasps.json")
NAMES = ("pinch", "tripod", "power") if MACAO else (None,)          # the grips to choose from
# how high the fingertips aim on the part, its width there, and its symmetry about the vertical
PARTS = {"thread-m8": (.003, .013, 60), "peg-insertion": (.024, .005, 10), "key-lock": (.068, .007, 180), "drawer": (None, .042, 180), "thread-m30": (.006, .046, 60), "lamp": (None, .055, 360),
         "valve": (None, .023, 360), "button-cover": (None, .056, 360), "high-valve": (None, .015, 60), "small-valve": (None, .012, 45), "shock-absorber": (None, .030, 360)}
DRAG = {"thread-m8": .02, "peg-insertion": .02, "thread-m30": .03, "lamp": .1}
STUD = {"thread-m8": (.0045, .030), "thread-m30": (.0155, .062)}          # what stands up through a seated nut: radius, height
SHAKE = {"thread-m8": (2, .04), "peg-insertion": (1.5, .02), "key-lock": (2, .05), "drawer": (3, .05), "thread-m30": (4, .15), "lamp": (3, .08), "shock-absorber": (8, .12), "button-cover": (4, .05)}


class Ready(Exception): pass


class Bench:
    """The task's own model with the hand held still in it. KEY is a part to pick off the bench, KEY:turn one already on its thread."""

    def __init__(self, key, source, reference):
        key, _, grip = key.partition("@"); self.key, _, mode = key.partition(":"); self.fixed = self.key in T.GRIPS; self.turn = mode == "turn" or self.key.endswith("valve"); self.way = 1 if self.key.endswith("-valve") else -1; self.arc = math.radians(90 if self.key == "valve" else 150); name, task = T.TASKS[self.key]; box = []

        def stop(w): box.append(w); raise Ready
        keep, SoftHand.compile = SoftHand.compile, stop
        try: task(source, min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size))
        except Ready: pass
        SoftHand.compile = keep; w = self.w = box[0]; root = w.root; part = {"valve": "ball_valve_lever", "button-cover": "button_cover_lid", "high-valve": "gate_valve_wheel", "small-valve": "gate_valve_wheel", "shock-absorber": "shock_absorber_segment4"}.get(self.key) or getattr(w, "part", "key"); w.shape = self.shape = shape(grip) if grip else w.shape
        for b in list(w.world):
            if b.get("name") == "thread_lift": w.world.remove(b)
        for e in list(w.equality):
            if e.get("name") in ("helix", "engage"): w.equality.remove(e)
        base = next(b for b in w.world if b.get("name") == "base")
        for j in base.findall("joint"): base.remove(j)
        ET.SubElement(base, "joint", name="sweep", type="hinge", axis="0 0 1", armature="100")          # carries the hand round the thread
        act = root.find("actuator")
        for a in list(act):
            if a.get("tendon") is None: act.remove(a)
        root.find("option").set("timestep", "0.002"); up, width, sym = PARTS[self.key]; width = .066 if mode == "top" else width; body = next(b for b in w.world.iter("body") if b.get("name") == part); self.spin = "spin"
        if self.key.endswith("valve"): self.spin = f"{part}_joint"
        elif self.turn:           # seated but for a hair, free to turn about the thread's axis, dragging a little
            Q = w.cell @ mat((0, 0, .001)) @ w.seat; body.remove(body.find("freejoint")); body.set("pos", fmt(Q[:3, 3])); body.set("quat", fmt(quat(Q))); I = np.linalg.inv(w.seat)
            ET.SubElement(body, "joint", name="spin", type="hinge", pos=fmt(I[:3, 3]), axis=fmt(I[:3, 2]), damping="0.002", frictionloss=str(DRAG[self.key]), armature="2e-4")
            for g in body.findall("geom"):
                if g.get("group") == "3": g.set("contype", str(HINGED)); g.set("conaffinity", str(ROBOT))
        m = self.m = w.m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")); w._touching(); d = self.d = mujoco.MjData(m); m.actuator_forcelimited[:w.DRIVES] = 1
        self.part = m.body(part).id; self.base = m.body("base").id; self.table = m.geom("table").id; self.palm = mat(m.body("palm").pos, R.from_quat(m.body("palm").quat[[1, 2, 3, 0]])); self.z = m.geom_pos[self.table, 2]
        self.sweep = m.joint("sweep").dofadr[0]; self.twin = {m.joint(i).name for i in range(m.njnt)}
        for j, v in self.shape.free(.05).items():
            d.joint(j).qpos = v
            if j + "_twin" in self.twin: d.joint(j + "_twin").qpos = v
        m.body_pos[self.base] = 0, 0, 2.0
        for _ in range(500 if self.fixed else 100): mujoco.mj_step(m, d)
        self.rest = d.qpos.copy(); P = d.xpos[self.part].copy(); Q = mat(P, R.from_matrix(d.xmat[self.part].reshape(3, 3))); w.d = d
        # the same aim as the task scripts take
        if self.fixed: p, yaw = np.zeros(3), 0.0
        elif self.key == "drawer": M = Q @ np.linalg.inv(w.seat); p = (M @ np.r_[T.SIDES, 1])[:3]; yaw = math.atan2(M[1, 0], M[0, 0])
        elif self.key == "lamp":
            C = w.cloud(part); A_ = np.linalg.inv(w.seat)[:3, 2]; V = (C - P) @ Q[:3, :3]; al = V @ A_; off = V - np.outer(al, A_); lo = off[al < al.min() + .02]; g = (lo.min(0) + lo.max(0)) / 2 + A_ * (al.max() - .0275); p = (Q @ np.r_[g, 1])[:3] - [0, 0, .010 if self.turn else .012]; yaw = math.pi / 2
        elif self.key == "key-lock": p = P + [0, 0, up]; yaw = math.pi if mode == "flip" else 0.0
        else: p = P + [0, 0, up]; yaw = math.atan2(Q[1, 0], Q[0, 0]) + math.radians({"thread-m30": -25.433}.get(self.key, 0.0))
        V = []
        for g in np.flatnonzero((m.geom_group == 4) & np.isin(m.geom_bodyid, [self.base, m.body("palm").id])):
            i = m.geom_dataid[g]; G = mat(m.geom_pos[g], R.from_quat(m.geom_quat[g][[1, 2, 3, 0]])); G = self.palm @ G if m.geom_bodyid[g] != self.base else G; X = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]]; V.append(X @ G[:3, :3].T + G[:3, 3])
        self.bulk = np.concatenate(V)
        seat = w.seat if hasattr(w, 'seat') else mat((0, 0, .02)); self.home = None if self.fixed else w.cell @ seat @ np.linalg.inv(Q)
        if self.key == "drawer" and mode == "flip": yaw += math.pi
        self.lie = Q; self.aim, self.width, self.axis = T.GRIPS[self.key](w, mode) if self.fixed else down(p, yaw), width, w.cell

    def start(self, x):
        return self.shape.grasp(x, self.width)

    def place(self, B):
        self.m.body_pos[self.base] = B[:3, 3]; self.m.body_quat[self.base] = quat(B); I = np.linalg.inv(B); j = self.m.joint("sweep").id
        self.m.jnt_pos[j] = I[:3, :3] @ self.w.cell[:3, 3] + I[:3, 3]; self.m.jnt_axis[j] = I[:3, :3] @ self.w.cell[:3, 2]

    def sunk(self, B, sweep=False):
        """How deep palm and forearm would stand in the bench, the board or the thread's stud, m: held still, the simulation does not see it."""
        X = self.bulk @ B[:3, :3].T + B[:3, 3]; w = self.w; C = np.linalg.inv(w.cell); L = X @ C[:3, :3].T + C[:3, 3]; r = np.linalg.norm(L[:, :2], axis=1); O = np.linalg.norm(X[:, :2] - w.board[:2, 3], axis=1)
        sweep |= self.turn; over = r < .25 if sweep else O < .13          # turning, the forearm sweeps over the whole board
        deep = np.where(over, .024, .004) - (X[:, 2] - self.z - .02); rad_, high = STUD.get(self.key, (0, 0)); inner = np.where((r < rad_ + .002) & sweep, high - L[:, 2], 0)
        return max(0.0, float(deep.max()), float(inner.max()))

    def strain(self):
        """What the hand presses on the bench and the board, N."""
        f = np.zeros(6); t = 0.0
        for i in range(self.d.ncon):
            g = self.d.contact[i].geom; k = [int(self.m.geom_contype[x]) & 15 for x in g]
            if ROBOT in k and FIXED in k: mujoco.mj_contactForce(self.m, self.d, i, f); t += abs(f[0])
        return t

    def trial(self, x, film=None):
        """x: offset of the pinch (3), lean, roll, turn, opening share, pull, closing share. Returns a cost."""
        m, d = self.m, self.d; G = self.start(x); s0, pull = np.clip(x[6], 0, .42), np.clip(x[7], .1, 1.2); mujoco.mj_resetData(m, d); d.qpos[:] = self.rest; free = self.shape.free(s0)
        for j, v in free.items():
            d.joint(j).qpos = v
            try: d.joint(j + "_twin").qpos = v
            except KeyError: pass
        B = self.aim @ np.linalg.inv(G) @ np.linalg.inv(self.palm); self.place(B); sunk = self.sunk(B)
        if sunk > .001: return 100 + 1000 * sunk
        if not self.turn and self.home is not None:            # and where the hand ends up, once the part is home
            sunk = self.sunk(self.home @ B, True)
            if sunk > .001: return 90 + 1000 * sunk
        m.geom_pos[self.table, 2] = self.z; mujoco.mj_forward(m, d)
        dig = -sum(min(0, c.dist + .0004) for c in d.contact[:d.ncon] if self.robot(c)); 
        if dig > .012: return 100 + 1000 * dig
        m.actuator_forcerange[:self.w.DRIVES] = -pull, pull; pose = lambda: np.linalg.inv(mat(d.xpos[self.base], R.from_matrix(d.xmat[self.base].reshape(3, 3)))) @ mat(d.xpos[self.part], R.from_matrix(d.xmat[self.part].reshape(3, 3)))
        p0 = pose(); n = 0

        self.pace = 0.0

        def go(steps, s=None, wrench=None):
            nonlocal n
            for i in range(steps):
                if s is not None: d.ctrl[:self.w.DRIVES] = self.w.drive(s(i), 0)
                d.xfrc_applied[self.part] = 0 if wrench is None else wrench
                d.qvel[self.sweep] = self.pace; mujoco.mj_step(m, d); n += 1
                if film and n % 60 == 0: film(self)
        s1 = np.clip(x[8], .45, 1.3); go(int((s1 - s0) / .9 / .002), lambda i: s0 + .9 * .002 * i); go(100); good = self.squeeze(); shut = pose(); moved = np.linalg.inv(p0) @ shut
        push = self.strain()
        if self.turn:
            a = lambda: float(d.joint(self.spin).qpos[0]); a0, most, slip = a(), 0.0, 0.0; N = 350; way = self.arc
            for i in range(1, N + 1):
                self.pace = self.way * way / N / .004 * min(1, i / 30, (N - i) / 30); go(2); slip = abs(float(d.joint("sweep").qpos[0]) - (a() - a0)); most = max(most, self.strain()) if i % 20 == 0 else most
                if slip > .6: return 60 - 25 * i / N - 5 * math.tanh(good / 3)
            self.pace = 0.0; a1 = a(); go(int((s1 - s0) / 1.2 / .002), lambda i: s1 - 1.2 * .002 * i); go(60); back = abs(a() - a1)
            return 20 * slip + 4 * abs(a0) + 6 * back + .15 * (push + most) + 400 * dig + 15 / (1 + good)
        m.geom_pos[self.table, 2] = -1; held = 0
        for _ in range(15):
            go(10)
            if not np.linalg.norm(pose()[:3, 3] - shut[:3, 3]) < .025: break
            held += 1
        if held < 15: return 60 - 20 * math.tanh(good / 3) - held / 3
        F, M = SHAKE[self.key]; cost = 0.0; was = pose(); self.lies = np.linalg.inv(self.palm) @ was          # how the part really sits in the hand
        for a in range(6):
            for sg in (1, -1):
                f = np.zeros(6); f[a] = sg * (F if a < 3 else M * (.4 if a < 5 else 1)); go(60, wrench=f); now = pose(); D = np.linalg.inv(was) @ now; e = 1000 * np.linalg.norm(D[:3, 3]) + 60 * np.linalg.norm(R.from_matrix(D[:3, :3]).as_rotvec()); cost += e
                if e > 40: return 30 + max(0, 12 - 2 * a) + e / 100
        go(100); last = np.linalg.inv(shut) @ pose()
        return cost / 12 + 200 * np.linalg.norm(last[:3, 3]) + 15 * np.linalg.norm(R.from_matrix(last[:3, :3]).as_rotvec()) + 60 * np.linalg.norm(moved[:3, 3]) + 10 * np.linalg.norm(R.from_matrix(moved[:3, :3]).as_rotvec()) + 400 * dig + .1 * push

    def squeeze(self):
        """The lesser of what the thumb and the fingers press on the part, N."""
        F = {"thumb": 0.0, "other": 0.0}; f = np.zeros(6); b = self.m.geom_bodyid
        for i in range(self.d.ncon):
            g = self.d.contact[i].geom
            if self.part in b[g]:
                o = self.m.geom(g[0] if b[g[1]] == self.part else g[1]).name.split("_")[0]
                if o in ("thumb", "index", "middle", "ring", "little", "palm"): mujoco.mj_contactForce(self.m, self.d, i, f); F["thumb" if o == "thumb" else "other"] += abs(f[0])
        return min(F.values())

    def robot(self, c):
        return any(self.m.geom_contype[g] & ROBOT for g in c.geom) and not all(self.m.geom_contype[g] & ROBOT for g in c.geom)


_b = {}


def work(a):
    key, xs, source, reference = a
    if key not in _b: _b[key] = Bench(key, source, reference)
    return [_b[key].trial(x) for x in xs]


START = np.array([0, 0, 0, .1, 0, 0, .30, .5, .9])
WIDE = np.array([.012, .008, .008, .35, .25, .35, .08, .25, .25])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("keys", nargs="+"); ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard"); ap.add_argument("--reference", type=Path, required=True); ap.add_argument("--seconds", type=float, default=50); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--go-on", action="store_true"); ap.add_argument("--robot", choices=("softhand", "macao"), default="softhand")
    a = ap.parse_args(); rng = np.random.default_rng(a.seed); book = json.loads(BOOK.read_text()) if BOOK.exists() else {}
    with ProcessPoolExecutor(int(os.environ.get("WORKERS", 14))) as pool:
        for key in [f"{k}@{g}" if g else k for k in a.keys for g in NAMES]:
            t = time.time(); mu, sd = START.copy(), WIDE.copy(); best = (1e9, None); n = 0; first = True; mu[6] = max(.02, (shape(key.split("@")[1]) if MACAO else SoftHand._shape.setdefault("softhand.xml", None) or import_module("softhand_world").Shape()).close_to(.066 if ":top" in key else PARTS[re.split("[:@]", key)[0]][1]) - .14)
            key, _, grip = key.partition("@"); name = f"{key}@{grip}" if grip else key
            if a.go_on and key in book: mu = np.array(book[key]["x"]); sd = WIDE * .3; first = False
            while time.time() - t < a.seconds / len(a.keys) / len(NAMES):
                N = 560 if first else 196; X = mu + sd * rng.normal(size=(N, 9)) * (1.4 if first else 1); X[0] = mu; c = np.array([v for r in pool.map(work, [(name, X[i::28], a.source, a.reference) for i in range(28)]) for v in r]); order = np.concatenate([np.arange(N)[i::28] for i in range(28)]); X = X[order]; n += N; top = np.argsort(c)[:24]; first = False
                if c[top[0]] < best[0]: best = (float(c[top[0]]), X[top[0]])
                mu = .3 * mu + .7 * X[top].mean(0); sd = .4 * sd + .6 * np.maximum(X[top].std(0), WIDE * .06)
            # of the best few, the one that forgives a hand a little out of place
            cand = [best[1], mu, *X[top[:10]]]; J = np.concatenate([[c0 + WIDE * .1 * rng.normal(size=9) for _ in range(14)] for c0 in cand]); r = np.array([v for g in pool.map(work, [(name, J[i::28], a.source, a.reference) for i in range(28)]) for v in g]); at = np.concatenate([np.arange(len(J))[i::28] for i in range(28)]); q = np.empty(len(J)); q[at] = r; q = q.reshape(len(cand), 14); k = int(np.argmin(q.mean(1))); best = (float(q[k].mean()), cand[k]); c = q[k]
            print(f"{name:22} {n} trials, cost {best[0]:.2f}, held in {np.sum(c < 30)} of {len(c)} tries a little off, x {np.round(best[1], 3).tolist()}", flush=True)
            if key not in book or best[0] < book[key]["cost"]: book = {**(json.loads(BOOK.read_text()) if BOOK.exists() else {}), key: {"cost": round(best[0], 3), "x": np.round(best[1], 5).tolist(), **({"grip": grip} if grip else {})}}; BOOK.write_text(json.dumps(book, indent=1))


if __name__ == "__main__":
    main()
