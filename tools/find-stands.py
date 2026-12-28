#!/usr/bin/env python3
"""For the Alter-Ego: look for a grasp and a parking place together, so that its arm can carry the grasp through the whole task.

  python3 tools/find-stands.py TASK[:HOW] ... --reference FR3_RECORDINGS [--seconds 60] [--workers 14]

First the arm's reach along the task's path, which costs little; only grasps it can carry are then tried with full physics, as in
tools/find-grasps.py. Writes tools/alterego_grasps.json: the nine numbers of the grasp and the three of the parking place.
"""
import argparse, json, math, os, time
os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
from pathlib import Path
import numpy as np
F = import_module("find-grasps")
import softhand_tasks as T, anymal_tasks as A
from anymal_world import shift, mat
from so101_world import R
from alterego_world import Arm, BOARD, BOOK, PRESS, TABLE, clear, parked

STEP = math.radians(7.5)


def legs(key, how, w):
    """The task as fingertip frames: [(frames, how many are enough, whole number of them that counts)]"""
    if key == "valve": L = [T.lever(w, how, a) for a in np.linspace(0, math.radians(92), 13)]; return [[T.lever(w, how, 0, .07), *L]]
    if key == "shock-absorber": return [T.spring_path(w, how)]
    if key == "button-cover": L = [T.lid(w, how, a) for a in np.linspace(0, math.radians(100), 14)]; return [[shift(L[0], w.cell[:3, 2] * .07), *L]]
    if key in T.WHEELS:
        _, _, _, first, apart, *_ = T.WHEELS[key]; return [[T.rim(w, how, key, first + k * apart, .06), *[T.rim(w, how, key, first + k * apart + STEP * i) for i in range(int(math.radians(200) / STEP))]] for k in range(round(2 * math.pi / apart))]
    raise SystemExit(f"no path for {key}")


def dense(frames, step=.024):
    """No longer strides than `step` between the poses."""
    out = [frames[0]]
    for a, b in zip(frames, frames[1:]):
        n = max(1, math.ceil(np.linalg.norm(b[:3, 3] - a[:3, 3]) / step)); r = R.from_matrix(b[:3, :3] @ a[:3, :3].T).as_rotvec(); out += [mat(a[:3, 3] + (b[:3, 3] - a[:3, 3]) * u, R.from_rotvec(r * u) * R.from_matrix(a[:3, :3])) for u in np.linspace(0, 1, n + 1)[1:]]
    return out


def carried(b, lie):
    """The same for parts carried from the table; `lie` is where on it the part waits: x and y from the board's middle, and turned how far."""
    w, up = b.w, np.array([0, 0, 1.0]); I = np.linalg.inv(b.lie); hand = lambda M: M @ I @ b.aim; pick = hand(mat((*(BOARD[:2] + lie[:2]), b.lie[2, 3]), R.from_euler("z", lie[2]) * R.from_matrix(b.lie[:3, :3])))
    if b.key == "key-lock":
        H = w.cfg["objects"]["parts"]["body"]["height"]; S = lambda h, a=0.0: w.cell @ mat((0, 0, H + h), R.from_euler("z", a))
        return [[shift(pick, .08 * up), pick], [hand(S(.07)), hand(S(.02)), hand(S(-.0106)), *[hand(S(-.0106, a)) for a in np.linspace(0, math.radians(96), 13)[1:]]]]
    if b.key == "drawer":
        d = w.cfg["demo"]; pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat; path = [np.array(p, float) for p in d["guide_path"]]; path[-1][2] = T.PROUD
        return [[shift(pick, .08 * up), pick], [shift(hand(at(path[0])), .05 * up), *[hand(at(p + (q - p) * u)) for p, q in zip(path, path[1:]) for u in (0, .33, .66, 1)]]]


class Both(F.Bench):
    def __init__(self, key, source, reference):
        super().__init__(key, source, reference); self.how = key.partition(":")[2]; import mujoco; self.d.qpos[:] = self.rest; mujoco.mj_forward(self.m, self.d); self.carry = self.key in CARRIED; self.paths = None if self.carry else legs(self.key, self.how, self.w); self.arm = Arm()

    def far(self, x):
        """What the arm cannot do, 0 when it carries the whole task."""
        stand = x[9:12]; gap = clear(stand); paths = self.paths
        if self.carry:
            (x0, x1), (y0, y1) = TABLE; u, v = x[12:14]; off = max(x0 + .04 - u, u - x1 + .04, y0 + .04 - v, v - y1 + .04, .165 - math.hypot(u, v))
            if off > 0: return 60 + 100 * off
            paths = carried(self, x[12:])
        elif self.key == "shock-absorber":
            import mujoco; mujoco.mj_resetData(self.m, self.d); self.d.qpos[:] = self.rest; mujoco.mj_forward(self.m, self.d)          # the spring back where it lies
            if abs(x[12]) > .7: return 60 + abs(x[12])
            paths = [T.spring_path(self.w, self.how, lag=x[12])]
        if gap < .10: return 60 + 100 * (.10 - gap)
        G = np.linalg.inv(self.start(x[:9])); self.arm.ready(stand)
        if self.key in T.WHEELS:         # as many strokes as it takes, but each at least one lobe
            apart = T.WHEELS[self.key][4]; n = max(self.arm.follow([f @ G for f in p])[0] for p in self.paths) - 2; span = max(0, n) * STEP
            return 50 - 10 * span / apart if span < apart else 3.0 * max(0, math.ceil(2 * math.pi / (apart * math.floor(span / apart + 1e-6))) - 3)
        paths = [dense(p) for p in paths]; got = [self.arm.follow([f @ G for f in p])[0] / len(p) for p in paths]; return 50 * (1 - np.mean(got)) + 8 if min(got) < 1 else 8 * (1 - max(0, self.arm.room))

    def both(self, x):
        f = self.far(x); return 100 + f if f >= 10 else self.trial(x[:9]) + f


def fist(a):
    """For what is pushed with the shut hand: heading, lean and parking place that let the arm make the whole push. Reach only."""
    key, seed, seconds, source, reference = a; rng = np.random.default_rng(seed); sh = F.Shape(); arm = Arm(); t = time.time(); name, task = T.TASKS[key]; box = []
    class Ready(Exception): pass
    keep = T.SoftHand.compile
    def stop(w): keep(w); box.append(w); raise Ready
    T.SoftHand.compile = stop
    try: task(source, min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size))
    except Ready: pass
    finally: T.SoftHand.compile = keep
    w = box[0]; good = []
    while key == "button-cover" and time.time() - t < seconds:          # two moves from one place: the cover swung up in a plain pinch, then the push
        if len(good) > 5 and rng.random() < .7: x = good[rng.integers(0, min(12, len(good)))][1] + rng.normal(size=7) * [0, .04, .08, 0, .03, .03, .15]
        else: x = np.r_[rng.choice([-1, 1]), rng.uniform(.15, .6), rng.uniform(.2, .8), rng.integers(len(PRESS)), stands(rng, 1)[0]]
        if clear(x[4:]) < .10 or not .1 < x[1] < .7: continue
        arm.ready(x[4:]); G = np.linalg.inv(sh.hold(sh.close_to(.056), x[1])); L = [T.lid(w, "back" if x[0] < 0 else None, a, x[2] * a) for a in np.linspace(0, math.radians(100), 14)]; back = L[-1]; L = [shift(L[0], w.cell[:3, 2] * .08), *L, *[back @ mat((0, 0, -h)) for h in (.03, .06, .08)]]
        n, q = arm.follow([f @ G for f in L]); got = n / len(L); room = 0
        if got == 1: G = np.linalg.inv(sh.hold(T.FIST, 0)); P = [T.press(w, *PRESS[int(x[3])], h) for h in (.09, .04, .003, -.006)]; n, r = arm.follow([f @ G for f in P]); got += n / len(P); room = 0 if r is None else min(.3, *np.minimum(q - arm.lo, arm.hi - q), *np.minimum(r - arm.lo, arm.hi - r))
        good.append((got + room, x)); good = sorted(good, key=lambda g: -g[0])[:40]
    while key != "button-cover" and time.time() - t < seconds:
        if len(good) > 5 and rng.random() < .6: x = good[rng.integers(0, min(12, len(good)))][1] + rng.normal(size=5) * [.15, .1, .03, .03, .15]
        else: x = np.r_[rng.uniform(-math.pi, math.pi), rng.uniform(-.6, 1.2), stands(rng, 1)[0]]
        if clear(x[2:]) < .10: continue
        G = np.linalg.inv(sh.hold(T.FIST, x[1])); arm.ready(x[2:]); L = T.pushes(w, key, x[0]); n, q = arm.follow([f @ G for f in L]); room = 0 if n < len(L) else float(np.minimum(q - arm.lo, arm.hi - q).min()); good.append((n / len(L) + min(room, .3), x)); good = sorted(good, key=lambda g: -g[0])[:40]
    return good[:3]


_b = {}


def work(a):
    key, xs, source, reference, quick = a
    if key not in _b: _b[key] = Both(key, source, reference)
    return [_b[key].far(x) if quick else _b[key].both(x) for x in xs]


START = np.r_[F.START, 0, 0, 0, 0, 0, 0]; WIDE = np.r_[F.WIDE * [1, 1, 1, 1.6, 1.6, 2, 1, 1, 1], .06, .06, .35, .05, .05, .5]
CARRIED = ("key-lock", "drawer")


def stands(rng, n):
    """Parking places all round the table with the board within the right arm's reach."""
    far, side, yaw = rng.uniform(.30, .60, n), rng.uniform(-.55, .10, n), rng.uniform(-math.pi, math.pi, n); return np.c_[-(np.cos(yaw) * far - np.sin(yaw) * side), -(np.sin(yaw) * far + np.cos(yaw) * side), yaw]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("keys", nargs="+"); ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard"); ap.add_argument("--reference", type=Path, required=True); ap.add_argument("--seconds", type=float, default=60); ap.add_argument("--workers", type=int, default=14); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--fist", action="store_true"); ap.add_argument("--spread", type=Path)
    a = ap.parse_args()
    if a.fist:
        with ProcessPoolExecutor(a.workers) as pool:
            for key in a.keys:
                r = sorted((g for s in pool.map(fist, [(key, s, a.seconds, a.source, a.reference) for s in range(a.workers)]) for g in s), key=lambda g: -g[0]); print(key, "fist: carried", [round(g[0], 2) for g in r[:8]], np.round(r[0][1], 2), flush=True)
                book = json.loads(BOOK.read_text()) if BOOK.exists() else {}; book[f"{key}:fist"] = {"cost": round((2.3 if key == "button-cover" else 1.3) - r[0][0], 3), "x": np.round(r[0][1], 5).tolist(), "more": [np.round(g[1], 5).tolist() for g in r[1:16]]}; BOOK.write_text(json.dumps(book, indent=1))
        return
    rng = np.random.default_rng(a.seed); shape = F.Shape()
    with ProcessPoolExecutor(a.workers) as pool:
        def run(X, quick=False):
            k = 2 * a.workers; r = [v for g in pool.map(work, [(key, X[i::k], a.source, a.reference, quick) for i in range(k)]) for v in g]; out = np.empty(len(X)); out[np.concatenate([np.arange(len(X))[i::k] for i in range(k)])] = r; return out
        for key in a.keys:
            t = time.time(); mu = START.copy(); mu[6] = max(.02, shape.close_to(F.PARTS[key.split(":")[0]][1]) - .14); D = 15 if key.split(':')[0] in CARRIED else 13 if key.startswith('shock') else 12; WIDE_ = WIDE[:D]; mu = mu[:D]; X = np.empty((0, D)); c = np.empty(0); old = json.loads(BOOK.read_text()).get(key) if BOOK.exists() else None
            firm = json.loads(F.BOOK.read_text()).get(key.replace(':flip', ''), {}).get('x')
            if old: X = np.array([(v + [0] * 6)[:D] for v in (old['x'], *old.get('more', []))]); c = run(X, True)          # go on from what is known
            while time.time() - t < .35 * a.seconds:           # reach alone, from everywhere, then round the best
                N = 700; Z = mu + 1.4 * WIDE_ * rng.normal(size=(N, D)); Z[:, 9:12] = stands(rng, N)
                if firm: Z[:, :9] = np.array(firm) + .3 * WIDE_[:9] * rng.normal(size=(N, 9))          # the free hand's own grasp, known to hold
                if D == 13: Z[:, 12] = rng.uniform(-.7, .7, N)
                if D > 13: Z[:, 12:] = np.c_[rng.uniform(-.17, .17, N), rng.uniform(-.17, .26, N), rng.uniform(-math.pi, math.pi, N)]
                if len(X): i = rng.integers(0, min(60, len(X)), N // 2); Z[:N // 2] = X[i] + .35 * WIDE_ * rng.normal(size=(N // 2, D))
                X = np.r_[X, Z]; c = np.r_[c, run(Z, True)]; o = np.argsort(c)[:400]; X, c = X[o], c[o]
            print(f"{key}: reach {np.round(c[[0, 20, 100]], 1)} after {time.time() - t:.0f} s", flush=True); reach = c.copy(); c = run(X[:280]); X = X[:280]; n = 280
            while time.time() - t < .88 * a.seconds:           # physics: breed from the best thirty, each keeping its own neighbourhood
                o = np.argsort(c)[:30]; X, c = X[o], c[o]; Z = X[rng.integers(0, len(X), 168)] + rng.choice([.1, .25, .5], (168, 1)) * WIDE_ * rng.normal(size=(168, D)) ; X = np.r_[X, Z]; c = np.r_[c, run(Z)]; n += 168
            o = np.argsort(c)
            if a.spread:          # many that differ, for a full run of the task to choose from
                far = []
                for i in o:
                    if c[i] < 14 and all(np.linalg.norm((X[i] - X[j]) / WIDE_) > .8 for j in far): far.append(i)
                a.spread.write_text(json.dumps([np.round(X[i], 5).tolist() for i in far[:60]])); print(key, len(far), "that differ")
            o = o[:8]; J = np.concatenate([[X[k] + np.r_[F.WIDE * .1, .004, .004, .01, .002, .002, .02][:D] * rng.normal(size=D) for _ in range(12)] for k in o]); q = run(J).reshape(len(o), 12); k = int(np.argmin(q.mean(1))); x = X[o[k]]
            print(f"{key:20} {n} trials, best {c[o[0]]:.2f}, cost {q[k].mean():.2f}, held in {np.sum(q[k] < 30)} of 12, x {np.round(x, 3).tolist()}", flush=True); book = json.loads(BOOK.read_text()) if BOOK.exists() else {}
            if key not in book or q[k].mean() < book[key]["cost"]: book[key] = {"cost": round(float(q[k].mean()), 3), "x": np.round(x, 5).tolist(), "more": [np.round(X[i], 5).tolist() for i in o if i != o[k]]}; BOOK.write_text(json.dumps(book, indent=1))


if __name__ == "__main__":
    main()
