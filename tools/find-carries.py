#!/usr/bin/env python3
"""For the Alter-Ego and parts it carries to the board: first many firm grasps that differ, then the parking place, the part's spot on
the table and the grasp with which the arm can do the whole task.

  python3 tools/find-carries.py library key-lock|drawer LIBRARY.json --reference FR3_RECORDINGS [--seconds 60] [--workers 16]
  python3 tools/find-carries.py settle key-lock|drawer LIBRARY.json --reference FR3_RECORDINGS
  python3 tools/find-carries.py plan key-lock|drawer LIBRARY.json PLANS.json --reference FR3_RECORDINGS
  python3 tools/find-carries.py refine key-lock|drawer PLANS.json REFINED.json --reference FR3_RECORDINGS
  python3 tools/find-carries.py chain key-lock LIBRARY.json PLANS.json --reference FR3_RECORDINGS
  python3 tools/find-carries.py onward key-lock LIBRARY.json PLANS.json --reference FR3_RECORDINGS

The first step is physics with the hand alone, the second with the arm, to see how each part really settles in the hand; the third is reach only (chain: with the key taken again on the way); refine and onward play the plans in full and correct them, onward choosing each new hold by trial; the plans are then tried in full by tools/alterego_tasks.py.
"""
import argparse, json, math, os, time
os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
from pathlib import Path
import numpy as np
F = import_module("find-grasps"); P = import_module("find-stands")
import softhand_tasks as T
from anymal_world import mat, shift
from alterego_world import Arm, BOARD, TABLE, clear
from so101_world import R

UP = np.array([0, 0, 1.0]); FULL = math.radians(96); STEP = math.radians(8)
LEANT = np.array([.015, .017, -.013, 1.05, .34, -.35, .37, .37, .92])          # another firm way to hold the key, the hand leaning back
_b = {}


def bench(key, source, reference):
    if key not in _b: _b[key] = F.Bench(key + ":flip" if key == "key-lock" else key, source, reference); _b[key].arm = Arm(); _b[key].arm.WANT = .22
    return _b[key]


def collect(a):
    """Firm grasps, the best for each way of tilting the hand."""
    key, seed, seconds, source, reference = a; b = bench(key, source, reference); rng = np.random.default_rng(seed); t = time.time(); best = {}; x0 = np.array(json.loads(F.BOOK.read_text())[key]["x"]); n = 0
    cell = lambda x: tuple(np.round(x[3:6] / .2).astype(int))
    while time.time() - t < .6 * seconds:
        if best and rng.random() < .85: v = list(best.values()); x = v[rng.integers(len(v))][1] + F.WIDE * rng.normal(size=9) * rng.choice([.15, .4, .8])
        else: x = (x0 if key == "drawer" or rng.random() < .5 else LEANT) + F.WIDE * rng.normal(size=9) * .5
        c = b.trial(x); n += 1
        if c < 22 and (cell(x) not in best or c < best[cell(x)][0]): best[cell(x)] = c, x, b.lies.copy()
    out = []
    for c, x, lies in sorted(best.values(), key=lambda g: g[0]):          # and it has to forgive small errors
        if time.time() - t > seconds: break
        q = []; same = True
        for _ in range(4):
            q.append(b.trial(x + F.WIDE * .06 * rng.normal(size=9))); same &= q[-1] < 29 and np.linalg.norm(R.from_matrix(b.lies[:3, :3].T @ lies[:3, :3]).as_rotvec()) < .12
        if same: out.append((float(np.mean([c, *q])), x.tolist(), lies.tolist()))
    return n, out


class Reach:
    def __init__(self, key, source, reference, library):
        self.b = b = bench(key, source, reference); self.key, self.arm, self.w = key, b.arm, b.w; self.I = np.linalg.inv(b.lie); self.G = [np.linalg.inv(b.start(np.array(x))) for _, x, _ in library]; self.held = [[np.linalg.inv(np.array(L)), np.linalg.inv(np.array(L) @ mat(r=R.from_euler("z", -math.pi)))] for *_, L in library]; p = b.aim[:3, 3]; self.aims = [b.aim, mat(p) @ mat(r=R.from_euler("z", math.pi)) @ mat(-p) @ b.aim]; self.fist = {}

    def palm(self, M, g, f): return M @ self.I @ self.aims[f] @ self.G[g]

    def carry(self, M, g, f):
        """The palm that puts the part at M, given how the part sits in that grasp."""
        return M @ self.held[g][f]

    def go(self, frames, seed=None):
        """Share of the way the arm can go, its room, and the joints there."""
        L = P.dense(frames); n, q = self.arm.follow(L, seed); return n / len(L), self.arm.room, q

    def lock(self, h, a=0.0): return self.w.cell @ mat((0, 0, self.w.cfg["objects"]["parts"]["body"]["height"] + h), R.from_euler("z", a))

    def key_lock(self, s):
        """Put the key in and turn it as far as the arm goes; the rest is pushed with the fist, which need not turn. Returns score and that angle."""
        self.arm.ready(s["stand"]); H = lambda h, a: self.carry(self.lock(h, a), *s["A"]); n, room, q = self.go([H(h, 0) for h in (.09, .045, 0, -.0106)])
        if n < 1: return n, 0.0
        a1, r1 = 0.0, room
        while a1 < FULL - 1e-6:
            m, r, k = self.go([H(-.0106, a1), H(-.0106, min(FULL, a1 + STEP))], q)
            if m < 1 or r < .12: break
            a1, q, r1 = min(FULL, a1 + STEP), k, min(r1, r)
        m, _, _ = self.go([H(-.0106, a1), shift(H(-.0106, a1), .05 * UP)], q); return 1 + 2 * a1 / FULL + .3 * m + (a1 >= FULL - 1e-6) * (m == 1) * (.5 + r1), a1

    def drawer(self, s):
        """Into its housing, out again, and the push."""
        w = self.w; self.arm.ready(s["stand"]); d = w.cfg["demo"]; pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat; path = [np.array(p, float) for p in d["guide_path"]]; path[-1][2] = T.PROUD
        H = lambda t: self.carry(at(t), *s["A"]); L = [shift(H(path[0]), .07 * UP), *[H(p + (q - p) * u) for p, q in zip(path, path[1:]) for u in (0, .33, .66, 1)]]; n, room, q = self.go([*L, shift(L[-1], .06 * UP)])
        if n < 1: return n, 0.0
        yaw, lean = s["push"]; G = np.linalg.inv(self.b.shape.hold(T.FIST, lean)); m, r2, _ = self.go([w.face([.0085, .001, T.FACE + h], yaw) @ G for h in (.09, .04, .003, -.0015)]); return 1 + m + (m == 1) * (1 + min(room, r2)), 0.0

    def pick(self, s):
        """Whether the part can be fetched from its spot on the table."""
        (x0, x1), (y0, y1) = TABLE; u, v, t = s["lie"]; off = max(x0 + .04 - u, u - x1 + .04, y0 + .04 - v, v - y1 + .04, (.165 if self.key == "key-lock" else .18) - math.hypot(u, v))
        if off > 0: return -off
        self.arm.ready(s["stand"]); L = self.b.lie; K = self.palm(mat((*(BOARD[:2] + (u, v)), L[2, 3]), R.from_euler("z", t) * R.from_matrix(L[:3, :3])), *s["A"]); n, room, _ = self.go([shift(K, h * UP) for h in (.08, .04, 0, .04, .10)]); return n + (n == 1) * room


def search(a):
    key, seed, seconds, source, reference, library = a; r = Reach(key, source, reference, library); rng = np.random.default_rng(seed); t = time.time(); good = []; done = []; N = len(library); W = lambda: [int(rng.integers(N)), int(rng.integers(2)) if key == "key-lock" else 0]
    score = r.key_lock if key == "key-lock" else r.drawer; top = 3.0 if key == "drawer" else 2.9; n = 0
    fresh = lambda: dict(stand=P.stands(rng, 1)[0].tolist(), A=W(), push=[rng.uniform(-math.pi, math.pi), rng.uniform(-.4, 1.0)], side=int(rng.choice([-1, 1])))
    while time.time() - t < seconds:
        if len(good) > 10 and rng.random() < .8:
            s = json.loads(json.dumps(good[rng.integers(min(25, len(good)))][1])); c = rng.random()
            if c < .6: s["stand"] = (np.array(s["stand"]) + rng.normal(size=3) * [.03, .03, .15]).tolist()
            if c > .45: s["A"] = W()
            if rng.random() < .5: s["push"] = (np.array(s["push"]) + rng.normal(size=2) * [.5, .2]).tolist()
        else: s = fresh()
        if clear(s["stand"]) < .10: continue
        v, a1 = score(s); s["turn"] = a1; n += 1; good = sorted([*good, (v, s)], key=lambda g: -g[0])[:60]
        if v > top:          # now the spot on the table
            best = (-1, None)
            for i in range(70):
                l = [rng.uniform(-.17, .17), rng.uniform(-.17, .26), rng.uniform(-math.pi, math.pi)] if i < 45 or best[1] is None else (np.array(best[1]) + rng.normal(size=3) * [.03, .03, .4]).tolist(); s["lie"] = l; p = r.pick(s); best = max(best, (p, l), key=lambda z: z[0])
                if p > 1.95: break
            if best[0] > 1.2: s["lie"] = best[1]; done.append((v + best[0], s))
    return n, good[0][0], sorted(done, key=lambda g: -g[0])[:12]


def chain(a):
    """The parking place from which a few holds, one after the other, put the key in and make its whole turn."""
    key, seed, seconds, source, reference, library = a; r = Reach(key, source, reference, library); r.arm.WANT = .15; rng = np.random.default_rng(seed); t = time.time(); good = []; done = []; n = 0; kinds = []
    for g in rng.permutation(len(library)):          # holds that differ by 12 deg
        M = np.linalg.inv(r.held[g][0])[:3, :3]
        if all(np.linalg.norm(R.from_matrix(M.T @ N).as_rotvec()) > .21 for _, N in kinds): kinds.append((int(g), M))
    def reach(g, f, a0, q=None):
        """How far the hold can turn the key from a0, with the hand drawn back at either end."""
        H = lambda h, a: r.carry(r.lock(h, a), g, f); lift = lambda a: shift(H(-.0106, a), .05 * UP); room = 1.0
        if q is None:
            m, room, q = r.go([lift(a0), H(-.0106, a0)])
            if m < 1: return a0, 0.0
        x = a0
        while x < FULL - 1e-6:
            m, k, z = r.go([H(-.0106, x), H(-.0106, min(FULL, x + STEP))], q)
            if m < 1 or k < .3: break
            x, q, room = min(FULL, x + STEP), z, min(room, k)
        return x, room
    def score(st):
        r.arm.ready(st); first = None
        for g, _ in kinds:
            for f in (0, 1):
                m, room, q = r.go([r.carry(r.lock(h), g, f) for h in (.09, .045, 0, -.0106)])
                if m < 1 or room < .3: continue
                x, k = reach(g, f, 0.0, q)
                if x >= rad12 and (first is None or (x, k) > first[:2]): first = x, min(room, k), g, f
        if not first: return 0, None
        x = first[0]; more = []; room = first[1]
        while x < FULL - 1e-6 and len(more) < 3:
            c = max(((*reach(g, f, x), g, f) for g, _ in kinds for f in (0, 1)), key=lambda c: (c[0] + .1 * c[1]))
            if c[0] < x + rad12: break
            x = c[0]; room = min(room, c[1]); more.append(dict(grasp=library[c[2]][1], held=r.held[c[2]][c[3]].tolist(), to=x))
        return x / FULL - .06 * len(more) + .2 * room, dict(stand=np.array(st).tolist(), A=[first[2], first[3]], grasp=library[first[2]][1], turn=first[0], more=more, end=x)
    rad12 = math.radians(12); known = [(-.43, .33, .17), (-.42, .19, .11), (.44, -.22, -2.96), (.54, -.14, -2.62)]
    while time.time() - t < seconds:
        st = np.array(known[rng.integers(4)]) + rng.normal(size=3) * [.03, .03, .12] if len(good) < 3 or rng.random() < .25 else np.array(good[rng.integers(min(5, len(good)))][1]["stand"]) + rng.normal(size=3) * [.03, .03, .12]
        if clear(st) < .10: continue
        v, s = score(st); n += 1
        if s: good = sorted([*good, (v, s)], key=lambda g: -g[0])[:20]
        if s and s["end"] >= math.radians(60):
            best = (-1, None)
            for i in range(70):
                l = [rng.uniform(-.17, .17), rng.uniform(-.17, .26), rng.uniform(-math.pi, math.pi)] if i < 45 or best[1] is None else (np.array(best[1]) + rng.normal(size=3) * [.03, .03, .4]).tolist(); s["lie"] = l; p = r.pick(s); best = max(best, (p, l), key=lambda z: z[0])
                if p > 1.95: break
            s["fetch"] = best[0]
            if best[0] > 1.2: s["lie"] = best[1]; done.append((v + best[0], s))
    if seed % 4 == 0 and good: v, s = good[0]; print("  best", round(v, 2), np.round(s["stand"], 2), "holds end at", [round(math.degrees(e)) for e in (s["turn"], *(m["to"] for m in s["more"]))], "first hold", s["A"], "fetch", round(s.get("fetch", 0), 2), flush=True)
    return n, good[0][0] if good else 0, sorted(done, key=lambda g: -g[0])[:4]


def forked(w, options, run, score, wide=4):
    """Try each option from the very state the simulation is in, each in a copy of this process; the scores."""
    out = [-9.0] * len(options); todo = list(range(len(options))); live = {}
    while todo or live:
        while todo and len(live) < wide:
            i = todo.pop(0); a, b = os.pipe(); pid = os.fork()
            if pid == 0:
                try: run(w, options[i]); v = float(score(w))
                except Exception: v = -9.0
                os.write(b, repr(v).encode()); os._exit(0)
            os.close(b); live[pid] = i, a
        pid, _ = os.wait()
        if pid in live: i, a = live.pop(pid); out[i] = float(os.read(a, 64) or b"-9"); os.close(a)
    return out


def onward(a):
    """Play a plan as far as the first turn, then find by trial how to let go and take the key again until it has gone all the way."""
    import alterego_tasks as E, so101_world as W
    key, seed, seconds, source, reference, library, s = a; r = Reach(key, source, reference, library); r.arm.WANT = .1; t = time.time(); name, task = E.TASKS[key]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size); box = []; steps = []; tale = []; pairs = [(g, f) for g in range(len(library)) for f in (0, 1)]
    init = W.World.__init__
    def note(w, *x, **y): box.append(w); init(w, *x, **y)
    W.World.__init__ = note
    def askew(w): K = np.linalg.inv(w.cell) @ w.T("key"); return math.degrees(math.acos(min(1, K[2, 2]))), 1000 * abs(K[2, 3] - r.w.cfg["objects"]["parts"]["body"]["height"] + .0106)
    def loose(w): tilt, up = askew(w); return -tilt / 4 - up / 4 + math.degrees(w.angle("barrel")) / 10
    def turned(w): tilt, up = askew(w); return math.degrees(w.angle("barrel")) - (up > 12) * 30
    def holds(w):
        K = w.T("key"); now = w.angle("barrel"); base = w.cell[:3, 3]; r.arm.ready(s["stand"]); found = []; q0 = w.d.qpos[:6].copy()
        for g, f in pairs:
            T = K @ r.held[g][f]; qs = []
            for sd in (q0, *r.arm.seeds[:7]):
                q = r.arm.solve(r.arm.base @ T, sd, 40)
                if q is not None and r.arm.low_() > .045 and not any(np.abs(q - o).max() < .05 for o in qs): qs.append(q)
            for q in qs:
                x, z = 0.0, q
                while x < FULL + .05 - now:
                    k = r.arm.solve(r.arm.base @ E.A.turned(T, w.cell[:3, 2], x + .07, base), z, 12)
                    if k is None or np.abs(k - z).max() > .4 or r.arm.low_() < .045 or min((k - r.arm.lo).min(), (r.arm.hi - k).min()) < .02: break
                    x += .07; z = k
                if x > .17: found.append((x, g, f, T, q))
        found.sort(key=lambda c: -c[0]); out = []; many = {}
        for x, g, f, T, q in found:
            if len(out) >= 16 or time.time() - t > seconds: break
            if many.get(g, 0) >= 2: continue
            for e in E.BACK[:13]:          # a way in, along which the arm follows
                P = T @ grip(library[g][1]); b = np.array(e) * .07; z = q; ok = True
                for u in np.linspace(0, 1, 6)[1:]:
                    z2 = r.arm.solve(r.arm.base @ P @ mat(b * u) @ np.linalg.inv(grip(library[g][1])), z, 12); ok = z2 is not None and np.abs(z2 - z).max() < .5
                    if not ok: break
                    z = z2
                if ok: out.append(dict(grasp=library[g][1], at=T.tolist(), back=b.tolist(), q=z.tolist(), turn=x)); many[g] = many.get(g, 0) + 1; break
        return out
    shape = {}
    def grip(x):
        k = tuple(x)
        if k not in shape: shape[k] = box[-1].shape.grasp(np.array(x), .007)
        return shape[k]
    def go(w):
        tale.append(f"in, {math.degrees(w.angle('barrel')):.0f} deg")
        while time.time() - t < seconds:
            L = [dict(open=o, back=(np.array(e) * .08).tolist()) for o in (max(0, w.WAIT), w.WAIT * .6, w.WAIT * .3, 0) for e in E.BACK[:7]]; v = forked(w, L, E.regrasp, loose); k = int(np.argmax(v))
            if v[k] < -8.9: tale.append("cannot let go"); return
            steps.append(L[k]); yield L[k]; tale.append("let go, askew %.0f deg up %.0f mm" % askew(w))
            if math.degrees(w.angle("barrel")) > 86: return
            H = holds(w); was = math.degrees(w.angle("barrel"))
            if not H: tale.append("no hold in reach"); return
            v = forked(w, H, E.regrasp, turned); k = int(np.argmax(v)); tale.append(f"{len(H)} holds, best to {v[k]:.0f}")
            if v[k] < was + 4: return
            steps.append(H[k]); yield H[k]
    E.NEXT = go; E.CANDS[:] = [s]; E.MORE[key] = 0
    try: task(source, file)
    except RuntimeError as e: tale.append(str(e)[:60])
    w = box[-1]; return math.degrees(w.angle("barrel")), dict(s, more=steps), tale


def settle(a):
    """Fetch the part with the whole arm from two places and note how it then sits in the hand; None if that is not the same twice."""
    import alterego_tasks as E
    key, g, seconds, source, reference, library = a; r = Reach(key, source, reference, library); rng = np.random.default_rng(g); t = time.time(); box = []; seen = []; f0 = E.take
    class Stop(RuntimeError): pass
    def take(w, *k): f0(w, *k); box.append(w.lies); raise Stop
    E.take = take; name, task = E.TASKS[key]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size)
    while time.time() - t < seconds and len(seen) < 2:
        s = dict(stand=P.stands(rng, 1)[0].tolist(), A=[g, 0], lie=[rng.uniform(-.17, .17), rng.uniform(-.17, .26), rng.uniform(-math.pi, math.pi)], grasp=library[g][1], push=[0, 0], side=1, turn=0)
        if clear(s["stand"]) < .10 or r.pick(s) < 1.3: continue
        E.CANDS[:] = [s]; E.MORE[key] = 0; box.clear()
        try: task(source, file)
        except RuntimeError: pass
        if box: seen.append(box[0])
    if len(seen) < 2: return None
    D = np.linalg.inv(seen[0]) @ seen[1]; return seen[0].tolist() if np.linalg.norm(D[:3, 3]) < .004 and np.linalg.norm(R.from_matrix(D[:3, :3]).as_rotvec()) < .07 else None


def refine(a):
    """Run a plan in full, see how the part really sat in the hand, shift the robot a little to suit, and run again. Returns the best run."""
    import alterego_tasks as E, so101_world as W
    key, seed, seconds, source, reference, s = a; rng = np.random.default_rng(seed); t = time.time(); name, task = E.TASKS[key]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size); box = []; init = W.World.__init__
    def note(w, *x, **y): box.append(w); init(w, *x, **y)
    W.World.__init__ = note; best = (-1, None, ""); told = []
    while time.time() - t < seconds:
        E.CANDS[:] = [s]; E.MORE[key] = 0; box.clear(); how = "done"; s["more"] = []
        try: task(source, file)
        except RuntimeError as e: how = str(e)[:70]
        w = box[-1]; got = math.degrees(w.angle("barrel")) if key == "key-lock" else -1000 * np.linalg.norm((np.linalg.inv(w.cell) @ w.T(w.part) @ np.linalg.inv(w.seat))[:3, 3]); told.append(round(got)); best = max(best, (got, s, how), key=lambda b: b[0])
        if how == "done" and got > (86 if key == "key-lock" else -1.5) or not hasattr(w, "lies"): break
        L = w.lies @ mat(r=R.from_euler("z", math.pi * s["A"][1])); r = Reach(key, source, reference, [(0, s["grasp"], L.tolist())]); g = [0, s["A"][1]]; top = None; T0 = time.time(); score = r.key_lock if key == "key-lock" else r.drawer
        while time.time() - T0 < 7:
            c = json.loads(json.dumps(top[1] if top else dict(s, A=g))); k = rng.choice([.3, 1, 2])
            if top: c["stand"] = (np.array(c["stand"]) + k * rng.normal(size=3) * [.015, .015, .07]).tolist(); c["push"] = (np.array(c["push"]) + k * rng.normal(size=2) * [.3, .12]).tolist(); c["lie"] = (np.array(c["lie"]) + k * rng.normal(size=3) * [.01, .01, .1]).tolist()
            if clear(c["stand"]) < .10: continue
            v, a1 = score(c); v += .5 * min(1.5, r.pick(c)); c["turn"] = a1
            if top is None or v > top[0]: top = v, c
        s = top[1]
    return best, told


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("what", choices=("library", "settle", "plan", "chain", "refine", "onward")); ap.add_argument("key", choices=("key-lock", "drawer")); ap.add_argument("library", type=Path); ap.add_argument("plans", type=Path, nargs="?"); ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard"); ap.add_argument("--reference", type=Path, required=True); ap.add_argument("--seconds", type=float, default=60); ap.add_argument("--workers", type=int, default=16); ap.add_argument("--seed", type=int, default=0); a = ap.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        if a.what == "library":
            r = list(pool.map(collect, [(a.key, a.seed + s, a.seconds, a.source, a.reference) for s in range(a.workers)])); best = {}
            for _, out in r:
                for c, x, l in out:
                    k = tuple(np.round(np.array(x[3:6]) / .2).astype(int))
                    if k not in best or c < best[k][0]: best[k] = c, x, l
            L = sorted(best.values()); a.library.write_text(json.dumps(L)); X = np.array([x for _, x, _ in L]); print(a.key, sum(n for n, _ in r), "trials,", len(L), "firm grasps")
        elif a.what == "settle":
            L = json.loads(a.library.read_text()); r = list(pool.map(settle, [(a.key, g, a.seconds, a.source, a.reference, L) for g in range(len(L))], chunksize=1)); keep = [(c, x, l) for (c, x, _), l in zip(L, r) if l]; a.library.write_text(json.dumps(keep)); print(a.key, len(keep), "of", len(L), "sit the same every time")
        elif a.what == "refine":          # LIBRARY.json is then the plans, PLANS.json the refined ones
            L = json.loads(a.library.read_text()); r = list(pool.map(refine, [(a.key, a.seed + i, a.seconds, a.source, a.reference, s) for i, s in enumerate(L)], chunksize=1)); r.sort(key=lambda b: -b[0][0]); a.plans.write_text(json.dumps([b[1] for b, _ in r]))
            for (got, _, how), told in r: print(round(got, 1), how, told)
        elif a.what == "onward":          # PLANS.json is read and written again with the steps found
            L = json.loads(a.library.read_text()); C = json.loads(a.plans.read_text()); r = sorted(pool.map(onward, [(a.key, i, a.seconds, a.source, a.reference, L, s) for i, s in enumerate(C)], chunksize=1), key=lambda b: -b[0]); a.plans.write_text(json.dumps([s for _, s, _ in r]))
            for v, _, tale in r: print(round(v, 1), "|", "; ".join(tale))
        else:
            L = json.loads(a.library.read_text()); r = list(pool.map(chain if a.what == "chain" else search, [(a.key, a.seed + s, a.seconds, a.source, a.reference, L) for s in range(a.workers)])); D = sorted((g for _, _, d in r for g in d), key=lambda g: -g[0]); print(a.key, sum(n for n, *_ in r), "tried, best", sorted((round(v, 2) for _, v, _ in r), reverse=True)[:6], "|", len(D), "plans")
            a.plans.write_text(json.dumps([dict(s, score=v, grasp=L[s["A"][0]][1]) for v, s in D[:60]]))
            for v, s in D[:4]: print(round(v, 2), "stand", np.round(s["stand"], 2), "turn", round(math.degrees(s["turn"])), s["A"], "lie", np.round(s["lie"], 2), "then to", [round(math.degrees(m["to"])) for m in s.get("more", [])])


if __name__ == "__main__":
    main()
