#!/usr/bin/env python3
"""How the Macao hand best pushes with its thumb: the heading of the hand, and where on the part the thumb goes.

  python3 tools/find-pushes.py valve|breaker|high-valve ... --reference FR3_RECORDINGS [--seconds 50] [--workers 5]

Every idea is played in full; the plan that finishes with the least force, overlap and knocking about goes to tools/macao_grasps.json.
"""
import argparse, json, math, os, time
os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import mujoco, numpy as np
import macao_tasks as T, so101_world as W
from macao_world import BOOK

# name: middle, spread, lowest, highest
RANGE = {
    "valve": dict(yaw=(-3.1, 3.1), r=(.07, .10), low=(-.004, .016), off=(.012, .026), **{"with": (0, 1)}),
    "breaker": dict(yaw=(-3.1, 3.1), off=(.006, .024), high=(-.004, .022), over=(0, 14)),
    "high-valve": dict(yaw=(-3.1, 3.1), r=(.044, .060), low=(-.004, .014), over=(-4, 16), loop=(0, 5), **{"with": (0, 0)}),
}
JOINT = {"valve": ("ball_valve_lever", -math.pi / 2), "breaker": ("circuit_breaker_toggle", math.pi / 3), "high-valve": ("gate_valve_wheel", 2 * math.pi)}


def search(a):
    key, seed, seconds, source, reference = a; rng = np.random.default_rng(seed); t = time.time(); name, run = T.TASKS[key]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size); box = []; init = W.World.__init__; G = RANGE[key]; done = []; n = 0
    def note(w, *x, **y): box.append(w); init(w, *x, **y)
    W.World.__init__ = note; bad = []; step = T.Macao.step
    def watch(w, n=1):
        step(w, n); d, m = w.d, w.m; f = np.zeros(6)
        for i in range(d.ncon):
            g = d.contact[i].geom; k = [int(m.geom_contype[x]) & 15 for x in g]
            if W.ROBOT in k and W.FIXED in k: mujoco.mj_contactForce(m, d, i, f); bad.append(abs(f[0]))
            elif W.ROBOT in k and k[0] != k[1]: deep[0] = max(deep[0], -d.contact[i].dist)
    T.Macao.step = watch; deep = [0.0]
    while time.time() - t < seconds:
        x = {k: float(rng.uniform(*v)) for k, v in G.items()} if len(done) < 6 or rng.random() < .25 else {k: float(np.clip(done[int(rng.integers(min(3, len(done))))][1][k] + .12 * (v[1] - v[0]) * rng.normal(), *v)) for k, v in G.items()}
        if "loop" in x: x["loop"] = round(x["loop"])
        T.CANDS[key] = x; box.clear(); bad.clear(); deep[0] = 0.0; n += 1; why = ""
        try: run(source, file)
        except RuntimeError as e: why = str(e)[:70]
        w = box[-1]; j, goal = JOINT[key]
        if not w.log: continue
        at = w.angle(j); c = 10 * abs(at - goal) + 100 * bool(why) + float(np.percentile([l["touch"] for l in w.log], 98)) / 20 + sum(bad) / 200 + 1500 * max(0, deep[0] - .0005) + len(w.log) / 1000
        done = sorted([*done, (c, x, round(math.degrees(at), 1), round(sum(bad)), round(1000 * deep[0], 2), round(max(l["touch"] for l in w.log)), len(w.log) / 50, why)], key=lambda q: q[0])
    return n, done[:3]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("keys", nargs="+", choices=list(RANGE)); ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard"); ap.add_argument("--reference", type=Path, required=True); ap.add_argument("--seconds", type=float, default=50); ap.add_argument("--workers", type=int, default=5); a = ap.parse_args()
    with ProcessPoolExecutor(a.workers * len(a.keys)) as pool:
        jobs = {k: [pool.submit(search, (k, i, a.seconds, a.source, a.reference)) for i in range(a.workers)] for k in a.keys}
        for k, J in jobs.items():
            r = [j.result() for j in J]; D = sorted((d for _, L in r for d in L), key=lambda d: d[0]); print(k, sum(n for n, _ in r), "played")
            for c, x, at, *more in D[:4]: print("  ", round(c, 2), f"{at} deg | N s on the fixed, mm overlap, peak N, s:", more, {q: round(v, 3) for q, v in x.items()})
            if D and D[0][0] < 10: book = json.loads(BOOK.read_text()) if BOOK.exists() else {}; book[k] = {q: round(v, 5) for q, v in D[0][1].items()}; BOOK.write_text(json.dumps(book, indent=1))


if __name__ == "__main__":
    main()
