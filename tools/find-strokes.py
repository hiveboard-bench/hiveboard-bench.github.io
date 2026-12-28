#!/usr/bin/env python3
"""For the parts wound by drawing the open hand along them: how to hold the hand and how hard to press (and where the Alter-Ego parks).

  python3 tools/find-strokes.py thread-m8|thread-m30|lamp|peg-insertion PLANS.json --reference FR3_RECORDINGS [--seconds 50] [--workers 16] [--robot softhand]

First reach only, then the same process plays its best ideas in full and works on from what turned the part the most.
"""
import argparse, json, math, os, time
os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor
from importlib import import_module
from pathlib import Path
import numpy as np
P = import_module("find-stands")
import alterego_tasks as E, softhand_tasks as S, so101_world as W
from alterego_world import Arm, clear
from anymal_world import R, mat

TRY = 5          # strokes when trying
SHAPE = dict(yaw=.12, dip=.1, roll=.1, press=.0012, skin=.0015, jaw=.05, pace=.15, up=.0015, lean=.004, rise=.0015)


def idea(rng, key):
    x = dict(stand=P.stands(rng, 1)[0].tolist(), yaw=rng.uniform(-math.pi, math.pi), dip=rng.uniform(0, .6), roll=rng.uniform(-.35, .35), press=rng.uniform(.001, .006), skin=rng.uniform(.004, .012), jaw=rng.choice([0, .08, .15]), pace=rng.uniform(.5, 1.1), y=float(rng.choice([-.043, -.0215, 0])), **{"from": rng.uniform(.03, .09), "to": .175}, lean=rng.uniform(0, .015), up=rng.uniform(0, .006) if key != "lamp" else 0.0, out=0.0)
    if key != "lamp": x["dip"] = rng.uniform(-.1, .2); x["roll"] = rng.uniform(-.6, .6); x["y"] = -.043 if rng.random() < .8 else x["y"]
    if key == "peg-insertion": x["pace"] = rng.uniform(.15, .6)
    if key == "thread-m30" and rng.random() < .5: x["up"] += .009; x["out"] = .010          # by its upper rim, not its waist
    return x


def vary(x, rng, key, k=1.0):
    x = json.loads(json.dumps(x)); x["stand"] = (np.array(x["stand"]) + k * rng.normal(size=3) * [.03, .03, .12]).tolist()
    for n, s in SHAPE.items():
        if rng.random() < .5: x[n] = float(x.get(n, 0) + k * s * rng.normal())
    x["jaw"] = float(np.clip(x["jaw"], 0, .3)); x["rise"] = float(np.clip(x.get("rise", 0), 0, .005)); x["lean"] = float(np.clip(x.get("lean", 0), 0, .04)); x["dip"] = float(np.clip(x["dip"], -.1, .9)); x["pace"] = float(np.clip(x["pace"], .12, 1.4)); x["from"] = float(np.clip(x["from"] + k * .015 * rng.normal(), .02, .11)); x["to"] = float(np.clip(x["to"] + k * .006 * rng.normal(), .14, .185))
    if key == "lamp": x["up"] = 0.0
    if rng.random() < .1: x["y"] = float(rng.choice([-.043, -.0215, 0]))
    return x


EDGES = ([0, -.045, .03], [0, -.045, .165], [0, .025, .17], [0, 0, .18], [0, .03, .02], [0, -.045, .09])          # of the open hand, in the palm's frame


def low(x, z, edges=EDGES):
    """The lowest the open hand comes, m above the module's foot, with the part home."""
    L = [T @ np.r_[p, 1] for T in (S.rubbing(x, z, 0, x["from"]), S.rubbing(x, z, 0, x["to"])) for p in edges]; return min(p[2] for p in L) - .009


def search(a):
    key, seed, seconds, source, reference, start, _ = a; rng = np.random.default_rng(seed); t = time.time(); arm = Arm(); arm.WANT = .12; name, z, r, _ = E.ROLLED[key]; run = E.TASKS[key][1]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size); travel = W.THREADS.get(name, {"travel": .015 if key == "peg-insertion" else .024})["travel"]; box = []; init = W.World.__init__
    def note(w, *x, **y): box.append(w); init(w, *x, **y)
    W.World.__init__ = note; cell = None; deep = []; step = E.AlterEgo.step
    def watch(w, n=1):
        step(w, n)
        if hasattr(w, "began") and w.d.ncon: c = w.d.contact; g = w.m.geom_bodyid[c.geom[:w.d.ncon]]; k = (g == w.m.body(w.part).id).any(1) & (w.m.geom_contype[c.geom[:w.d.ncon]] & 1).any(1); deep.append(1000 * max(0, -c.dist[:w.d.ncon][k].min(initial=0)))
    E.AlterEgo.step = watch
    def reach(x):
        nonlocal cell
        if clear(x["stand"]) < .10: return -1
        l = low(x, z + x.get("up", 0) + x.get("rise", 0))
        if l < (.022 if key == "lamp" else .0155): return -1 + l
        arm.ready(x["stand"]); path = [cell @ S.rubbing(x, z + x.get('up', 0) + x.get('rise', 0) * (1 - h / travel) + h, r + x.get('out', 0), s, off) for h, s, off in ((travel, x["from"], .035), (travel, x["from"], 0), (travel, (x["from"] + x["to"]) / 2, 0), (travel, x["to"], 0), (travel, x["to"], .015), (travel / 2, x["to"], .015), (0, x["to"], .015), (0, x["to"], 0), (0, x["from"], 0))]
        path = P.dense(path); best = -1
        for sd in arm.seeds[:12]:
            q = arm.solve(arm.base @ path[0], sd, 40)
            if q is None or arm.low_() < .045: continue
            n, k, room = 1, q, 1.0
            for T in path[1:]:
                g = arm.solve(arm.base @ T, k, 12)
                if g is None or np.abs(g - k).max() > .5 or arm.low_() < .045: break
                k = g; n += 1; room = min(room, float(np.minimum(k - arm.lo, arm.hi - k).min()) / arm.WANT)
            v = n / len(path) + (n == len(path)) * min(1, room)
            if v > best: best = v; x["q"] = q.tolist()
            if best > 1.95: break
        return best
    def play(x):
        """How fast the part goes down over a few strokes, less for pressing hard; done to the end only later."""
        E.CANDS[:] = [x]; E.MORE[key] = 0; S.LIMIT = 40 if key == "thread-m8" else 12 if key == "peg-insertion" else TRY; deep.clear(); box.clear(); how = "home"
        try: run(source, file)
        except RuntimeError as e: how = str(e)[:80]
        w = box[-1]; S = getattr(w, "strokes", []); push = float(np.percentile([l["touch"] for l in w.log], 97)) if w.log else 0
        if len(S) < 2: return -1, how, [], 0
        T = (len(w.log) - w.began) / 50; v = sum(S) / T; V = v - .5 * max(0, max(deep, default=0) - .8) - max(0, push - 60) / 100 + (how == "home"); return V, how + f" rolls {100 * share:.0f}%, overlap {max(deep, default=0):.1f} mm", [round(float(s), 2) for s in S], round(T / len(S), 2), round(push), round(w.th["travel"] * 1000 / v if v > 0 else 999)
    w = E.start(name, source, file, stand=(-.43, .33, .17)); cell = w.cell.copy(); good = []; n = 0
    seeds = json.loads(Path(start).read_text()) if start else []; good = [(1.5, x) for x in seeds[seed % max(1, len(seeds))::a[-1]][:3]]
    while time.time() - t < (.1 if seeds else .35) * seconds:
        x = vary(good[rng.integers(len(good))][1], rng, key) if len(good) > 3 and rng.random() < .75 else idea(rng, key); v = reach(x); n += 1
        if v > 0: good = sorted([*good, (v, x)], key=lambda g: -g[0])[:12]
    done = []; told = 0
    while time.time() - t < seconds and good and good[0][0] > 1:
        k = len(done); x = good[k][1] if k < min(5, len(good)) and good[k][0] > 1 else vary(done[min(len(done) - 1, int(rng.integers(3)))][1], rng, key, float(rng.choice([.4, 1])))
        if k >= 5 and reach(x) < 1.1: continue
        v, *more = play(x); done = sorted([*done, (v, x, *more)], key=lambda g: -g[0])
    return n, good[0][0] if good else -1, done[:3], len(done)


def floating(a):
    """The same for a hand that floats: only how to hold it and stroke, no place to park."""
    key, seed, seconds, source, reference, start, workers, robot = a; rng = np.random.default_rng(seed); t = time.time(); F = import_module(f"{robot}_tasks"); name, z, r, _ = S.ROLLED[key]; file = min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size); box = []; init = W.World.__init__
    def note(w, *x, **y): box.append(w); init(w, *x, **y)
    W.World.__init__ = note; deep = []; Hand = F.HAND; step = Hand.step; REACH = F.REACH
    def watch(w, n=1):
        step(w, n)
        if hasattr(w, "began"): deep.append(sunk(w)); w.taken = getattr(w, "taken", 0) + 1
        if len(w.log) > 50 * 150: raise RuntimeError("too long")
    Hand.step = watch
    def fresh():
        x = idea(rng, key); x["y"] = float(rng.choice(REACH["rows"])); x["skin"] = rng.uniform(*REACH["skin"]); x["from"] = rng.uniform(*REACH["from"]); x["to"] = REACH["to"]; x["pace"] = rng.uniform(.2, 1.05); return x
    def change(x, k):
        y = vary(x, rng, key, k); y["pace"] = float(np.clip(x["pace"] + k * .2 * rng.normal(), .15, 1.05)); y["from"] = float(np.clip(x["from"] + k * .012 * rng.normal(), REACH["from"][0] - .01, REACH["from"][1])); y["to"] = float(np.clip(x["to"] + k * .005 * rng.normal(), REACH["to"] - .03, REACH["to"] + .01))
        if y["y"] not in REACH["rows"]: y["y"] = float(rng.choice(REACH["rows"]))
        return y
    def play(x):
        S.CANDS[:] = [x]; S.LIMIT = 60; deep.clear(); box.clear(); how = "home"
        try: S.rolled(key, F.start)(source, file)
        except RuntimeError as e: how = str(e)[:80]
        w = box[-1]; s = getattr(w, "strokes", []); push = float(np.percentile([l["touch"] for l in w.log], 97)) if w.log else 0
        if len(s) < 2: return -1, how, [], 0
        T = (len(w.log) - w.began) / 50; v = sum(s) / T; share = sum(s) / len(s) / 1000 / (abs(x["to"] - x["from"]) / (2 * math.pi * (r + x.get("out", 0))) * w.th["pitch"]); return min(v, 1.5) - 5 * max(0, .75 - share) - 2 * max(0, max(deep, default=0) - .7) - max(0, push - 60) / 100 + 2 * (how == "home"), how + f" rolls {100 * share:.0f}%, overlap {max(deep, default=0):.1f} mm", [round(float(q), 2) for q in s], round(T, 1), round(push)
    done = []; seeds = json.loads(Path(start).read_text()) if start else []; tries = 0
    first = [x for x in seeds[seed % max(1, len(seeds))::workers]][:3]
    while time.time() - t < seconds:
        x = {**(f := first.pop()), "pace": min(f["pace"], .8)} if first else fresh() if len(done) < 8 or rng.random() < .15 else change(done[int(rng.integers(3))][1], float(rng.choice([.4, 1]))); tries += 1
        if low(x, z + x.get("up", 0) + x.get("rise", 0), REACH["edges"]) < (.022 if key == "lamp" else .0155): continue
        v, *more = play(x); done = sorted([*done, (v, x, *more)], key=lambda g: -g[0])
    return tries, 2, done[:3], len(done)


def sunk(w):
    c = w.d.contact; n = w.d.ncon; g = w.m.geom_bodyid[c.geom[:n]]; k = (g == w.m.body(w.part).id).any(1) & (w.m.geom_contype[c.geom[:n]] & 1).any(1); return 1000 * max(0, -c.dist[:n][k].min(initial=0))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("key", choices=list(E.ROLLED)); ap.add_argument("plans", type=Path); ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard"); ap.add_argument("--reference", type=Path, required=True); ap.add_argument("--seconds", type=float, default=50); ap.add_argument("--workers", type=int, default=16); ap.add_argument("--start", help="earlier plans to work on from"); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--robot", choices=("alterego", "softhand", "macao"), default="alterego"); a = ap.parse_args()
    with ProcessPoolExecutor(a.workers) as pool: jobs = [(a.key, a.seed + i, a.seconds, a.source, a.reference, a.start, a.workers) for i in range(a.workers)]; r = list(pool.map(search, jobs) if a.robot == "alterego" else pool.map(floating, [(*j, a.robot) for j in jobs]))
    D = sorted((d for *_, d, _ in r for d in d), key=lambda d: -d[0]); a.plans.write_text(json.dumps([d[1] for d in D])); print(a.key, sum(x[0] for x in r), "reach tries, best", round(max(x[1] for x in r), 2), "|", sum(x[3] for x in r), "played")
    for v, x, how, S, *T in D[:5]: print(round(v, 2), how, "| mm a stroke", S, "s a stroke, N, s in all", T, "|", {k: np.round(q, 3).tolist() for k, q in x.items() if k != "q"})


if __name__ == "__main__":
    main()
