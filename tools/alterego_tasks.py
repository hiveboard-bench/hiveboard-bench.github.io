"""The HiveBoard tasks for the simulated Alter-Ego. Grasps and parking places come from tools/find-stands.py (alterego_grasps.json)."""
import json, math
from functools import partial
import numpy as np
import anymal_tasks as A, softhand_tasks as T
from anymal_tasks import inside, rad
from anymal_world import R, mat, shift
from alterego_world import AlterEgo, BOARD, BOOK, PRESS
from softhand_world import FIST
from so101_world import fmt, quat


def start(name, src, rec, key=None, stand=None, **k):
    return AlterEgo(name, src, rec, stand=json.loads(BOOK.read_text())[key]["x"][9:] if stand is None else stand, **{**T.PLACE[name], **k})


def ahead(w, frames, q):
    """Joint paths along fingertip frames for as long as the arm can follow."""
    out = []
    for F in frames:
        n = w.solve(F, q)
        if n is None or np.abs(n - q).max() > .5: break
        q = n; out.append(q)
    return out


def plan(w, frames, roomy=False):
    """The arm pose for the first frame from which it can follow all the others; `roomy`: the one that stays farthest from the joints' limits."""
    best = (0, None); good = []
    for q in w.solutions(frames[0]):
        way = ahead(w, frames[1:], q); n = len(way) + 1
        if n > best[0]: best = n, q
        if n == len(frames):
            if not roomy: return q
            good.append((float(min(np.minimum(k - w.lo, w.hi - k).min() for k in (q, *way))), q))
    if good: return max(good, key=lambda g: g[0])[1]
    raise RuntimeError(f"{w.task}: the arm follows only {best[0]} of {len(frames)} poses")


BACK = ((0, 0, -1), *((s * math.sin(t) * math.cos(f), s * math.sin(t) * math.sin(f), -math.cos(t)) for t in (.35, .7, 1.0) for f in np.linspace(0, math.pi, 5)[:4] for s in (1, -1)))


def away(w, d=.05):
    """A way to draw the hand back off what it held, among those the arm can go: straight back first, then more and more aslant."""
    for e in BACK:
        if len(ahead(w, [w.cmd @ mat(np.array(e) * d * u) for u in np.linspace(0, 1, 9)[1:]], w.q)) == 8: return np.array(e) * d
    raise RuntimeError(f"{w.task}: no way to draw the hand back")


def handwheel(src, rec, key, how="side", step=rad(5)):
    """Wind a wheel a full turn, lobe by lobe: each stroke starts wherever the arm can then go on the longest."""
    name, _, _, first, apart, width, _ = T.WHEELS[key]; far = .06; at = lambda a, out=0.0: T.rim(w, how, key, a, out); w = start(name, src, rec, f"{key}:{how}"); n = A.wheel_body(w, name); w.use(f"{key}:{how}", width); w.set_jaw(w.WAIT, extra=0, keep=False); goal = 2 * math.pi; done = 0.0
    for stroke in range(12):
        w.stall = None; best = (0, None)
        for k in range(round(2 * math.pi / apart)):
            a = first + done + k * apart
            for q in w.solutions(at(a, far)):
                down = ahead(w, [at(a, far * (1 - u)) for u in np.linspace(0, 1, 7)], q)
                if len(down) < 7: continue
                go = ahead(w, [at(a + step * i) for i in range(1, 60)], down[-1]); m = len(go) * step - rad(6)
                if m > best[0] + .02: best = (m, a, q)
        if best[1] is None: raise RuntimeError(f"{w.task}: no lobe within reach at {math.degrees(done):.0f} deg")
        m, a, q = best; turn = min(m, goal - done + rad(2)); w.jump(at(a, far), q=q); w.move(at(a), .7); w.shut(width)
        w.trace([at(a + turn * u) for u in np.linspace(0, 1, max(3, math.ceil(turn / .04)))[1:]]); w.wait(.1); w.set_jaw(w.WAIT, extra=.05); w.stall = None; w.move(at(a + turn, far)); done = w.angle(n)
        if done > goal - rad(4): break
    w.wait(.3)
    if done < goal - rad(8): raise RuntimeError(f"{w.task}: only {math.degrees(done):.0f} deg after {stroke + 1} strokes")
    return w


GRASPS = json.loads(BOOK.read_text())
CANDS, SPRING = [], "shock-absorber:back"          # grasps to try instead of the book's; the side of the spring the hand comes from
MORE = {"button-cover": 4}          # which of the found poses to use, when not the first


def fisted(key, name, src, rec, **k):
    """The robot parked for a push, its hand held at the heading and lean that go with it."""
    g = GRASPS[f"{key}:fist"]; yaw, lean, *stand = [g["x"], *g["more"]][MORE.get(key, 0)]; w = start(name, src, rec, stand=stand, lean=lean, **k); face = w.face; w.face = lambda p, _=0.0: face(p, yaw); return w


def valve(src, rec):
    """Push the lever round with the side of the fist."""
    def begin(*a, **k):
        w = fisted("valve", *a, **k); w.solutions = lambda T: (_ for _ in ()).throw(Ready(w)); return w
    class Ready(Exception): pass
    try: A.valve(src, rec, start=begin)
    except Ready as r: w = r.args[0]
    del w.solutions; n = "ball_valve_lever"; at = lambda a, off, up=0.0: w.face(A.polar(.092, -a) + off * A.polar(1, -a + math.pi / 2) + [0, 0, .040 + up])
    w.set_jaw(FIST, extra=0, keep=False); off = .060; w.jump(at(0, off, .06), q=plan(w, [at(0, off, .06), at(0, off, .03), at(0, off), at(0, .054), *[at(rad(94) * u, .054) for u in np.linspace(0, 1, 30)[1:]]])); w.move(at(0, off), .7); b = w.m.body(n).id
    while not any(b in w.m.geom_bodyid[c.geom] for c in w.d.contact[:w.d.ncon]) and off > 0: off -= .0012; q = w.solve(at(0, off), w.q); w.q = w.q if q is None else q; w.step()
    w.cmd = at(0, off); w.trace([at(rad(88) * u, off - .001) for u in np.linspace(0, 1, 60)[1:]]); a = rad(88)
    while w.angle(n) > -rad(89.6) and a < rad(93): a += rad(.15); q = w.solve(at(a, off - .001), w.q); w.q = w.q if q is None else q; w.step()          # gently on to the stop
    w.cmd = at(a, off - .001); w.wait(.1); w.relax(); w.move(at(rad(90.4), off + .02), .7); w.move(at(rad(90.4), off + .02, .08)); w.wait(.3)
    return w


def breaker(src, rec): return A.breaker(src, rec, start=lambda *a, **k: fisted("breaker", *a, **k))


def button(src, rec):
    """Swing the cover up by its sides in a plain pinch, draw back still curled, and press the button with the fist."""
    g = GRASPS["button-cover:fist"]; side, lean, ratio, yaw, *stand = [g["x"], *g["more"]][MORE.get("button-cover", 0)]; yaw, dx, dy = PRESS[int(yaw)]
    def begin(*a, **k):
        w = start(*a, stand=stand, lean=lean, **k); slow = w.set_jaw; w.set_jaw = lambda x, speed=.55, *r, **q: slow(x, min(speed, .3), *r, **q)          # the wrist has to follow the closing fingers
        w.open = lambda *_, **__: w.relax(); w.handy = lambda T: T @ mat(r=R.from_euler("z", math.pi if side < 0 else 0)); jump, move = w.jump, w.move
        def first(T0, **k):          # at the cover: the arm pose that can take it all the way
            w.jump = jump; L = [T.lid(w, "back" if side < 0 else None, a, ratio * a) for a in np.linspace(0, rad(100), 40)]; w.jump(T0, q=plan(w, [T0, shift(T0, -w.cell[:3, 2] * .04), *L]))
        w.jump = first
        def step(T1, *a, **k): return move(T1 if len(ahead(w, [T1], w.q)) or np.linalg.norm(T1[:3, 3] - w.cmd[:3, 3]) < .085 else w.cmd @ mat(away(w, .08)), *a, **k)
        w.move = step; return w
    def press(w, B, h):
        if w.stall is not None: w.stall = None; w.LEAN = 0; w.cmd = w.tip()          # the hand is a fist now, no longer round the cover
        return w.face([B[0] + dx, B[1] + dy, h], rad(yaw))
    return A.button(src, rec, start=begin, press=press, lean=ratio)


def fetched(name, key, src, rec):
    """The robot parked, the part lying at its spot, and the plan (tools/find-carries.py) that goes with them."""
    x = CANDS[MORE[key]] if CANDS else GRASPS[key]; u, v, turn = x["lie"]; w = start(name, src, rec, stand=x["stand"], loose=(BOARD[0] + u, BOARD[1] + v), loose_yaw=math.degrees(turn)); w.TAKE = {key: x["grasp"]}; return x, w


def inhand(w, name):
    """How a held part sits in the hand."""
    b = w.m.body("palm").id; return np.linalg.inv(mat(w.d.xpos[b], R.from_matrix(w.d.xmat[b].reshape(3, 3)))) @ w.T(name)


def take(w, name, T0, width):
    """Fetch a part from the table: come down on it, close, lift."""
    up = np.array([0, 0, 1.0]); w.set_jaw(w.WAIT, extra=0, keep=False); w.jump(shift(T0, .08 * up), q=plan(w, [shift(T0, h * up) for h in np.linspace(.08, 0, 6)])); w.move(T0, .7); w.shut(width); w.move(shift(w.cmd, .10 * up), .7); w.held = w.m.body(name).id; w.lies = inhand(w, name)


def drawer(src, rec):
    """Carry the drawer by its sides, start it in its housing, then push it home with the fist."""
    x, w = fetched("drawer", "drawer", src, rec); w.assembly(); w.compile(); w.use("drawer", .042); w.wait(.2); d = w.cfg["demo"]; S = w.cell @ w.seat; n = w.part
    w.report = lambda: "part vs seat %s mm, off %.1f deg" % (np.round((inside(w, w.T(n)) @ np.linalg.inv(w.seat))[:3, 3] * 1000, 1), math.degrees(np.linalg.norm(R.from_matrix(S[:3, :3].T @ w.T(n)[:3, :3]).as_rotvec())))
    M = w.T(n) @ np.linalg.inv(w.seat); take(w, n, A.down((M @ np.r_[T.SIDES, 1])[:3], math.atan2(M[1, 0], M[0, 0])), .042); pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat
    path = [np.array(p, float) for p in d["guide_path"]]; path[-1][2] = T.PROUD; top = path[0] + [0, 0, .015, 0]; Hold = np.linalg.inv(w.T(n)) @ w.cmd; dense = [path[0]]
    for a, b in zip(path, path[1:]): k = max(2, math.ceil(max(np.linalg.norm(b[:3] - a[:3]) / .001, abs(b[3] - a[3]) / 1.5))); dense += [a + (b - a) * u for u in np.linspace(0, 1, k + 1)[1:]]
    T0 = shift(at(top) @ Hold, w.cell[:3, 2] * .05); w.jump(T0, q=plan(w, [T0, at(top) @ Hold, *[at(t) @ Hold for t in dense[::4]]], roomy=True)); w.held = -1; w.aim(n, at(top), .5, 5); w.carry(n, [at(t) for t in dense], .35, A.GAIN, A.TWIST)
    w.relax(); w.set_jaw(w.WAIT, keep=False); w.stall = None; w.cmd = w.tip(); w.move(w.cmd @ mat(away(w, .07))); yaw, lean = x["push"]; w.use(); w.LEAN = lean; w.set_jaw(FIST, extra=0, keep=False); push = lambda h: w.face([.0085, .001, T.FACE + h], yaw)
    w.jump(push(T.PROUD + .05), q=plan(w, [push(h) for h in (T.PROUD + .05, T.PROUD + .02, T.PROUD, .005, -.0015)])); w.move(push(T.PROUD + .003), .7); w.move(push(-.0015), .3); w.wait(.2); w.move(push(.07)); w.wait(.3); return w


def key(src, rec):
    """Put the key in the lock, turn it as far as the arm goes, let go, and take it again for the rest, as a person does."""
    x = CANDS[MORE["key-lock"]] if CANDS else GRASPS["key-lock"]; lie = x["lie"]; box = []
    class Ready(Exception): pass
    def begin(*a, **k):
        _, w = fetched("key_lock", "key-lock", src, rec); box.append(w); free, wait = w.free, w.wait; w.free = lambda n, P, *r: free(n, P @ mat(r=R.from_euler("z", lie[2])), *r)
        def ready(*_): w.wait = wait; raise Ready
        w.wait = ready; return w
    try: A.key(src, rec, start=begin)
    except Ready: pass
    w = box[0]; w.wait(.2); H = w.cfg["objects"]["parts"]["body"]["height"]; w.use("key-lock", .007); turned = lambda: w.angle("barrel")
    w.report = lambda: f"key at {np.round(inside(w, w.T('key'))[:3, 3] * 1000, 1)} mm, barrel {math.degrees(turned()):.1f} deg"
    S = lambda h, a=0.0: w.cell @ mat((0, 0, H + h), R.from_euler("z", a)); P = w.T("key"); take(w, "key", A.down(P[:3, 3] + [0, 0, .068], (math.pi if x["A"][1] == 0 else 0) + lie[2]), .007); hold = np.linalg.inv(w.T("key")) @ w.cmd
    far = x["turn"]
    while True:          # the key may sit a little askew in the hand: turn only as far as the arm can then follow
        path = [S(h) @ hold for h in (.09, .06, .03, 0, -.0106)] + [S(-.0106, a) @ hold for a in np.linspace(0, far, 20)[1:]]
        try: q = plan(w, path, roomy=True); break
        except RuntimeError:
            far -= rad(6)
            if far < rad(12): raise
    w.jump(path[0], q=q); w.held = -1; w.aim("key", S(.09), .7, 2); w.lies = inhand(w, "key"); w.aim("key", S(.012), .5, 4); w.carry("key", [S(h) for h in np.arange(.011, -.0106, -.001)], .3); c = w.cmd.copy()
    w.trace([A.turned(c, w.cell[:3, 2], a, w.cell[:3, 3]) for a in np.linspace(0, far, 30)[1:]], .7); w.wait(.1)
    for step in x["more"] if NEXT is None else NEXT(w):          # let go, take it again with the hold that suits that part of the turn, and so on
        regrasp(w, step)
    w.wait(.3); return w


NEXT = None          # the search for those steps, when it is on


def regrasp(w, s):
    """One step of a turn in several holds: open the hand by so much and draw it back, or take the key again and turn it on."""
    if "open" in s: w.relax(); w.stall = None; w.set_jaw(s["open"], extra=0, keep=False); w.wait(.1); w.cmd = w.tip(); w.trace([w.cmd @ mat(np.array(s["back"]) * u) for u in np.linspace(0, 1, 12)[1:]], .7); return
    w.TAKE["again"] = s["grasp"]; w.use("again", .007); w.set_jaw(w.WAIT, extra=0, keep=False); at = np.array(s["at"]) @ w.grasp; b = np.array(s["back"]); w.jump(at @ mat(b), q=np.array(s["q"])); w.trace([at @ mat(b * u) for u in np.linspace(1, 0, 12)[1:]], .6); w.shut(.007); w.wait(.15); c = w.cmd.copy()
    w.trace([A.turned(c, w.cell[:3, 2], t, w.cell[:3, 3]) for t in np.linspace(0, s["turn"], 30)[1:]], .7); w.wait(.1)


ROLLED = T.ROLLED


def rolled(key):
    """Wind a part down its thread with the open hand (T.strokes). The part starts on the thread."""
    name, z, r, drag = ROLLED[key]
    def run(src, rec, z=z, r=r):
        x = CANDS[MORE[key]] if CANDS else GRASPS[key]; w = start(name, src, rec, stand=x["stand"]); w.assembly(); w.thread(); T.on_thread(w, drag); w.compile()
        end = T.strokes(w, x, z, r, q=np.array(x["q"])); n, up, f = T.sides(w, x)
        for v in (n, n + up, n + 2 * up, up, up - f):          # draw the hand off, whichever way the arm can
            L = [shift(end, v / np.linalg.norm(v) * .05 * u) for u in np.linspace(0, 1, 7)[1:]]
            if len(ahead(w, L, w.q)) == 6: w.trace(L); break
        w.wait(.3); return w
    return run


def shock(src, rec):
    x = CANDS[MORE["shock-absorber"]] if CANDS else GRASPS[SPRING]["x"]; LAG = x[12]; side = SPRING.partition(":")[2]
    def begin(*a, **k):
        w = start(*a, stand=x[9:12], **k); w.TAKE = {SPRING: x}; jump = w.jump
        def first(F, **k): w.jump = jump; P = T.spring_path(w, side, n=40, lag=LAG); jump(F, q=plan(w, [F, *P]))
        w.jump = first; return w
    keep, T.start = T.start, begin
    try: return T.shock(src, rec, ":" + side if side else "", lag=LAG)
    finally: T.start = keep


TASKS = {**{k: (v[0], rolled(k)) for k, v in ROLLED.items()}, 
    "key-lock": ("key_lock", key), "drawer": ("drawer", drawer),
    "valve": ("ball_valve", valve), "breaker": ("circuit_breaker", breaker), "button-cover": ("button_cover", button), "shock-absorber": ("shock_absorber", shock),
    "high-valve": ("gate_valve_large", partial(handwheel, key="high-valve")), "small-valve": ("gate_valve_small", partial(handwheel, key="small-valve")),
}
