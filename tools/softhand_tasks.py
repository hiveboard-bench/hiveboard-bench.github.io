"""The twelve HiveBoard tasks for the simulated floating SoftHand, over a board lying flat."""
import json, math
from functools import partial
import numpy as np
import anymal_tasks as A
from anymal_tasks import inside, rad
from anymal_world import R, fmt, frame, mat, shift
from so101_world import quat
from softhand_world import SoftHand, FIST
from yubi_world import BOARD

A.CLOSED = FIST
LOOSE = (BOARD[0] - .02, .20)
SIDES = (.0025, 0, .037)          # where the drawer is held, in its housing's frame
PLACE = {
    "ball_valve": {}, "circuit_breaker": {}, "gate_valve_large": {}, "gate_valve_small": {}, "button_cover": dict(yaw=0), "key_lock": dict(loose=LOOSE),
    "light_bulb": dict(cell=2, loose=LOOSE), "thread_m8": dict(loose=LOOSE), "thread_m30": dict(loose=LOOSE), "peg_insertion": dict(loose=LOOSE),
    "drawer": dict(loose=LOOSE), "shock_absorber": {},
}


def start(name, src, rec, **k):
    return SoftHand(name, src, rec, **{**PLACE[name], **k})


# parts wound by the open hand: where it rubs them (height when home, radius), and the thread's own friction
ROLLED = {"thread-m8": ("thread_m8", .0283, .0070, .012), "thread-m30": ("thread_m30", .0276, .0166, .03), "lamp": ("light_bulb", .088, .0277, .1), "peg-insertion": ("peg_insertion", .029, .0025, .02)}
LIMIT = 80          # strokes at most


def rubbing(x, z, r, s, off=0.0, press=0.0):
    """The palm, seen from the module, with the finger x["y"] against the part, s along the hand; `off`: clear of it by so much. Fingers
    point along x["yaw"], tipped down by x["dip"]; the palm side faces the part."""
    f = np.array([math.cos(x["yaw"]), math.sin(x["yaw"]), 0]); n = np.cross([0, 0, 1.0], f); f = f * math.cos(x["dip"]) - np.array([0, 0, math.sin(x["dip"])]); M = R.from_rotvec(x["roll"] * f).as_matrix() @ np.c_[n, np.cross(f, n), f]
    return mat(np.array([0, 0, z]) - n * (r + off - press) - M @ [x["skin"], x["y"], s], R.from_matrix(M))


def on_thread(w, drag):
    """Before compiling: the loose part stands at the start of its thread, which drags by so much."""
    next(j for j in w.world.iter("joint") if j.get("name") == "thread_turn").set("frictionloss", str(drag)); T0 = w.cell @ mat((0, 0, w.th["travel"] - .0004)) @ w.seat
    b = next(b for b in w.world if b.get("name") == w.part); b.set("pos", fmt(T0[:3, 3])); b.set("quat", fmt(quat(T0)))


def sides(w, x):
    """Away from the part, up, and the way the fingers point."""
    f = w.cell[:3, :3] @ [math.cos(x["yaw"]), math.sin(x["yaw"]), 0]; return np.cross(f, w.cell[:3, 2]), w.cell[:3, 2], f


def strokes(w, x, z, r, **k):
    """Wind a part down its thread without taking hold of it, as in the trials: the open hand is laid against it and drawn back, so that
    it rolls along the fingers; then clear of it, forward again, and once more. Returns the last hand pose."""
    z += x.get("up", 0); r += x.get("out", 0); travel = w.th["travel"]; w.set_jaw(x["jaw"], extra=0, keep=False); w.wait(.2)
    depth = lambda: travel if w.depth() is None else w.depth(); w.report = lambda: f"{1000 * depth():.1f} mm to go"; F = np.linalg.inv(w.palm) @ w.pinched(); at = lambda s, off=0.0, press=0.0: w.cell @ rubbing(x, z + depth() + x.get("rise", 0) * (1 - depth() / travel), r, s, off, press) @ F; a, e = x["from"], x["to"]; k.setdefault("q", None); k["q"] = facing(w, at(a, .035)) if k["q"] is None else k["q"]; w.jump(at(a, .035), **k); w.strokes = []; w.began = len(w.log)
    for k in range(LIMIT):
        h = depth(); w.trace([at(a, o) for o in np.linspace(.035 if k == 0 else .012, 0, 5)], .8); w.trace([at(a, 0, x["press"] * u) for u in (.5, 1)], .5)
        w.trace([at(a + (e - a) * u, 0, x["press"] + x.get("lean", 0) * u) for u in np.linspace(0, 1, 14)[1:]], x["pace"])          # the fingers give way toward their tips: press on
        w.trace([at(e, o) for o in (.002, .012)], .8); w.strokes.append(1000 * (h - depth()))
        if depth() < .0004: return at(e, .012)
        if k > 1 and max(w.strokes[-2:]) < .15: raise RuntimeError(f"{w.task}: the part no longer turns, {1000 * depth():.1f} mm to go after {k + 1} strokes")
        w.trace([at(e + (a - e) * u, .012 + .006 * math.sin(math.pi * u)) for u in np.linspace(0, 1, 9)[1:]], 1.2)
    raise RuntimeError(f"{w.task}: {1000 * depth():.1f} mm to go after {LIMIT} strokes")


def facing(w, T):
    """Wrist angles for a hand pose, looked for from all round; those farthest from the wrist's stops."""
    best = (-1, None)
    for a in np.linspace(-3, 3, 9):
        for b in (0, .8, -.8, 1.5, -1.5, 2.2, -2.2):
            for c in (0, .9, -.9):
                q = w.solve(T, np.clip([T[0, 3], T[1, 3], T[2, 3] + .1, a, b, c], w.lo, w.hi)); room = -1 if q is None else float(np.minimum(q - w.lo, w.hi - q)[3:].min()) - .1 * abs(q[3])
                if room > best[0]: best = room, q
    if best[1] is None: raise RuntimeError(f"{w.task}: the wrist cannot hold the hand that way")
    return best[1]


CANDS = []          # strokes to use instead of the book's, while searching


def stroked(w, key):
    """The strokes for a part that is on its thread, then the hand off to the side."""
    _, z, r, _ = ROLLED[key]; x = CANDS[0] if CANDS else json.loads(w.BOOK.read_text())[key + ":roll"]["x"]; w.use(); w.stall = None; end = strokes(w, x, z, r, lift=.2)
    n, up, _ = sides(w, x); w.trace([shift(end, (n + up) / math.sqrt(2) * .07 * u) for u in np.linspace(0, 1, 7)[1:]]); w.wait(.3); return w


def rolled(key, start=start):
    """The part starts on its thread, as in the trials with the real hand."""
    def run(src, rec):
        name, _, _, drag = ROLLED[key]; w = start(name, src, rec); w.assembly(); w.thread(); on_thread(w, drag); w.compile(); return stroked(w, key)
    return run


def onto(w, key, width, up, flat, sym, clear=.08):
    """Come over a part that sits on its thread and close on it with the grasp meant for turning; `up` is where, above its seat."""
    w.use(key, width); w.set_jaw(w.WAIT, extra=0, keep=False); N = inside(w, w.T(w.part)); own = math.atan2(N[1, 0], N[0, 0]) + rad(flat); s = rad(sym); yaw = own + s * math.floor((w.START - own) / s); at = lambda h: w.face([0, 0, up + w.depth() + h], yaw)
    w.jump(at(clear), q=A.pose_for(w, at(clear)), lift=.2); w.move(at(0), .7); w.shut(width)


def wind(w, width, up, flat, sym, clear, end=.0004):
    """Turn the part home. Between strokes the hand lets go, draws back off the part, unwinds its wrist and comes down for the next."""
    k = w.th["pitch"] / 2 / math.pi; c = inside(w, w.cmd); yaw = math.atan2(c[1, 1], c[0, 1]); at = lambda a, h=0.0: w.face([0, 0, up + w.depth() + h], a)
    for lap in range(45):
        d0 = w.depth(); turn = min(w.hi[w.WRIST] - .05 - w.q[w.WRIST], d0 / k + rad(10)); n = max(2, math.ceil(turn / .1))
        w.trace([w.face([0, 0, max(d0 - k * turn * u, 0) + up], yaw - turn * u) for u in np.linspace(0, 1, n + 1)[1:]]); yaw -= turn
        w.set_jaw(0, extra=.05); w.stall = None; w.move(at(yaw, clear))
        if w.depth() <= end or w.depth() > d0 - .02 * k: break
        N = inside(w, w.T(w.part)); own = math.atan2(N[1, 0], N[0, 0]) + rad(flat); s = rad(sym); new = own + s * math.floor((yaw + (w.q[w.WRIST] - w.lo[w.WRIST]) - .1 - own) / s)
        w.spin(yaw, new, lambda a, u: at(a, clear)); yaw = new; w.set_jaw(w.WAIT, extra=0, keep=False); w.move(at(yaw)); w.shut(width)
    w.move(at(yaw, clear + .05)); w.wait(.3)
    if w.depth() > end + .0004: raise RuntimeError(f"{w.task}: stopped {1000 * w.depth():.1f} mm short after {lap + 1} strokes")


def screw(name, key, width, up, flat=0.0, sym=60, drag=None, picked=True, high=.05, clear=.035, roll=False):
    """Put a loose part on its thread and wind it home. The smallest parts start on the thread, as in the trials with the real hand."""
    def run(src, rec):
        w = start(name, src, rec); w.assembly(); w.thread(); z0, travel = w.seat[2, 3], w.th["travel"]
        if drag: next(j for j in w.world.iter("joint") if j.get("name") == "thread_turn").set("frictionloss", str(drag))
        if not picked: T = w.cell @ mat((0, 0, travel - .0004)) @ w.seat; b = next(b for b in w.world if b.get("name") == w.part); b.set("pos", fmt(T[:3, 3])); b.set("quat", fmt(quat(T)))
        w.compile()
        if picked:
            w.use(key, width); w.wait(.2); P = w.T(w.part); yaw = math.atan2(P[1, 0], P[0, 0]) + rad(flat); yaw += rad(sym) * round((TURNED.get(key, 0) - yaw) / rad(sym)); A.pick(w, P[:3, 3] + [0, 0, up], yaw, width)
            fit(w, travel, high)
        w.report = lambda: f"{1000 * (9 if w.depth() is None else w.depth()):.1f} mm to go"
        if roll: return stroked(w, key)
        onto(w, key + ":turn", width, z0 + up, flat, sym); wind(w, width, z0 + up, flat, sym, clear); return w
    return run


def fit(w, travel, high):
    """Carry the held part over the thread, start it, and let go."""
    seated = lambda h: w.cell @ mat((0, 0, h), R.from_euler("z", w.nut()[3])) @ w.seat
    w.move(shift(w.cmd, [0, 0, .12])); H = np.linalg.inv(w.T(w.part)) @ w.cmd; w.move(seated(travel + high) @ H); w.aim(w.part, seated(travel + .010), .6); h = travel + .010
    while not w.engaged and h > travel - .006: h -= .001; w.carry(w.part, [seated(h)], .25)
    w.relax()
    if not w.engaged: raise RuntimeError(f"{w.task}: thread did not start, part at {np.round(w.nut(), 4)}")
    w.wait(.1); w.set_jaw(w.WAIT); w.stall = None; w.move(w.cmd @ mat((0, 0, -.08)))


def lamp(src, rec):
    """Lift the bulb by its globe, stand it in the socket, then wind it with the open hand."""
    w = start("light_bulb", src, rec); w.assembly(); w.thread(); j = next(j for j in w.world.iter("joint") if j.get("name") == "thread_turn"); j.set("frictionloss", "0.1"); j.set("armature", "0.002"); ax = np.linalg.inv(w.seat)[:3, 2]
    b = next(b for b in w.world if b.get("name") == w.part); b.set("quat", fmt(quat(mat(r=R.from_euler("z", math.pi - math.atan2(ax[1], ax[0])))))); w.compile(); w.use("lamp", .055); w.wait(.3)
    P = np.linalg.inv(w.T(w.part)); V = w.cloud(w.part); V = V @ P[:3, :3].T + P[:3, 3]; along = V @ ax; off = V - np.outer(along, ax); low = off[along < along.min() + .02]; globe = (low.min(0) + low.max(0)) / 2 + ax * (along.max() - .0275)
    ctr = lambda T: (T @ np.r_[globe, 1])[:3]; A.pick(w, ctr(w.T(w.part)) - [0, 0, .012], math.pi / 2, .055); fit(w, w.th["travel"], .05)
    return stroked(w, "lamp")


FACE, PROUD = .038, .016      # the drawer's front when home, and how far out it is left for the push


# the wheels: middle of the rim, its height, the first lobe and how far apart they are, how wide to open, room to come in
WHEELS = {"high-valve": ("gate_valve_large", .0525, .146, rad(30), rad(60), .015, .10), "small-valve": ("gate_valve_small", .030, .111, rad(30), rad(45), .012, .07)}


def rim(w, how, key="high-valve", a=None, out=0.0):
    """On the rim at angle a, from the side; or ("top") round the whole wheel, from above."""
    _, r, z, first, *_ = WHEELS[key]; a = first if a is None else a; p = A.polar(r, a) + [0, 0, z]
    if how == "top": return w.face([0, 0, z + out], a)
    lean = rad(35); way = -A.polar(math.cos(lean), a) - [0, 0, math.sin(lean)]; return w.cell @ frame(p - way * out, way, A.polar(math.sin(lean), a) - [0, 0, math.cos(lean)])


HOLD, RAISE = .055, .000         # where the spring is held: how far from its clamp, how far over its axis


def coil(w, how=None):
    """Across the spring as it hangs, just behind its free eye."""
    s0 = inside(w, w.T("shock_absorber_segment0")); o = s0[:3, 3]; e = inside(w, w.T("shock_absorber_segment4") @ mat((.08232, 0, -.002)))[:3, 3]; a = math.atan2(e[1] - o[1], e[0] - o[0])
    return w.face(o + A.polar(HOLD, a) + [0, 0, e[2] - o[2] + RAISE], a + (-1 if how == "back" else 1) * math.pi / 2)


def lever(w, how=None, a=0.0, out=0.0):
    """Across the ball valve's lever near its end, `a` round from shut."""
    return w.face(A.polar(.095, -a, .055 + out), -a + (-1 if how == "back" else 1) * math.pi / 2)


def lid(w, how=None, a=0.0, lean=None):
    """On the two sides of the button's cover, `a` round from shut, the hand leaning after it by half as much."""
    M = w.T("button_cover_lid") @ mat(r=R.from_euler("z", a - w.angle("button_cover_lid"))); p = (M @ [.044, .0115, 0, 1])[:3]; axis = M[:3, 2]; lean = .5 * a if lean is None else lean
    return A.turned(frame(p, -w.cell[:3, 2], axis * (-1 if how == "back" else 1)), axis, lean, p)


def press(w, yaw, dx, dy, h):
    """The end of the fist over the button."""
    B = inside(w, w.T("button_cover_button"))[:3, 3]; V = w.cloud("button_cover_button"); return w.face([B[0] + dx, B[1] + dy, ((V - w.cell[:3, 3]) @ w.cell[:3, 2]).max() + h], rad(yaw))


def bow(w, yaw, side, angles, off=.045, r=.009, up=.06):
    """The fist beside the key's bow, pushing one end of it round: `side` is which end, `off` how far the middle of the fist stays from it."""
    H = w.cfg["objects"]["parts"]["body"]["height"]; out = []
    for a in angles: x, y = A.polar(1, a), A.polar(1, a + math.pi / 2); out.append(w.face(side * (r * y + off * x) + [0, 0, H + .045], yaw))
    return [shift(out[0], w.cell[:3, 2] * up), *out, shift(out[-1], w.cell[:3, 2] * up)]


def pushes(w, key, yaw):
    """Where the end of the fist goes when it does the task by pushing, for any heading of the hand."""
    if key == "valve":          # beside the lever's end, then round with it
        P = lambda a, off: A.polar(.092, -a) + off * A.polar(1, -a + math.pi / 2) + [0, 0, .040]
        L = [(P(0, .062), .06), (P(0, .062), 0), *[(P(a, .054), 0) for a in np.linspace(0, rad(94), 14)], (P(rad(94), .075), 0), (P(rad(94), .075), .08)]
    elif key == "breaker":
        D = inside(w, w.T("circuit_breaker_toggle")); d = np.cross(D[:3, 1], [0, 0, 1]); d /= np.linalg.norm(d); L = [(D[:3, 3] + d * s + [0, 0, .010 - low], up) for s, low, up in ((-.055, 0, .07), (-.055, 0, 0), (-.03, 0, 0), (0, 0, 0), (.02, .01, 0), (.035, .02, 0), (.035, .02, .07))]
    else:          # the button, from above
        B = inside(w, w.T("button_cover_button"))[:3, 3]; V = w.cloud("button_cover_button"); top = ((V - w.cell[:3, 3]) @ w.cell[:3, 2]).max(); L = [([*B[:2], top], h) for h in (.09, .04, .003, -.006)]
    return [w.face(np.array(p) + [0, 0, up], yaw) for p, up in L]


GRIPS = {"valve": lever, "button-cover": lid, "high-valve": rim, "small-valve": partial(rim, key="small-valve"), "shock-absorber": coil}


def drawer(src, rec):
    """Carry the drawer by its sides, start it in its housing, then push it home with the fist."""
    w = start("drawer", src, rec); w.assembly(); w.compile(); w.use("drawer", .042); w.wait(.2); d = w.cfg["demo"]; S = w.cell @ w.seat
    w.report = lambda: "part vs seat %s mm, off %.1f deg" % (np.round((inside(w, w.T(w.part)) @ np.linalg.inv(w.seat))[:3, 3] * 1000, 1), math.degrees(np.linalg.norm(R.from_matrix(S[:3, :3].T @ w.T(w.part)[:3, :3]).as_rotvec())))
    M = w.T(w.part) @ np.linalg.inv(w.seat); A.pick(w, (M @ np.r_[SIDES, 1])[:3], math.atan2(M[1, 0], M[0, 0]), .042); pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat
    path = [np.array(p, float) for p in d["guide_path"]]; path[-1][2] = PROUD; top = path[0] + [0, 0, .015, 0]; w.move(shift(w.cmd, [0, 0, .12])); Hold = np.linalg.inv(w.T(w.part)) @ w.cmd
    T = shift(at(top) @ Hold, [0, 0, .06]); found = w.solutions(T)
    if not found: raise RuntimeError("drawer: cannot face the housing")
    w.jump(T, q=min(found, key=lambda q: abs(q[w.WRIST])), lift=.3); w.aim(w.part, at(top), .5, 5); dense = [path[0]]
    for a, b in zip(path, path[1:]): n = max(2, math.ceil(max(np.linalg.norm(b[:3] - a[:3]) / .001, abs(b[3] - a[3]) / 1.5))); dense += [a + (b - a) * u for u in np.linspace(0, 1, n + 1)[1:]]
    w.carry(w.part, [at(t) for t in dense], .35, A.GAIN, A.TWIST); w.relax(); w.set_jaw(w.WAIT); w.stall = None; w.move(w.cmd @ mat((0, 0, -.07))); home(w); return w


def home(w):
    w.use(); w.set_jaw(FIST, extra=0, keep=False); yaw = math.atan2(*inside(w, w.cmd)[[1, 0], 1]); push = lambda h: w.face([.0085, .001, FACE + h], yaw)
    w.move(push(PROUD + .04)); w.move(push(PROUD + .003), .7); w.move(push(-.0015), .3); w.wait(.2); w.move(push(.07)); w.wait(.3)


def key(src, rec):
    """Turned half round from the way it was searched for, so that the wrist has the quarter turn left; the hand opens wide to leave the key where it is."""
    def begin(*a, **k):
        w = start(*a, grasp=("key-lock", .007), **k)
        def wide(*_, **__): w.relax(); w.stall = None; w.set_jaw(0, extra=0, keep=False); w.wait(.1)
        w.open = wide; return w
    return A.key(src, rec, start=begin, yaw=math.pi)


def spring_path(w, how="", lift=20, n=26, lag=0.0):
    """Fingertip frames that swing, lift and stretch the spring and lay its eye over the pin."""
    e = inside(w, w.T("shock_absorber_segment4") @ mat((.08232, 0, -.002)))[:3, 3]; peg = inside(w, w.T("shock_absorber_peg"))[:3, 3]; o = inside(w, w.T("shock_absorber_segment0"))[:3, 3]; hand = np.linalg.inv(w.cell) @ coil(w, how)
    a0 = math.atan2(e[1] - o[1], e[0] - o[0]); away, L = peg - o, np.linalg.norm((e - o)[:2]); turn = (math.atan2(away[1], away[0]) - a0 + math.pi) % (2 * math.pi) - math.pi; pull = np.linalg.norm(away[:2]) - L; side = np.array([-math.sin(a0), math.cos(a0), 0]); up = rad(lift); more = pull + L * (1 / math.cos(up) - 1)
    at = lambda t, l, p: w.cell @ mat(o) @ mat(r=R.from_rotvec([0, 0, t])) @ mat(r=R.from_rotvec(-l * side)) @ mat(A.polar(p, a0) - o) @ hand if not lag else A.turned(w.cell @ mat(o) @ mat(r=R.from_rotvec([0, 0, t])) @ mat(r=R.from_rotvec(-l * side)) @ mat(A.polar(p, a0) - o) @ hand, w.cell[:3, 2], -lag * t / turn, (w.cell @ mat(o) @ mat(r=R.from_rotvec([0, 0, t])) @ mat(r=R.from_rotvec(-l * side)) @ mat(A.polar(p, a0) - o) @ np.r_[e, 1])[:3])
    return [shift(at(0, 0, 0), w.cell[:3, 2] * .07), at(0, 0, 0), at(0, up / 2, 0), *[at(turn * u, up, 0) for u in np.linspace(0, 1, n - 11)[1:]], *[at(turn, up, more * u) for u in (.5, 1)], *[at(turn, up * (1 - u), more + (pull + .006 - more) * u) for u in np.linspace(0, 1, 7)[1:]], shift(at(turn, 0, pull), w.cell[:3, 2] * .05)]


def shock(src, rec, how=":back", lift=20, lag=0.0):
    """Take the spring behind its eye and move the hand exactly as it swings, lifts and stretches, then lower the eye over the pin. The
    hand may turn less than the spring swings, by `lag`: the eye is round, and the spring bends."""
    w, eye, peg, s = A.spring(src, rec, start, collar=True); w.use("shock-absorber" + how, .030); e0 = eye(); C = np.linalg.inv(w.cell); o = inside(w, w.T("shock_absorber_segment0"))[:3, 3]
    a0 = math.atan2(e0[1] - o[1], e0[0] - o[0]); hand = C @ coil(w, how[1:]); away, L = peg - o, np.linalg.norm((e0 - o)[:2]); turn = (math.atan2(away[1], away[0]) - a0 + math.pi) % (2 * math.pi) - math.pi; pull = np.linalg.norm(away[:2]) - L
    whole = turn
    def at(turn, lift, pull):
        side = np.array([-math.sin(a0), math.cos(a0), 0]); M = w.cell @ mat(o) @ mat(r=R.from_rotvec([0, 0, turn])) @ mat(r=R.from_rotvec(-lift * side)) @ mat(A.polar(pull, a0) - o); return A.turned(M @ hand, w.cell[:3, 2], -lag * turn / whole, (M @ np.r_[e0, 1])[:3]) if lag else M @ hand
    now = np.zeros(3); lift = rad(lift)
    def go(goal, speed):
        nonlocal now
        goal = np.array(goal, float); n = max(4, math.ceil(np.abs((goal - now) / [.04, .02, .001]).max())); w.trace([at(*(now + (goal - now) * u)) for u in np.linspace(0, 1, n + 1)[1:]], speed); now = goal
    T = at(0, 0, 0); w.jump(shift(T, w.cell[:3, 2] * .08)); w.set_jaw(w.WAIT, extra=0, keep=False); w.move(T, .7); w.shut(.030)
    go((0, lift, 0), .6); go((turn, lift, 0), .7); go((turn, lift, pull + L * (1 / math.cos(lift) - 1)), .5)
    for _ in range(12 if lag else 0):          # bent, the spring holds its eye off to one side: bring it over the pin first
        off = (peg - eye())[:2]; u = away[:2] / np.linalg.norm(away[:2])
        if np.linalg.norm(off) < .0015: break
        go((now[0] + .7 * (off @ [-u[1], u[0]]) / L, now[1], now[2] + .7 * (off @ u)), .4); w.wait(.04)
    for h in np.linspace(lift, 0, 18)[1:]:           # lower the eye over the pin, steering by where it really is
        off = (peg - eye())[:2]; u = away[:2] / np.linalg.norm(away[:2]); go((now[0] + .7 * (off @ [-u[1], u[0]]) / L, h, min(now[2] + .7 * (off @ u), pull + (.03 if lag else .011))), .4)
    w.wait(.1); w.relax(); w.set_jaw(w.WAIT, keep=False); w.stall = None; w.move(shift(w.cmd, w.cell[:3, 2] * .09)); w.wait(.3); return w


def handwheel(src, rec, key, how="side"):
    """Take a wheel by a lobe of its rim and walk the hand round with it, a whole turn."""
    name, _, _, LOBE, apart, width, far = WHEELS[key]; at = lambda a, out=0.0: rim(w, how, key, a, out); w = start(name, src, rec); n = A.wheel_body(w, name); w.use(f"{key}:{how}", width); w.set_jaw(w.WAIT, extra=0, keep=False); goal = 2 * math.pi; best = None
    for k in range(round(2 * math.pi / apart)):          # the lobe that leaves the wrist the longest way to go
        for q in w.solutions(at(LOBE + k * apart, far)):
            if best is None or q[w.WRIST] > best[0]: best = q[w.WRIST], LOBE + k * apart, q
    _, a, q = best; w.jump(at(a, far), q=q); done = 0.0
    for _ in range(6):
        w.move(at(a), .7); w.shut(width); turn = min(w.q[w.WRIST] - w.lo[w.WRIST] - .1, goal - done + rad(1))
        w.trace([at(a + turn * u) for u in np.linspace(0, 1, max(3, math.ceil(turn / .04)))[1:]]); w.wait(.1); a += turn; w.set_jaw(w.WAIT, extra=.05); w.stall = None; w.move(at(a, far)); done = w.angle(n)
        if done > goal - rad(3): break
        b = LOBE + done; b -= apart * math.floor((b - (a - (w.hi[w.WRIST] - w.q[w.WRIST]) + .1)) / apart); w.trace([at(a + (b - a) * u, far) for u in np.linspace(0, 1, 40)[1:]]); a = b
    w.wait(.3); return w


def button(src, rec, **k):
    """Once the cover stands, the hand draws back still curled: opening right behind it, its fingers would knock it shut again."""
    def begin(*a, **b):
        w = start(*a, **b); w.open = lambda *_, **__: w.relax(); return w
    k.setdefault("press", lambda w, B, h: w.face([B[0] - .006, B[1] + .014, h], 0))       # the arm on the far side from the cover
    return A.button(src, rec, start=begin, **k)


HAND = SoftHand
REACH = {"rows": (-.043, -.0215, 0), "skin": (.004, .012), "from": (.03, .09), "to": .175, "edges": ([0, -.045, .03], [0, -.045, .165], [0, .025, .17], [0, 0, .18], [0, .03, .02], [0, -.045, .09])}          # fingers across the palm, its face, the stretch along the hand
TURNED = {}
TASKS = {k: (n, partial(f, start=start)) for k, (n, f) in A.TASKS.items()}
TASKS.update({
    "thread-m8": ("thread_m8", rolled("thread-m8")),
    "peg-insertion": ("peg_insertion", rolled("peg-insertion")),
    "thread-m30": ("thread_m30", screw("thread_m30", "thread-m30", .046, .006, flat=-25.433, high=.03, roll=True)),
    "high-valve": ("gate_valve_large", partial(handwheel, key="high-valve")), "small-valve": ("gate_valve_small", partial(handwheel, key="small-valve")),
    "shock-absorber": ("shock_absorber", shock),
    "lamp": ("light_bulb", lamp), "drawer": ("drawer", drawer), "button-cover": ("button_cover", button), "key-lock": ("key_lock", key),
})
