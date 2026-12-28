"""The HiveBoard tasks, start to finish, for the simulated Spot. Most of the work is shared with anymal_tasks.py."""
from functools import partial
import math
import numpy as np
import anymal_tasks as A
from anymal_tasks import deg, inside, pick, rad
from anymal_world import frame
from spot_world import Spot, CLOSED, R, mat, shift

LOOSE = (.84, .20)
PLACE = {
    "ball_valve": dict(yaw=0), "circuit_breaker": dict(yaw=0), "gate_valve_large": dict(yaw=0), "gate_valve_small": dict(yaw=0),
    "button_cover": dict(yaw=-60), "key_lock": dict(yaw=0, loose=LOOSE), "light_bulb": dict(cell=2, loose=(.86, .17)),
    "thread_m8": dict(loose=LOOSE), "thread_m30": dict(loose=LOOSE), "peg_insertion": dict(loose=LOOSE),
    "drawer": dict(yaw=120, loose=LOOSE), "shock_absorber": dict(yaw=0),
}


def start(name, src, rec):
    return Spot(name, src, rec, **PLACE[name])


FACE, PROUD = .038, .016      # the drawer's front when home, and how far out it is left for the push


def drawer(src, rec):
    """The handle is too shallow for this gripper: carry the drawer by its sides, then push it home with the shut hand."""
    w = start("drawer", src, rec); w.assembly(); w.compile(); w.wait(.2); d = w.cfg["demo"]; S = w.cell @ w.seat; width = .039
    w.report = lambda: "part vs seat %s mm, off %.1f deg" % (np.round((inside(w, w.T(w.part)) @ np.linalg.inv(w.seat))[:3, 3] * 1000, 1), deg(np.linalg.norm(R.from_matrix(S[:3, :3].T @ w.T(w.part)[:3, :3]).as_rotvec())))
    M = w.T(w.part) @ np.linalg.inv(w.seat); g = (M @ [.0025, 0, FACE - .002, 1])[:3]; pick(w, g, math.atan2(M[1, 0], M[0, 0]), width, spare=.03)
    pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat
    path = [np.array(p, float) for p in d["guide_path"]]; path[-1][2] = PROUD; top = path[0] + [0, 0, .015, 0]
    Hold = np.linalg.inv(w.T(w.part)) @ w.cmd; w.move(shift(w.cmd, [0, 0, .12])); T = shift(at(top) @ Hold, w.cell[:3, 2] * .05); found = w.solutions(T)
    if not found: raise RuntimeError("drawer: cannot face the housing")
    w.jump(T, q=min(found, key=lambda q: abs(q[5])), lift=.3); w.aim(w.part, at(top), .5, 5); dense = [path[0]]
    for a, b in zip(path, path[1:]):
        n = max(2, math.ceil(max(np.linalg.norm(b[:3] - a[:3]) / .001, abs(b[3] - a[3]) / 1.5))); dense += [a + (b - a) * u for u in np.linspace(0, 1, n + 1)[1:]]
    w.carry(w.part, [at(t) for t in dense], .35, A.GAIN, A.TWIST); w.relax(); w.open(width + .03); w.move(w.cmd @ mat((0, 0, -.07)))
    yaw = math.atan2(*inside(w, w.cmd)[[1, 0], 1]); push = lambda h: w.poke([.0085, .001, FACE + h], yaw)        # on the face, beside the handle
    w.move(push(PROUD + .03)); w.move(push(PROUD + .003), .7); w.move(push(-.0015), .3); w.wait(.2); w.move(push(.07)); w.wait(.3)
    return w


def press(w, button, height):
    """The tongue on the button; the hand's flat underside faces the open lid, which stands right beside it."""
    return w.poke([button[0], button[1], height], -math.pi / 2)


HOLD, RAISE = .061, .012      # where along the spring the hand takes it, and how high above its axis
PULL = .011                   # m the hand may draw the spring out beyond what reaching the pin takes
LIFT = 13                     # degrees the spring is tipped off the board to pass over the pin
GRIP = .012                   # a light squeeze: the coil has to slide through while the spring is drawn out
LOW = 5                       # degrees left when the eye is on the pin's tip: lower, and the long finger would meet the board


SIDE = 1      # which side of the spring the finger is on


def shock(src, rec):
    """Hold the spring round its coil and collar and move the hand exactly as the spring swings, lifts and stretches."""
    w, eye, peg, s = A.spring(src, rec, start, collar=True); width = .030; e0 = eye(); C = inside(w, w.T("shock_absorber_segment0")); o = C[:3, 3]
    a0 = math.atan2(e0[1] - o[1], e0[0] - o[0]); hand = np.linalg.inv(w.cell) @ w.face(o + A.polar(HOLD, a0) + [0, 0, e0[2] - o[2] + RAISE], a0 + SIDE * math.pi / 2)
    axis = lambda a: np.array([-math.sin(a), math.cos(a), 0])
    def at(turn, lift, pull):       # the grasp carried along with the spring
        T = mat(o) @ mat(r=R.from_rotvec([0, 0, turn])) @ mat(r=R.from_rotvec(-lift * axis(a0))) @ mat(A.polar(pull, a0) - o) @ hand; return w.cell @ T
    w.jump(shift(w.cell @ hand, w.cell[:3, 2] * .08)); w.set_jaw(w.close_to(width + .025), extra=0); w.move(w.cell @ hand, .7); w.shut(width, GRIP)
    away, L = peg - o, np.linalg.norm((e0 - o)[:2]); turn = (math.atan2(away[1], away[0]) - a0 + math.pi) % (2 * math.pi) - math.pi; pull = np.linalg.norm(away[:2]) - L
    lift = rad(LIFT); now = np.zeros(3)
    def go(goal, speed):
        nonlocal now
        n = max(4, math.ceil(np.abs((np.array(goal) - now) / [.04, .02, .001]).max())); w.trace([at(*(now + (np.array(goal) - now) * u)) for u in np.linspace(0, 1, n + 1)[1:]], speed); now = np.array(goal, float)
    go((0, lift, 0), .6); go((turn, lift, 0), .7); go((turn, lift, pull + L * (1 / math.cos(lift) - 1)), .5)
    for h in np.linspace(lift, rad(LOW), 14)[1:]:       # lower the eye over the pin, steering by where it really is
        off = (peg - eye())[:2]; u = away[:2] / np.linalg.norm(away[:2]); go((now[0] + .7 * (off @ [-u[1], u[0]]) / L, h, min(now[2] + .7 * (off @ u), pull + PULL)), .4)
    w.relax(); w.open(width + .025); w.move(w.cmd @ mat((0, 0, -.08))); w.set_jaw(CLOSED, keep=False)
    c = o + (peg - o) * .72; yaw = math.atan2(away[1], away[0]) + SIDE * math.pi / 2; down_to = lambda h: w.poke([c[0], c[1], e0[2] + .015 + h], yaw)       # press the collar down
    w.move(down_to(.05)); w.move(down_to(.012), .7); w.move(down_to(-.0015), .3); w.wait(.2); w.move(down_to(.07)); w.wait(.3)
    return w


def handwheel(src, rec, r=.054, squeeze=.05, span=90, lean=rad(35)):
    """Pinch the rim of the large wheel from its edge, one jaw behind it and one in front, and walk the hand round with it."""
    w = start("gate_valve_large", src, rec); n = A.wheel_body(w, "gate_valve_large"); C = np.linalg.inv(w.cell); V = w.cloud(n) @ C[:3, :3].T + C[:3, 3]
    rim = V[np.linalg.norm(V[:, :2], axis=1) > .045]; z = (rim[:, 2].min() + rim[:, 2].max()) / 2; width = float(np.ptp(rim[:, 2])); wide = width + .03
    lobes = rad(30)          # the first of its six lobes; the hand takes the middle of one, leaning in from the front
    def at(a, out=0.0):
        way = -A.polar(math.cos(lean), a) - [0, 0, math.sin(lean)]; return w.cell @ frame(A.polar(r, a) + [0, 0, z] - way * out, way, A.polar(math.sin(lean), a) - [0, 0, math.cos(lean)])
    a = -rad(90); T = at(a, .11); w.jump(T, q=min(w.solutions(T), key=lambda q: abs(q[5]))); w.set_jaw(w.close_to(wide), extra=0); goal = 2 * math.pi; done = 0.0
    while True:
        w.move(at(a), .7); w.shut(width, squeeze); turn = min(rad(span) - a, goal - done + rad(1)); n0 = w.angle(n)
        w.trace([at(a + turn * u) for u in np.linspace(0, 1, max(3, math.ceil(turn / .04)))[1:]]); w.wait(.1); w.open(wide); a += turn; w.move(at(a, .05)); done = w.angle(n)
        if done > goal - rad(3): break
        b = lobes + done; b -= rad(60) * math.floor((b + rad(span) + rad(3)) / rad(60)); w.trace([at(a + (b - a) * u, .05) for u in np.linspace(0, 1, 40)[1:]]); a = b
    w.wait(.3)
    return w


TASKS = {k: (n, partial(f, start=start)) for k, (n, f) in A.TASKS.items()}
TASKS.update({
    # wide parts are held near their outer edge, right over the tongue's tooth: the slanted finger then has no lever to tip them
    "thread-m30": ("thread_m30", partial(A.screw("thread_m30", .046, .022, flat=-25.433, spare=.018), start=start)),
    # thin or low parts: the hand leans so that the long finger and the tongue reach the bench together
    "peg-insertion": ("peg_insertion", partial(A.screw("peg_insertion", .005, .022, symmetry=10, spare=.02, tilt=-rad(10), again=(.035, -rad(10)), drag=.02), start=start)),
    "thread-m8": ("thread_m8", partial(A.screw("thread_m8", .013, .003, spare=.012, squeeze=.08, tilt=-rad(15), again=(.016, -rad(8)), drag=.02), start=start)),
    "button-cover": ("button_cover", partial(A.button, start=start, press=press, out=.016, squeeze=.03)),
    "valve": ("ball_valve", partial(A.valve, start=start, outer=.006)),
    "key-lock": ("key_lock", partial(A.key, start=start, yaw=-math.pi / 2, width=.024, steer=True)),       # by the edges of its bow: across its thickness the slanted finger tips it
    "shock-absorber": ("shock_absorber", shock),
    "drawer": ("drawer", drawer),
    "breaker": ("circuit_breaker", partial(A.breaker, start=start, high=.008, over=10)),
    "high-valve": ("gate_valve_large", handwheel),
})
