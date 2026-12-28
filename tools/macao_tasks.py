"""The twelve HiveBoard tasks for the simulated floating Macao hand, over a board lying flat, done the way the trials show them: the end
of the thumb pushes the lever, the toggle, the button and the large wheel; the fingers hold what has to be carried; the open hand winds
what sits on a thread."""
import json, math
from functools import partial
import numpy as np
import anymal_tasks as A, softhand_tasks as T
from anymal_tasks import inside, rad
from anymal_world import R, mat, shift
from macao_world import Macao


def start(name, src, rec, **k):
    return Macao(name, src, rec, **{**T.PLACE[name], **k})


T.start = start; T.HAND = HAND = Macao          # the shared task code works with this hand from here on
REACH = {"rows": (-.033, -.011, .011), "skin": (.016, .022), "from": (.03, .115), "to": .150, "edges": ([.01, -.044, -.05], [.01, -.041, .02], [.01, -.041, .12], [.01, -.02, .14], [.01, .0, .15], [.153, .02, .047])}
PUSH = {"valve": (0, .026), "high-valve": (0, .0), "breaker": (0, .010), "button-cover": (0, 0)}          # heading of the hand; how far the thumb's middle is from what it pushes
CANDS = {}          # plans to try instead of the book's


def plan(w, key):
    return CANDS.get(key) or json.loads(w.BOOK.read_text())[key]


def valve(src, rec):
    """The thumb beside the lever's end, then round with it."""
    box = []
    class Ready(Exception): pass
    def begin(*a, **k):
        w = start(*a, **k); box.append(w); w.solutions = lambda *_: (_ for _ in ()).throw(Ready()); return w
    try: A.valve(src, rec, start=begin)
    except Ready: pass
    w = box[0]; del w.solutions; x = plan(w, "valve"); n = "ball_valve_lever"; C = np.linalg.inv(w.cell); V = w.cloud(n) @ C[:3, :3].T + C[:3, 3]; far = V[np.linalg.norm(V[:, :2], axis=1) > .05]; a0 = math.atan2(*far[:, [1, 0]].mean(0)); w.use(); w.wait(.2)
    at = lambda a, off, up=0.0: w.face(A.polar(x["r"], a0 - a) + off * A.polar(1, a0 - a + math.pi / 2) + [0, 0, far[:, 2].min() - x["low"] + up], x["yaw"] - x["with"] * a)
    F = at(0, .045, .08); w.jump(F, q=T.facing(w, F)); w.move(at(0, .045), .8); w.move(at(0, x["off"]), .8); w.trace([at(a, x["off"]) for a in np.linspace(0, rad(91.5), 50)[1:]], .8); w.wait(.2); w.move(at(rad(91), .045)); w.move(at(rad(91), .045, .08)); w.wait(.3); return w


def breaker(src, rec):
    """The thumb behind the toggle, then over with it."""
    box = []; keep = A.CLOSED
    class Ready(Exception): pass
    def begin(*a, **k):
        w = start(*a, **k); box.append(w); jaw = w.set_jaw; w.set_jaw = lambda *_, **__: (_ for _ in ()).throw(Ready()); return w
    try: A.breaker(src, rec, start=begin)
    except Ready: pass
    w = box[0]; del w.set_jaw; x = plan(w, "breaker"); n = "circuit_breaker_toggle"; w.use(); w.wait(.2); D = inside(w, w.T(n)); d = np.cross(D[:3, 1], [0, 0, 1]); d /= np.linalg.norm(d); a0 = w.angle(n)
    at = lambda a, s=0.0, up=0.0: w.face(D[:3, 3] + A.turned(np.eye(4), D[:3, 1], a, np.zeros(3))[:3, :3] @ (d * (s - x["off"]) + [0, 0, x["high"]]) + [0, 0, up], x["yaw"])
    F = at(0, -.03, .07); w.jump(F, q=T.facing(w, F)); w.move(at(0, -.03)); w.move(at(0), .7); full = rad(60) - a0; w.trace([at(a) for a in np.linspace(0, full + rad(x["over"]), 40)[1:]], .7); w.wait(.2); w.move(shift(w.cmd, w.cell[:3, 2] * .08)); w.wait(.3); return w


def big_wheel(src, rec):
    """The thumb down one of the wheel's loops, and round with it: the hand goes in a circle and need not turn."""
    name, r, z, first, apart, *_ = T.WHEELS["high-valve"]; w = start(name, src, rec); n = A.wheel_body(w, name); x = plan(w, "high-valve"); w.use(); w.wait(.2); a0 = first + x["loop"] * apart; at = lambda a, up=0.0: w.face(A.polar(x["r"], a) + [0, 0, z - x["low"] + up], x["yaw"] + x["with"] * (a - a0))
    F = at(a0, .08); w.jump(F, q=T.facing(w, F)); w.move(at(a0), .7); w.trace([at(a0 + t) for t in np.linspace(0, 2 * math.pi + rad(x["over"]), 160)[1:]], 1.0); w.wait(.2); w.move(at(a0 + 2 * math.pi + rad(x["over"]) - rad(4))); w.move(at(a0 + 2 * math.pi + rad(x["over"]) - rad(4), .09)); w.wait(.3); w.report = lambda: f"{math.degrees(w.angle(n)):.0f} deg"; return w


def button(src, rec):
    """The cover swung up by its sides, then the end of the thumb on the button."""
    x = CANDS.get("press") or json.loads(Macao.BOOK.read_text())["press"]
    def press(w, B, h): w.use(); return w.face([*B[:2], h], x["yaw"])
    return A.button(src, rec, start=opening, press=press, out=x["out"], lean=x["lean"])


def opening(*a, **k):
    w = start(*a, **k); k0 = w.T; w.handy = lambda F: F @ mat(r=R.from_euler("z", math.pi * plan(w, "press")["flip"])); jaw = w.set_jaw
    def first(F, **q): w.use("button-cover", .056); del w.jump; w.jump(F, **q)
    w.jump = first; w.open = lambda *_, **__: w.relax() or w.set_jaw(w.WAIT, keep=False); return w


def spring(src, rec):
    """The spring taken by its eye and laid over the pin."""
    return T.shock(src, rec, **json.loads(Macao.BOOK.read_text())["spring"])


def loose(key, name, width, up, flat=0.0, sym=60):
    """Taken from the table, started on its thread, then wound by the open hand."""
    return T.screw(name, key, width, up, flat=flat, sym=sym, high=.03, roll=True)


TASKS = {
    "valve": ("ball_valve", valve), "breaker": ("circuit_breaker", breaker), "high-valve": ("gate_valve_large", big_wheel), "small-valve": ("gate_valve_small", partial(T.handwheel, key="small-valve", how="top")),
    "button-cover": ("button_cover", button), "key-lock": ("key_lock", T.key), "drawer": ("drawer", T.drawer), "shock-absorber": ("shock_absorber", spring),
    **{k: (T.ROLLED[k][0], T.rolled(k, start)) for k in T.ROLLED},
}
GRIPS, SIDES = T.GRIPS, T.SIDES
