"""The twelve HiveBoard tasks, start to finish, for the simulated ANYmal (DynaArm and Robotiq 2F-140, upright board)."""
import math, xml.etree.ElementTree as ET
import numpy as np
from anymal_world import Anymal, BENCH, CLOSED, down, frame, mat, shift, turned, R, PART, FIXED, HINGED, fmt
from so101_world import RATE, obj_pieces, quat

rad, deg = math.radians, math.degrees
polar = lambda r, a, z=0.0: np.array([r * math.cos(a), r * math.sin(a), z])
AXIS = R.from_matrix  # rotation of a 3x3
# where each module sits: cell, turn of the module, and where its loose part lies
PLACE = {
    "ball_valve": dict(yaw=0), "circuit_breaker": dict(yaw=0), "gate_valve_large": dict(yaw=0), "gate_valve_small": dict(yaw=0),
    "button_cover": dict(yaw=-120), "key_lock": dict(yaw=0, loose=(.66, .20)), "light_bulb": dict(cell=2, loose=(.68, .17)),
    "thread_m8": dict(loose=(.66, .20)), "thread_m30": dict(loose=(.66, .20)), "peg_insertion": dict(loose=(.66, .20)),
    "drawer": dict(yaw=120, loose=(.66, .20)), "shock_absorber": dict(yaw=0),
}


def start(name, src, rec):
    return Anymal(name, src, rec, **PLACE[name])


def inside(w, T):
    return np.linalg.inv(w.cell) @ T


def pick(w, p, yaw, width, spare=.03, clear=.09, squeeze=.05, tilt=0.0):
    """Come down on a part lying on the bench and close on it; `p` is where the fingertips go, `tilt` leans the hand towards one finger."""
    w.stall = None; T = down(p, yaw); T = turned(T, T[:3, 0], tilt, T[:3, 3]); w.jaw_goal = w.close_to(width + spare)
    w.jump(shift(T, [0, 0, clear])); w.set_jaw(w.jaw_goal, extra=0); w.move(T, .7); w.shut(width, squeeze)


def to_wall(w, yaw, p, high=.12, lift=.3):
    """Lift, then swing the held part round until it faces the board over p (module frame)."""
    w.move(shift(w.cmd, [0, 0, high]))
    T = w.face(p, yaw); w.jump(T, q=pose_for(w, T), lift=lift)


def pose_for(w, T, sense=-1):
    """Arm pose for T whose wrist has the most room left; sense -1 winds clockwise, +1 anticlockwise, seen from the robot."""
    found = w.solutions(T)
    if not found: raise RuntimeError(f"{w.task}: cannot face {np.round(T[:3, 3], 3)}")
    return min(found, key=lambda q: -sense * q[w.WRIST])


# -------------------------------------------------------------------- threads
def screw(name, width, grip_z, flat=0.0, symmetry=60, spare=.014, squeeze=.05, tilt=0.0, again=None, drag=None):
    def run(src, rec, start=start):
        w = start(name, src, rec); w.assembly(); w.thread()
        if drag:                    # a printed thread rubs: let go of, a small part stays where it was turned to
            j = next(j for j in w.world.iter("joint") if j.get("name") == "thread_turn"); j.set("frictionloss", str(drag))
        w.compile(); w.wait(.2)
        P = w.T(w.part); travel = w.th["travel"]; yaw = math.atan2(P[1, 0], P[0, 0]) + rad(flat)
        yaw += rad(symmetry) * round((math.pi / 2 - yaw) / rad(symmetry))
        pick(w, P[:3, 3] + [0, 0, grip_z], yaw, width, spare, squeeze=squeeze, tilt=tilt)
        z0 = w.seat[2, 3]; to_wall(w, w.START, (0, 0, z0 + travel + .05 + grip_z))
        seated = lambda h: w.cell @ mat((0, 0, h), R.from_euler("z", w.nut()[3])) @ w.seat
        w.aim(w.part, seated(travel + .008), .6); h = travel + .008
        while not w.engaged and h > travel - .006:
            h -= .001; w.carry(w.part, [seated(h)], .25)
        w.relax()
        if not w.engaged: raise RuntimeError(f"{name}: thread did not start, nut at {np.round(w.nut(), 4)}")
        if again is not None:       # started, the thread holds the part: let go, come back, and hold it anew: `again` is how high above its seat, and the hand's lean
            w.wait(.1); w.open(width + spare); w.move(w.cmd @ mat((0, 0, -w.BACK))); lean = mat(r=R.from_euler("x", again[1])); T = w.face([0, 0, z0 + w.depth() + again[0] + w.BACK], w.START) @ lean; w.jump(T, q=pose_for(w, T), lift=.1)
            w.move(w.face([0, 0, z0 + w.depth() + again[0]], w.START) @ lean, .8); w.shut(width, squeeze); wind(w, lambda: z0 + w.depth() + again[0], width, flat, symmetry, spare, squeeze, tilt=again[1]); return w
        wind(w, lambda: z0 + w.depth() + grip_z, width, flat, symmetry, spare, squeeze, tilt=tilt)
        return w
    return run


def blend(A, B, u):
    a, b = R.from_matrix(A[:3, :3]), R.from_matrix(B[:3, :3]); return mat(r=a * R.from_rotvec((a.inv() * b).as_rotvec() * u))


def wind(w, height, width, flat, symmetry, spare, squeeze=.05, end=.0004, retreat=.06, tilt=0.0):
    """Turn an engaged part home, letting go and reaching back between strokes."""
    k = w.th["pitch"] / 2 / math.pi; c = inside(w, w.cmd); yaw = math.atan2(c[1, 1], c[0, 1]); over = height() - w.depth()
    lean = mat(r=R.from_euler("x", tilt)); held = np.linalg.inv(w.face(c[:3, 3], yaw)) @ w.cmd; held[:3, 3] = 0          # how the hand leans from square on: as it holds the part now, and once it regrips
    if np.linalg.norm(R.from_matrix(held[:3, :3]).as_rotvec()) < rad(10): held = lean
    for lap in range(40):
        d0 = w.depth(); turn = min(w.hi[w.WRIST] - .05 - w.q[w.WRIST], d0 / k + rad(8)); n = max(2, math.ceil(turn / .1)); p0 = c[:3, 3]
        w.trace([w.face([*(p0[:2] * (1 - min(1, 3 * u))), max(d0 - k * turn * u, 0) + over], yaw - turn * u) @ held for u in np.linspace(0, 1, n + 1)[1:]])
        yaw -= turn
        if w.depth() <= end: break
        w.open(width + spare, extra=.04)
        N = inside(w, w.T(w.part)); own = math.atan2(N[1, 0], N[0, 0]) + rad(flat); s = rad(symmetry)
        new = own + s * math.floor((yaw + (w.q[w.WRIST] - w.lo[w.WRIST]) - .06 - own) / s)
        z = w.depth() + over; w.spin(yaw, new, lambda a, u: w.face([0, 0, z], a) @ blend(held, lean, u)); held = lean; yaw = new; w.shut(width, squeeze); c = inside(w, w.face([0, 0, w.depth() + over], yaw))
    w.wait(.2); w.open(width + spare); w.move(w.cmd @ mat((0, 0, -retreat))); w.wait(.3)


def lamp(src, rec, start=start):
    """Lift the bulb by its globe, slide its thread into the socket, then come round behind it and wind."""
    w = start("light_bulb", src, rec); w.assembly(); w.thread()
    j = next(j for j in w.world.iter("joint") if j.get("name") == "thread_turn"); j.set("frictionloss", "0.1"); j.set("armature", "0.002")     # a lamp thread drags: let go of, the bulb stays put
    A = np.linalg.inv(w.seat)[:3, 2]                                    # screw axis in the bulb's frame, away from the socket
    b = next(b for b in w.world if b.get("name") == w.part); b.set("quat", fmt(quat(mat(r=R.from_euler("z", math.pi - math.atan2(A[1], A[0])))))); w.compile(); w.wait(.3)
    P = np.linalg.inv(w.T(w.part)); V = w.cloud(w.part); V = V @ P[:3, :3].T + P[:3, 3]; along = V @ A
    off = V - np.outer(along, A); low = off[along < along.min() + .02]; mid = (low.min(0) + low.max(0)) / 2; globe = mid + A * (along.max() - .0275)
    ctr = lambda T: (T @ np.r_[globe, 1])[:3]; g = ctr(w.T(w.part)); width = .055
    pick(w, g - [0, 0, .012], math.pi / 2, width); travel = w.th["travel"]
    seated = lambda h: w.cell @ mat((0, 0, h), R.from_euler("z", w.nut()[3])) @ w.seat
    H = np.linalg.inv(w.T(w.part)) @ w.cmd; w.move(shift(w.cmd, [0, 0, .10]))
    w.move(seated(travel + .05) @ H); w.aim(w.part, seated(travel + .012), .6); h = travel + .012
    while not w.engaged and h > travel - .006:
        h -= .001; w.carry(w.part, [seated(h)], .25)
    w.relax()
    if not w.engaged: raise RuntimeError(f"bulb did not start: {np.round(w.nut(), 4)}")
    w.wait(.1); w.open(width + .035); w.move(shift(w.cmd, [0, 0, w.BACK]))
    top = inside(w, mat(ctr(w.T(w.part))))[2, 3] - w.depth()            # globe centre above the plate once seated
    T = w.face([0, 0, top + w.depth() + w.BACK], w.START); w.jump(T, q=pose_for(w, T), lift=.3)
    w.move(w.face([0, 0, top + w.depth() - .010], w.START), .8); w.shut(width)
    wind(w, lambda: top + w.depth() - .010, width, 0, 5, .02, retreat=.08)
    return w


# -------------------------------------------------------------------- mechanisms
def valve(src, rec, start=start, outer=None):
    w = start("ball_valve", src, rec); b = w.fixed(w.part_named("_base")); w.hull(b, "ball_valve/valve_Mesh.obj", w.own("_base"), FIXED)
    b = w.hinged(w.part_named("_lever"), (1, 0, 0), range="-1.5708 0", damping=.1, frictionloss=.02)
    w.hull(b, "ball_valve/valve_Mesh_1.obj", w.own("_lever"), HINGED); w.compile()
    w.report = lambda: f"lever {deg(w.angle('ball_valve_lever')):.1f} deg"
    C = np.linalg.inv(w.cell); V = w.cloud("ball_valve_lever") @ C[:3, :3].T + C[:3, 3]; far = V[np.linalg.norm(V[:, :2], axis=1) > .05]
    a0 = math.atan2(*far[:, [1, 0]].mean(0)); r = .082; across = far @ [-math.sin(a0), math.cos(a0), 0]; width = float(np.ptp(across)); z = far[:, 2].min() - .004 if outer is None else far[:, 2].max() - outer
    at = lambda a: w.face(polar(r, a, z), a + math.pi / 2)
    T = at(a0); q = min(w.solutions(T), key=lambda q: abs(q[w.WRIST] - w.MIDDLE)); w.jump(shift(T, w.cell[:3, 2] * .08)); w.set_jaw(w.close_to(width + .03), extra=0); w.move(at(a0), .8)
    w.shut(width, .03); w.trace([at(a0 - u) for u in np.linspace(0, rad(90), 60)[1:]]); w.wait(.2)
    w.open(width + .03); w.move(w.cmd @ mat((0, 0, -.08))); w.wait(.3)
    return w


HIGH, OVER = .010, 4       # height of the shut hand's end above the toggle's hinge; degrees it pushes past the stop


def breaker(src, rec, start=start, high=HIGH, over=OVER):
    w = start("circuit_breaker", src, rec); f = "circuit_breaker/breaker_tn__"
    b = w.fixed(w.part_named("_base")); w.hull(b, f + "corpo1_dC_Corpo1_Mesh.obj", w.own("_base"), FIXED)
    b = w.hinged(w.part_named("_toggle"), (0, 1, 0), range="0 1.0472", damping=.06, frictionloss=.01); w.hull(b, f + "Alavanca1_zH_Corpo1_Mesh.obj", w.own("_toggle"), HINGED); w.compile()
    n = "circuit_breaker_toggle"; w.report = lambda: f"toggle {deg(w.angle(n)):.1f} deg"
    T = inside(w, w.T(n)); push = np.cross(T[:3, 1], [0, 0, 1]); push /= np.linalg.norm(push); o = T[:3, 3]; yaw = math.atan2(push[1], push[0]) + math.pi / 2
    at = lambda s, low=0.0: w.face(o + push * s + [0, 0, high - low], yaw)
    w.set_jaw(CLOSED, extra=0, keep=False); s = -.055; w.jump(shift(at(s), w.cell[:3, 2] * .07)); w.move(at(s))
    a0 = w.angle(n); b = w.m.body(n).id; hit = lambda: [np.array(c.pos) for c in w.d.contact[:w.d.ncon] if b in w.m.geom_bodyid[c.geom]]
    while not (P := hit()) and s < .06: s += .0008; w.q = w.solve(at(s), w.q); w.step()
    # from there the hand travels round the hinge with the toggle: pushed in a straight line, the grippy rubber would wedge it
    p = inside(w, mat(np.mean(P, 0)))[:3, 3] - o; r = np.array([p @ push, p[2]]); full = rad(60) - a0 + rad(over); N = round(1.1 * RATE)
    for k in range(1, N + 1):
        u = k / N; a = full * u * u * (3 - 2 * u); d = np.array([math.cos(a) * r[0] + math.sin(a) * r[1], math.cos(a) * r[1] - math.sin(a) * r[0]]) - r
        T = at(s + d[0], -d[1]); w.q = w.solve(T, w.q); w.cmd = T; w.step()
    w.wait(.1); w.move(shift(w.cmd, w.cell[:3, 2] * .08)); w.wait(.3)
    return w


def wheel_body(w, name):
    g = w.cfg["gate_valve"]; mesh = w.cfg["objects"]["mesh"]
    b = w.fixed(w.part_named("_base")); w.hull(b, f"{name}/{mesh['base_file']}", w.own("_base"), FIXED, 1.6)
    b = w.hinged(w.part_named("_wheel"), (0, 0, 1), mass=w.cfg["objects"]["wheel"]["mass"], inertia=2e-4, range="0 6.4", damping=g["damping"], frictionloss=g["friction"])
    w.hull(b, f"{name}/{mesh['wheel_file'][:-4]}_coacd.obj", w.own("_wheel"), HINGED, g["contact_friction"], split=True); w.compile()
    n = "gate_valve_wheel"; w.report = lambda: f"wheel {deg(w.angle(n)):.1f} deg"; return n


def wheel(name, lobe, into, spare=.012, squeeze=.04):
    """Take a handwheel round its rim and wind it one full turn."""
    def run(src, rec, start=start):
        w = start(name, src, rec); n = wheel_body(w, name)
        C = np.linalg.inv(w.cell); V = w.cloud(n) @ C[:3, :3].T + C[:3, 3]; rim = V[np.linalg.norm(V[:, :2], axis=1) > .6 * np.linalg.norm(V[:, :2], axis=1).max()]
        spread = [np.ptp(rim @ polar(1, a)) for a in np.linspace(0, math.pi, 181)]; best = rad(int(np.argmin(spread) if lobe == "narrow" else np.argmax(spread))); width = float(min(spread) if lobe == "narrow" else max(spread))
        z = rim[:, 2].min() - into
        def grab(limit):          # finger yaw on that diameter, wrist wound back
            a = best + w.angle(n); T = w.face([0, 0, z], a + math.pi * math.floor((limit - a) / math.pi)); return T
        T = grab(w.FIRST); q = pose_for(w, shift(T, w.cell[:3, 2] * .06), 1); w.jump(shift(T, w.cell[:3, 2] * .06), q=q); w.set_jaw(w.close_to(min(width + spare, w.WIDEST)), extra=0)
        goal = 2 * math.pi
        for lap in range(6):
            w.move(T, .7); w.shut(width, squeeze); c = inside(w, T); yaw = math.atan2(c[1, 1], c[0, 1])
            turn = min(goal - w.angle(n) + rad(2), 2 * math.pi)
            sense = 1; room = w.q[w.WRIST] - w.lo[w.WRIST] - .05; turn = min(turn, room)
            w.trace([w.face([0, 0, z], yaw + turn * u) for u in np.linspace(0, 1, max(3, math.ceil(turn / .08)))[1:]]); w.wait(.1)
            w.open(min(width + spare, w.WIDEST)); w.move(w.cmd @ mat((0, 0, -.05)))
            if w.angle(n) > goal - rad(4): break
            a = best + w.angle(n); T = w.face([0, 0, z], a - math.pi * math.floor((a - (yaw + turn - (w.hi[w.WRIST] - w.q[w.WRIST]) + .06)) / math.pi)); w.spin(yaw + turn, a - math.pi * math.floor((a - (yaw + turn - (w.hi[w.WRIST] - w.q[w.WRIST]) + .06)) / math.pi), lambda a, u: w.face([0, 0, z + .05], a))
        w.wait(.3)
        return w
    return run


SMOOTH = .6         # rubber on the lid's smooth printed sides: it must be able to turn between the fingers
ARC = 100           # how far the lid is swung, deg
DRAG = .03           # N m of drag in the cover's printed hinge: enough to hold the 82 g lid up when it opens upwards


def button(src, rec, start=start, press=None, out=.0115, squeeze=.10, lean=.5):
    """Swing the cover up by its sides, leave it standing on its own hinge, and press the button with the shut hand."""
    w = start("button_cover", src, rec); c = w.cfg["button_cover"]; f = "button_cover/button-cover_tn__"
    b = w.fixed(w.part_named("_base")); w.hull(b, f + "corpo1_dC_Corpo1_Mesh_coacd.obj", w.own("_base"), FIXED, 1.6, split=True)
    b = w.hinged(w.part_named("_button"), (1, 0, 0), kind="slide", mass=.0377, inertia=1e-5, com=(.009, 0, 0), range="-0.005 0", stiffness=c["button_stiffness"], damping=c["button_damping"], frictionloss=c["button_friction"])
    for r, lo, hi in w.cfg["objects"]["parts"]["button"]["discs"]:
        w.solid(b, HINGED, 1.6, type="cylinder", size=fmt((r, (hi - lo) / 2)), pos=fmt(((hi + lo) / 2, 0, 0)), quat="0.70710678 0 0.70710678 0")
    b = w.hinged(w.part_named("_lid"), (0, 0, 1), mass=.0824, inertia=5e-5, com=c["urdf"]["lid_center_of_mass"], range="0 1.9199", damping=c["lid_damping"], frictionloss=DRAG)
    w.hull(b, f + "Tampa1_dC_Corpo1_Mesh_coacd.obj", w.own("_lid"), HINGED, 1.6, split=True); w.compile()
    j = w.m.jnt_dofadr[w.m.body("button_cover_lid").jntadr[0]]; w.m.dof_solref[j] = .002, 1; w.m.dof_solimp[j, :3] = .999, .9999, .001        # dry friction that really holds, without creeping
    for g in range(w.m.ngeom):
        if w.m.body(w.m.geom_bodyid[g]).name == "button_cover_lid": w.m.geom_friction[g, 0] = SMOOTH; w.m.geom_priority[g] = 1
    lid, but = "button_cover_lid", "button_cover_button"; w.report = lambda: f"lid {deg(w.angle(lid)):.1f} deg, pressed {-1000 * w.angle(but):.1f} mm"
    w.wait(.1); L = w.T(lid) @ mat(r=R.from_euler("z", -w.angle(lid))); grip = np.array([.044, out, 0]); width = .056; axis = L[:3, 2]; wall = -w.cell[:3, 2]
    at = lambda a, lean: turned(frame((L @ mat(r=R.from_euler("z", a)) @ np.r_[grip, 1])[:3], wall, axis), axis, lean, (L @ mat(r=R.from_euler("z", a)) @ np.r_[grip, 1])[:3])
    F = np.linalg.inv(at(0, 0)) @ w.handy(at(0, 0)); plain = at; at = lambda a, lean: plain(a, lean) @ F
    w.jump(shift(at(0, 0), w.cell[:3, 2] * .08)); w.set_jaw(w.close_to(width + .02), extra=0); w.move(at(0, 0), .7); w.shut(width, squeeze)
    w.trace([at(a, lean * a) for a in np.linspace(0, rad(ARC), 50)[1:]], .8)
    w.wait(.1)
    w.open(width + .03); w.move(w.cmd @ mat((0, 0, -.09)))
    w.set_jaw(CLOSED, extra=0, keep=False); B = inside(w, w.T(but))[:3, 3]; V = w.cloud(but); top = ((V - w.cell[:3, 3]) @ w.cell[:3, 2]).max()
    up = inside(w, mat(r=R.from_matrix(np.eye(3))))[:3, :3] @ axis; T = (lambda h: w.face([*B[:2], top + h], math.atan2(up[1], up[0]))) if press is None else (lambda h: press(w, B, top + h))
    w.jump(T(.09)); w.move(T(.003), .8); w.move(T(-.0055), .3); w.wait(.5)
    return w


def key(src, rec, start=start, yaw=0.0, width=.007, steer=False):
    w = start("key_lock", src, rec); o = w.cfg["objects"]["parts"]; k = w.cfg["key_lock"]; fr = k["contact_friction"]
    b = w.fixed(w.part_named("_base")); body, plug, way = o["body"], o["plug"], o["keyway"]
    for ax in (0, 1):
        for sg in (-1, 1):
            wall = (body[("half_x", "half_y")[ax]] - plug["clearance"]) / 2; half = [body["half_x"], body["half_y"], body["height"] / 2]; half[ax] = wall
            off = [0, 0, body["height"] / 2]; off[ax] = sg * (plug["clearance"] + wall); w.solid(b, FIXED, fr, type="box", size=fmt(half), pos=fmt(off))
    T = w.cell @ mat((0, 0, body["height"])); q = ET.SubElement(w.world, "body", name="barrel", pos=fmt(T[:3, 3]), quat=fmt(quat(T)))
    ET.SubElement(q, "inertial", pos="0 0 0", mass=str(o["barrel_mass"]), diaginertia="1e-5 1e-5 1e-5")
    ET.SubElement(q, "joint", name="barrel_joint", type="hinge", axis="0 0 1", range=f"0 {k['turn_limit']}", damping=str(k["barrel_damping"]), frictionloss="0.002", solreflimit="0.004 1")
    hx, hy, wl, dp = way["half_x"], way["half_y"], way["wall"], way["depth"]
    for ax in (0, 1):
        for sg in (-1, 1):
            half = [hx + wl, hy + wl, dp / 2]; half[ax] = wl / 2; off = [0, 0, -dp / 2]; off[ax] = sg * ((hx, hy)[ax] + wl / 2); w.solid(q, FIXED, .4, type="box", size=fmt(half), pos=fmt(off))
    w.solid(q, FIXED, .4, type="box", size=fmt((hx + wl, hy + wl, wl / 2)), pos=fmt((0, 0, -dp - wl / 2)))
    K = o["key"]; b = w.free("key", mat((*w.loose, w.TABLE + .0003)), .02, .06)
    w.solid(b, PART, fr, type="box", pos=fmt(K["tip_center"]), size=fmt(K["tip_half"])); w.solid(b, PART, fr, type="cylinder", pos=fmt(K["shaft_center"]), size=fmt((K["shaft_radius"], K["shaft_half_length"])))
    w.solid(b, PART, fr, type="box", pos=fmt(K["bow_center"]), size=fmt(K["bow_half"])); w.compile(); w.wait(.2)
    w.report = lambda: f"key at {np.round(inside(w, w.T('key'))[:3, 3] * 1000, 1)} mm, barrel {deg(w.angle('barrel')):.1f} deg"
    P = w.T("key"); H = body["height"]; pick(w, P[:3, 3] + [0, 0, .068], yaw, width, spare=.03)
    S = lambda h, a=0.0: w.cell @ mat((0, 0, H + h), R.from_euler("z", a)); to_wall(w, yaw, (0, 0, H + .15 + .068), lift=.6)     # high: the key hangs far below the hand
    w.aim("key", S(.09), .7, 2); w.aim("key", S(.012), .5, 4)       # line up well clear of the board, then go straight in
    w.carry("key", [S(h) for h in np.arange(.011, -.0106, -.001)], .3)
    c = w.cmd.copy()
    if steer: w.glide("key", lambda u: S(-.0106, rad(96) * u), 3.0); w.wait(.1)
    else: w.trace([turned(c, w.cell[:3, 2], a, w.cell[:3, 3]) for a in np.linspace(0, rad(96), 40)[1:]], .7); w.wait(.1)
    w.open(width + .038); w.move(w.cmd @ mat((0, 0, -.08))); w.wait(.3)
    return w


GAIN, TWIST = .3, .12      # how eagerly the hand corrects the drawer, and by how much at most (rad)


def drawer(src, rec, start=start):
    w = start("drawer", src, rec); w.assembly(); w.compile(); w.wait(.2); d = w.cfg["demo"]; S = w.cell @ w.seat
    w.report = lambda: "part vs seat %s mm, off %.1f deg" % (np.round((inside(w, w.T(w.part)) @ np.linalg.inv(w.seat))[:3, 3] * 1000, 1), deg(np.linalg.norm(AXIS(S[:3, :3].T @ w.T(w.part)[:3, :3]).as_rotvec())))
    h = np.array(d["handle"]); grip = np.array([-h[2], h[1], h[0]]); M = w.T(w.part) @ np.linalg.inv(w.seat)      # module axes carried by the part
    g = (M @ np.r_[grip - [0, 0, .0035], 1])[:3]; pick(w, g, math.atan2(M[1, 0], M[0, 0]), .005, spare=.03)
    pin = np.array(d["pin_axis"]); at = lambda t: w.cell @ mat(pin + t[:3]) @ mat(r=R.from_euler("y", t[3], degrees=True)) @ mat(-pin) @ w.seat
    path = [np.array(p, float) for p in d["guide_path"]]; top = path[0] + [0, 0, .015, 0]
    Hold = np.linalg.inv(w.T(w.part)) @ w.cmd; w.move(shift(w.cmd, [0, 0, .12])); T = shift(at(top) @ Hold, w.cell[:3, 2] * .05); found = w.solutions(T)
    if not found: raise RuntimeError("drawer: cannot face the housing")
    w.jump(T, q=min(found, key=lambda q: abs(q[w.WRIST] - w.MIDDLE)), lift=.3); w.aim(w.part, at(top), .5, 5); dense = [path[0]]
    for a, b in zip(path, path[1:]):
        n = max(2, math.ceil(max(np.linalg.norm(b[:3] - a[:3]) / .001, abs(b[3] - a[3]) / 1.5))); dense += [a + (b - a) * u for u in np.linspace(0, 1, n + 1)[1:]]
    w.carry(w.part, [at(t) for t in dense], .35, GAIN, TWIST); w.wait(.2); w.open(.03); w.move(w.cmd @ mat((0, 0, -.08))); w.wait(.3)
    return w


PIN = .0039      # the printed pin; the ring around it is 4.85 mm inside


def spring(src, rec, start, collar=False):
    """The spring hanging from its clamp, and the pin it goes on."""
    w = start("shock_absorber", src, rec); s = w.cfg["shock_absorber"]; f = "shock_absorber/"
    b = w.fixed(w.part_named("_clamp"))
    if collar:                          # the clamp's ears stand beside the coil, within reach of a wide hand
        n = w.part_named("_clamp"); P = w.own("_clamp"); file = next(c for c in w.spec[n] if "TriangleMesh" in c["kind"]); path = file["filename"] if file["filename"].startswith("/") else w.source / file["filename"]
        V = np.concatenate(obj_pieces(path)) * file["scale"]; V = V @ P[:3, :3].T + P[:3, 3]; ears = V[V[:, 2] > .0155]
        for a in np.linspace(ears[:, 0].min(), ears[:, 0].max(), 5)[:-1]:
            for c in np.linspace(ears[:, 1].min(), ears[:, 1].max(), 5)[:-1]:
                Q = ears[(ears[:, 0] >= a - 1e-4) & (ears[:, 0] <= a + np.ptp(ears[:, 0]) / 4 + 1e-4) & (ears[:, 1] >= c - 1e-4) & (ears[:, 1] <= c + np.ptp(ears[:, 1]) / 4 + 1e-4)]
                if len(Q) > 8 and np.ptp(Q, 0).min() > 5e-4: w.solid(b, FIXED, .4, type="mesh", mesh=w.mesh(Q))
    b = w.fixed(w.part_named("_peg_base")); w.hull(b, "peg_insertion/Base_principal_Corpo1_coacd.obj", mat(), FIXED, split=True)
    b = w.fixed(w.part_named("absorber_peg")); w.solid(b, FIXED, .4, type="capsule", size=fmt((PIN, (s["peg_top"] - .015) / 2 - PIN)), pos=fmt((0, 0, (.015 + s["peg_top"]) / 2)))
    seg = [w.part_named(f"_segment{k}") for k in range(5)]; T0 = w.cell @ w.rel[seg[0]]
    # it starts hanging straight down from its clamp, as gravity leaves it
    C0 = inside(w, T0); down_here = inside(w, mat(w.cell[:3, 3] - [0, 0, 1]))[:3, 3]; C0[:3, :3] = R.from_euler("z", math.atan2(down_here[1], down_here[0])).as_matrix() if np.linalg.norm(down_here[:2]) > .1 else C0[:3, :3]; T0 = w.cell @ C0
    swing = ET.SubElement(w.world, "body", name="swing", pos=fmt(T0[:3, 3]), quat=fmt(quat(T0)))
    ET.SubElement(swing, "inertial", pos="0 0 0", mass="0.001", diaginertia="1e-6 1e-6 1e-6"); ET.SubElement(swing, "joint", name="swing_joint", type="hinge", axis="0 0 1", damping=str(s["swing_damping"]), frictionloss="0.003")
    parent, m = swing, s["mass"] / 5
    for k, n in enumerate(seg):
        com = (.0823 * (k + .5) / 5, 0, -.002)
        if k == 0: b = w.hinged(n, (0, 1, 0), T=mat(), parent=parent, mass=m, com=com, inertia=2e-6, range=f"{-rad(s['max_lift_degrees'])} 0", damping=s["lift_damping"], frictionloss=.002)
        else: b = w.hinged(n, (1, 0, 0), T=mat(), parent=parent, kind="slide", mass=m, com=com, inertia=2e-6, range=f"{s['spring_range'][0] / 4} {s['spring_range'][1] / 4}", stiffness=s["spring_stiffness"] * 4, damping=s["spring_damping"] * 4)
        P = w.own(f"_segment{k}")
        if k == 4 and collar:       # held by the collar behind the eye
            for part in ('disc', 'neck'): w.hull(b, f + f"Corpo3_seg4_{part}_hull.obj", P, HINGED, scale=.001)
        if k < 4: w.hull(b, f + f"Corpo3_seg{k}_coacd.obj", P, HINGED, scale=.001, split=True)
        else:
            e = s["free_eye_collision"]; i, o, t = e["inner_radius"], e["outer_radius"], e["half_thickness"]
            for j in range(12):
                a = 2 * math.pi * j / 12; r = np.array([0, math.cos(a), math.sin(a)]); E = P @ mat(np.array(s["free_eye_mm"]) / 1000 + r * (i + o) / 2000, R.from_euler("x", a))
                w.solid(b, PART, 1.0, type="box", size=fmt(np.array([t, (o - i) / 2, o * math.tan(math.pi / 12)]) / 1000), pos=fmt(E[:3, 3]), quat=fmt(quat(E)))
        parent = b
    w.compile(); last = "shock_absorber_segment4"; eye = lambda: inside(w, w.T(last) @ mat((.08232, 0, -.002)))[:3, 3]; peg = inside(w, w.T("shock_absorber_peg"))[:3, 3]
    w.report = lambda: f"eye off pin {np.linalg.norm((eye() - peg)[:2]) * 1000:.1f} mm, height above plate {1000 * (eye()[2] - peg[2] - .015):.1f} mm"
    w.wait(.8); w.log.clear()
    return w, eye, peg, s


def shock(src, rec, start=start):
    w, eye, peg, s = spring(src, rec, start); width, dip = .015, .005; e0 = eye(); a0 = math.atan2(e0[1], e0[0]); a1 = math.atan2(peg[1], peg[0]); a1 = a0 + (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    hand = lambda p, a: w.face(np.array(p) - [0, 0, dip], a + math.pi / 2); T = hand(e0, a0); w.jump(shift(T, w.cell[:3, 2] * .08)); w.set_jaw(w.close_to(width + .02), extra=0); w.move(T, .7); w.shut(width, .03)
    L, L1 = np.linalg.norm(e0[:2]), np.linalg.norm(peg[:2]); up = peg[2] + s["peg_top"] + .0045 + .004 - e0[2]; yaw = lambda: math.atan2(*inside(w, w.cmd)[[1, 0], 1])
    w.trace([hand(polar(L, a0, e0[2] + up * u), a0) for u in np.linspace(0, 1, 15)[1:]], .6)
    w.trace([hand(polar(L + (L1 - L) * u, a0 + (a1 - a0) * u, e0[2] + up), a0 + (a1 - a0) * u) for u in np.linspace(0, 1, 50)[1:]], .7)
    nudge = lambda v, sp: w.move(shift(w.cmd, w.cell[:3, :3] @ v), sp)
    for _ in range(4): nudge(np.r_[(peg - eye())[:2], 0], .4); w.wait(.05)
    for _ in range(16):
        nudge(np.r_[(peg - eye())[:2] * .8, -min(.003, max(0, eye()[2] - e0[2] + .001))], .4)
        if eye()[2] < e0[2] + .0005: break
    w.wait(.1); w.open(width + .025); w.move(w.cmd @ mat((0, 0, -.08))); w.wait(.3)
    return w


TASKS = {
    "valve": ("ball_valve", valve),
    "high-valve": ("gate_valve_large", wheel("gate_valve_large", "narrow", .004)),
    "small-valve": ("gate_valve_small", wheel("gate_valve_small", "narrow", .004, spare=.02)),
    "breaker": ("circuit_breaker", breaker),
    "lamp": ("light_bulb", lamp),
    "thread-m8": ("thread_m8", screw("thread_m8", .013, .001)),
    "thread-m30": ("thread_m30", screw("thread_m30", .046, .003, flat=-25.433, spare=.018)),
    "peg-insertion": ("peg_insertion", screw("peg_insertion", .005, .026, symmetry=10, spare=.02)),
    "button-cover": ("button_cover", button),
    "key-lock": ("key_lock", key),
    "drawer": ("drawer", drawer),
    "shock-absorber": ("shock_absorber", shock),
}
