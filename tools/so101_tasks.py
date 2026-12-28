"""The twelve HiveBoard tasks, start to finish, for the simulated SO-101."""
import math
import numpy as np
from so101_world import World, mat, R, PART, FIXED, HINGED, BOARD, fmt

rad, deg = math.radians, math.degrees


def pick(w, at, width, heading, z, tilt=0.0, clear=0.06, spare=0.012, depth=0.098, shy=0.003, gentle=0.6):
    """Come down over a loose part with the fixed jaw a little clear of it, touch it with that jaw, then close."""
    x = w.pad(depth) + width / 2
    w.jaw_target = w.open_for(width + spare)
    w.jump([*at, z + clear], tilt, heading, x + shy, depth); w.set_jaw(w.jaw_target, extra=0)
    w.go(p=[*at, z], speed=gentle)
    w.go(x=x, speed=gentle); w.shut(width)


def screw(name, width, grip_z, loose, loose_yaw=0.0, flat=0.0, symmetry=60, regrasp_lift=0.0, spare=0.012, cell=0, hover=0.006, stroke=270, carry=0.10):
    """Pick a nut or peg off the bench, stand it on its thread, and wind it home, regrasping between strokes."""
    def run(src, rec):
        w = World(name, src, rec, cell=cell, loose=loose, loose_yaw=loose_yaw); w.assembly(); w.thread(); w.compile(); w.wait(.2)
        P = w.T(w.part); travel = w.th["travel"]; axis = w.cell[:3, 3]
        yaw = math.atan2(P[1, 0], P[0, 0]) + rad(flat)
        h = wrist_at(yaw, P[:2, 3], 0.0, symmetry); pick(w, P[:2, 3], width, h, grip_z, spare=spare)
        held = np.linalg.inv(grip_frame(w)) @ w.T(w.part)          # how the part sits in the hand
        w.go(p=[*P[:2, 3], carry]); 
        z0 = axis[2] + w.seat[2, 3]                                 # part frame height when seated
        # turn towards the wrist's far end so the first stroke has room
        h = wrist_at(w.at["heading"], axis[:2], rad(stroke / 2 - 20), 360) if symmetry > 60 else axis_roll(axis, w, stroke)
        w.swing([*axis[:2], carry], h)
        lag = w.T(w.part)[:2, 3] - axis[:2]
        w.go(p=[*(axis[:2] - lag), z0 + travel + hover + grip_z], speed=.7)
        lag = w.T(w.part)[:2, 3] - axis[:2]; w.go(p=[*(w.at["p"][:2] - lag), z0 + travel + hover + grip_z], speed=.5)
        w.go(p=[*w.at["p"][:2], z0 + travel - .001 + grip_z], speed=.25)
        if not w.engaged: raise RuntimeError(f"{name}: thread did not start, nut at {w.nut()}")
        wind(w, axis, z0, grip_z, width, symmetry, regrasp_lift, spare, stroke, flat)
        return w
    return run


def axis_roll(axis, w, stroke):
    """Heading over the module with the wrist wound to where a clockwise stroke starts."""
    return math.atan2(axis[1], axis[0]) + rad(stroke / 2)


def wrist_at(heading, xy, roll, symmetry):
    pan = math.atan2(xy[1], xy[0]); s = rad(symmetry)
    # wrist roll = heading - pan (see World.solve)
    return heading + s * round((roll + pan - heading) / s)


def grip_frame(w):
    return w.T("gripper")


def wind(w, axis, z0, grip_z, width, symmetry, lift, spare, stroke, flat, end=0.0004, depth=0.098):
    k = w.th["pitch"] / 2 / math.pi
    for lap in range(40):
        # clockwise (seen from above) winds it down; follow the helix with the hand
        room = w.at["heading"] - math.atan2(w.at["p"][1], w.at["p"][0]) + rad(150)
        turn = min(room, w.depth() / k + rad(8)); h0, d0 = w.at["heading"], w.depth()
        n = max(2, math.ceil(turn / rad(10)))
        path, q, a = [w.q], w.q, dict(w.at)
        for j in range(1, n + 1):
            p = np.array([*axis[:2], z0 + max(d0 - k * turn * j / n, 0) + grip_z])
            u = min(1, j / 3); p[:2] = a["p"][:2] * (1 - u) + axis[:2] * u
            q = w.solve(p, 0, h0 - turn * j / n, a["x"], a["depth"], q)
            if q is None: raise RuntimeError("wind: out of reach")
            path.append(q)
        w.follow(path); w.at = dict(a, p=p, heading=h0 - turn)
        if w.depth() <= end: break
        w.set_jaw(w.open_for(width + spare), extra=.04)
        x = a["x"]; w.go(x=x + .003)
        if lift: w.go(p=p + [0, 0, lift])
        # line the jaws up again on the nut where it was left, near the start of the wrist's travel
        N = np.linalg.inv(w.cell) @ w.T(w.part); yaw = math.atan2(w.T(w.part)[1, 0], w.T(w.part)[0, 0]) + rad(flat)
        h = wrist_at(yaw, axis[:2], rad(stroke / 2) - rad(symmetry / 2) if symmetry > 20 else rad(stroke / 2), symmetry)
        w.go(heading=h)
        p = np.array([*axis[:2], z0 + w.depth() + grip_z])
        w.go(p=p, speed=.7); w.go(x=x, speed=.7); w.shut(width)
    w.wait(.2); w.set_jaw(w.open_for(width + spare)); w.go(x=w.at["x"] + .003); w.go(p=w.at["p"] + [0, 0, .04])


PLACE = {
    "ball_valve": dict(yaw=300), "circuit_breaker": dict(yaw=300), "gate_valve_large": dict(yaw=0), "gate_valve_small": dict(yaw=0),
    "button_cover": dict(cell=4, yaw=0), "key_lock": dict(yaw=60, loose=(.09, .20)), "light_bulb": dict(cell=3, loose=(.105, .155)),
    "drawer": dict(cell=6, yaw=240, loose=(.10, .19), loose_yaw=0), "shock_absorber": dict(yaw=300),
}
TIP = dict(x=-.0065, depth=.102)       # the closed jaws used as one finger
pan = lambda p: math.atan2(p[1], p[0])
spin = lambda v, a: np.array([v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a)])


def valve(src, rec):
    w = World("ball_valve", src, rec, **PLACE["ball_valve"])
    b = w.fixed(w.part_named("_base")); w.hull(b, "ball_valve/valve_Mesh.obj", w.own("_base"), FIXED)
    n = w.part_named("_lever"); b = w.hinged(n, (1, 0, 0), range="-1.5708 0", damping=.1, frictionloss=.02)
    w.hull(b, "ball_valve/valve_Mesh_1.obj", w.own("_lever"), HINGED); w.compile()
    w.report = lambda: f"lever {deg(w.angle('ball_valve_lever')):.1f} deg"
    c = w.cell[:2, 3]; V = w.cloud("ball_valve_lever"); far = V[np.linalg.norm(V[:, :2] - c, axis=1) > .05]
    a0 = pan(far[:, :2].mean(0) - c); z = far[:, 2].min() - .012; r = .078
    at = lambda a: (np.array([*(c + r * np.array([math.cos(a), math.sin(a)])), z]))
    w.set_jaw(-.17, extra=0); lead = math.asin(.0195 / r)
    p = at(a0 + lead + rad(10)); w.jump(p + [0, 0, .06], 0, pan(p), **TIP); w.go(p=p, speed=.8)
    arc = [a0 + lead + rad(10) - u * rad(10 + 86) for u in np.linspace(0, 1, 60)[1:]]
    w.trace([(at(a), 0, pan(at(a))) for a in arc]); w.wait(.2)
    back = at(arc[-1] + rad(8)); w.go(p=back); w.go(p=back + [0, 0, .06]); w.wait(.3)
    return w


SNAP, HIGH, DROP = 58.5, .017, 0.0     # toggle angle to stop at, fingertip height over its pivot, and how far it dips


def breaker(src, rec):
    w = World("circuit_breaker", src, rec, **PLACE["circuit_breaker"])
    b = w.fixed(w.part_named("_base")); w.hull(b, "circuit_breaker/breaker_tn__corpo1_dC_Corpo1_Mesh.obj", w.own("_base"), FIXED)
    n = w.part_named("_toggle"); b = w.hinged(n, (0, 1, 0), range="0 1.0472", damping=.06, frictionloss=.01)
    w.hull(b, "circuit_breaker/breaker_tn__Alavanca1_zH_Corpo1_Mesh.obj", w.own("_toggle"), HINGED); w.compile()
    w.report = lambda: f"toggle {deg(w.angle('circuit_breaker_toggle')):.1f} deg"
    T = w.T("circuit_breaker_toggle"); axis = T[:3, 1]; push = np.cross(axis, [0, 0, 1]); push /= np.linalg.norm(push); o = T[:3, 3]
    w.set_jaw(-.17, extra=0); at = lambda s, h: o + push * s + [0, 0, h]
    p = at(-.045, HIGH); w.jump(p + [0, 0, .06], 0, pan(p), **TIP); w.go(p=p)
    s = -.045
    while w.angle("circuit_breaker_toggle") < rad(SNAP) and s < .05:
        s += .002; q = at(s, HIGH - DROP * max(0, (s + .02) / .05)); w.trace([(q, 0, pan(q))], speed=.8)
    w.wait(.1); w.go(p=w.at["p"] - push * .01 + [0, 0, .004], speed=.5); w.go(p=w.at["p"] + [0, 0, .06]); w.wait(.3)
    return w


def wheel(name, width, dz, spare, phase=0.0, depth=.098, stroke=200, lift=.02, hover=.05):
    """Wind a handwheel one full turn, letting go and reaching back between strokes."""
    def run(src, rec):
        w = World(name, src, rec, **PLACE[name]); g = w.cfg["gate_valve"]; mesh = w.cfg["objects"]["mesh"]
        b = w.fixed(w.part_named("_base")); w.hull(b, f"{name}/{mesh['base_file']}", w.own("_base"), FIXED, 1.6)
        n = w.part_named("_wheel"); b = w.hinged(n, (0, 0, 1), mass=w.cfg["objects"]["wheel"]["mass"], inertia=2e-4, range="0 6.4", damping=g["damping"], frictionloss=g["friction"])
        w.hull(b, f"{name}/{mesh['wheel_file'][:-4]}_coacd.obj", w.own("_wheel"), HINGED, g["contact_friction"], split=True); w.compile()
        short = "gate_valve_wheel"; w.report = lambda: f"wheel {deg(w.angle(short)):.1f} deg"
        c = w.cell[:2, 3]; top = w.cloud(short)[:, 2].max(); p = np.array([*c, top + dz]); x = w.pad(depth) + width / 2; sym = rad(phase[1]) if phase else rad(60)
        def ready():     # heading that lines up with the wheel, wrist wound back
            T = w.T(short); a = math.atan2(T[1, 0], T[0, 0]) + rad(phase[0] if phase else 0)
            return a + sym * math.ceil((pan(c) - rad(stroke / 2) - a) / sym)
        w.jump(p + [0, 0, hover], 0, ready(), x + .003, depth); w.set_jaw(w.open_for(width + spare), extra=0)
        goal = 2 * math.pi
        for lap in range(12):
            w.go(p=p, speed=.6); w.go(x=x, speed=.6); w.shut(width)
            left = goal - w.angle(short); turn = min(left + rad(2), pan(c) + rad(150) - w.at["heading"]); h = w.at["heading"]
            w.trace([(p, 0, h + turn * u) for u in np.linspace(0, 1, max(3, math.ceil(turn / .08)))[1:]])
            w.wait(.1); w.set_jaw(w.open_for(width + spare), extra=.05); w.go(x=x + .003); w.go(p=p + [0, 0, lift])
            if w.angle(short) > goal - rad(4): break
            w.go(heading=ready())
        w.go(p=p + [0, 0, hover]); w.wait(.3)
        return w
    return run


PRESS, LEAN, ARC = 0, .55, 104


def button(src, rec):
    w = World("button_cover", src, rec, **PLACE["button_cover"]); c = w.cfg["button_cover"]; f = "button_cover/button-cover_tn__"
    b = w.fixed(w.part_named("_base")); w.hull(b, f + "corpo1_dC_Corpo1_Mesh_coacd.obj", w.own("_base"), FIXED, 1.6, split=True)
    b = w.hinged(w.part_named("_button"), (1, 0, 0), kind="slide", mass=.0377, inertia=1e-5, com=(.009, 0, 0), range="-0.005 0", stiffness=c["button_stiffness"], damping=c["button_damping"], frictionloss=c["button_friction"])
    for r, lo, hi in w.cfg["objects"]["parts"]["button"]["discs"]:
        w.solid(b, HINGED, 1.6, type="cylinder", size=fmt((r, (hi - lo) / 2)), pos=fmt(((hi + lo) / 2, 0, 0)), quat="0.70710678 0 0.70710678 0")
    b = w.hinged(w.part_named("_lid"), (0, 0, 1), mass=.0824, inertia=5e-5, com=c["urdf"]["lid_center_of_mass"], range="0 1.9199", damping=c["lid_damping"], frictionloss=c["lid_friction"])
    w.hull(b, f + "Tampa1_dC_Corpo1_Mesh_coacd.obj", w.own("_lid"), HINGED, 1.6, split=True); w.compile()
    lid, but = "button_cover_lid", "button_cover_button"; w.report = lambda: f"lid {deg(w.angle(lid)):.1f} deg, pressed {-1000 * w.angle(but):.1f} mm"
    w.wait(.1); T0 = w.T(lid); T0[:3, :3] = T0[:3, :3] @ R.from_euler("z", -w.angle(lid)).as_matrix()
    grip, width, depth = np.array(w.cfg["demo"]["lid_grip_point"]), .056, .098
    side = T0[:3, 2]; h = math.atan2(side[1], side[0]); h += math.pi * round((pan(T0[:2, 3]) + math.pi / 2 - h) / math.pi)
    at = lambda a: (T0 @ mat(r=R.from_euler("z", a)) @ np.r_[grip, 1])[:3]
    x = w.pad(depth) + width / 2; p = at(0)
    w.jump(p + [0, 0, .06], 0, h, x + .003, depth); w.set_jaw(w.open_for(width + .012), extra=0)
    w.go(p=p, speed=.6); w.go(x=x, speed=.6); w.shut(width)
    w.trace([(at(min(a, rad(108))), LEAN * a, h) for a in np.linspace(0, rad(ARC), 40)[1:]], speed=.8)
    w.set_jaw(w.open_for(width + .02)); w.go(x=x + .004); r = np.array([math.cos(pan(p)), math.sin(pan(p))])
    w.go(p=w.at["p"] + [*(-r * .01), .05], tilt=rad(35)); w.go(p=w.at["p"] + [0, 0, .02], tilt=rad(20))
    w.set_jaw(-.17, extra=0); B = w.T(but)[:3, 3]; top = w.cloud(but)[:, 2].max(); p = np.array([*B[:2], top])
    w.jump(p + [0, 0, .075], 0, pan(p) + rad(PRESS), **TIP); w.go(p=p + [0, 0, .002], speed=.8); w.go(p=p - [0, 0, .007], speed=.3); w.wait(.5)
    return w


def key(src, rec):
    w = World("key_lock", src, rec, **PLACE["key_lock"]); o = w.cfg["objects"]["parts"]; k = w.cfg["key_lock"]; fr = k["contact_friction"]
    b = w.fixed(w.part_named("_base")); body, plug, way = o["body"], o["plug"], o["keyway"]
    for ax in (0, 1):
        for sg in (-1, 1):
            wall = (body[("half_x", "half_y")[ax]] - plug["clearance"]) / 2; half = [body["half_x"], body["half_y"], body["height"] / 2]; half[ax] = wall
            off = [0, 0, body["height"] / 2]; off[ax] = sg * (plug["clearance"] + wall); w.solid(b, FIXED, fr, type="box", size=fmt(half), pos=fmt(off))
    T = w.cell @ mat((0, 0, body["height"])); import xml.etree.ElementTree as ET
    q = ET.SubElement(w.world, "body", name="barrel", pos=fmt(T[:3, 3]), quat=fmt(R.from_matrix(T[:3, :3]).as_quat()[[3, 0, 1, 2]]))
    ET.SubElement(q, "inertial", pos="0 0 0", mass=str(o["barrel_mass"]), diaginertia="1e-5 1e-5 1e-5")
    ET.SubElement(q, "joint", name="barrel_joint", type="hinge", axis="0 0 1", range=f"0 {k['turn_limit']}", damping=str(k["barrel_damping"]), frictionloss="0.002")
    hx, hy, wl, dp = way["half_x"], way["half_y"], way["wall"], way["depth"]
    for ax in (0, 1):
        for sg in (-1, 1):
            half = [hx + wl, hy + wl, dp / 2]; half[ax] = wl / 2; off = [0, 0, -dp / 2]; off[ax] = sg * ((hx, hy)[ax] + wl / 2)
            w.solid(q, FIXED, .4, type="box", size=fmt(half), pos=fmt(off))
    w.solid(q, FIXED, .4, type="box", size=fmt((hx + wl, hy + wl, wl / 2)), pos=fmt((0, 0, -dp - wl / 2)))
    K = o["key"]; b = w.free("key", mat((*w.loose, .0003), R.from_matrix(w.cell[:3, :3])), .02, .06)
    w.solid(b, PART, fr, type="box", pos=fmt(K["tip_center"]), size=fmt(K["tip_half"])); w.solid(b, PART, fr, type="cylinder", pos=fmt(K["shaft_center"]), size=fmt((K["shaft_radius"], K["shaft_half_length"])))
    w.solid(b, PART, fr, type="box", pos=fmt(K["bow_center"]), size=fmt(K["bow_half"])); w.compile(); w.wait(.2)
    w.report = lambda: f"key at {np.round((np.linalg.inv(w.cell) @ w.T('key'))[:3, 3] * 1000, 1)} mm, barrel {deg(w.angle('barrel')):.1f} deg"
    P, c, z = w.T("key"), w.cell[:3, 3], .070; yaw = math.atan2(P[1, 0], P[0, 0])
    lock = math.atan2(w.cell[1, 0], w.cell[0, 0]); turn = lock - yaw      # the key's own turn from bench to lock
    best = None
    for k in range(-4, 5):
        h = yaw + k * math.pi / 2 * 2; r0 = h - pan(P[:2, 3])
        for n in (-1, 0, 1):
            goal = h + turn + 2 * math.pi * n; r1 = goal - pan(c)
            if abs(r0) < rad(150) and rad(-152) < r1 < rad(50) and (best is None or abs(r0) + abs(r1) < best[0]): best = (abs(r0) + abs(r1), h, goal)
    _, h, goal = best
    pick(w, P[:2, 3], .007, h, z, spare=.02); w.go(p=[*P[:2, 3], .095]); goal -= math.atan2(*(w.T("key")[[1, 0], 0])) - yaw
    top = c[2] + body["height"]
    w.swing([*c[:2], top + .02 + z], goal)
    for _ in range(3):
        lag = w.T("key")[:2, 3] - c[:2]; w.go(p=w.at["p"] - [*lag, 0], speed=.4); w.wait(.05)
    w.go(p=[*w.at["p"][:2], top - .0105 + z], speed=.4); p, h = w.at["p"], w.at["heading"]
    w.trace([(p, 0, h + a) for a in np.linspace(0, rad(98), 30)[1:]], speed=.7); w.wait(.1)
    w.set_jaw(w.open_for(.027)); w.go(x=w.at["x"] + .004); w.go(p=w.at["p"] + [0, 0, .05]); w.wait(.3)
    return w


def drawer(src, rec):
    w = World("drawer", src, rec, **PLACE["drawer"]); w.assembly(); w.compile(); w.wait(.2); d = w.cfg["demo"]
    w.report = lambda: "part vs seat %s mm, tilt %.1f deg" % (np.round((np.linalg.inv(w.cell @ w.seat) @ w.T(w.part))[:3, 3] * 1000, 1), deg(math.acos(np.clip((np.linalg.inv(w.cell @ w.seat) @ w.T(w.part))[2, 2], -1, 1))))
    H = np.array(d["handle"]); grip = np.array([-H[2], H[1], H[0]])   # urdf x is up here
    w.grip = grip; F = w.frame = np.linalg.inv(w.seat)               # module axes -> part axes
    P = w.T(w.part); g = (P @ F @ np.r_[grip, 1])[:3]; ax = (P @ F)[:3, 0]
    h = math.atan2(ax[1], ax[0]); h += math.pi * round((pan(g) - h) / math.pi)
    pick(w, g[:2], .005, h, g[2] - .001, spare=.018, shy=.005, depth=.103)
    w.go(p=w.at["p"] + [0, 0, .07])
    S = w.cell @ mat(); sx = S[:3, 0]; h2 = math.atan2(sx[1], sx[0]); ph = h - math.atan2(ax[1], ax[0]); h2 += ph; h2 += 2 * math.pi * round((pan(S[:2, 3]) - h2) / 2 / math.pi)
    pin = np.array(d["pin_axis"]); sg = 1 if math.cos(h2 - ph - pan(S[:2, 3])) > 0 else -1
    def hand(t):          # grasp point for a drawer standing at guide pose t = (x, y, z, tilt)
        Rt = R.from_euler("y", t[3], degrees=True).as_matrix(); return (S @ np.r_[Rt @ (grip - pin) + pin + t[:3], 1])[:3]
    path = [np.array(p, float) for p in d["guide_path"]]; w.hand = hand
    first = hand(path[0]); w.swing([*first[:2], first[2] + .02], h2)
    aim = lambda t: (hand(t), rad(t[3]) * -sg, h2)
    dense = [path[0]]
    for a, b in zip(path, path[1:]):
        n = max(2, math.ceil(max(np.linalg.norm(b[:3] - a[:3]) / .001, abs(b[3] - a[3]) / 1.5))); dense += [a + (b - a) * u for u in np.linspace(0, 1, n + 1)[1:]]
    fix = np.zeros(3); lean = 0.0; M = np.linalg.inv(S)
    def steer(t):         # watch where the part really is and correct the hand, as the FR3 script does
        nonlocal fix, lean
        G = w.T(w.part) @ F; miss = hand(t) - (G @ np.r_[grip, 1])[:3]; tilt = math.degrees(math.atan2((M @ G)[0, 2], (M @ G)[2, 2]))
        fix = np.clip(fix + .5 * miss, -.008, .008); lean = np.clip(lean + .5 * (t[3] - tilt), -14, 14)
    def goto(t, speed):
        p, l, hd = aim(t + [0, 0, 0, lean]); w.trace([(hand(t) + fix, l, hd)], speed)
    top = path[0] + [0, 0, .012, 0]
    w.trace([(hand(top + (a - 1) * np.array([0, 0, 0, top[3]])), rad(top[3] * a) * -sg, h2) for a in np.linspace(0, 1, 12)], speed=.5)
    for _ in range(6): w.wait(.05); steer(top); goto(top, .4)
    for t in dense[::2] + [dense[-1]]: goto(t, .35); steer(t)
    w.wait(.2)
    w.set_jaw(w.open_for(.022)); w.go(x=w.at["x"] + .003); w.go(p=w.at["p"] + [0, 0, .05]); w.wait(.3)
    return w


PIN = .0039      # the printed pin; the ring around it is 4.85 mm inside


def shock(src, rec):
    import xml.etree.ElementTree as ET
    w = World("shock_absorber", src, rec, **PLACE["shock_absorber"]); s = w.cfg["shock_absorber"]; f = "shock_absorber/"
    w.fixed(w.part_named("_clamp")); b = w.fixed(w.part_named("_peg_base")); w.hull(b, "peg_insertion/Base_principal_Corpo1_coacd.obj", mat(), FIXED, split=True)
    b = w.fixed(w.part_named("absorber_peg")); w.solid(b, FIXED, .4, type="capsule", size=fmt((PIN, (s["peg_top"] - .015) / 2 - PIN)), pos=fmt((0, 0, (.015 + s["peg_top"]) / 2)))
    seg = [w.part_named(f"_segment{k}") for k in range(5)]; T0 = w.cell @ w.rel[seg[0]]
    swing = ET.SubElement(w.world, "body", name="swing", pos=fmt(T0[:3, 3]), quat=fmt(R.from_matrix(T0[:3, :3]).as_quat()[[3, 0, 1, 2]]))
    ET.SubElement(swing, "inertial", pos="0 0 0", mass="0.001", diaginertia="1e-6 1e-6 1e-6")
    ET.SubElement(swing, "joint", name="swing_joint", type="hinge", axis="0 0 1", damping=str(s["swing_damping"]), frictionloss="0.003")
    parent, m = swing, s["mass"] / 5
    for k, n in enumerate(seg):
        com = (.0823 * (k + .5) / 5, 0, -.002)
        if k == 0: b = w.hinged(n, (0, 1, 0), T=mat(), parent=parent, mass=m, com=com, inertia=2e-6, range=f"{-rad(s['max_lift_degrees'])} 0", damping=s["lift_damping"], frictionloss=.002)
        else: b = w.hinged(n, (1, 0, 0), T=mat(), parent=parent, kind="slide", mass=m, com=com, inertia=2e-6, range=f"{s['spring_range'][0] / 4} {s['spring_range'][1] / 4}", stiffness=s["spring_stiffness"] * 4, damping=s["spring_damping"] * 4)
        P = w.own(f"_segment{k}")
        if k < 4: w.hull(b, f + f"Corpo3_seg{k}_coacd.obj", P, HINGED, scale=.001, split=True)
        else:
            e = s["free_eye_collision"]; i, o, t = e["inner_radius"], e["outer_radius"], e["half_thickness"]
            for j in range(12):
                a = 2 * math.pi * j / 12; r = np.array([0, math.cos(a), math.sin(a)])
                E = P @ mat(np.array(s["free_eye_mm"]) / 1000 + r * (i + o) / 2000, R.from_euler("x", a))
                w.solid(b, PART, 1.0, type="box", size=fmt(np.array([t, (o - i) / 2, o * math.tan(math.pi / 12)]) / 1000), pos=fmt(E[:3, 3]), quat=fmt(R.from_matrix(E[:3, :3]).as_quat()[[3, 0, 1, 2]]))
        parent = b
    w.compile(); last = "shock_absorber_segment4"; eye = lambda: (w.T(last) @ [.08232, 0, -.002, 1])[:3]
    peg = w.T("shock_absorber_peg")[:3, 3]; w.report = lambda: f"eye off pin {np.linalg.norm((eye() - peg)[:2]) * 1000:.1f} mm, height above plate {1000 * (eye()[2] - peg[2] - .015):.1f} mm"
    w.wait(.2); c = w.T(last)[:2, 3]; e0 = eye(); a0 = pan((e0 - w.cell[:3, 3])[:2]); a1 = pan((peg - w.cell[:3, 3])[:2]); a1 = a0 + (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    width, dz = .015, 0.0; h0 = a0 + math.pi / 2; h0 += math.pi * round((pan(e0) - (h0 + (a1 - a0) / 2)) / math.pi)
    pick(w, e0[:2], width, h0, e0[2] + dz, spare=.012)
    L = np.linalg.norm((e0 - w.cell[:3, 3])[:2]); L1 = np.linalg.norm((peg - w.cell[:3, 3])[:2]); up = peg[2] + s["peg_top"] + .0045 + .004 - e0[2]
    ctr = w.cell[:2, 3]; spot = lambda a, l, z: np.array([*(ctr + l * np.array([math.cos(a), math.sin(a)])), e0[2] + z])
    w.trace([(spot(a0, L + (L1 - L) * .0 * u, up * u), 0, h0) for u in np.linspace(0, 1, 15)[1:]], speed=.6)
    w.trace([(spot(a0 + (a1 - a0) * u, L + (L1 - L) * u, up), 0, h0 + (a1 - a0) * u) for u in np.linspace(0, 1, 40)[1:]], speed=.7)
    for _ in range(4):
        miss = (peg - eye())[:2]; w.go(p=w.at["p"] + [*miss, 0], speed=.4); w.wait(.05)
    for _ in range(14):
        miss = (peg - eye())[:2]; w.go(p=w.at["p"] + [*(miss * .8), -min(.003, max(0, eye()[2] - e0[2] + .001))], speed=.4)
        if eye()[2] < e0[2] + .0005: break
    w.wait(.1)
    w.set_jaw(w.open_for(width + .014)); w.go(x=w.at["x"] + .004); w.go(p=w.at["p"] + [0, 0, .05]); w.wait(.3)
    return w


def lamp(src, rec):
    """Take the bulb by its globe, stand it up by pitching the wrist, set it in the socket, then wind it from above."""
    w = World("light_bulb", src, rec, **PLACE["light_bulb"]); w.assembly(); w.thread()
    A = np.linalg.inv(w.seat)[:3, 2]                         # screw axis in the bulb's frame (up when seated)
    r = np.array(w.loose) / np.linalg.norm(w.loose); f = mat(r=R.from_euler("z", pan(r) - pan(A))); w.start_yaw = f
    b = next(b for b in w.world if b.get("name") == w.part); b.set("quat", fmt(R.from_matrix(f[:3, :3]).as_quat()[[3, 0, 1, 2]])); w.compile(); w.wait(.3)
    globe = (np.linalg.inv(w.seat) @ [0, 0, .035 + .0797 - .0397, 1])[:3]; ctr = lambda: (w.T(w.part) @ np.r_[w.globe, 1])[:3]
    V = w.cloud(w.part); P = np.linalg.inv(w.T(w.part)); V = V @ P[:3, :3].T + P[:3, 3]; along = V @ A; fat = V[along > along.max() - .055]
    off = V - np.outer(along, A); mid = (off[along < along.min() + .02].min(0) + off[along < along.min() + .02].max(0)) / 2
    w.globe = mid + A * (along.max() - .0275); w.top = along.max()
    g = ctr(); up = (w.T(w.part)[:3, :3] @ A); lean = math.asin(up[2])          # how far the axis already points up
    width = .055; t0 = -rad(18); pick(w, g[:2], width, pan(g) + math.pi / 2, g[2], tilt=t0, clear=.05, spare=.012)
    tilt = t0 + math.pi / 2 - lean
    axis = w.cell[:3, 3]; hold = np.array([.27 * r[0], .27 * r[1], .16])
    w.go(p=hold, tilt=tilt)
    seat_g = (w.cell @ w.seat @ np.r_[w.globe, 1])[:3]; travel = w.th["travel"]
    w.swing([*axis[:2], seat_g[2] + travel + .03], pan(axis) + math.pi / 2)
    off = lambda: (w.T(w.part) @ np.linalg.inv(w.seat))[:2, 3] - axis[:2]
    for _ in range(6):        # stand it straight and centre its thread over the socket, from where it really is
        w.wait(.05); up = w.T(w.part)[:3, :3] @ A; f = pan(w.at["p"]); rr, side = np.array([math.cos(f), math.sin(f)]), np.array([-math.sin(f), math.cos(f)])
        w.go(tilt=w.at["tilt"] + .8 * math.atan2(up[:2] @ rr, up[2]), heading=w.at["heading"] - .8 * (up[:2] @ side) / math.sin(w.at["tilt"]), speed=.4)
        w.wait(.05); w.go(p=w.at["p"] - [*(off() * .9), 0], speed=.4)
    w.upright = lambda: deg(math.acos(np.clip((w.T(w.part)[:3, :3] @ A)[2], -1, 1)))
    while not w.engaged and ctr()[2] > seat_g[2] + travel - .004: w.go(p=w.at["p"] - [0, 0, .003], speed=.4)
    if not w.engaged: raise RuntimeError(f"bulb did not start: {w.nut()} upright {w.upright():.1f}")
    # let go, bring the open hand round over the globe, and wind it in from above
    w.set_jaw(w.open_for(width + .015)); x = w.at["x"]; w.go(x=x + .005)
    w.go(p=[*axis[:2], seat_g[2] + w.depth()], tilt=0.0, heading=pan(axis) + math.pi / 2, speed=.7)
    w.go(heading=pan(axis) + rad(150)); w.go(x=x, speed=.6); w.shut(width)
    wind(w, axis, seat_g[2], 0.0, width, 10, 0.0, .012, 300, 0)
    return w


TASKS = {
    "lamp": ("light_bulb", lamp),
    "thread-m8": ("thread_m8", screw("thread_m8", .013, .0045, (.09, .20), regrasp_lift=0.016)),
    "thread-m30": ("thread_m30", screw("thread_m30", .046, .012, (.09, .20), flat=-25.433, regrasp_lift=0.026)),
    "peg-insertion": ("peg_insertion", screw("peg_insertion", .005, .031, (.09, .20), symmetry=10)),
    "valve": ("ball_valve", valve),
    "breaker": ("circuit_breaker", breaker),
    "high-valve": ("gate_valve_large", wheel("gate_valve_large", .014, -.0035, .016, phase=(0, 60), depth=.102, lift=.012, hover=.014)),
    "small-valve": ("gate_valve_small", wheel("gate_valve_small", .070, -.004, .012, phase=(0, 45))),
    "button-cover": ("button_cover", button),
    "key-lock": ("key_lock", key),
    "drawer": ("drawer", drawer),
    "shock-absorber": ("shock_absorber", shock),
}
