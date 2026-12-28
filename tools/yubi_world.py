"""The hand-held YUBI gripper against a HiveBoard lying flat on a bench, in MuJoCo.

Nobody is drawn holding it: the hand floats, driven through six axes with the strength of a person's arm. Two geared fingers turn
towards each other on parallel pins. Modules, contacts and threads are those of so101_world.py, the hand-pose tools those of
anymal_world.py: z is the way the hand points, y the way the fingers close, and the origin is the middle of the fingertips.
"""
import math, xml.etree.ElementTree as ET
import mujoco, numpy as np
from scipy.spatial import ConvexHull
from anymal_world import Anymal, down, frame, mat, shift, turned
from so101_world import MODELS, ROBOT, PART, FIXED, HINGED, RATE, R, fmt, quat, obj_pieces

BOARD = np.array([0.30, 0.0, 0.0])
FORCE = np.array([80, 80, 80, 8, 8, 5.0])      # what a person's arm and wrist give: N, then N m
MOTOR = 4.1                                    # the finger drive's own limit (the powered YUBI's XM430-W350), N m
BITE = .017                                    # the flat last stretch of each finger, which does the gripping
PIN = .0151


def finger(side):
    """Vertices of a finger and its rubber in the finger's own frame."""
    return np.concatenate([np.concatenate(obj_pieces(MODELS / f"assets/yubi/{n}_{side}.obj")) for n in ("finger", "rubber")])


def _gap():
    """Opening between the fingertips, and how far they stand beyond the pins, over the finger angle."""
    V = np.concatenate(obj_pieces(MODELS / "assets/yubi/rubber_l.obj")); V = V[V[:, 2] > V[:, 2].max() - BITE - 5e-4]; q = np.linspace(-.2, .6, 161); g, t = [], []
    for a in q:            # the left finger opens by turning about -x
        c, s = math.cos(-a), math.sin(-a); g.append(2 * (PIN + (c * V[:, 1] - s * V[:, 2]).min())); t.append((s * V[:, 1] + c * V[:, 2]).max())
    return q, np.array(g), np.array(t)


ANGLE, GAP, TIP = _gap()
CLOSED = float(np.interp(0, GAP, ANGLE))


def slices(V, cuts):
    """A finger cut across into convex blocks: its hollow stays hollow."""
    lo, hi = V[:, 2].min(), V[:, 2].max(); from_faces = []
    for a, b in zip(cuts, cuts[1:]):
        P = V[(V[:, 2] >= a - 1e-6) & (V[:, 2] <= b + 1e-6)]
        if len(P) > 5 and np.ptp(P, 0).min() > 5e-4: from_faces.append(P[ConvexHull(P).vertices])
    return from_faces


def surface(names, side, n=60000):
    return np.concatenate([surface_of(f"{name}_{side}", n) for name in names])


def surface_of(name, n=60000):
    """Points spread over a drawn mesh, vertices included."""
    rng = np.random.default_rng(0)
    lines = (MODELS / f"assets/yubi/{name}.obj").read_text().splitlines(); V = np.array([l.split()[1:] for l in lines if l.startswith("v ")], float); F = np.array([l.split()[1:] for l in lines if l.startswith("f ")], int) - 1
    T = V[F]; a = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1); T = T[rng.choice(len(T), n, p=a / a.sum())]; return np.concatenate([V, np.einsum("nij,ni->nj", T, rng.dirichlet([1, 1, 1], n))])


class Yubi(Anymal):
    ARM, NQ, TABLE = 6, 8, 0.0
    MIDDLE, WIDEST = 0.0, .11
    ROLLS = (0, 1.5, -1.5, 3, -3)
    BACK = .07
    START, FIRST = None, None
    HOME = np.array([.24, 0, .27, 0, 0, 0.0])

    def __init__(self, *a, board_yaw=90, **k):
        super().__init__(*a, board_yaw=board_yaw, **k)
        turn = math.atan2(self.cell[1, 0], self.cell[0, 0])          # hand_turn t puts the fingers along world yaw -90 deg - t
        self.START, self.FIRST = -math.pi / 2 + 3.15 - turn, -math.pi / 2 - 3.15 - turn

    def board_pose(self, yaw):
        return mat(BOARD, R.from_euler("z", yaw, degrees=True))

    def _bench(self):
        ET.SubElement(self.world, "geom", name="table", type="box", size="0.45 0.45 0.02", pos=f"{BOARD[0]} 0 -0.02", rgba=".8 .82 .85 1", contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        self.root.find("option").append(ET.Element("flag", multiccd="enable"))

    def _robot(self):
        src = ET.parse(MODELS / "yubi.xml").getroot(); self.root.append(src.find("actuator"))
        for e in src.find("equality"): self.equality.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base")
        for m in src.find("asset"):
            if m.tag == "material" or m.get("file", "").startswith("yubi/"): self.asset.append(m)
        solid = lambda b, **k: ET.SubElement(b, "geom", dict(group="4", rgba=".2 .5 .8 .3", mass="0", **k))
        for side in ("l", "r"):
            b = next(b for b in robot.iter("body") if b.get("name") == f"finger_{side}"); V = surface(("finger", "rubber"), side); top = V[:, 2].max()
            for P in slices(V, [.016, *np.linspace(.024, top - BITE, 12), top]): solid(b, type="mesh", mesh=self.mesh(P))
            P = surface(("flap",), side, 2000); solid(b, type="mesh", mesh=self.mesh(P[ConvexHull(P).vertices]))
        # the case with its screws, the camera on its bracket and the handle, a few blocks each: everything drawn can touch
        c = np.concatenate([surface_of(n) for n in ("case", "metal", "camera")])
        for lo, hi in zip((-.07, -.05, -.036, -.022, -.008, .006, .016, .04), (-.05, -.036, -.022, -.008, .006, .016, .04, .1)):
            P = c[(c[:, 0] >= lo - 1e-4) & (c[:, 0] <= hi + 1e-4)]; solid(robot, type="mesh", mesh=self.mesh(P[ConvexHull(P).vertices]), name=f"case{lo}")
        self.world.append(robot)

    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m); root = m.body("base").id
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            while b and b != root: b = m.body_parentid[b]
            if b == root:
                on = m.geom_group[g] >= 3; m.geom_contype[g] = ROBOT * on; m.geom_conaffinity[g] = (PART | FIXED | HINGED) * on; m.geom_solref[g] = .004, 1
                if m.geom_bodyid[g] != root: m.geom_friction[g] = 1.6, .01, .0005; m.geom_condim[g] = 4; m.geom_solimp[g, :3] = .95, .99, .0008
        kp = np.array([9000, 9000, 9000, 220, 220, 160, 60.]); kv = np.array([260, 260, 260, 5, 5, 3.5, 1.2])
        m.actuator_gainprm[:7, 0], m.actuator_biasprm[:7, 1], m.actuator_biasprm[:7, 2] = kp, -kp, -kv; self.LEAD = (kv / kp * RATE)[:6]
        m.actuator_forcelimited[:7] = 1; lim = np.r_[FORCE, MOTOR]; m.actuator_forcerange[:7] = np.c_[-lim, lim]
        m.dof_armature[:8] = 1.2, 1.2, 1.2, .02, .02, .015, .003, .003          # the arm behind it, and the geared drive
        self.site = m.site("tcp").id; self.ik = mujoco.MjData(m); self.lo, self.hi = m.jnt_range[:6].T
        self.log, self.jaw, self.stall, self.time = [], .15, None, 0.0
        self.q = self.HOME.copy(); self.was = self.q; d.qpos[:6] = self.q; d.qpos[6:8] = self.jaw; d.ctrl[:6] = self.q; d.ctrl[6] = self.jaw
        mujoco.mj_forward(m, d); self.poses = [(m.body(n).id, k) for k, n in self.names.items()]; self.cmd = self.tip()
        return self

    @staticmethod
    def close_to(width):
        return float(np.interp(width, GAP, ANGLE))

    def reach(self, jaw=None):
        """How far the fingertips stand beyond the steered site."""
        jaw = self.jaw if jaw is None else jaw
        return float(np.interp(jaw if self.stall is None else max(jaw, self.stall), ANGLE, TIP)) - .105

    def tip(self):
        d = self.d; T = np.eye(4); T[:3, :3] = d.site_xmat[self.site].reshape(3, 3); T[:3, 3] = d.site_xpos[self.site] + T[:3, 2] * (float(np.interp(d.qpos[6], ANGLE, TIP)) - .105); return T

    def solutions(self, T):
        out = []
        for w in self.ROLLS:
            q = self.solve(T, np.clip([T[0, 3], T[1, 3], T[2, 3] + .1, 0, 0, w], self.lo, self.hi))
            if q is not None and not any(np.abs(q - o).max() < .01 for o in out): out.append(q)
        return sorted(out, key=lambda q: np.abs(q[3:] - self.q[3:]).max() + 4 * max(0, .8 - min(q[5] - self.lo[5], self.hi[5] - q[5])))

    def jump(self, T, speed=1.0, q=None, lift=0.0):
        """Free move; `lift` raises the hand on the way, to pass above things."""
        if q is None:
            found = self.solutions(T)
            if not found: raise RuntimeError(f"{self.task}: cannot reach {np.round(T[:3, 3], 3)} pointing {np.round(T[:3, 2], 2)}")
            q = found[0]
        n = max(2, math.ceil(max(np.abs(q - self.q)[3:].max() / .03, np.linalg.norm((q - self.q)[:3]) / .004 + .3 * lift / .004))); away = np.array([0, 0, .3 * lift, 0, 0, 0])
        self.follow([self.q + (q - self.q) * u + away * math.sin(math.pi * u) ** 2 for u in np.linspace(0, 1, n + 1)], speed); self.cmd = T

    def shut(self, width, squeeze=0.05):
        self.stall = self.close_to(width); self.set_jaw(max(self.stall - squeeze, -.2))
