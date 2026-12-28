"""ANYmal's DynaArm and Robotiq 2F-140 against a HiveBoard standing on a bench, in MuJoCo.

Same modules, contact settings and thread model as so101_world.py; the board is upright and faces the robot, as it is on the
real platform, and loose parts lie on the bench in front of it. Hand poses are 4x4 frames at the middle of the fingertips:
z is the way the hand points, y the way the fingers close.
"""
import math, xml.etree.ElementTree as ET
import mujoco, numpy as np
from so101_world import World, MODELS, ROBOT, PART, FIXED, HINGED, RATE, R, fmt, mat, quat

BOARD = np.array([0.92, 0.0, 0.95])      # centre of the upright board's back
BENCH = 0.76                             # bench height
FRONT = 0.57                             # the bench's edge towards the robot
GRIP = np.array([0, .1, .2, .3, .4, .5, .55, .6, .65, .7, .74, .78])                              # finger joint, rad
GAP = 2 * np.array([72.2, 64.4, 56.1, 47.2, 38, 28.4, 23.5, 18.5, 13.6, 8.6, 4.6, .6]) / 1000     # opening
TIP = np.array([7.5, 13.8, 19.3, 24, 27.7, 30.5, 31.5, 32.3, 32.8, 33.1, 33.2, 33.1]) / 1000      # fingertips beyond the tcp site
CLOSED = 0.78


def _pads():
    """Each finger's body frame seen from the tcp site with the gripper open, and which side of it the finger is on."""
    m = mujoco.MjModel.from_xml_path(str(MODELS / "anymal.xml")); d = mujoco.MjData(m); mujoco.mj_forward(m, d); out = {}
    S = mat(d.site("tcp").xpos, R.from_matrix(d.site("tcp").xmat.reshape(3, 3)))
    for side in ("left", "right"):
        b = d.body(f"{side}_inner_finger"); T = np.linalg.inv(S) @ mat(b.xpos, R.from_matrix(b.xmat.reshape(3, 3)))
        g = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == b.id and m.geom_group[g] == 3); out[side] = (np.sign((np.linalg.inv(S) @ np.r_[d.geom_xpos[g], 1])[1]), T)
    return out


PADS = _pads()


def frame(p, approach, closing):
    z = np.array(approach, float); z /= np.linalg.norm(z); y = np.array(closing, float); y -= z * (y @ z); y /= np.linalg.norm(y)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = np.cross(y, z), y, z, p
    return T


def down(p, yaw=0.0):
    """Hand pointing straight down, fingers closing along `yaw`."""
    return frame(p, (0, 0, -1), (math.cos(yaw), math.sin(yaw), 0))


def shift(T, v):
    T = T.copy(); T[:3, 3] += v; return T


def turned(T, axis, angle, about):
    """T rotated about a world axis through a point."""
    M = mat(r=R.from_rotvec(np.asarray(axis) / np.linalg.norm(axis) * angle)); c = np.asarray(about)
    return mat(c) @ M @ mat(-c) @ T


class Anymal(World):
    ARM, NQ, TABLE = 6, 14, BENCH
    WRIST = 5                           # the joint that turns the hand about its own axis
    MIDDLE = 1.57                       # wrist angle with as much room either way
    WIDEST = .144
    ROLLS = (0, 1.57, 3.1)              # wrist angles to start looking from
    BACK = .10                          # room taken to come round behind a bulb
    START = 2.95        # finger yaw, in the module's frame, that leaves the wrist nearly a full clockwise turn
    FIRST = math.pi - START     # and the largest one to begin an anticlockwise turn from
    HOME = np.array([0, -0.381, 2.001, 0, 0.451, 0.0])      # hand over the bench, in front of the board

    def board_pose(self, yaw):
        # x up, y to the robot's left, z out of the wall towards the robot
        return mat(BOARD, R.from_matrix(np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0.0]])) * R.from_euler("z", yaw, degrees=True))

    def __init__(self, *a, board_yaw=0, **k):
        super().__init__(*a, board_yaw=board_yaw, **k)

    def _bench(self):
        ET.SubElement(self.world, "geom", name="table", type="box", size=f"0.36 0.5 0.02", pos=f"{FRONT + .36} 0 {BENCH - .02}", rgba=".8 .82 .85 1",
                      contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        self.root.find("option").append(ET.Element("flag", multiccd="enable"))

    def _robot(self):
        src = ET.parse(MODELS / "anymal.xml").getroot()
        for tag in ("default", "actuator", "contact"):
            for e in src.findall(tag): self.root.append(e)
        for e in src.find("equality"):
            if "HiveBoard" not in str(e.attrib) and not any(k in str(e.attrib) for k in ("Prismatic", "Revolute", "Rise")): self.equality.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base")
        meshes = {g.get("mesh") for g in robot.iter("geom") if g.get("mesh")}
        for m in src.find("asset"):
            if m.tag in ("material", "texture") or (m.tag == "mesh" and m.get("name", (m.get("file") or "").split("/")[-1].rsplit(".", 1)[0]) in meshes): self.asset.append(m)
        self._rubber(robot); self.world.append(robot)

    @staticmethod
    def _rubber(robot):
        # the rubber pads are flat; as boxes over the same faces they touch a part along a surface, not at a corner
        for side in ("left", "right"):
            b = next(b for b in robot.iter("body") if b.get("name") == f"{side}_inner_finger")
            for g in [g for g in b.findall("geom") if g.get("group") == "3"]: g.set("name", f"{side}_shell{len(b.findall('geom'))}_{g.get('mesh')}")
            T = np.linalg.inv(PADS[side][1]) @ mat((0, PADS[side][0] * .0764, -.0255))
            ET.SubElement(b, "geom", name=f"{side}_pad", type="box", group="4", rgba=".2 .2 .2 1", pos=fmt(T[:3, 3]), quat=fmt(quat(T)), size=".011 .0042 .0325",
                          condim="4", friction="2 .01 .0005", solref="0.004 1", solimp="0.95 0.99 0.0008")

    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m)
        root, arm = m.body("base").id, m.body("arm_mount").id
        for g in range(m.ngeom):
            up, b = set(), m.geom_bodyid[g]
            while b: up.add(b); b = m.body_parentid[b]
            if root in up:
                on = arm in up and m.geom_group[g] >= 3 and not (m.geom(g).name.endswith(('047_left_inner_finger', '053_right_inner_finger')))
                m.geom_solref[g] = 0.004, 1; m.geom_contype[g] = ROBOT * on; m.geom_conaffinity[g] = (PART | FIXED | HINGED) * on
        # stiff position servos inside the arm's own torque limits, as its real controller holds them
        kp, kv = np.array([4000, 4000, 4000, 1500, 1500, 600.]), np.array([160, 160, 160, 40, 40, 14.])
        m.actuator_gainprm[:6, 0], m.actuator_biasprm[:6, 1], m.actuator_biasprm[:6, 2] = kp, -kp, -kv; self.LEAD = kv / kp * RATE
        m.actuator_ctrlrange[6] = 0, .8
        m.eq_solref[m.eq_type != mujoco.mjtEq.mjEQ_WELD] = .003, 1      # a stiff finger linkage
        self.site = m.site("tcp").id; self.ik = mujoco.MjData(m); self.lo, self.hi = m.jnt_range[:6].T
        self.log, self.jaw, self.stall, self.time = [], 0.2, None, 0.0
        self.q = self.HOME.copy(); self.was = self.q; d.qpos[:6] = self.q; self._fingers(d, self.jaw); d.ctrl[:6] = self.q; d.ctrl[6] = self.jaw
        mujoco.mj_forward(m, d)
        self.poses = [(m.body(n).id, k) for k, n in self.names.items()]; self.cmd = self.tip()
        return self

    @staticmethod
    def _fingers(d, g):
        d.qpos[6:14] = g, 0, -g, g, g, 0, -g, g

    def _record(self):
        mujoco.mj_kinematics(self.m, self.d); super()._record()         # poses of this very instant, not of the last sub-step

    # ---------------------------------------------------------------- the hand
    @staticmethod
    def close_to(width):
        return float(np.interp(-width, -GAP, GRIP))

    def reach(self, jaw=None):
        """How far the fingertips stand beyond the tcp site: they advance as the gripper closes, until a part stops them."""
        jaw = self.jaw if jaw is None else jaw
        return float(np.interp(jaw if self.stall is None else min(jaw, self.stall), GRIP, TIP))

    @staticmethod
    def anchor(T, reach):
        """Where the steered site goes for a hand pose."""
        return T[:3, 3] - T[:3, 2] * reach

    def tip(self):
        d = self.d; T = np.eye(4); T[:3, :3] = d.site_xmat[self.site].reshape(3, 3); T[:3, 3] = d.site_xpos[self.site] + T[:3, 2] * float(np.interp(d.qpos[6], GRIP, TIP)); return T

    def solve(self, T, seed, reach=None):
        m, d = self.m, self.ik; q = np.array(seed, float); r = self.reach() if reach is None else reach; Jp, Jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        want = self.anchor(T, r); Rw = R.from_matrix(T[:3, :3])
        for _ in range(80):
            d.qpos[:6] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_jacSite(m, d, Jp, Jr, self.site)
            e = np.r_[want - d.site_xpos[self.site], (Rw * R.from_matrix(d.site_xmat[self.site].reshape(3, 3)).inv()).as_rotvec()]
            if np.abs(e).max() < 2e-5: return q
            A = np.r_[Jp[:, :6], Jr[:, :6]]
            q = np.clip(q + np.clip(A.T @ np.linalg.solve(A @ A.T + 1e-7 * np.eye(6), e), -.2, .2), self.lo, self.hi)
        return None

    SEEDS = [(-.7, 1.9, 0, .25), (-.3, 1.5, 0, .4), (-.9, 1.6, 0, 1.0), (-.2, 1.9, 0, 1.3), (.1, 1.5, 0, 1.5), (-.7, 1.9, math.pi, -.25), (-.3, 1.5, math.pi, -.5)]

    def solutions(self, T):
        """Every arm pose found for a hand pose, nearest first."""
        out = []
        for a, b, c, e in self.SEEDS:
            for w in self.ROLLS:
                q = self.solve(T, np.clip([math.atan2(T[1, 3], T[0, 3]), a, b, c, e, w], self.lo, self.hi))
                if q is not None and abs(q[3]) < 2.2 and not any(np.abs(q - o).max() < .01 for o in out): out.append(q)
        # nearest first, but not with the wrist up against its stops
        return sorted(out, key=lambda q: np.abs(q - self.q).max() + 4 * max(0, .8 - min(q[5] - self.lo[5], self.hi[5] - q[5])))

    def move(self, T, speed=1.0, step=0.003):
        """Straight-line move of the fingertips, the hand turning evenly on the way."""
        A = self.cmd; r = R.from_matrix(T[:3, :3] @ A[:3, :3].T).as_rotvec(); n = max(2, math.ceil(np.linalg.norm(T[:3, 3] - A[:3, 3]) / step), math.ceil(np.linalg.norm(r) / .03))
        self.trace([mat(A[:3, 3] + (T[:3, 3] - A[:3, 3]) * u, R.from_rotvec(r * u) * R.from_matrix(A[:3, :3])) for u in np.linspace(0, 1, n + 1)[1:]], speed)

    def trace(self, frames, speed=1.0):
        path, q = [self.q], self.q
        for T in frames:
            q2 = self.solve(T, q)
            if q2 is None or np.abs(q2 - q).max() > .5: raise RuntimeError(f"{self.task}: out of reach at {np.round(T[:3, 3], 3)}, pointing {np.round(T[:3, 2], 2)}, joints {np.round(q, 2)}")
            q = q2; path.append(q)
        self.follow(path, speed); self.cmd = frames[-1]

    def relax(self):
        """Stop pushing: carry on from where the arm really is."""
        self.q = self.d.qpos[:6].copy(); self.was, self.vel = self.q, 0.0; self.cmd = self.tip(); self.wait(.1)

    def spin(self, a, b, T, speed=1.0):
        """Turn the hand from yaw a to yaw b, the long way if need be, while it goes to T(yaw, share of the way)."""
        n = max(2, math.ceil(abs(b - a) / .1)); self.trace([T(a + (b - a) * u, u) for u in np.linspace(0, 1, n + 1)[1:]], speed)

    def handy(self, T):
        """T, or T with the hand turned half round (the fingers are alike): whichever leaves the wrist freer."""
        both = [T, T @ mat(r=R.from_euler("z", math.pi))]; found = [(self.solutions(t) or [None])[0] for t in both]
        cost = [9e9 if q is None else abs(q[self.WRIST] - self.MIDDLE) for q in found]; return both[int(np.argmin(cost))]

    def jump(self, T, speed=1.0, q=None, lift=0.0):
        """Joint-space move through free space; `lift` draws the shoulder back on the way, to pass above things."""
        if q is None:
            found = self.solutions(T)
            if not found: raise RuntimeError(f"{self.task}: cannot reach {np.round(T[:3, 3], 3)} pointing {np.round(T[:3, 2], 2)}")
            q = found[0]
        n = max(2, math.ceil((np.abs(q - self.q).max() + 2 * lift) / .02)); away = np.array([0, -lift, 0, 0, 0, 0])
        self.follow([self.q + (q - self.q) * u + away * math.sin(math.pi * u) ** 2 for u in np.linspace(0, 1, n + 1)], speed); self.cmd = T

    def set_jaw(self, angle, speed=1.2, extra=0.15, keep=True):
        """Drive the fingers; the hand backs off as they close so the fingertips stay at the same depth."""
        start = self.jaw; n = max(1, math.ceil(abs(angle - start) / speed * RATE))
        for k in range(1, n + 1):
            self.jaw = start + (angle - start) * k / n
            if keep:
                q = self.solve(self.cmd, self.q)
                if q is not None: self.q = q
            self.step()
        self.wait(extra)

    def shut(self, width, squeeze=0.05):
        self.stall = self.close_to(width); self.set_jaw(min(self.stall + squeeze, .8))

    def open(self, width, extra=0.1):
        self.set_jaw(self.close_to(width), extra=extra); self.stall = None

    # ---------------------------------------------------------------- held parts
    def aim(self, name, target, speed=.4, passes=3):
        """Bring a held part to a pose, watching where it really is."""
        for _ in range(passes):
            self.wait(.04); self.move(target @ np.linalg.inv(self.T(name)) @ self.cmd, speed)

    def carry(self, name, poses, speed=.4, gain=.6, twist=1.0):
        """Take a held part through a list of poses, correcting the hand from where the part really is."""
        fix = np.eye(4); H = np.linalg.inv(self.T(name)) @ self.cmd
        for P in poses:
            want = P @ H; self.trace([mat(fix[:3, 3]) @ mat(want[:3, 3], R.from_matrix(fix[:3, :3]) * R.from_matrix(want[:3, :3]))], speed)
            now = self.T(name); fix[:3, 3] = np.clip(fix[:3, 3] + gain * (P[:3, 3] - now[:3, 3]), -.01, .01)
            v = (R.from_rotvec(gain * R.from_matrix(P[:3, :3] @ now[:3, :3].T).as_rotvec()) * R.from_matrix(fix[:3, :3])).as_rotvec()
            fix[:3, :3] = R.from_rotvec(v * min(1, twist / max(np.linalg.norm(v), 1e-9))).as_matrix()

    def glide(self, name, pose, seconds, gain=.08):
        """Take a held part through pose(0..1) in one unbroken motion, correcting the hand a little at every instant."""
        H = np.linalg.inv(self.T(name)) @ self.cmd; slip, tilt, n = np.zeros(3), np.zeros(3), round(seconds * RATE); was = pose(0)
        for k in range(1, n + 1):
            now = self.T(name); slip = np.clip(slip + gain * (was[:3, 3] - now[:3, 3]), -.01, .01); tilt = tilt + gain * R.from_matrix(was[:3, :3] @ now[:3, :3].T).as_rotvec()
            u = k / n; was = pose(u * u * (3 - 2 * u)); want = was @ H; T = mat(want[:3, 3] + slip, R.from_rotvec(tilt) * R.from_matrix(want[:3, :3])); q = self.solve(T, self.q)
            if q is None: raise RuntimeError(f"{self.task}: out of reach while turning {name}")
            self.q = q; self.cmd = T; self.step()

    def face(self, p, yaw=0.0):
        """Hand facing the board over a point of the module's frame, fingers closing along `yaw` in that frame."""
        return self.cell @ frame(p, (0, 0, -1), (math.cos(yaw), math.sin(yaw), 0))
