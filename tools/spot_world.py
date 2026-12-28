"""Spot's arm and gripper against the upright HiveBoard, in MuJoCo.

Board, bench, modules and thread model are those of anymal_world.py. The gripper is a fixed tongue and one hinged finger, so
a hand pose is the middle of the opening: as the finger closes, the hand moves over by half as much and the tongue meets the
part at the same moment. z is the way the hand points, y the way from the tongue to the finger.
"""
import math, xml.etree.ElementTree as ET
import mujoco, numpy as np
from anymal_world import Anymal, down, frame, mat, shift, turned
from so101_world import MODELS, ROBOT, PART, FIXED, HINGED, RATE, R, fmt, quat

BOARD = np.array([1.08, 0.0, 0.70])
BENCH = 0.51
FRONT = 0.73
TOOTH = np.array([0.2235, 0.0, -0.0335])      # the tongue's raised tooth, in the wrist's frame
HINGE = np.array([0.1174, 0.0, 0.0148])
LIMITS = np.array([90.9, 181.8, 90.9, 30.3, 30.3, 30.3, 15.3])      # joint torques, N m
CLOSED = 0.0


def _gap():
    """Opening between the tooth and the finger's flat middle, over the finger's angle."""
    q = np.linspace(-1.57, 0, 80); p = np.array([TOOTH[0], 0, -0.0325]) - HINGE       # the flat face over the tooth, finger shut
    out = []
    for a in q:           # follow the face: a line through p along x, turned about the hinge
        c, s = np.cos(a), np.sin(a); P = np.array([c * p[0] + s * p[2], -s * p[0] + c * p[2]]); D = np.array([c, -s])
        k = min((TOOTH[0] - HINGE[0] - P[0]) / max(D[0], .2), .02); out.append(P[1] + D[1] * k + HINGE[2] - TOOTH[2])
    return q, np.maximum.accumulate(np.array(out)[::-1])[::-1]


ANGLE, GAP = _gap()


def finger_pieces():
    """The drawn finger cut into small convex blocks: a flat middle, two side teeth and the arms, as the real one has."""
    m = mujoco.MjModel.from_xml_path(str(MODELS / "spot.xml")); f = m.body("arm_link_fngr").id; pts, rng = [], np.random.default_rng(0)
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != f or m.geom_group[g] != 2: continue
        k = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]]; T = V[m.mesh_face[m.mesh_faceadr[k]:][:m.mesh_facenum[k]]]
        a = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1); T = T[rng.choice(len(T), 120000, p=a / a.sum())]; u = rng.dirichlet([1, 1, 1], len(T))
        M = np.zeros(9); mujoco.mju_quat2Mat(M, m.geom_quat[g]); pts.append(np.einsum("nij,ni->nj", T, u) @ M.reshape(3, 3).T + m.geom_pos[g]); pts.append(V @ M.reshape(3, 3).T + m.geom_pos[g])
    P = np.concatenate(pts); out = []
    M = np.zeros(9); mujoco.mju_quat2Mat(M, m.body_quat[f]); W = P @ M.reshape(3, 3).T + m.body_pos[f]          # wrist frame, finger shut
    from scipy.spatial import ConvexHull
    for x0, x1 in ((.10, .125), (.125, .15), (.15, .17), (.17, .19), (.19, .205), (.205, .22), (.22, .235), (.235, .25)):
        for y0, y1 in ((-.05, -.036), (-.036, -.027), (-.027, -.0145), (-.0145, .0145), (.0145, .027), (.027, .036), (.036, .05)):
            on = (W[:, 0] >= x0) & (W[:, 0] <= x1) & (W[:, 1] >= y0) & (W[:, 1] <= y1)
            if on.sum() < 60 or np.ptp(W[on], 0).min() < 5e-4: continue
            Q = P[on]; out.append(Q[ConvexHull(Q).vertices])
    return out


class Spot(Anymal):
    ARM, NQ, TABLE = 6, 7, BENCH
    MIDDLE, WIDEST = 0.0, .15
    START, FIRST = 2.75, .35
    ROLLS = (0, -1.5, 1.5, -2.7, 2.7)
    BACK = .065
    HOME = np.array([0, -1.9, 2.0, 0, 0.6, 0.0])
    SEEDS = [(-1.9, 2.0, 0, -.6), (-2.5, 2.4, 0, 0), (-1.2, 1.6, 0, -.4), (-1.3, 1.5, 0, 1.2), (-2.0, 2.0, 0, 1.5), (-2.6, 2.6, 0, 1.4), (-1.8, 2.4, 0, .9), (-1.0, .9, 0, .2)]

    def board_pose(self, yaw):
        T = super().board_pose(yaw); T[:3, 3] = BOARD; return T

    def _bench(self):
        ET.SubElement(self.world, "geom", name="table", type="box", size="0.36 0.5 0.02", pos=f"{FRONT + .36} 0 {BENCH - .02}", rgba=".8 .82 .85 1",
                      contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        self.root.find("option").append(ET.Element("flag", multiccd="enable"))

    def _robot(self):
        src = ET.parse(MODELS / "spot.xml").getroot()
        robot = next(b for b in src.find("worldbody") if b.get("name") == "body"); own = {b.get("name") for b in robot.iter("body")} | {j.get("name") for j in robot.iter("joint")}
        for tag in ("default", "actuator", "contact"):
            for e in src.findall(tag):
                if tag != "default":
                    for x in [x for x in e if not {x.get(k) for k in ("joint", "body1", "body2") if x.get(k)} <= own]: e.remove(x)
                self.root.append(e)
        meshes = {g.get("mesh") for g in robot.iter("geom") if g.get("mesh")}
        for m in src.find("asset"):
            if m.tag in ("material", "texture") or (m.tag == "mesh" and m.get("name", (m.get("file") or "").split("/")[-1].rsplit(".", 1)[0]) in meshes): self.asset.append(m)
        finger = next(b for b in robot.iter("body") if b.get("name") == "arm_link_fngr"); wrist = next(b for b in robot.iter("body") if b.get("name") == "arm_link_wr1")
        for V in finger_pieces():
            ET.SubElement(finger, "geom", type="mesh", mesh=self.mesh(V), group="4", rgba=".2 .2 .2 1", mass="0")
        ET.SubElement(wrist, "site", name="grasp", pos=fmt(TOOTH), quat=fmt(quat(mat(r=R.from_matrix(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0.0]]))))))
        self.world.append(robot)

    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m)
        root, arm, finger = m.body("body").id, m.body("arm_link_sh0").id, m.body("arm_link_fngr").id
        for g in range(m.ngeom):
            up, b = set(), m.geom_bodyid[g]
            while b: up.add(b); b = m.body_parentid[b]
            if root in up:
                on = arm in up and m.geom_group[g] >= 3 and not (m.geom_bodyid[g] == finger and m.geom_group[g] == 3)
                m.geom_contype[g] = ROBOT * on; m.geom_conaffinity[g] = (PART | FIXED | HINGED) * on; m.geom_solref[g] = .004, 1
                if m.geom_bodyid[g] in (finger, m.body("arm_link_wr1").id): m.geom_friction[g] = 1.5, .01, .0005; m.geom_condim[g] = 4; m.geom_solimp[g, :3] = .95, .99, .0008
        kp, kv = np.array([4000, 4000, 4000, 1500, 1500, 600, 300.]), np.array([160, 160, 160, 40, 40, 14, 6.])
        m.actuator_gainprm[:7, 0], m.actuator_biasprm[:7, 1], m.actuator_biasprm[:7, 2] = kp, -kp, -kv; self.LEAD = (kv / kp * RATE)[:6]
        m.actuator_forcelimited[:7] = 1; m.actuator_forcerange[:7] = np.c_[-LIMITS, LIMITS]; m.actuator_ctrlrange[6] = -1.57, .02
        m.dof_armature[:7] = np.maximum(m.dof_armature[:7], [.3, .3, .3, .1, .1, .05, .03])       # the geared motors' own inertia: without it hand and finger buzz on contact
        m.jnt_solref[6] = .004, 1; m.jnt_solimp[6, :3] = .99, .999, .001                          # the finger stops dead where the real one meets the tongue
        self.site, self.mark = m.site("grasp").id, m.site("tcp").id; self.ik = mujoco.MjData(m); self.lo, self.hi = m.jnt_range[:6].T
        self.log, self.jaw, self.stall, self.time = [], -.6, None, 0.0
        self.q = self.HOME.copy(); self.was = self.q; d.qpos[:6] = self.q; d.qpos[6] = self.jaw; d.ctrl[:6] = self.q; d.ctrl[6] = self.jaw
        mujoco.mj_forward(m, d)
        self.poses = [(m.body(n).id, k) for k, n in self.names.items()]; self.cmd = self.tip()
        return self

    @staticmethod
    def close_to(width):
        return float(np.interp(-width, -GAP, ANGLE))

    def reach(self, jaw=None):
        """Half the opening: how far the tongue stands from the middle of it, until a part stops the finger."""
        jaw = self.jaw if jaw is None else jaw
        return float(np.interp(jaw if self.stall is None else min(jaw, self.stall), ANGLE, GAP)) / 2

    def poke(self, p, yaw, jaw=None):
        """Hand facing the board with the middle of the tongue's end at p (module frame); the finger is on the side of `yaw`."""
        y = np.array([math.cos(yaw), math.sin(yaw), 0]); return self.face(np.array(p) + y * (.0135 + self.reach(jaw)) + [0, 0, .0125], yaw)

    @staticmethod
    def anchor(T, reach):
        return T[:3, 3] - T[:3, 1] * reach

    def tip(self):
        d = self.d; T = np.eye(4); T[:3, :3] = d.site_xmat[self.site].reshape(3, 3); T[:3, 3] = d.site_xpos[self.site] + T[:3, 1] * float(np.interp(d.qpos[6], ANGLE, GAP)) / 2; return T
