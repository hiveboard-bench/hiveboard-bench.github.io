"""A floating SoftHand against a HiveBoard lying flat on a bench, in MuJoCo.

The hand has 19 joints and one motor: a tendon over every joint closes it, springs open it, and a finger that meets something stops
while the others go on (tools/softhand.py). It is steered as a pinch between the thumb and the index finger: `hold(s)` is where that
pinch sits on the hand once the tendon has closed it by a share s, with nothing in the way. As for the YUBI, nobody is drawn behind
the hand; six axes with a person's strength carry it. Everything else is shared with yubi_world.py.
"""
import json, math, xml.etree.ElementTree as ET
from pathlib import Path
import mujoco, numpy as np
from scipy.spatial import ConvexHull
import softhand as H
from anymal_world import Anymal
from yubi_world import Yubi, FORCE
from so101_world import MODELS, ROBOT, PART, FIXED, HINGED, RATE, R, fmt, mat, quat, obj_pieces

BOOK = Path(__file__).with_name("softhand_grasps.json")       # grasps found by tools/find-grasps.py
PULL = 0.6                                   # what the motor puts on the tendon at most: the torque it gives a joint of ratio 1, N m
FINGERS = ("thumb", "index", "middle", "ring", "little")
MEET = .50                                   # share of closing at which thumb and index touch
FIST = .85
# which of its own fingers each finger can touch
NEAR = {"thumb": ("index", "middle", "ring", "little"), "index": ("thumb", "middle"), "middle": ("thumb", "index", "ring"), "ring": ("thumb", "middle", "little"), "little": ("thumb", "ring")}
BIT = {f: 16 << k for k, f in enumerate(FINGERS)}


class Shape:
    """The hand alone, closing on nothing: where the pinch is, how wide, and what reaches furthest."""

    def __init__(self, file="softhand.xml", prefix="", site=None):
        self.m = m = mujoco.MjModel.from_xml_path(str(MODELS / file)); self.d = d = mujoco.MjData(m); self.prefix = prefix; p = m.body(prefix + "palm").id
        self.joints = [(m.joint(i).name, m.tendon(prefix + "tendon")) for i in range(m.njnt) if m.joint(i).name.startswith(tuple(prefix + f for f in FINGERS)) and not m.joint(i).name.endswith("_twin")]
        t = m.tendon(prefix + "tendon").id; a, n = m.tendon_adr[t], m.tendon_num[t]; coef = {m.joint(m.wrap_objid[k]).name: m.wrap_prm[k] for k in range(a, a + n)}; self.coef = coef
        self.grid = np.linspace(0, 1, 81); self.gap, self.pinch, self.close, self.length, self.fist = [], [], [], [], []; tip = {f: next(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(f"{prefix}{f}_outer_link").id) for f in FINGERS}; f = np.zeros(6)
        for s in self.grid:
            q = self.free(s); L = 0
            for j, v in q.items():
                d.joint(j).qpos = v; L += coef.get(j, 0) * v
                if j + "_twin" in [m.joint(i).name for i in range(m.njnt)]: d.joint(j + "_twin").qpos = v
            mujoco.mj_kinematics(m, d); P = np.linalg.inv(mat(d.xpos[p], R.from_matrix(d.xmat[p].reshape(3, 3)))); g = mujoco.mj_geomDistance(m, d, tip["thumb"], tip["index"], .3, f)
            at = lambda x: P[:3, :3] @ x + P[:3, 3]; a, b = at(f[:3]), at(f[3:]); self.gap.append(g); self.pinch.append((a + b) / 2); self.close.append((b - a) / g); self.length.append(L)
            far = []
            for k in tip.values():
                i = m.geom_dataid[k]; V = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]] @ d.geom_xmat[k].reshape(3, 3).T + d.geom_xpos[k]; far.append(V @ P[:3, :3].T + P[:3, 3])
            self.fist.append(far)
        self.gap, self.pinch, self.close, self.length = map(np.array, (self.gap, self.pinch, self.close, self.length)); n = int(np.argmin(np.abs(self.grid - MEET))); self.gap[n:] = np.minimum(self.gap[n:], 0)
        for k in range(n - 1, len(self.grid)): self.pinch[k], self.close[k] = self.pinch[n - 2], self.close[n - 2]      # past the touch the pinch stays put

    def free(self, s):
        """Joint angles once the tendon has closed the unhindered hand by a share s: each joint gives by its pull over its spring."""
        T = s * math.pi / 4 * H.STIFF; out = {}
        for j, _ in self.joints:
            side = j.endswith("_abd") and "thumb" not in j; lo, hi = self.m.joint(j).range; t = self.m.tendon(self.prefix + "tendon").id
            c = {self.m.joint(self.m.wrap_objid[k]).name: self.m.wrap_prm[k] for k in range(self.m.tendon_adr[t], self.m.tendon_adr[t] + self.m.tendon_num[t])}.get(j, 0) if not hasattr(self, "coef") else self.coef.get(j, 0)
            out[j] = float(np.clip(T * c / (H.SPREAD if side else H.STIFF), lo, hi))
        return out

    MEET = MEET

    def close_to(self, width):
        n = int(np.argmin(np.abs(self.grid - self.MEET))) + 1; return float(np.interp(-width, -self.gap[:n], self.grid[:n]))

    def grasp(self, x, width):
        return self.hold(self.close_to(width), .35 + x[3]) @ mat(x[:3], R.from_euler("xz", [x[4], x[5]]))

    def hold(self, s, lean):
        """The pinch as a frame on the palm: y from thumb to index, z the way the hand points, leaned `lean` from the palm's own facing."""
        at = lambda A: np.array([np.interp(s, self.grid, A[:, k]) for k in range(3)]); y = at(self.close); y /= np.linalg.norm(y); x = np.array([1.0, 0, 0]); x -= y * (x @ y); x /= np.linalg.norm(x)
        up = np.cross(x, y); up *= np.sign(up[2]); z = math.cos(lean) * x + math.sin(lean) * up; T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = np.cross(y, z), y, z, at(self.pinch)
        if s > MEET + .05:        # shut: what counts is the end of the fist
            V = np.concatenate(self.fist[int(round(s * 80))][:3]); e = V[(V @ z) > (V @ z).max() - .004].mean(0); e += z * ((V @ z).max() - e @ z); u = min(1, (s - MEET - .05) / .15); T[:3, 3] += (e - T[:3, 3]) * u
        return T


class SoftHand(Yubi):
    NQ = 6 + 19 + 14
    WIDEST, BACK = .075, .08
    HOME = np.array([.20, 0, .30, 0, 0, 0.0])
    LEAN, SQUEEZE, PULL = .35, 14.0, PULL
    SMOOTH = True
    TAKE = {}          # grasps to use instead of the book's
    BOOK = BOOK
    WRIST = 3                           # the wrist's turn about the vertical comes first of its three axes
    FILE, PREFIX, FOLDER = "softhand.xml", "", "softhand/"
    _shape = {}

    def __init__(self, *a, lean=None, pull=None, grasp=None, **k):
        self.shape = self._shape.setdefault(self.FILE, None) or Shape(self.FILE, self.PREFIX); self._shape[self.FILE] = self.shape
        if lean is not None: self.LEAN = lean
        if pull is not None: self.PULL = pull
        self.grasp = None; self.first = grasp
        super().__init__(*a, **k)

    def _skin(self, robot):
        """What can touch: each finger bone, the palm in slices, the socket."""
        solid = lambda b, V, f, **k: ET.SubElement(b, "geom", dict(name=f"{self.PREFIX}{f}_{self.n}", group="4", rgba=".2 .5 .8 .3", mass="0", type="mesh", mesh=self.mesh(V[ConvexHull(V).vertices]), **k)); read = lambda n: np.concatenate(obj_pieces(MODELS / f"assets/softhand/{n}.obj"))
        for b in robot.iter("body"):
            n = b.get("name", "")[len(self.PREFIX):]; f = n.split("_")[0]
            if f in FINGERS and (n.endswith("_link") or n.endswith("_knuckle")): solid(b, read(b.find("geom").get("mesh")[3:]), f)
            if n == "palm":
                V = read("palm_right")
                for lo, hi in zip((-.012, .02, .045, .07, .092), (.02, .045, .07, .092, .114)):
                    P = V[(V[:, 2] >= lo) & (V[:, 2] <= hi)]
                    for side in (P[P[:, 0] > -.0125], P[P[:, 0] < -.0115]):
                        if len(side) > 8 and np.ptp(side, 0).min() > 1e-3: solid(b, side, "palm")
                if b.find("geom[@mesh='sh_socket']") is not None:
                    for n in ("cuff", "socket"): solid(b, read(n), "palm")

    def _robot(self):
        src = ET.parse(MODELS / self.FILE).getroot()
        for tag in ("actuator", "tendon"): self.root.append(src.find(tag))
        for e in src.find("equality"): self.equality.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base")
        for m in src.find("asset"):
            if m.tag == "material" or m.get("file", "").startswith(self.FOLDER): self.asset.append(m)
        self._skin(robot); self.world.append(robot)

    def _touching(self):
        m = self.m; root = m.body("base").id
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            while b and b != root: b = m.body_parentid[b]
            if b != root: continue
            on = m.geom_group[g] >= 3; f = m.geom(g).name[len(self.PREFIX):].split("_")[0]
            m.geom_contype[g] = (ROBOT | BIT.get(f, 0)) * on; m.geom_conaffinity[g] = ((PART | FIXED | HINGED) | sum(BIT[k] for k in NEAR.get(f, ()))) * on; m.geom_solref[g] = .004, 1
            if f in FINGERS: m.geom_friction[g] = 1.4, .01, .0005; m.geom_condim[g] = 4; m.geom_solimp[g, :3] = .95, .99, .0008; m.geom_margin[g] = 0

    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m); self._touching()
        kp = np.array([9000, 9000, 9000, 220, 300, 300.]); kv = np.array([260, 260, 260, 5, 7, 7.])
        m.actuator_gainprm[:6, 0], m.actuator_biasprm[:6, 1], m.actuator_biasprm[:6, 2] = kp, -kp, -kv; self.LEAD = kv / kp * RATE
        m.actuator_forcelimited[:6 + self.DRIVES] = 1; lim = np.r_[FORCE[[0, 1, 2, 5, 3, 4]] * [1, 1, 1, 2, 2, 2], [self.PULL] * self.DRIVES]; m.actuator_forcerange[:6 + self.DRIVES] = np.c_[-lim, lim]; m.dof_armature[:6] = 1.2, 1.2, 1.2, .015, .02, .02
        self._begin(); return self

    def _begin(self):
        m, d = self.m, self.d; self.site = m.site("tcp").id; self.ik = mujoco.MjData(m); self.lo, self.hi = m.jnt_range[:6].T
        self.names_of = [(m.joint(self.PREFIX + j).qposadr[0], [m.joint(self.PREFIX + j + "_twin").qposadr[0]] if j + "_twin" in {m.joint(i).name[len(self.PREFIX):] for i in range(m.njnt)} else [], self.PREFIX + j) for j in (n[len(self.PREFIX):] for n, _ in self.shape.joints)]
        self.log, self.jaw, self.stall, self.time = [], .1, None, 0.0; self.q = self.HOME.copy(); self.was = self.q; d.qpos[:6] = self.q
        for at, twin, j in self.names_of:
            for i in (at, *twin): d.qpos[i] = self.shape.free(self.jaw)[j]
        d.ctrl[:6] = self.q; d.ctrl[6:6 + self.DRIVES] = self.drive(self.jaw); S = np.linalg.inv(mat(m.site_pos[self.site], R.from_quat(m.site_quat[self.site][[1, 2, 3, 0]])))
        self.palm = S @ mat(m.body(self.PREFIX + "palm").pos, R.from_quat(m.body(self.PREFIX + "palm").quat[[1, 2, 3, 0]])); mujoco.mj_forward(m, d)       # palm, seen from the steered site
        self.poses = [(m.body(n).id, k) for k, n in self.names.items()]; self.cmd = self.tip()
        self.use(*self.first) if self.first else self._yaws()

    def use(self, key=None, width=0.0):
        """From here on, take things by a grasp found by the search: where the part sits in the hand, how far open the hand comes, how
        hard and how far it closes. Without one, the plain pinch (or, shut, the end of the fist)."""
        self.stall = None; pull = type(self).PULL if key is None else None; self.grasp = None
        if key is not None: x = self.TAKE.get(key) or json.loads(self.BOOK.read_text())[key]["x"]; self.grasp = self.shape.grasp(x, width); self.WAIT, pull, self.CLOSE = max(0, x[6]), x[7], x[8]
        self.m.actuator_forcerange[self.ARM:self.ARM + self.DRIVES] = -pull, pull; self.cmd = self.tip(); self._yaws()

    def _yaws(self):
        """Finger yaws that leave the wrist its whole turn, either way."""
        for z in (.1, .16, .06):
            c = self.solve(self.face([0, 0, z]), np.clip([*self.cell[:2, 3], 0.2, 0, 0, 0], self.lo, self.hi))
            if c is not None: self.START, self.FIRST = c[self.WRIST] - self.lo[self.WRIST] - .25, c[self.WRIST] - self.hi[self.WRIST] + .25; return
        raise RuntimeError(f"{self.task}: no wrist pose over the module")

    # the jaw command is the share of closing; the motor holds the tendon's length, plus what the springs ask for
    def drive(self, s, first=6):
        k = self.m.actuator_gainprm[first, 0]; L = float(np.interp(s, self.shape.grid, self.shape.length)); T = min(s, 1) * math.pi / 4 * H.STIFF; return L + T / k + max(0, s - 1)

    def step(self, n=1):
        for _ in range(n):
            s = self.jaw; self.jaw = self.drive(s)
            try: super().step()
            finally: self.jaw = s

    def close_to(self, width): return self.shape.close_to(width) if self.grasp is None else self.WAIT

    def pinched(self, s=None):
        if self.grasp is not None: return self.palm @ self.grasp
        s = self.jaw if s is None else s; return self.palm @ self.shape.hold(float(np.clip(s if self.stall is None else min(s, self.stall), 0, 1)), self.LEAN)

    def reach(self, jaw=None): return 0.0

    def tip(self):
        d = self.d; return mat(d.site_xpos[self.site], R.from_matrix(d.site_xmat[self.site].reshape(3, 3))) @ self.pinched()

    def solve(self, T, seed, reach=None):
        return Anymal.solve(self, T @ np.linalg.inv(self.pinched()), seed, 0.0)

    def solutions(self, T):
        out = []
        for w in self.ROLLS:
            for tilt in (0, .4, -.4):
                q = self.solve(T, np.clip([T[0, 3], T[1, 3], T[2, 3] + .1, w, tilt, 0], self.lo, self.hi))
                if q is not None and not any(np.abs(q - o).max() < .01 for o in out): out.append(q)
        return sorted(out, key=lambda q: np.abs(q[3:] - self.q[3:]).max() + 4 * max(0, .8 - min(q[self.WRIST] - self.lo[self.WRIST], self.hi[self.WRIST] - q[self.WRIST])))

    def set_jaw(self, angle, speed=.55, extra=0.15, keep=True):
        Anymal.set_jaw(self, float(np.clip(angle, 0, 2.5)), speed, extra, keep)

    def shut(self, width, squeeze=0.05):
        if self.grasp is not None: self.stall = self.CLOSE; self.set_jaw(self.CLOSE, .9, .2); return
        self.stall = self.close_to(width); self.set_jaw(self.stall + squeeze * self.SQUEEZE, .9)       # with one motor for everything, the pinch only hardens once the free fingers have folded
