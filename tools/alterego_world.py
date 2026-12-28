"""The Alter-Ego's right arm and SoftHand at a table with the HiveBoard lying on it, in MuJoCo.

The hand is that of softhand_world.py; here an arm of six joints carries it. The robot has wheels: for each task it parks where the arm
reaches best, and stays there. The table top is z = 0; the robot's floor lies TOP below it.
"""
import json, math, xml.etree.ElementTree as ET
from pathlib import Path
import mujoco, numpy as np
from scipy.spatial import ConvexHull
import softhand_world as SH
from softhand_world import SoftHand, FINGERS
from anymal_world import Anymal, mat, shift
from yubi_world import BOARD
from so101_world import MODELS, ROBOT, PART, FIXED, HINGED, RATE, R, fmt, quat, obj_pieces

TOP, AXLE = .70, .13                # table top and wheel axle above the floor, m
TABLE = ((-.21, .21), (-.21, .30))     # the table round the board's middle, x and y
SOLID = ("cube_add", "cube", "wrist", "flange_c", "flange_large")
# headings (deg) and offsets from the button (m) at which the upright fist reaches it without touching the open cover
PRESS = [(-120, -0.006, -0.014), (-120, 0, -0.014), (-105, 0, -0.014), (-105, 0.006, -0.014), (-105, 0.012, -0.014), (-90, 0.012, -0.014), (-75, 0.012, -0.014), (-75, 0.012, -0.007), (-60, 0.012, -0.007), (-45, 0.012, -0.007), (-30, -0.012, -0.007), (-30, 0.012, -0.007), (-15, -0.012, -0.014), (-15, -0.012, -0.007), (0, -0.012, -0.014), (0, -0.012, -0.007), (0, -0.006, -0.014), (0, -0.006, -0.007), (15, -0.012, -0.014), (15, -0.012, -0.007), (15, -0.006, -0.014), (15, -0.006, -0.007), (30, -0.006, -0.014), (30, -0.006, -0.007), (30, 0, -0.014), (30, 0, -0.007), (45, 0, -0.014), (45, 0.006, -0.014)]
BOOK = Path(__file__).with_name("alterego_grasps.json")


def parked(stand):
    """The robot's base for a parking place: x and y from the board's middle, and heading."""
    return mat((BOARD[0] + stand[0], BOARD[1] + stand[1], AXLE - TOP), R.from_euler("z", stand[2]))


def clear(stand):
    """How far the robot's column stands from the table's edge, m."""
    (x0, x1), (y0, y1) = TABLE; return math.hypot(max(x0 - stand[0], stand[0] - x1, 0), max(y0 - stand[1], stand[1] - y1, 0))


class Arm:
    WANT = .08          # how far from its limits a joint should stay, rad
    """Just the arm: which palm poses can it hold from a parking place?"""

    def __init__(self):
        root = ET.parse(MODELS / "alterego.xml").getroot(); root.find("compiler").set("meshdir", str(MODELS / "assets")); root.remove(root.find("tendon")); act = root.find("actuator"); act.clear(); root.find("equality").clear(); asset = root.find("asset"); world = root.find("worldbody"); [root.remove(k) for k in root.findall("keyframe")]
        for b in list(world):          # only the robot, without the clips' modules
            if b.get("name") != "base": world.remove(b)
        for b in root.iter("body"):
            for g in b.findall("geom"): b.remove(g)
            if b.get("name") == "palm":
                for c in b.findall("body"): b.remove(c)
        for e in asset.findall("mesh"): asset.remove(e)
        self.m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")); self.d = mujoco.MjData(self.m); self.lo, self.hi = self.m.jnt_range[:6].T; self.palm = self.m.body("palm").id
        self.home = np.linalg.inv(mat((0, 0, AXLE))); rng = np.random.default_rng(3); self.seeds = [self.lo + (self.hi - self.lo) * u for u in np.r_[[[.5] * 6], rng.random((19, 6))]]; self.J = np.zeros((6, 6)); self.low = [self.m.body(n).id for n in ("arm_elbow_cube", "arm_forearm_cube", "arm_wrist_roll", "arm_wrist")]

    def solve(self, T, q, tries=30):
        """Joint angles for a palm pose in the frame of the axle's floor, or None."""
        m, d, b, J = self.m, self.d, self.palm, self.J
        for _ in range(tries):
            d.qpos[:6] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); E = T[:3, :3] @ d.xmat[b].reshape(3, 3).T; e = np.r_[T[:3, 3] - d.xpos[b], np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2]
            if np.trace(E) < 1: e[3:] *= 1.5 / (np.linalg.norm(e[3:]) + .3)
            elif np.abs(e[:3]).max() < 3e-4 and np.abs(e[3:]).max() < 3e-3: return q
            mujoco.mj_jacBody(m, d, J[:3], J[3:], b); q = np.clip(q + np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), e), -.35, .35), self.lo, self.hi)
        return None

    def ready(self, stand): self.base = mat((0, 0, AXLE)) @ np.linalg.inv(parked(stand)); self.up = np.linalg.inv(self.base)

    def low_(self):
        """The arm's lowest joint over the table, m above it."""
        z = [1.0]
        for b in self.low:
            p = (self.up @ np.r_[self.d.xpos[b], 1])[:3]; x, y = p[0] - BOARD[0], p[1] - BOARD[1]
            if TABLE[0][0] - .04 < x < TABLE[0][1] + .04 and TABLE[1][0] - .04 < y < TABLE[1][1] + .04: z.append(p[2])
        return min(z)

    def follow(self, frames, seed=None):
        """How many of the palm poses (world frame) can be held one after the other, trying several ways to begin."""
        best, bq = 0, None; self.room = 0.0          # and how far it stays from its limits, 1 for enough
        spare = lambda q: min(1.0, float(np.minimum(q - self.lo, self.hi - q).min()) / self.WANT, (self.low_() - .045) / .012)
        for s in (self.seeds if seed is None else [seed]):
            q = self.solve(self.base @ frames[0], s, 60)
            if q is None or self.low_() < .045: continue
            n = 1; room = spare(q)
            for T in frames[1:]:
                k = self.solve(self.base @ T, q, 12)
                if k is None or np.abs(k - q).max() > .6 or self.low_() < .045: break
                q = k; n += 1; room = min(room, spare(q))
            if n > best or n == best and room > self.room: best, bq, self.room = n, q, room
            if best == len(frames) and self.room > .95: break
        return best, bq


class AlterEgo(SoftHand):
    FILE, BOOK = "alterego.xml", BOOK
    WRIST = 4
    LIMIT = np.array([30, 30, 15, 15, 15, 15.0])          # what the joints may give, N m
    ROLLS = (0,)

    def __init__(self, *a, stand=(0, 0, 0), **k):
        self.stand = np.array(stand, float); self.HOME = np.array(k.pop("home", (.9, -.5, 0, 1.2, 0, 0)), float); super().__init__(*a, **k)

    def _skin(self, robot):
        super()._skin(robot)
        for b in robot.iter("body"):
            for g in b.findall("geom"):
                n = (g.get("mesh") or "")[4:]
                if b.get("name", "").startswith("arm_") and n in SOLID and g.get("group") == "2":
                    V = np.concatenate(obj_pieces(MODELS / f"assets/alterego/{n}.obj")); ET.SubElement(b, "geom", name=f"arm_{b.get('name')}_{n}", group="4", rgba=".2 .5 .8 .3", mass="0", type="mesh", mesh=self.mesh(V[ConvexHull(V).vertices]))

    def _robot(self):
        src = ET.parse(MODELS / self.FILE).getroot()
        for tag in ("actuator", "tendon"): self.root.append(src.find(tag))
        for e in src.find("equality"): self.equality.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base"); P = parked(self.stand); robot.set("pos", fmt(P[:3, 3])); robot.set("quat", fmt(quat(P)))
        for m in src.find("asset"):
            if m.tag == "material" or m.get("file", "").startswith(("softhand/", "alterego/")): self.asset.append(m)
        self._skin(robot); self.world.append(robot)

    def _bench(self):
        (x0, x1), (y0, y1) = TABLE
        ET.SubElement(self.world, "geom", name="table", type="box", size=fmt(((x1 - x0) / 2, (y1 - y0) / 2, .02)), pos=fmt((BOARD[0] + (x0 + x1) / 2, BOARD[1] + (y0 + y1) / 2, -.02)), rgba=".8 .82 .85 1", contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        self.root.find("option").append(ET.Element("flag", multiccd="enable"))

    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m); self._touching()
        kp = np.array([3000, 3000, 2000, 2000, 900, 600.]); kv = np.array([110, 110, 70, 60, 22, 14.])
        m.actuator_gainprm[:6, 0], m.actuator_biasprm[:6, 1], m.actuator_biasprm[:6, 2] = kp, -kp, -kv; self.LEAD = kv / kp * RATE
        m.actuator_forcelimited[:7] = 1; lim = np.r_[self.LIMIT, self.PULL]; m.actuator_forcerange[:7] = np.c_[-lim, lim]; m.dof_armature[:6] = .15, .15, .08, .08, .03, .02
        self._begin(); return self

    def save(self, path):
        super().save(path); run = json.loads(Path(path).read_text()); P = parked(self.stand); run["base"] = [*P[:3, 3].tolist(), *quat(P).tolist()]; Path(path).write_text(json.dumps(run))

    def _yaws(self): self.START = self.FIRST = 0.0

    SEEDS = [np.array(q) for q in np.random.default_rng(3).random((40, 6))]

    def solutions(self, T):
        out = []
        for q0 in (self.q, *(self.lo + (self.hi - self.lo) * u for u in self.SEEDS)):
            q = self.solve(T, q0)
            if q is not None and not any(np.abs(q - o).max() < .01 for o in out): out.append(q)
        return sorted(out, key=lambda q: np.abs(q - self.q).max())

    def jump(self, T, speed=1.0, q=None, lift=0.0):
        """Free move through joint space, checked for the board and the table on the way; if the straight way is barred, over the top."""
        found = [q] if q is not None else self.solutions(T)
        if not found: raise RuntimeError(f"{self.task}: cannot reach {np.round(T[:3, 3], 3)} pointing {np.round(T[:3, 2], 2)}")
        for goal in found:
            for via in (None, *self._over(goal)):
                stops = [self.q, goal] if via is None else [self.q, via, goal]; path = [self.q]
                for a, b in zip(stops, stops[1:]): n = max(2, math.ceil(np.abs(b - a).max() / .03)); path += [a + (b - a) * (3 * u * u - 2 * u ** 3) for u in np.linspace(0, 1, n + 1)[1:]]
                if self._free(path): self.follow(path, speed); self.cmd = T; return
        raise RuntimeError(f"{self.task}: no free way to {np.round(T[:3, 3], 3)}")

    def _over(self, goal):
        rng = np.random.default_rng(0); mid = (self.q + goal) / 2; return [np.clip(mid + rng.normal(size=6) * s, self.lo, self.hi) for s in (.3, .5, .8) for _ in range(25)]

    def _free(self, path):
        """Nothing of arm or hand meets anything but the two ends' own surroundings."""
        d = self.ik; d.qpos[:] = self.d.qpos; ends = []
        def deep(q):
            d.qpos[:6] = q; mujoco.mj_kinematics(self.m, d); mujoco.mj_comPos(self.m, d); mujoco.mj_collision(self.m, d); held = self.held if hasattr(self, "held") else -1
            return sum(1 for c in d.contact[:d.ncon] if c.dist < 0 and any(self.m.geom_contype[g] & ROBOT for g in c.geom) != all(self.m.geom_contype[g] & ROBOT for g in c.geom) and held not in self.m.geom_bodyid[c.geom])
        return all(deep(q) == 0 for q in path[1:-1:2])
