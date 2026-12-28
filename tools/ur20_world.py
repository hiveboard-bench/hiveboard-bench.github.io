"""UR20 and Robotiq 2F-140 beside a table with the HiveBoard clamped flat near its edge, as in the trials, in MuJoCo.

The gripper and everything done with it come from anymal_world.py, the modules and contacts from so101_world.py; new here are the arm,
the table and the board's place on it.
"""
import math, xml.etree.ElementTree as ET
import mujoco, numpy as np
from anymal_world import Anymal, PADS, down, mat
from so101_world import MODELS, ROBOT, PART, FIXED, RATE, R, fmt, quat

BENCH = 0.76                                 # table top
BOARD = np.array([0.80, 0.0, BENCH])
FRONT = 0.64                                 # the table's edge towards the arm


class UR20(Anymal):
    ARM, NQ, TABLE = 6, 14, BENCH
    MIDDLE = 0.0
    ROLLS = (0, 1.5, -1.5, 3, -3)
    START, FIRST = None, None
    HOME = np.array([-0.2677, -1.7478, 1.6523, -1.4753, -1.5708, 0.0000])          # clear of the tallest module, the hand straight down

    def __init__(self, *a, board_yaw=90, **k):
        super().__init__(*a, board_yaw=board_yaw, **k)
        turn = math.atan2(self.cell[1, 0], self.cell[0, 0]); self.HAND_AT = turn

    def board_pose(self, yaw):
        return mat(BOARD, R.from_euler("z", yaw, degrees=True))

    def _bench(self):
        ET.SubElement(self.world, "geom", name="table", type="box", size="0.36 0.5 0.02", pos=f"{FRONT + .36} 0 {BENCH - .02}", rgba=".8 .82 .85 1", contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        self.root.find("option").append(ET.Element("flag", multiccd="enable"))

    def _robot(self):
        src = ET.parse(MODELS / "ur20.xml").getroot(); self.root.append(src.find("actuator"))
        for e in src.find("equality"): self.equality.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base"); meshes = {g.get("mesh") for g in robot.iter("geom")}
        for m in src.find("asset"):
            if m.tag == "material" or m.get("name", (m.get("file") or "").split("/")[-1].rsplit(".", 1)[0]) in meshes: self.asset.append(m)
        self._rubber(robot); self.world.append(robot)

    def compile(self):
        super().compile(); m, d = self.m, self.d
        kp, kv = np.array([40000, 40000, 30000, 6000, 6000, 3000.]), np.array([2400, 2400, 1500, 160, 160, 80.])
        m.actuator_gainprm[:6, 0], m.actuator_biasprm[:6, 1], m.actuator_biasprm[:6, 2] = kp, -kp, -kv; self.LEAD = kv / kp * RATE
        q = self.solutions(down(self.cell[:3, 3] + [0, 0, .2], 0.0))[0]; zero = q[5]          # fingers along world yaw t put the last joint at zero - t
        self.START, self.FIRST = zero + 3.15 - self.HAND_AT, zero - 3.15 - self.HAND_AT; return self

    def jump(self, T, speed=1.0, q=None, lift=0.0):
        super().jump(T, speed, q, min(lift, .12))          # over a flat board a low arc is enough

    def solutions(self, T):
        """Arm poses with the elbow up and the wrist to the same side, nearest first."""
        out, far = [], math.hypot(T[0, 3], T[1, 3]); pan = math.atan2(T[1, 3], T[0, 3]) - math.asin(min(.9, .201 / max(far, .25)))
        for a, b, c in ((-1.75, 1.95, -1.77), (-1.4, 1.6, -1.77), (-2.1, 2.2, -1.67), (-1.5, 1.9, -2.6), (-1.6, 1.9, -1.0)):
            for w in self.ROLLS:
                q = self.solve(T, np.clip([pan, a, b, c, -1.571, w], self.lo, self.hi))
                if q is not None and q[2] > .3 and -3.0 < q[4] < -.15 and not any(np.abs(q - o).max() < .01 for o in out): out.append(q)
        return sorted(out, key=lambda q: np.abs(q - self.q).max() + 4 * max(0, .8 - min(q[5] - self.lo[5], self.hi[5] - q[5])))
