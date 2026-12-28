"""The floating Macao hand against a HiveBoard lying flat on a bench, in MuJoCo.

Four motors pull the tendons (tools/macao.py); the operator picks a grip and all the motors in it close together, as the buttons on the
real forearm do. `s` is the share of closing. Without a grip the hand stays open and works with the tip of its thumb, as in the trials.
Everything else is shared with softhand_world.py.
"""
import json, math, xml.etree.ElementTree as ET
from pathlib import Path
import mujoco, numpy as np
from scipy.spatial import ConvexHull
import macao as H
from softhand_world import SoftHand, Shape
from so101_world import MODELS, R, mat, obj_pieces

BOOK = Path(__file__).with_name("macao_grasps.json")
# share of the common closing each motor takes: thumb, index, middle, ring with little
GRIPS = {"pinch": (.85, 1, 0, 0), "tripod": (.85, 1, 1, 0), "power": (.85, 1, 1, 1), "thumb": (0, 0, 0, 0)}
LENGTH = .1115          # of a finger, from its root


class Closing(Shape):
    """The hand alone, closing in one of its grips."""

    def __init__(self, grip):
        self.m = m = mujoco.MjModel.from_xml_path(str(MODELS / "macao.xml")); self.d = d = mujoco.MjData(m); self.prefix = ""; self.grip = grip; self.shares = dict(zip(H.MOTORS, GRIPS[grip])); self.share = {f: self.shares[n] for n, D in H.MOTORS.items() for f in D}; self.joints = [(f"{f}_{b}", None) for f in H.DIGITS for b in H.BONES]
        self.grid = np.linspace(0, 1, 81); A, B = [], []; p = m.body("palm").id; against = ["index"] if grip in ("pinch", "thumb") else ["index", "middle"]
        def pad(f):
            b = m.body(f"{f}_distal_link").id; g = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_matid[g] == m.material("mc_pad").id); i = m.geom_dataid[g]; V = m.mesh_vert[m.mesh_vertadr[i]:][:m.mesh_vertnum[i]] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]; return d.xmat[p].reshape(3, 3).T @ (V.mean(0) - d.xpos[p])
        for s in self.grid:
            for j, v in self.free(s).items(): d.joint(j).qpos = v
            mujoco.mj_kinematics(m, d); A.append(pad("thumb")); B.append(np.mean([pad(f) for f in against], 0))
        A, B = np.array(A), np.array(B); B[:, 1] = A[:, 1] = (A[:, 1] + B[:, 1]) / 2; D = B - A; far = np.linalg.norm(D, axis=1); n = next((k for k in range(1, 80) if far[k] < .006 or far[k + 1] > far[k]), 1)
        self.MEET = float(self.grid[n]); self.gap = np.maximum(far - .005, 0); self.gap[n:] = 0; self.pinch = (A + B) / 2; self.close = D / far[:, None]
        for k in range(max(n - 1, 1), len(self.grid)): self.pinch[k], self.close[k] = self.pinch[max(n - 2, 0)], self.close[max(n - 2, 0)]

    def free(self, s):
        return {f"{f}_{b}": float(np.clip(s * H.FULL * self.share[f], 0, 1.5)) for f in H.DIGITS for b in H.BONES}

    def hold(self, s, lean):
        if self.grip != "thumb": return super().hold(min(s, self.MEET), lean)
        T = np.eye(4); M = H.TURN["thumb"]; T[:3, 2] = M[:, 2]; T[:3, 1] = 0, 1, 0; T[:3, 0] = np.cross(T[:3, 1], T[:3, 2]); T[:3, 3] = np.array(H.ROOT["thumb"]) + M[:, 2] * LENGTH          # the end of the thumb, straight
        return mat(T[:3, 3], R.from_rotvec((lean - Macao.LEAN) * T[:3, 1]) * R.from_matrix(T[:3, :3]))


_shapes = {}


def shape(grip):
    if grip not in _shapes: _shapes[grip] = Closing(grip)
    return _shapes[grip]


class Macao(SoftHand):
    NQ, DRIVES, PULL, BOOK = 6 + 15, 4, .35, BOOK          # 50 N on a tendon about 7 mm from the pins
    FILE, FOLDER = "macao.xml", "macao/"
    HOME = np.array([.20, 0, .32, 0, 0, 0.0])
    ROLLS = (0, 1.5, -1.5, 3, -3)

    def __init__(self, *a, **k):
        self._shape["macao.xml"] = shape("thumb"); super().__init__(*a, **k)

    def _skin(self, robot):
        """What can touch: each bone and its rubber, the palm and the thumb's socket in slices, the forearm."""
        solid = lambda b, V, f: ET.SubElement(b, "geom", name=f"{f}_{self.n}", group="4", rgba=".2 .5 .8 .3", mass="0", type="mesh", mesh=self.mesh(V[ConvexHull(V).vertices])); read = lambda n: np.concatenate(obj_pieces(MODELS / f"assets/macao/{n}.obj"))
        def cut(b, V, cuts, axis=2):
            for lo, hi in zip(cuts, cuts[1:]):
                P = V[(V[:, axis] >= lo - 1e-4) & (V[:, axis] <= hi + 1e-4)]
                if len(P) > 8 and np.ptp(P, 0).min() > 1e-3: solid(b, P, "palm")
        for b in robot.iter("body"):
            n = b.get("name", ""); f = n.split("_")[0]
            if n.endswith("_link"):
                bone = n.split("_")[1]; pin = np.array([0, 0, H.PINS[H.BONES.index(bone)]]); solid(b, read(f"finger_{bone}") - pin, f); solid(b, read(f"finger_{bone}_pad") - pin, f)
            if n == "thumb_root": solid(b, read("finger_base"), "palm")
            if n == "palm":
                V = np.concatenate([read("palm_middle"), read("palm_cover")]); cut(b, V[V[:, 0] < .012], (-.075, -.03, .0, .028)); V = V[V[:, 0] < .012]
                for lo, hi in ((.022, .044), (0, .022), (-.022, 0), (-.044, -.022)): P = V[(V[:, 1] > lo - 1e-4) & (V[:, 1] < hi + 1e-4)]; cut(b, P, (.02, .058))
                V = read("palm_outer"); cut(b, V[V[:, 0] < .047], (-.083, -.04, -.012, -.002, .02, .058)); P = V[V[:, 0] > .040]; solid(b, P[P[:, 2] > -.06], "palm"); cut(b, read("palm_cover"), (-.103, -.07, -.045))
                for n in ("forearm", "forearm_base"): cut(b, read(n), (-.29, -.268, -.2, -.14, -.085))

    def drive(self, s, first=6):
        """Where the four motors hold their tendons, plus what the springs ask for."""
        k = self.m.actuator_gainprm[first:first + 4, 0]; many = np.array([len(D) for D in H.MOTORS.values()]); on = np.array(GRIPS[self.shape.grip]); a = np.clip(s * H.FULL * on, 0, 1.5); return many * 3 * a + a * H.STIFF / k + max(0, s - 1) * on * many

    def use(self, key=None, width=0.0):
        """A grasp found by the search, or the open hand and its thumb."""
        x = None if key is None else self.TAKE.get(key) or json.loads(self.BOOK.read_text())[key]; self.shape = shape("thumb" if x is None else x["grip"])
        if x is None: super().use()
        else: keep = self.TAKE; self.TAKE = {key: x["x"]}; super().use(key, width); self.TAKE = keep

    def close_to(self, width): return 0.0 if self.grasp is None else self.WAIT

