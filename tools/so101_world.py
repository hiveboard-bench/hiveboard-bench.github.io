"""SO-101 against the HiveBoard modules in MuJoCo: model building, arm control and recording.

The arm is mujoco_menagerie's SO-101 with its own servo gains and 2.94 N m torque limit. Loose parts are free bodies held by
friction alone; mechanisms turn on joints with the friction, damping and travel used in maniskill-hiveboard. The one device
that stands in for geometry is the screw thread: once a nut sits square on its stud it is tied to a carriage that can only
move along the helix, so it goes down exactly as far as the gripper turns it.
"""
import json, math, xml.etree.ElementTree as ET
from pathlib import Path
import mujoco, numpy as np, yaml
from scipy.spatial.transform import Rotation as R

REPO = Path(__file__).resolve().parent.parent
MODELS = REPO / "public/sim/models"
RISER = 0.10                    # block under the robot's base, so the tall modules are within a vertical grasp
BOARD = np.array([0.205, 0.0, 0.0])
RATE = 50                       # commands and recorded samples per second
HAND, JOINT, EASE = 0.15, 1.8, 0.12   # the pace shared with the FR3 clips: m/s, rad/s, and seconds to reach it
ROBOT, PART, FIXED, HINGED = 1, 2, 4, 8     # collision classes
CELLS = [(0, 0), (0, .086603), (.075, .043301), (.075, -.043301), (0, -.086603), (-.075, -.043301), (-.075, .043301)]
fmt = lambda v: " ".join(f"{x:.8g}" for x in np.ravel(v))


def mat(p=(0, 0, 0), r=None):
    T = np.eye(4); T[:3, 3] = p
    if r is not None: T[:3, :3] = r.as_matrix()
    return T


def pose(v):
    return mat(v[:3], R.from_quat(np.asarray(v[3:])[[1, 2, 3, 0]]))


def quat(T):
    return R.from_matrix(T[:3, :3]).as_quat()[[3, 0, 1, 2]]


def urdf(d):
    return mat(d.get("xyz", (0, 0, 0)), R.from_euler("xyz", d.get("rpy", (0, 0, 0))))


def obj_pieces(path):
    """Vertices of every object in an OBJ file."""
    out = [[]]
    for line in open(path):
        if line.startswith("o ") and out[-1]: out.append([])
        elif line.startswith("v "): out[-1].append([float(x) for x in line.split()[1:4]])
    return [np.array(p) for p in out if len(p) > 3]


# The nuts mesh at the very tip of their screws and wind down all of it: seat to tip, measured on the printed parts.
THREADS = {"thread_m8": {"travel": 0.0190}, "thread_m30": {"travel": 0.0485}}


class World:
    LEAD, was, vel = 0.0, 0.0, 0.0                # how far the servos' targets run ahead, to cancel their lag
    SMOOTH = False                      # feed the hand's motor evenly within a command step, for a hand light enough to feel the jumps
    DRIVES = 1                          # motors of the hand
    mark = None                         # the site whose path is recorded, when it is not the one being steered
    ARM, NQ, TABLE = 5, 6, 0.0          # arm joints, recorded joints (arm, then gripper), height loose parts rest at

    def __init__(self, task, source, recording, cell=0, yaw=0, board_yaw=90, loose=None, loose_yaw=0.0):
        self.task, self.source = task, Path(source)
        self.cfg = yaml.safe_load((self.source / f"tasks/{task}/config.yaml").read_text())
        self.assets = self.source / "fr3_assets/hiveboard"
        run = json.loads(Path(recording).read_text())
        self.spec = {n: s for n, s in run["spec"].items() if "threaded_nut" not in n and "marker" not in n and n != "gray_floor"}
        frames = run["frames"]
        self.board = self.board_pose(board_yaw)
        self.cell = self.board @ mat((*CELLS[cell], 0.005), R.from_euler("z", yaw, degrees=True))
        self.root = root = ET.Element("mujoco", model=f"so101 {task}")
        ET.SubElement(root, "compiler", angle="radian", autolimits="true", meshdir=str(MODELS / "assets"))
        ET.SubElement(root, "option", timestep="0.001", integrator="implicitfast", cone="elliptic", impratio="10")
        ET.SubElement(ET.SubElement(root, "visual"), "global", offwidth="1280", offheight="960")
        self.asset, self.world = ET.SubElement(root, "asset"), ET.SubElement(root, "worldbody")
        self.equality, self.n = ET.SubElement(root, "equality"), 0
        self._robot()
        ET.SubElement(self.world, "light", pos="0.5 -0.5 1.5", dir="-0.2 0.3 -1")
        self._bench()
        self._board()
        # where each module body sits relative to its own cell in the recording
        old = pose(frames[0]["b"]["hiveboard"])
        base = next(n for n in self.spec if n.split("/")[-1].endswith(("_support", "_base", "_clamp")) and "peg_base" not in n)
        cell0 = np.linalg.inv(old) @ pose(frames[0]["b"][base]); up = cell0[2, 2] > .99; cell0[:3, :3] = cell0[:3, :3] if up else np.eye(3); cell0[2, 3] = 0.005
        self.rel = {n: np.linalg.inv(cell0) @ np.linalg.inv(old) @ pose(frames[0]["b"][n]) for n in self.spec}
        self.frames, self.base_name, self.old, self.cell0 = frames, base, old, cell0
        self.names, self.moving = {}, []
        self.loose, self.loose_yaw = loose, loose_yaw

    # ---------------------------------------------------------------- model
    def board_pose(self, yaw):
        return mat(BOARD, R.from_euler("z", yaw, degrees=True))

    def _bench(self):
        ET.SubElement(self.world, "geom", name="table", type="box", size="0.45 0.45 0.02", pos="0.12 0 -0.02", rgba=".8 .82 .85 1",
                      contype=str(FIXED), conaffinity=str(ROBOT | PART), friction="1", solref="0.004 1")
        ET.SubElement(self.world, "geom", type="box", size=f"0.055 0.05 {RISER / 2}", pos=f"0.02 0 {RISER / 2}", rgba=".7 .72 .75 1", contype="0", conaffinity="0")

    def _robot(self):
        src = ET.parse(MODELS / "so101.xml").getroot()
        for tag in ("default", "actuator", "contact"):
            for e in src.findall(tag): self.root.append(e)
        robot = next(b for b in src.find("worldbody") if b.get("name") == "base")
        robot.set("pos", f"0 0 {RISER}")
        meshes = {g.get("mesh") for g in robot.iter("geom") if g.get("mesh")}
        for m in src.find("asset"):
            if m.tag == "material" or (m.tag == "mesh" and m.get("name", Path(m.get("file", "")).stem) in meshes): self.asset.append(m)
        self.world.append(robot)

    def _board(self):
        b = ET.SubElement(self.world, "body", name="hiveboard", pos=fmt(self.board[:3, 3]), quat=fmt(quat(self.board)))
        self.visuals(b, self.spec["hiveboard"], "hb_panel")
        for x, y in CELLS:
            for low, high, inner in ((0, .005, .03845), (.005, .02, .04423)):
                o, i = .05 * math.cos(math.pi / 6), inner * math.cos(math.pi / 6)
                for side in range(6):
                    a = math.pi / 6 + side * math.pi / 3; d = (o + i) / 2
                    self.solid(b, FIXED, type="box", size=fmt(((o - i) / 2, .025, (high - low) / 2)),
                               pos=fmt((x + d * math.cos(a), y + d * math.sin(a), (low + high) / 2)), quat=fmt((math.cos(a / 2), 0, 0, math.sin(a / 2))))

    def mesh(self, verts):
        self.n += 1; name = f"hull{self.n}"
        ET.SubElement(self.asset, "mesh", name=name, vertex=fmt(verts))
        return name

    def visuals(self, body, shapes, material):
        for s in shapes:
            if "TriangleMesh" in s["kind"]:
                self.n += 1; name = f"vis{self.n}"
                path = s["filename"] if s["filename"].startswith("/") else str(self.source / s["filename"])
                ET.SubElement(self.asset, "mesh", name=name, file=path, scale=fmt(s["scale"]), inertia="shell")
                ET.SubElement(body, "geom", type="mesh", mesh=name, material=material, pos=fmt(s["pose"][:3]), quat=fmt(s["pose"][3:]),
                              group="2", contype="0", conaffinity="0", mass="0")

    def solid(self, body, kind, friction=1.0, **kw):
        near = {FIXED: ROBOT | PART, PART: ROBOT | PART | FIXED, HINGED: ROBOT}[kind]
        return ET.SubElement(body, "geom", dict(group="3", rgba="0 .6 .3 .4", contype=str(kind), conaffinity=str(near), mass="0",
                                                friction=f"{friction} 0.005 0.0001", solref="0.004 1", solimp="0.95 0.99 0.0005", **kw))

    def shapes(self, body, spec, folder, frame, kind, friction=1.0):
        """Collision shapes listed in a task's config."""
        for c in spec["collisions"]:
            T = frame @ urdf(c); at = dict(pos=fmt(T[:3, 3]), quat=fmt(quat(T)))
            if "box" in c: self.solid(body, kind, friction, type="box", size=fmt(np.array(c["box"]) / 2), **at)
            elif "cylinder" in c: self.solid(body, kind, friction, type="cylinder", size=fmt((c["cylinder"][0], c["cylinder"][1] / 2)), **at)
            elif "capsule" in c: self.solid(body, kind, friction, type="capsule", size=fmt((c["capsule"][0], c["capsule"][1] / 2 - c["capsule"][0])), **at)
            else:
                for V in (obj_pieces(self.assets / folder / c["file"]) if c.get("convex_parts") else [np.concatenate(obj_pieces(self.assets / folder / c["file"]))]):
                    self.solid(body, kind, friction, type="mesh", mesh=self.mesh(V * c.get("scale", spec.get("mesh_scale", 1.0))), **at)

    def body(self, name, T, material, parent=None):
        short = name.split("/")[-1]; self.names[name] = short
        b = ET.SubElement(self.world if parent is None else parent, "body", name=short, pos=fmt(T[:3, 3]), quat=fmt(quat(T)))
        self.visuals(b, self.spec[name], material)
        return b

    def fixed(self, name):
        return self.body(name, self.cell @ self.rel[name], "hb_shell")

    def free(self, name, T, mass, size):
        b = self.body(name, T, "hb_accent"); short = self.names[name]; self.moving.append(short)
        I = mass * size ** 2 / 6
        ET.SubElement(b, "inertial", pos="0 0 0", mass=str(mass), diaginertia=fmt([max(I, 1e-6)] * 3))
        ET.SubElement(b, "freejoint", name=f"{short}_free")
        return b

    def hinged(self, name, axis, mass=0.05, kind="hinge", inertia=2e-5, com=(0, 0, 0), T=None, parent=None, **joint):
        b = self.body(name, self.cell @ self.rel[name] if T is None else T, "hb_accent", parent); short = self.names[name]; self.moving.append(short)
        ET.SubElement(b, "inertial", pos=fmt(com), mass=str(mass), diaginertia=fmt([inertia] * 3))
        ET.SubElement(b, "joint", dict(name=f"{short}_joint", type=kind, axis=fmt(axis), solreflimit="0.004 1", solimplimit="0.99 0.999 0.0005", **{k: str(v) for k, v in joint.items()}))
        return b

    def assembly(self):
        """A support bolted to the board and its loose part resting on the bench (threads, peg, bulb, drawer)."""
        a = self.cfg["assembly"]; frame = urdf(a["urdf_to_module"])
        sup, part = next(n for n in self.spec if n.endswith("_support")), next(n for n in self.spec if n.endswith("_part"))
        b = self.fixed(sup); self.support = self.names[sup]
        self.shapes(b, a["support"], a["asset_dir"], frame, FIXED)
        p = a["part"]; v0 = p["visuals"][0]
        seated = frame @ urdf(p.get("link", {})) @ urdf(v0)
        own = pose(self.spec[part][0]["pose"])                      # the same visual, in the part's own frame
        self.seat = seated @ np.linalg.inv(own)                     # part frame, relative to the module, when seated
        to_part = np.linalg.inv(self.seat) @ frame @ urdf(p.get("link", {}))
        T = mat((*self.loose, self.TABLE + 0.0005), R.from_euler("z", self.loose_yaw, degrees=True))
        pts = np.concatenate([np.concatenate(obj_pieces(self.assets / a["asset_dir"] / c["file"])) * p.get("mesh_scale", 1) for c in p["collisions"] if "file" in c])
        b = self.free(part, T, p["mass"], float(np.ptp(pts, 0).max()))
        self.shapes(b, p, a["asset_dir"], to_part, PART, a["contact_friction"])
        self.part = self.names[part]

    def hull(self, body, path, T, kind, friction=1.0, scale=1.0, split=None):
        """Collision hull(s) of a mesh file placed at T in the body; `split` reads its convex pieces."""
        pieces = obj_pieces(self.assets / path) if split else [np.concatenate(obj_pieces(self.assets / path))]
        for V in pieces: self.solid(body, kind, friction, type="mesh", mesh=self.mesh(V * scale), pos=fmt(T[:3, 3]), quat=fmt(quat(T)))

    def own(self, name, k=0):
        """Pose of the k-th drawn shape in its body's frame."""
        return pose(next(self.spec[n] for n in self.spec if n.endswith(name))[k]["pose"])

    def part_named(self, end):
        return next(n for n in self.spec if n.endswith(end))

    def angle(self, short):
        return float(self.d.joint(f"{short}_joint").qpos[0])

    def cloud(self, short):
        """World points of a body's drawn mesh vertices."""
        b = self.m.body(short).id; out = []
        for g in np.flatnonzero((self.m.geom_bodyid == b) & (self.m.geom_group == 2)):
            i = self.m.geom_dataid[g]; V = self.m.mesh_vert[self.m.mesh_vertadr[i]:][:self.m.mesh_vertnum[i]]
            out.append(V @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g])
        return np.concatenate(out)

    def trace(self, poses, speed=1.0):
        """Follow a list of (point, tilt, heading) with the present grasp offset."""
        path, q, a = [self.q], self.q, self.at
        for p, tilt, heading in poses:
            q = self.solve(np.array(p, float), tilt, heading, a["x"], a["depth"], q)
            if q is None: raise RuntimeError(f"{self.task}: trace out of reach at {np.round(p, 3)}")
            path.append(q)
        self.follow(path, speed); self.at = dict(a, p=np.array(poses[-1][0], float), tilt=poses[-1][1], heading=poses[-1][2])

    def thread(self):
        """The carriage an engaged nut rides on: a slide tied to a hinge by the pitch."""
        t = self.th = dict(self.cfg["thread"], **THREADS.get(self.task, {})); seat = self.cell @ mat((0, 0, 0))
        lift = ET.SubElement(self.world, "body", name="thread_lift", pos=fmt(seat[:3, 3]), quat=fmt(quat(seat)))
        ET.SubElement(lift, "inertial", pos="0 0 0", mass="0.005", diaginertia="1e-6 1e-6 1e-6")
        ET.SubElement(lift, "joint", name="thread_lift", type="slide", axis="0 0 1", range=f"0 {t['travel'] + .003}", armature="0.05", damping="2", solreflimit="0.004 1")
        turn = ET.SubElement(lift, "body", name="thread_turn")
        ET.SubElement(turn, "inertial", pos="0 0 0", mass="0.005", diaginertia="1e-6 1e-6 1e-6")
        ET.SubElement(turn, "joint", name="thread_turn", type="hinge", axis="0 0 1", armature=str(t["spin_armature"]), damping=str(t["spin_damping"]), frictionloss=str(t["spin_friction"]))
        ET.SubElement(self.equality, "joint", name="helix", joint1="thread_lift", joint2="thread_turn", polycoef=f"0 {t['pitch'] / 2 / math.pi} 0 0 0", solref="0.0025 1", solimp="0.99 0.9999 0.0001")
        ET.SubElement(self.equality, "weld", name="engage", body1="thread_turn", body2=self.part, active="false", solref="0.0025 1", solimp="0.99 0.9999 0.0001")
        self.engaged = False

    # ---------------------------------------------------------------- running
    def compile(self):
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(self.root, encoding="unicode")); self.d = d = mujoco.MjData(m)
        arm = m.body("base").id
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            while b and b != arm: b = m.body_parentid[b]
            if b == arm:
                m.geom_solref[g] = 0.004, 1
                on = m.geom_group[g] >= 3; m.geom_contype[g] = ROBOT * on; m.geom_conaffinity[g] = (PART | FIXED | HINGED) * on
        self.grip_body, self.site = m.body("gripper").id, m.site("tcp").id
        self.ik = mujoco.MjData(m); self.lo, self.hi = m.jnt_range[:5].T
        self.log, self.jaw, self.time = [], 1.0, 0.0
        self.q = np.array([0.0, -1.2, 1.0, 1.4, 0.0])
        d.qpos[:5] = self.q; d.qpos[5] = self.jaw; d.ctrl[:5] = self.q; d.ctrl[5] = self.jaw
        mujoco.mj_forward(m, d)
        self.poses = [(m.body(n).id, k) for k, n in self.names.items()]
        self.slack = 0.0
        return self

    def T(self, name):
        b = self.d.body(name); T = np.eye(4); T[:3, 3] = b.xpos; T[:3, :3] = b.xmat.reshape(3, 3); return T

    # grasp point between the jaws, in the gripper frame: `depth` below the wrist, `x` across the closing direction
    @staticmethod
    def pad(depth):          # face of the fixed jaw at a given depth
        return np.interp(depth, [.0727, .0905, .0982, .103], [-.0115, -.0098, -.0080, -.0079])

    @staticmethod
    def open_for(width, depth=0.098):        # jaw angle whose gap is `width`
        return float(np.interp(width, [.0025, .0159, .0387, .0632, .089], [-.17, 0, .3, .6, 1.0]))

    def solve(self, p, tilt, heading, x, depth, seed):
        """Joint angles putting the grasp point at p, pitched `tilt` from vertical in the arm's plane, jaws closing along `heading`."""
        m, d = self.m, self.ik; q = seed.copy(); local = np.array([x, 0, -depth]); J = np.zeros((3, m.nv))
        for _ in range(60):
            d.qpos[:5] = q; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
            at = d.xpos[self.grip_body] + d.xmat[self.grip_body].reshape(3, 3) @ local
            mujoco.mj_jac(m, d, J, None, at, self.grip_body)
            e = np.r_[p - at, (math.pi / 2 - tilt) - q[1:4].sum(), heading + .0487 + q[0] - q[4]]
            if np.abs(e[:3]).max() < 1e-5 and np.abs(e[3:]).max() < 1e-5: return q
            A = np.zeros((5, 5)); A[:3] = J[:, :5]; A[3, 1:4] = 1; A[4, 0] = -1; A[4, 4] = 1
            q = q + np.clip(np.linalg.solve(A.T @ A + 1e-9 * np.eye(5), A.T @ e), -.25, .25)
            q = np.clip(q, self.lo, self.hi)
        return None

    def step(self, n=1):
        for _ in range(n):
            self.vel = 0.7 * self.vel + 0.3 * (self.q - self.was); self.was = self.q.copy(); hand = slice(self.ARM, self.ARM + self.DRIVES); held = self.d.ctrl[hand].copy(); self.d.ctrl[:self.ARM] = self.q + self.LEAD * self.vel; self.d.ctrl[hand] = self.jaw
            n_sub = round(1 / RATE / self.m.opt.timestep); self.pull = np.zeros(self.ARM)      # the motors' mean over the whole step: at its end alone the held target reads low
            for i in range(n_sub):
                if self.SMOOTH: self.d.ctrl[hand] = held + (self.jaw - held) * (i + 1) / n_sub
                mujoco.mj_step(self.m, self.d); self.pull += (self.d.qfrc_actuator + self.d.qfrc_gravcomp)[:self.ARM] / n_sub
            if hasattr(self, "th"): self._thread_state()
            self._record()

    def _record(self):
        d = self.d; tcp = d.site_xpos[self.mark if self.mark is not None else self.site]
        touch = 0.0; f = np.zeros(6)
        for i in range(d.ncon):
            a, b = d.contact[i].geom; k = {int(self.m.geom_contype[a]) & 15, int(self.m.geom_contype[b]) & 15}
            if ROBOT in k and (PART in k or HINGED in k): mujoco.mj_contactForce(self.m, d, i, f); touch += abs(f[0])
        self.log.append(dict(q=np.r_[d.qpos[:self.NQ]].tolist(), tau=self.pull.tolist(), tcp=tcp.tolist(), touch=touch, i=dict(thread_depth=self.th["travel"] - self.depth()) if getattr(self, "engaged", False) else {},
                             b={k: np.r_[d.xpos[b], d.xquat[b]].tolist() for b, k in self.poses}))

    def wait(self, seconds):
        self.step(max(1, round(seconds * RATE)))

    def follow(self, path, speed=1.0):
        """Run a list of joint targets (dense) at the shared pace, easing in and out. Speed below 1 is slower."""
        path = np.array(path); tcp = []
        for q in path:
            self.ik.qpos[:self.ARM] = q; mujoco.mj_kinematics(self.m, self.ik); tcp.append(self.ik.site_xpos[self.site].copy())
        need = np.maximum(np.abs(np.diff(path, axis=0)).max(1) / JOINT, np.linalg.norm(np.diff(tcp, axis=0), axis=1) / HAND) / speed
        s = np.r_[0, np.cumsum(need)]; total = s[-1]
        if total < 1e-6: return
        ease = min(EASE, total / 2); T = total + ease; t = np.arange(1, math.ceil(T * RATE) + 1) / RATE
        def at(t):
            t = np.minimum(t, T); return np.where(t < ease, t * t / 2 / ease, np.where(t > T - ease, total - (T - t) ** 2 / 2 / ease, t - ease / 2))
        for x in at(t):
            self.q = np.array([np.interp(x, s, path[:, j]) for j in range(self.ARM)]); self.step()

    def go(self, p=None, tilt=None, heading=None, x=None, depth=None, speed=1.0, step=0.002, via=None):
        """Straight-line move of the grasp point. Unspecified values stay as commanded."""
        a = self.at; b = dict(a, **{k: v for k, v in dict(p=p, tilt=tilt, heading=heading, x=x, depth=depth).items() if v is not None})
        b["p"] = np.array(b["p"], float)
        n = max(2, math.ceil(np.linalg.norm(b["p"] - a["p"]) / step), math.ceil(abs(b["heading"] - a["heading"]) / .03), math.ceil(abs(b["tilt"] - a["tilt"]) / .03), math.ceil(abs(b["x"] - a["x"]) / .001))
        path, q = [self.q], self.q
        for u in np.linspace(0, 1, n + 1)[1:]:
            q = self.solve(*(a[k] + (b[k] - a[k]) * u for k in ("p", "tilt", "heading", "x", "depth")), q)
            if q is None: raise RuntimeError(f"{self.task}: out of reach at {np.round(a['p'] + (b['p'] - a['p']) * u, 3)}, tilt {math.degrees(b['tilt']):.0f}, heading {math.degrees(b['heading']):.0f}")
            path.append(q)
        self.follow(path, speed); self.at = b

    def jump(self, p, tilt=0.0, heading=None, x=0.0, depth=0.098, speed=1.0):
        """Joint-space move to a pose in free space."""
        p = np.array(p, float)
        for seed in ([0, -.6, .9, 1.2], [0, .2, .4, 1.0], [0, -1.2, 1.4, 1.2], [0, -.8, .9, 0], [0, .5, .6, .4]):
            pan = math.atan2(p[1], p[0]); h = pan if heading is None else heading
            q = self.solve(p, tilt, h, x, depth, np.clip(np.r_[-pan, seed[1:], h - pan], self.lo, self.hi))
            if q is not None: break
        else: raise RuntimeError(f"{self.task}: cannot reach {np.round(p, 3)} tilt {math.degrees(tilt):.0f}")
        n = max(2, math.ceil(np.abs(q - self.q).max() / .02))
        self.follow([self.q + (q - self.q) * u for u in np.linspace(0, 1, n + 1)], speed)
        self.at = dict(p=p, tilt=tilt, heading=h, x=x, depth=depth)

    def swing(self, p, heading, tilt=None, speed=1.0):
        """Carry something round the base: the pan joint sweeps while reach and wrist change evenly."""
        a = self.at; p = np.array(p, float); t1 = a["tilt"] if tilt is None else tilt
        r0, r1 = np.hypot(*a["p"][:2]), np.hypot(*p[:2]); f0, f1 = math.atan2(a["p"][1], a["p"][0]), math.atan2(p[1], p[0])
        n = max(8, math.ceil(max(abs(f1 - f0), abs(heading - a["heading"])) / .03)); path, q = [self.q], self.q
        for u in np.linspace(0, 1, n + 1)[1:]:
            r, f = r0 + (r1 - r0) * u, f0 + (f1 - f0) * u
            q = self.solve(np.array([r * math.cos(f), r * math.sin(f), a["p"][2] + (p[2] - a["p"][2]) * u]), a["tilt"] + (t1 - a["tilt"]) * u,
                           a["heading"] + (heading - a["heading"]) * u, a["x"], a["depth"], q)
            if q is None: raise RuntimeError(f"{self.task}: swing out of reach")
            path.append(q)
        self.follow(path, speed); self.at = dict(a, p=p, tilt=t1, heading=heading)

    def set_jaw(self, angle, speed=2.5, extra=0.12):
        """Move the jaw servo; closing on a part, it stalls at its torque limit."""
        start = self.jaw; n = max(1, math.ceil(abs(angle - start) / speed * RATE))
        for k in range(1, n + 1): self.jaw = start + (angle - start) * k / n; self.step()
        self.wait(extra)

    def shut(self, width=0.0):
        """Close on something about `width` wide: command well past it and let the servo stall."""
        self.set_jaw(max(-.17, self.open_for(max(width, .0026)) - .35))

    # ---------------------------------------------------------------- thread
    def nut(self):
        """Nut relative to its seated pose: (offset from the axis, height, tilt, turn)."""
        O = np.linalg.inv(self.cell) @ self.T(self.part) @ np.linalg.inv(self.seat)
        return np.hypot(*O[:2, 3]), O[2, 3], math.acos(np.clip(O[2, 2], -1, 1)), math.atan2(O[1, 0], O[0, 0])

    def _thread_state(self):
        m, d, t = self.m, self.d, self.th
        if self.engaged: return
        off, h, tilt, turn = self.nut()
        if off <= t["engage_radius"] and tilt <= math.radians(t["engage_tilt_degrees"]) and -t["engage_height"] <= h <= t["travel"] + .0005:
            k = t["pitch"] / 2 / math.pi; h = min(max(h, 0), t["travel"])
            jl, jt = m.joint("thread_lift").qposadr[0], m.joint("thread_turn").qposadr[0]
            d.qpos[jl], d.qpos[jt] = h, turn; d.qvel[m.joint("thread_lift").dofadr[0]] = d.qvel[m.joint("thread_turn").dofadr[0]] = 0
            helix, weld = m.equality("helix").id, m.equality("engage").id
            m.eq_data[helix, 0] = h - k * turn - 0.0
            m.eq_data[weld, :3] = 0; m.eq_data[weld, 3:6] = self.seat[:3, 3]; m.eq_data[weld, 6:10] = quat(self.seat)
            d.eq_active[weld] = 1
            # threads meshed: the nut no longer rests on the stud's end
            b = m.body(self.part).id
            for g in np.flatnonzero(m.geom_bodyid == b):
                if m.geom_contype[g]: m.geom_conaffinity[g] = ROBOT; m.geom_contype[g] = HINGED
            self.engaged, self.start = True, (h, turn, off, math.degrees(tilt))
            mujoco.mj_forward(m, d)

    def depth(self):
        return self.d.joint("thread_lift").qpos[0] if self.engaged else None

    def save(self, path):
        spec = {n: s for n, s in self.spec.items()}
        for f in self.log: f["b"]["hiveboard"] = np.r_[self.board[:3, 3], quat(self.board)].tolist()
        Path(path).write_text(json.dumps(dict(task=self.task, seed=0, hz=RATE, spec=spec, frames=self.log)))
