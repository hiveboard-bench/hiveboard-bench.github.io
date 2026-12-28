"""Joint torques for clips whose recording has none: what the arm's motors must supply for its own motion and weight.

  python3 tools/joint_torque.py spot      add them to a published robot's clips (build-fr3-maniskill.py does it for the FR3)

Rigid-body inverse dynamics on the site's model; the force of touching the board is not included.
"""
import gzip, json, sys
from pathlib import Path
import mujoco, numpy as np
from scipy.ndimage import gaussian_filter1d

MODELS = Path(__file__).resolve().parent.parent / "public/sim/models"


def from_motion(robot, qpos, rate, grip=None):
    m = mujoco.MjModel.from_xml_path(str(MODELS / f"{robot}.xml")); d = mujoco.MjData(m)
    m.body_gravcomp[:] = 0
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT | mujoco.mjtDisableBit.mjDSBL_EQUALITY | mujoco.mjtDisableBit.mjDSBL_LIMIT
    if m.nkey: mujoco.mj_resetDataKeyframe(m, d, 0)
    q = gaussian_filter1d(np.array(qpos, float), 0.06 * rate, axis=0); n = q.shape[1]
    v = np.gradient(q, 1 / rate, axis=0); a = np.gradient(v, 1 / rate, axis=0); out = np.zeros_like(q)
    for i in range(len(q)):
        d.qpos[:n] = q[i]; d.qvel[:] = 0; d.qacc[:] = 0; d.qvel[:n] = v[i]; d.qacc[:n] = a[i]
        if grip is not None: d.qpos[n] = grip[i]
        mujoco.mj_inverse(m, d); out[i] = d.qfrc_inverse[:n]
    return out


def joint_names(robot, n):
    m = mujoco.MjModel.from_xml_path(str(MODELS / f"{robot}.xml")); return [m.joint(i).name for i in range(n)]


if __name__ == "__main__":
    for robot in sys.argv[1:]:
        p = MODELS / f"{robot}.traj.json"; clips = json.loads(p.read_text())
        for c in clips.values():
            c["torque"] = np.round(from_motion(robot, c["qpos"], c.get("rate", 50)), 3).tolist(); c["torqueFrom"] = "motion"
        p.write_text(json.dumps(clips, separators=(",", ":"))); Path(f"{p}.gz").write_bytes(gzip.compress(p.read_bytes(), 9, mtime=0))
