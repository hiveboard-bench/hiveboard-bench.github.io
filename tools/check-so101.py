"""Replay the browser's SO-101 motor commands with live MuJoCo contacts."""
import gzip
import json

import mujoco
import numpy as np

import traj_edit


def main():
    scene = traj_edit.scene("so101")
    model, data = scene["model"], scene["data"]
    factories = traj_edit.factories(scene["cfg"])
    archive = traj_edit.MODELS / "so101.traj.json.gz"
    with gzip.open(archive, "rt") as source:
        trajectories = json.load(source)
    if set(trajectories) != set(factories):
        raise ValueError("SO-101 task catalogue and trajectories disagree")

    modules = traj_edit.st.module_geoms(model)
    masks = model.geom_contype.copy(), model.geom_conaffinity.copy()
    arm = set()
    for geom, body in enumerate(model.geom_bodyid):
        while body and body != model.body("base").id:
            body = model.body_parentid[body]
        if body:
            arm.add(geom)

    failures = []
    for name, trajectory in trajectories.items():
        traj_edit.st.only_module(model, modules, masks, name)
        mujoco.mj_resetDataKeyframe(model, data, 0)
        data.qpos[scene["spin_adr"]] = trajectory["spin"]
        mujoco.mj_forward(model, data)
        task = factories[name](model, data, scene["cfg"])
        joint = model.joint(task["watch"]).qposadr[0]
        contacts = 0
        penetration = 0.0
        readings = []
        for target, grip in zip(trajectory["qpos"], trajectory["grip"], strict=True):
            for _ in range(round(1 / (trajectory["rate"] * model.opt.timestep))):
                mujoco.mj_step1(model, data)
                data.ctrl[:5] = target
                data.ctrl[5] = grip
                mujoco.mj_step2(model, data)
                for contact in data.contact:
                    a, b = contact.geom
                    if b in arm:
                        a, b = b, a
                    if a in arm and b not in arm:
                        penetration = max(penetration, -contact.dist)
                        contacts += b in modules[name]
            readings.append(data.qpos[joint])

        ratio = np.array(readings) / task["goal"]
        reached = ratio.max() >= task.get("tolerance", 0.85)
        if task.get("returns"):
            reached &= abs(ratio[-1]) <= 0.12
        if task.get("holds"):
            reached &= ratio[-1] >= 0.9
        passed = (reached and contacts and penetration <= 0.002 and
                  not trajectory["demo"] and np.isfinite(ratio).all())
        print(f"{name:16} peak/goal {ratio.max():6.2f}  end/goal {ratio[-1]:6.2f}"
              f"  deepest contact {penetration * 1000:5.2f} mm  {'PASS' if passed else 'FAIL'}")
        if not passed:
            failures.append(name)
    if failures:
        raise SystemExit("Contact replay failed for " + ", ".join(failures))


if __name__ == "__main__":
    main()
