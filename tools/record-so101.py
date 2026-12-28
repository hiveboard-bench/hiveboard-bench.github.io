#!/usr/bin/env python3
"""Simulate the SO-101, the ANYmal, Spot, the YUBI gripper, the SoftHand, the Macao hand or the Alter-Ego doing every HiveBoard task and save the runs that finish.

  python3 tools/record-so101.py OUTDIR [TASK ...] [--robot anymal|spot|yubi|softhand|alterego|macao] [--source ~/maniskill-hiveboard] [--reference FR3_RECORDINGS]

The FR3 recordings only supply the list of drawn meshes and where each module's bodies sit; the motion is simulated here.
"""
import argparse, importlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path


def run(job):
    key, out, source, reference, robot = job; TASKS = importlib.import_module(f"{robot}_tasks").TASKS
    name, task = TASKS[key]
    try:
        w = task(source, min(reference.glob(f"{name}_[0-9]*.json"), key=lambda f: f.stat().st_size))
    except RuntimeError as e:
        print(f"{key:15} FAILED: {e}", flush=True); return False
    w.save(out / f"{name}_0.json"); print(f"{key:15} {len(w.log) / 50:6.1f} s", flush=True); return True


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path); ap.add_argument("tasks", nargs="*")
    ap.add_argument("--robot", choices=("so101", "anymal", "spot", "yubi", "softhand", "alterego", "macao", "ur20"), default="so101")
    ap.add_argument("--source", type=Path, default=Path.home() / "maniskill-hiveboard")
    ap.add_argument("--reference", type=Path, required=True)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(6) as pool:
        ok = list(pool.map(run, [(k, a.out, a.source, a.reference, a.robot) for k in a.tasks or importlib.import_module(f"{a.robot}_tasks").TASKS]))
    raise SystemExit(not all(ok))
