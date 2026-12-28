"""The twelve HiveBoard tasks for the simulated hand-held YUBI gripper, over a board lying flat."""
import math
from functools import partial
import numpy as np
import anymal_tasks as A
from anymal_tasks import inside, polar, rad, deg, wind
from anymal_world import down, frame, mat, shift, turned, R, fmt
from yubi_world import Yubi, BOARD, CLOSED
from so101_world import RATE, quat

A.CLOSED = CLOSED - .01          # "shut" for this gripper; the scripts are shared, each robot runs in its own process
LOOSE = (BOARD[0] - .02, .20)
PLACE = {
    "ball_valve": {}, "circuit_breaker": {}, "gate_valve_large": {}, "gate_valve_small": {}, "button_cover": dict(yaw=0), "key_lock": dict(loose=LOOSE),
    "light_bulb": dict(cell=2, loose=LOOSE), "thread_m8": dict(loose=LOOSE), "thread_m30": dict(loose=LOOSE), "peg_insertion": dict(loose=LOOSE),
    "drawer": dict(loose=LOOSE), "shock_absorber": {},
}


def start(name, src, rec):
    return Yubi(name, src, rec, **PLACE[name])


TASKS = {k: (n, partial(f, start=start)) for k, (n, f) in A.TASKS.items()}
TASKS.update({
    "key-lock": ("key_lock", partial(A.key, start=start, yaw=math.pi)),
})
