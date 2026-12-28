"""The twelve HiveBoard tasks for the simulated UR20 with its Robotiq 2F-140, over a board clamped flat near the table's edge."""
import math
from functools import partial
import anymal_tasks as A
from ur20_world import UR20, BOARD

LOOSE = (BOARD[0] - .02, .21)
PLACE = {
    "ball_valve": {}, "circuit_breaker": {}, "gate_valve_large": {}, "gate_valve_small": {}, "button_cover": dict(yaw=0), "key_lock": dict(loose=LOOSE),
    "light_bulb": dict(cell=2, loose=LOOSE), "thread_m8": dict(loose=LOOSE), "thread_m30": dict(loose=LOOSE), "peg_insertion": dict(loose=LOOSE),
    "drawer": dict(loose=LOOSE), "shock_absorber": {},
}


def start(name, src, rec):
    return UR20(name, src, rec, **PLACE[name])


TASKS = {k: (n, partial(f, start=start)) for k, (n, f) in A.TASKS.items()}
