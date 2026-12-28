# Records scripted FR3 rollouts from maniskill-hiveboard: every visual mesh once, and every body pose per control step.
import sys, json, time
sys.path.insert(0, '/home/math/maniskill-hiveboard')
import os; os.chdir('/home/math/maniskill-hiveboard')
sys.dont_write_bytecode = True
import numpy as np, gymnasium as gym, sapien, torch
from tasks import TASKS, ENV_CLASSES
import tasks.generate_demos as g
from env.fr3_table_env import ROBOT_BASE_POSE, REFLEX_KEYS, set_domain_randomization
task, seeds, limit, out = sys.argv[1], range(int(sys.argv[2]), int(sys.argv[3])), float(sys.argv[4]), sys.argv[5]
set_domain_randomization(False)
o = ENV_CLASSES[task].config['objects']
o['board_center_xy'] = [0.008, 0.536] if len(sys.argv) < 7 else [float(v) for v in sys.argv[6].split(',')]
o['board_position_offset_xy'] = [[0, 0], [0, 0]]; o['board_yaw_range_degrees'] = [0, 0]; o['module_cell_positions_xy'] = [[0.0, 0.0]]
# the nuts mesh at the tip of their screws and wind down the whole length, as measured on the printed parts
travel = {'thread_m8': 0.0190, 'thread_m30': 0.0485}.get(task)
if travel: ENV_CLASSES[task].config['thread']['travel'] = travel
env = gym.make(TASKS[task], num_envs=1, max_episode_steps=12000, obs_mode='state', control_mode=g.CONTROL_MODE, sim_backend='cpu')
b = env.unwrapped; inv = ROBOT_BASE_POSE.inv()
row = lambda P: [float(x) for x in np.r_[P.p, P.q]]
def entities():
    E = {}
    for n, a in b.scene.actors.items(): E[n] = (a, a._objs[0])
    for an, art in b.scene.articulations.items():
        if art is b.agent.robot: continue
        for l in art.links: E[f'{an}/{l.name}'] = (l, l._objs[0].entity)
    return E
def shapes(ent):
    r = []
    for c in ent.components:
        if isinstance(c, sapien.render.RenderBodyComponent):
            for s in c.render_shapes:
                d = dict(kind=type(s).__name__, pose=row(s.local_pose))
                for k in ('filename', 'scale', 'radius', 'half_length', 'half_size'):
                    if hasattr(s, k):
                        v = getattr(s, k); d[k] = v if isinstance(v, (str, float)) else [float(x) for x in np.ravel(v)]
                try: d['color'] = [float(x) for x in s.material.base_color]
                except Exception: 
                    try: d['color'] = [float(x) for x in s.parts[0].material.base_color]
                    except Exception: pass
                r.append(d)
    return r
best = []; t0 = time.time()
for seed in seeds:
    if time.time() - t0 > limit: break
    obs, _ = env.reset(seed=seed); E = entities(); spec = {n: shapes(e) for n, (a, e) in E.items()}
    spec = {n: s for n, s in spec.items() if s and n not in ('gray_floor',) and not any(k in n for k in ('wall', 'ground', 'table', 'marker', 'power', 'glow'))}
    T = []; 
    def snap(info=None):
        f = dict(q=b.agent.robot.get_qpos()[0].tolist(), tcp=row(inv * b.agent.tcp.pose.sp), b={})
        for n in spec:
            P = E[n][0].pose.sp
            if hasattr(b, 'nut_pose') and E[n][0] is b.part: P = b.nut_pose.sp
            f['b'][n] = row(inv * P)
        if info is not None:
            f['i'] = {k: float(v.reshape(-1)[0]) for k, v in info.items() if torch.is_tensor(v) and v.numel() == 1}
        T.append(f)
    snap(b.get_info())
    def step(a):
        _, _, term, trunc, info = env.step(torch.from_numpy(np.asarray(a))[None] if np.ndim(a) == 1 else a)
        snap(info); return term, trunc, info
    try:
        res = g.SOLVERS[task](g.CartesianPlanner(env, 0, step, g.slice_info(b.get_info(), 0)))
        ok = bool(res['success'].item()); rf = [k for k in REFLEX_KEYS if bool(res[k].item())]
    except Exception as e: ok, rf = False, [repr(e)[:200]]
    print(task, 'seed', seed, 'ok', ok, rf, 'steps', len(T), f'{time.time()-t0:.0f}s', flush=True)
    if ok and not rf:
        json.dump(dict(task=task, seed=seed, hz=b.control_freq, board=[0.0, 0.0], spec=spec, frames=T), open(f'{out}/{task}_{seed}.json', 'w'))
