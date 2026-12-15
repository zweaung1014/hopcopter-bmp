#!/usr/bin/env python3
"""Experiment evaluation: controllers x noise levels x courses in hopsim (docs/RL_hopping.md, 8).

Every (course, level, seed) cell runs each controller on the same physics draw, start jitter and
noise seed (common random numbers), so controller differences are paired. Writes one row per
episode (episodes.csv) and per touchdown (touchdowns.csv); rl/report.py aggregates them.

    PYTHONPATH= .venv/bin/python rl/evaluate.py --policy rl/runs/exp1/policy.npz \
        --out experiment_results/experiment_1/data --seeds 40
"""
import argparse
import csv
import json
import os
import sys
import time
from multiprocessing import Pool

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')

import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..')))

from rl.hopsim.noise import LEVEL_ORDER  # noqa: E402
from rl.hopsim.runner import Episode, courses  # noqa: E402

CONTROLLERS = ('C0', 'C1', 'C2', 'R1')
COURSES = ('in_place', 'flat_out', 'flat_back', 'zigzag', 'low_wall_out', 'low_wall_back', 'stairs',
           'lilypads')
_POLICY = None


def _init(policy_path):
    global _POLICY
    if policy_path:
        from hopping_robot.JumpLib.rl_policy import MlpPolicy
        _POLICY = MlpPolicy(policy_path)


def run(job):
    ctl, level, cname, seed = job
    c = {x['name']: x for x in courses()}[cname]
    if cname == 'in_place':
        c = dict(c, duration=20.0)
    if ctl == 'R1':
        e = Episode(c, 'R1', level, seed=seed, policy=_POLICY)
    else:
        e = Episode(c, ctl, level, seed=seed)
    t0 = time.time()
    s = e.run()
    s['wall'] = time.time() - t0
    s['seed'] = seed
    shield = []
    if e.residual is not None and ctl == 'R1':
        shield = [a.get('shielded', False) for a in e.apexes if a['steered']]
    s['shield_rate'] = float(np.mean(shield)) if shield else 0.0
    tds = [{'t': h['t'], 'tilt': h['tilt'], 'omega': h['omega'], 'att_err': h['att_err'],
            'err': h['err'], 'mode': h['mode'], 'steered': h['steered']} for h in e.hops[2:]]
    return s, tds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', default=os.path.join(HERE, 'runs', 'exp1', 'policy.npz'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--seeds', type=int, default=40)
    ap.add_argument('--levels', default=','.join(LEVEL_ORDER))
    ap.add_argument('--controllers', default=','.join(CONTROLLERS))
    ap.add_argument('--courses', default=','.join(COURSES))
    ap.add_argument('--jobs', type=int, default=20)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    ctls = args.controllers.split(',')
    jobs = [(ctl, lvl, cn, seed) for lvl in args.levels.split(',') for cn in args.courses.split(',')
            for seed in range(args.seeds) for ctl in ctls]
    t0 = time.time()
    with Pool(args.jobs, initializer=_init, initargs=(args.policy if 'R1' in ctls else None,)) as p:
        res = p.map(run, jobs, chunksize=2)
    print(f'{len(jobs)} episodes in {time.time() - t0:.0f} s')
    ep_cols = ['controller', 'level', 'course', 'seed', 'outcome', 'success', 'sim_time', 'hops',
               'steered_hops', 'retries', 'shielded', 'shield_rate', 'peak_tilt', 'push_time', 'drift_rms',
               'land_err_p50', 'land_err_max', 'n_land', 'apex_rms', 'n_apex', 'wall']
    with open(os.path.join(args.out, 'episodes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(ep_cols)
        for (s, _), (ctl, lvl, cn, seed) in zip(res, jobs):
            le = s['land_err']
            ae = np.asarray(s['apex_err'])
            w.writerow([ctl, lvl, cn, seed, s['outcome'], int(s['success']), f"{s['sim_time']:.2f}", s['hops'],
                        s['steered_hops'], s['retries'], s['shielded'], f"{s['shield_rate']:.3f}",
                        f"{s['peak_tilt']:.2f}", f"{s['push_time']:.2f}",
                        '' if s.get('drift_rms') is None else f"{s['drift_rms']:.4f}",
                        f'{np.median(le):.4f}' if le else '', f'{np.max(le):.4f}' if le else '', len(le),
                        f'{np.sqrt(np.mean(ae ** 2)):.4f}' if len(ae) else '', len(ae), f"{s['wall']:.2f}"])
    with open(os.path.join(args.out, 'touchdowns.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['controller', 'level', 'course', 'seed', 'k', 't', 'tilt_deg', 'omega_dps', 'att_err_deg',
                    'land_err', 'mode'])
        for (s, tds), (ctl, lvl, cn, seed) in zip(res, jobs):
            for k, h in enumerate(tds):
                w.writerow([ctl, lvl, cn, seed, k, f"{h['t']:.3f}", f"{h['tilt']:.3f}", f"{h['omega']:.2f}",
                            f"{h['att_err']:.3f}", '' if h['err'] is None else f"{h['err']:.4f}", h['mode'] or ''])
    with open(os.path.join(args.out, 'apexes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['controller', 'level', 'course', 'seed', 'apex_err'])
        for (s, _), (ctl, lvl, cn, seed) in zip(res, jobs):
            for a in s['apex_err']:
                w.writerow([ctl, lvl, cn, seed, f'{a:.4f}'])
    with open(os.path.join(args.out, 'eval_config.json'), 'w') as f:
        json.dump({'controllers': ctls, 'levels': args.levels.split(','), 'courses': args.courses.split(','),
                   'seeds': args.seeds, 'policy': args.policy, 'episodes': len(jobs)}, f, indent=1)


if __name__ == '__main__':
    main()
