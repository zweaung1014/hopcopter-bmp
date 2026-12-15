#!/usr/bin/env python3
"""Tune C2: C1 with its guards retuned for noise (docs/RL_hopping.md, section 8, fix 3).

A grid over the landing tilt cap (HopController.landing_tilt_max) and an apex margin added to
every waypoint's target apex, at N1, on tuning seeds 10000+ (the evaluation uses seeds 0+).
Picks the highest success rate, then the lowest median landing error; writes rl/c2_tuning.json.

    PYTHONPATH= .venv/bin/python rl/tune_c2.py
"""
import itertools
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..')))

from rl.hopsim.runner import C2_FILE, Episode, courses  # noqa: E402

TILTS = (12.0, 16.0, 20.0)
MARGINS = (0.0, 0.05, 0.10)
COURSES = ('flat_out', 'zigzag', 'low_wall_out', 'stairs', 'lilypads')
SEEDS = range(10000, 10012)


def run(job):
    tilt, margin, cname, seed = job
    c = {x['name']: x for x in courses()}[cname]
    s = Episode(c, 'C2', 'N1', seed=seed, c2={'landing_tilt_max_deg': tilt, 'apex_margin': margin}).run()
    return tilt, margin, s['success'], s['land_err']


def main():
    jobs = [(t, m, c, s) for t, m in itertools.product(TILTS, MARGINS) for c in COURSES for s in SEEDS]
    with Pool(int(os.environ.get('JOBS', 4))) as p:
        res = p.map(run, jobs, chunksize=4)
    table = []
    for t, m in itertools.product(TILTS, MARGINS):
        r = [x for x in res if x[0] == t and x[1] == m]
        succ = float(np.mean([x[2] for x in r]))
        le = np.concatenate([x[3] for x in r] + [[np.nan]])
        table.append({'landing_tilt_max_deg': t, 'apex_margin': m, 'success': succ,
                      'land_p50': float(np.nanmedian(le)), 'n': len(r)})
        print(table[-1], flush=True)
    best = sorted(table, key=lambda x: (-x['success'], x['land_p50']))[0]
    out = {'landing_tilt_max_deg': best['landing_tilt_max_deg'], 'apex_margin': best['apex_margin'],
           'level': 'N1', 'courses': list(COURSES), 'seeds': [SEEDS.start, SEEDS.stop], 'grid': table}
    with open(C2_FILE, 'w') as f:
        json.dump(out, f, indent=1)
    print('chosen', best)


if __name__ == '__main__':
    main()
