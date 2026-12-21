#!/usr/bin/env python3
"""List the obstacles in an elevation-map snapshot, with numbers.

    ros2 run hopcopter_perception map_obstacles.py [snapshot.json] [--min-height 0.15]

Default: the newest data/data_elevation_map/snapshot_*.json. The floor is the median measured
cell; an obstacle is a connected group of measured cells at least --min-height above it (unseen
cells, e.g. a box's top the LiDAR can't see, are not counted). For each: its cells, the x/y
extent and centre of those cells, and the top height (95th percentile and max). Also writes
<snapshot>.csv: every cell's x, y (cell centre), elevation, upper_bound.
"""
import glob
import json
import os
import sys

import numpy as np
from scipy import ndimage

DATA = os.path.join(os.environ.get('HOPCOPTER_DATA_DIR', os.path.expanduser('~/hopcopter-bmp/data')),
                    'data_elevation_map')


def grid(s, k):
    v = s.get(k)
    if v is None:
        return None
    return np.array([np.nan if x is None else x for x in v], float).reshape(s['rows'], s['cols'])


def main():
    args = sys.argv[1:]
    min_h = 0.15
    if '--min-height' in args:
        i = args.index('--min-height')
        min_h = float(args[i + 1])
        del args[i:i + 2]
    path = args[0] if args else max(glob.glob(os.path.join(DATA, 'snapshot_*.json')), key=os.path.getmtime)
    s = json.load(open(path))
    res, x0, y0 = s['resolution'], s['origin_x'], s['origin_y']
    el, ub = grid(s, 'elevation'), grid(s, 'upper_bound')
    rows, cols = el.shape
    yy, xx = np.mgrid[0:rows, 0:cols]
    X, Y = x0 + (xx + 0.5) * res, y0 + (yy + 0.5) * res

    floor = np.nanmedian(el)
    print(f'{os.path.basename(path)}: {np.isfinite(el).sum()} measured cells of {res} m, '
          f'floor (median) {floor:+.3f} m')
    high = np.isfinite(el) & (el > floor + min_h)
    lab, n = ndimage.label(high, structure=np.ones((3, 3)))
    objs = []
    for k in range(1, n + 1):
        m = lab == k
        if m.sum() < 3:
            continue
        objs.append((m.sum(), m))
    objs.sort(key=lambda o: -o[0])
    for i, (cnt, m) in enumerate(objs):
        z = el[m]
        print(f'obstacle {i + 1}: {cnt} cells, x {X[m].min() - res / 2:+.2f}..{X[m].max() + res / 2:+.2f}'
              f'  y {Y[m].min() - res / 2:+.2f}..{Y[m].max() + res / 2:+.2f}'
              f'  centre ({X[m].mean():+.2f}, {Y[m].mean():+.2f})'
              f'  top {np.percentile(z, 95):+.3f} m (max {z.max():+.3f})')
    if not objs:
        print(f'no measured cells {min_h} m above the floor')

    out = os.path.splitext(path)[0] + '.csv'
    with open(out, 'w') as f:
        f.write('x,y,elevation,upper_bound\n')
        for r in range(rows):
            for c in range(cols):
                e = el[r, c]
                u = ub[r, c] if ub is not None else np.nan
                if np.isfinite(e) or np.isfinite(u):
                    f.write(f'{X[r, c]:.3f},{Y[r, c]:.3f},{e:.4f},{u:.4f}\n')
    print(f'every cell: {out}')


if __name__ == '__main__':
    main()
