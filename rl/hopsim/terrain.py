"""The scenario terrain for hopsim: the known 2.5D map hopcopter and the planner use, and the solid
geometry MuJoCo collides with.

world_z() is a port of elevation_map_publisher/scenarios.hpp (world_z, reference_z) for the
scenarios hopsim flies. geoms() builds the same terrain as boxes and cylinders, as the Gazebo
worlds do, so a foot meets a vertical face where the map has an edge."""

import math

import numpy as np

# name: (size_x, size_y, origin_x, origin_y, goal_x, goal_y), as scenarios.hpp
SCENARIOS = {
    'flat': (5.0, 5.0, -0.5, -2.5, 4.0, 0.0),
    'low_wall': (5.0, 5.0, -0.5, -2.5, 4.0, 0.0),
    'stairs': (5.0, 5.0, -0.5, -4.5, 4.0, -2.0),
    'lilypads': (16.0, 6.0, -2.0, -3.0, 11.75, 0.0),
}

# lilypads, world frame: {x, y, radius, top z}
PADS = [(2.0, 0.9, 0.60, 1.8),
        (3.4, 1.6, 0.40, 2.0), (3.5, 0.2, 0.35, 1.9), (3.3, -1.3, 0.75, 2.2),
        (4.9, 1.7, 0.40, 2.1), (4.9, 0.4, 0.70, 2.0), (5.0, -1.3, 0.40, 1.9),
        (6.4, 1.8, 0.40, 1.9), (6.4, 0.6, 0.40, 2.0), (6.4, -0.6, 0.40, 2.1), (6.4, -1.8, 0.40, 2.0),
        (7.8, 1.8, 0.40, 2.0), (7.8, 0.7, 0.35, 1.9), (7.8, -0.5, 0.40, 2.0), (7.8, -1.7, 0.40, 2.1),
        (9.1, 1.2, 0.40, 2.1), (9.1, 0.0, 0.35, 2.0), (9.1, -1.2, 0.40, 1.9),
        (10.2, 0.6, 0.35, 2.0), (10.2, -0.6, 0.35, 2.1)]


def _in(v, lo, hi):
    eps = 1e-9
    return v >= lo - eps and v < hi - eps


def world_z(scenario, x, y):
    """Terrain height at world (x, y) (a cell centre), as elevation_map_publisher publishes it."""
    if scenario == 'flat':
        return 0.0
    if scenario == 'low_wall':
        return 0.4 if _in(x, 2.5, 2.7) else 0.0
    sx, sy, ox, oy, _, _ = SCENARIOS[scenario]
    xr, yr = x - ox, y - oy
    if scenario == 'stairs':
        if not _in(yr, 1.0, 4.0) or xr < 1.5:
            return 0.0
        return 0.18 * min(8, 1 + int(math.floor((xr - 1.5 + 1e-9) / 0.3)))
    if scenario == 'lilypads':
        wx, wy = xr - 2.0, yr - 3.0
        if _in(wx, -1.5, 1.0) and _in(wy, -2.0, 2.0):
            return 2.0
        if _in(wx, 11.0, 12.5) and _in(wy, -1.5, 1.5):
            return 2.0
        for px, py, r, top in PADS:
            if (wx - px) ** 2 + (wy - py) ** 2 < r * r:
                return top
        return 0.0
    raise ValueError(scenario)


def grid(scenario, res=0.1):
    """The scenario's map as grid[ix, iy] and the lower corner of cell (0, 0)."""
    sx, sy, ox, oy, _, _ = SCENARIOS[scenario]
    nx, ny = int(round(sx / res)), int(round(sy / res))
    g = np.empty((nx, ny))
    for i in range(nx):
        for j in range(ny):
            g[i, j] = world_z(scenario, ox + (i + 0.5) * res, oy + (j + 0.5) * res)
    return g, (ox, oy)


def geoms(scenario):
    """MJCF geoms for the terrain (besides the ground plane at z 0)."""
    out = []

    def box(x0, x1, y0, y1, z1, z0=0.0):
        out.append(f'<geom type="box" pos="{(x0 + x1) / 2} {(y0 + y1) / 2} {(z0 + z1) / 2}" '
                   f'size="{(x1 - x0) / 2} {(y1 - y0) / 2} {(z1 - z0) / 2}" class="terrain"/>')

    if scenario == 'low_wall':
        box(2.5, 2.7, -20.0, 20.0, 0.4)
    elif scenario == 'stairs':
        # reference x 1.5 + 0.3 (k - 1) is world x 1.0 + 0.3 (k - 1); y 1..4 is world -3.5..-0.5
        for k in range(1, 9):
            x0 = 1.0 + 0.3 * (k - 1)
            x1 = x0 + 0.3 if k < 8 else 6.0
            box(x0, x1, -3.5, -0.5, 0.18 * k)
    elif scenario == 'lilypads':
        box(-1.5, 1.0, -2.0, 2.0, 2.0)
        box(11.0, 12.5, -1.5, 1.5, 2.0)
        for px, py, r, top in PADS:
            out.append(f'<geom type="cylinder" pos="{px} {py} {top / 2}" size="{r} {top / 2}" '
                       f'class="terrain"/>')
    return out


def start_ground(scenario):
    return 2.0 if scenario == 'lilypads' else 0.0
