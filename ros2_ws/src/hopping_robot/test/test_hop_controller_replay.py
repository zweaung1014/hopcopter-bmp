"""Replay parity of JumpLib/hop_controller.HopController against hopcopter's apex decision as it
was before the refactor (test/reference_apex_decision.py, verbatim; docs/RL_hopping.md, S2).

Both run on the same maps (hand-made and LiDAR-style), paths, apex states and decision histories;
every command and logged value must agree to 1e-9. This replaces the CSV replay of the first plan,
which could not work: apex_decisions_*.csv rounds to 1e-4 and does not log the map or the
tracker."""
import copy
import math
import types
import zlib

import numpy as np
import pytest

from hopping_robot.JumpLib.hop_controller import ElevationMap, HopController
from hopping_robot.JumpLib.jumping_model import LandingStateEstimator
from hopping_robot.JumpLib.takeoff_solver import HopModel, dilate
from hopping_robot.JumpLib.waypoint_tracker import WaypointTracker

from reference_apex_decision import ReferenceApex

RES = 0.1
SEED_OFFSET = 0


class _Log:
    def warn(self, *_):
        pass

    info = warn


def _grid(kind, rng):
    """A 60 x 40 cell map (origin (-1, -2)) of one of the scenario kinds, with the robot near x 0."""
    x = -1.0 + (np.arange(60) + 0.5) * RES
    y = -2.0 + (np.arange(40) + 0.5) * RES
    X, Y = np.meshgrid(x, y, indexing='ij')
    g = np.zeros_like(X)
    if kind == 'low_wall':
        g[(X >= 1.5) & (X < 1.7)] = 0.4
    elif kind == 'stairs':
        g = np.where(X >= 0.8, 0.18 * np.minimum(8, 1 + np.floor((X - 0.8) / 0.3)), 0.0)
    elif kind == 'pads':
        g[:] = -2.0
        g[X < 0.6] = 0.0
        for cx, cy, r in ((1.6, 0.3, 0.5), (2.8, -0.4, 0.4), (3.9, 0.2, 0.6)):
            g[(X - cx) ** 2 + (Y - cy) ** 2 < r * r] = rng.uniform(-0.2, 0.2)
    elif kind == 'poles':
        g[(np.abs(X - 1.5) < 0.1) & (np.abs(Y - 0.3) < 0.1)] = np.nan
        g[(X >= 3.0) & (X < 3.2)] = 0.5
    return g


def _make_pair(kind, lidar, rng):
    grid = _grid(kind, rng)
    bound = None
    if lidar:
        grid = grid.copy()
        unseen = rng.random(grid.shape) < 0.08
        grid[unseen] = np.nan
        bound = np.where(unseen & (rng.random(grid.shape) < 0.7), 1.0, np.nan)
    origin = (-1.0, -2.0)
    ctrl = HopController()
    ctrl.current_ground_z = float(rng.uniform(-0.05, 0.05))
    ctrl.map_from_grid(grid, origin, RES, bound=bound)
    m = ctrl.emap

    ref = types.SimpleNamespace()
    ref.get_logger = lambda: _Log()
    ref._publish_decision = lambda *a: None
    ref.LJC = types.SimpleNamespace(roll=0.0, pitch=0.0)
    ref._emap_data, ref._emap_res = m.data, m.res
    ref._emap_nrows, ref._emap_ncols = m.nrows, m.ncols
    ref._emap_cx, ref._emap_cy = m.cx, m.cy
    ref._emap_inner_start, ref._emap_outer_start = m.inner_start, m.outer_start
    ref._emap_lidar = m.lidar
    ref._emap_floor = m.floor
    # hopcopter's map callback, as it was
    ref._emap_grid = m.grid
    ref._emap_field = dilate(m.grid, RES, 0.15 + 0.03, steep_noise=0.02 if lidar else 0.0)
    ref._emap_origin = origin
    ref.current_ground_z = ctrl.current_ground_z
    ref.hop_model = HopModel(leg=0.366, g_up=9.55, g_down=9.55)
    ref.leg_length = 0.366
    ref.LSE = LandingStateEstimator()
    ref.tracker = WaypointTracker(reach=0.8, max_retries=2)
    ref.landing_tilt_max = math.radians(20.0)
    ref.desired_rel_z = 0.8
    ref.bottom_clearance = 0.2
    ref.apex_clear_margin = 0.01
    ref.clearance_active_tol = 0.05
    ref.clearance_start_exempt = 0.15 + 0.03 + 0.1 * math.sqrt(2.0) / 2.0
    ref.apex_raise_max = 0.5
    ref.pump_apex_max = 1.5
    ref.face_waypoint = True
    ref.face_min_dist = 0.5
    ref.desired_yaw = 0.0
    ref._touchdown_since_decision = True
    ref._decision = None
    ref._last_td = None
    for name in ('_ground_elevation_at', '_is_unseen', '_predict_touchdown', '_lookahead_axis',
                 '_solve_hop', '_decide_and_steer'):
        setattr(ref, name, types.MethodType(getattr(ReferenceApex, name), ref))
    return ctrl, ref


def _path(kind, rng):
    n = int(rng.integers(2, 6))
    pts = [(0.05, 0.05, 0.8)]
    x, y = 0.05, 0.05
    for _ in range(n):
        x += rng.uniform(0.6, 1.6)
        y += rng.uniform(-0.7, 0.7)
        pts.append((x, y, rng.uniform(0.6, 1.2)))
    return pts


def _close(a, b):
    if a is None or b is None:
        return a is b
    return np.allclose(np.asarray(a, dtype=float), np.asarray(b, dtype=float), atol=1e-9, rtol=0.0,
                       equal_nan=True)


@pytest.mark.parametrize('kind', ['flat', 'low_wall', 'stairs', 'pads', 'poles'])
@pytest.mark.parametrize('lidar', [False, True])
def test_replay_parity(kind, lidar):
    rng = np.random.default_rng(zlib.crc32(f"{kind}{lidar}".encode()) + SEED_OFFSET)
    checked, stalls = 0, []
    for case in range(12):
        ctrl, ref = _make_pair(kind, lidar, rng)
        if case % 4 != 3:                        # the last of every four flies with no path (idle)
            path = _path(kind, rng)
            ctrl.tracker.set_path(path)
            ref.tracker.set_path(path)
        px, py = 0.0, 0.0
        for apex in range(6):
            px += rng.uniform(-0.2, 1.0)
            py += rng.uniform(-0.3, 0.3)
            z = rng.uniform(0.9, 1.6) + ctrl.ground_at(px, py)
            v = np.array([rng.uniform(-0.5, 2.5), rng.uniform(-1.0, 1.0), rng.uniform(-0.15, 0.05)])
            t = 0.9 * apex
            # a real touchdown since the last decision, or a second apex in one flight
            flag = bool(rng.random() < 0.85)
            ctrl._touchdown_since_decision = flag or ctrl._touchdown_since_decision
            ref._touchdown_since_decision = ctrl._touchdown_since_decision
            ref.pos_x, ref.pos_y = px, py
            ref_state = copy.deepcopy((ref.tracker, ref._decision, ref._touchdown_since_decision))
            try:
                d1, hop1 = ref._decide_and_steer(z, v, 0.0, t)
            except TypeError:
                # The old code crashed on an arrival too slow to hop at all; the controller lands
                # level instead ('stall') and keeps the decision
                d2, hop2, _ = ctrl.decide_and_steer((px, py), z, v, t)
                assert hop2['solve'] == 'stall' and _close(hop2['z_land'], (0.0, 0.0, 1.0))
                stalls.append(1)
                ref.tracker, ref._decision, ref._touchdown_since_decision = ref_state
                ref.tracker.apply(d2)
                ref._decision, ref._touchdown_since_decision = d2, False
                ctrl.current_ground_z = ref.current_ground_z = float(ctrl.ground_at(*hop2['foot']))
                checked += 1
                continue
            d2, hop2, _ = ctrl.decide_and_steer((px, py), z, v, t)
            assert (d1.mode, d1.land, d1.retries) == (d2.mode, d2.land, d2.retries)
            assert _close((d1.aim_x, d1.aim_y), (d2.aim_x, d2.aim_y))
            for k in ('z_land', 'd_cmd', 'theta_v', 'tilt_needed', 'apex', 'raised', 'ground',
                      'foot', 'fall_h', 'fall_t', 'v_in'):
                assert _close(hop1[k], hop2[k]), (k, hop1[k], hop2[k])
            assert hop1['solve'] == hop2['solve']
            for a in ('alpha_leg', 'v_leg', 'v_h', 't_push', 't_up', 't_down', 'land'):
                assert _close(getattr(hop1['f_cmd'], a, None), getattr(hop2['f_cmd'], a, None)), a
            assert (ref.tracker.land, ref.tracker.retries, ref.tracker.holding) == \
                (ctrl.tracker.land, ctrl.tracker.retries, ctrl.tracker.holding)
            assert _close((ref.LSE.landing_x, ref.LSE.landing_y), (ctrl.LSE.landing_x, ctrl.LSE.landing_y))
            assert ref._last_td.kind == ctrl._last_td.kind
            # the next landing's ground becomes the takeoff ground, as in hopcopter
            g = float(ctrl.ground_at(*hop2['foot']))
            ctrl.current_ground_z = ref.current_ground_z = g
            checked += 1
    assert checked == 72


def test_gridmap_layout_roundtrip():
    """ElevationMap.from_grid stores grid[ix, iy] in grid_map's layout, and a circular buffer
    (start indices) reads back the same terrain as hopcopter's callback did."""
    rng = np.random.default_rng(3)
    grid = rng.uniform(-1, 1, (30, 20))
    m = ElevationMap.from_grid(grid, (-1.0, -2.0), RES)
    assert np.array_equal(m.grid, grid)
    for _ in range(50):
        i, j = int(rng.integers(30)), int(rng.integers(20))
        x, y = -1.0 + (i + 0.5) * RES, -2.0 + (j + 0.5) * RES
        assert m.ground_at(x, y, fallback=99.0) == grid[i, j]
    # The same terrain stored circularly from start indices (3, 7)
    data = copy.copy(m.data).reshape(20, 30)
    rolled = np.roll(np.roll(data, 3, axis=0), 7, axis=1).reshape(-1)
    m2 = ElevationMap(rolled, 30, 20, RES, m.cx, m.cy, outer_start=3, inner_start=7)
    assert np.array_equal(m2.grid, grid)
