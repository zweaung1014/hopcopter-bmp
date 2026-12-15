"""The RL apex residual (JumpLib/rl_policy.py): observation, shield and the numpy policy."""
import math

import numpy as np
import pytest

from hopping_robot.JumpLib.hop_controller import HopController
from hopping_robot.JumpLib.rl_policy import (ACTION_SCALE, OBS_DIM, MlpPolicy, apply_residual,
                                             clamp_tilt, d_out_from_landing, observe)
from hopping_robot.JumpLib.takeoff_solver import HopModel, tilt_of, unit


def _decision(ground=0.0, path=((0.05, 0.05, 0.8), (1.35, 0.05, 0.72), (2.65, 0.05, 0.72))):
    """A steered decision at an apex above the start, falling slowly forward."""
    c = HopController()
    grid = np.full((60, 40), ground)
    c.map_from_grid(grid, (-1.0, -2.0), 0.1)
    c.current_ground_z = ground
    c.tracker.set_path(list(path))
    d, hop, _ = c.decide_and_steer((0.02, 0.0), ground + 1.15, np.array([0.3, 0.0, -0.2]), 10.0)
    return c, d, hop


STATE = {'pos': np.array([0.02, 0.0, 1.15]), 'v': np.array([0.3, 0.0, -0.2]),
         'quat': (0.0, 0.0, 0.0, 1.0), 'z_f': 1.15}


def test_stance_inversion_recovers_the_takeoff():
    m = HopModel()
    rng = np.random.default_rng(0)
    for _ in range(50):
        v_in = np.array([*rng.uniform(-1.5, 1.5, 2), -rng.uniform(3.0, 4.5)])
        d_out = unit(rng.uniform(-math.pi, math.pi), math.radians(rng.uniform(45.0, 85.0)))
        z_land = m.stance(v_in, d_out)[0]
        assert np.allclose(d_out_from_landing(m, v_in, z_land), d_out, atol=1e-9)


def test_clamp_tilt_keeps_azimuth():
    z = unit(0.7, math.radians(90.0 - 30.0))
    c = clamp_tilt(z, math.radians(20.0))
    assert tilt_of(c) == pytest.approx(math.radians(20.0))
    assert math.atan2(c[1], c[0]) == pytest.approx(0.7)
    small = unit(0.7, math.radians(80.0))
    assert np.allclose(clamp_tilt(small, math.radians(20.0)), small)


def test_observation_shape_and_determinism():
    c, d, hop = _decision()
    o1 = observe(c, d, hop, STATE)
    o2 = observe(c, d, hop, dict(STATE))
    assert o1.shape == (OBS_DIM,) and o1.dtype == np.float32
    assert np.all(np.isfinite(o1))
    assert np.array_equal(o1, o2)


def test_zero_action_is_the_classical_hop():
    c, d, hop = _decision()
    new, info = apply_residual(c, d, hop, np.zeros(3))
    assert new is hop and info['shield'] == 0


def test_residual_moves_the_landing_axis_and_apex_within_bounds():
    c, d, hop = _decision()
    assert d.mode == 'track'
    new, info = apply_residual(c, d, hop, np.array([0.2, -0.2, 0.4]))   # lands ~0.35 m from the target
    assert info['shield'] == 0
    ang = math.acos(float(np.clip(np.dot(new['z_land'], hop['z_land']), -1.0, 1.0)))
    assert 0.0 < ang <= math.hypot(ACTION_SCALE[0], ACTION_SCALE[1]) * 0.5 + 1e-9
    assert new['apex'] == pytest.approx(hop['apex'] + 0.4 * ACTION_SCALE[2])
    assert tilt_of(new['z_land']) <= c.landing_tilt_max + 1e-9
    # the classical hop is not modified
    assert not np.array_equal(new['z_land'], hop['z_land'])


def test_tilt_and_apex_are_clamped():
    c, d, hop = _decision()
    c.landing_tilt_max = math.radians(8.0)
    new, info = apply_residual(c, d, hop, np.array([1.0, 1.0, -1.0]))
    assert tilt_of(new['z_land']) <= math.radians(8.0) + 1e-9
    assert new['apex'] >= 0.4 - 1e-12


def test_a_landing_into_a_gap_is_rejected():
    # The target is a pad surrounded by a pit: a residual that lands off it must be refused
    c = HopController()
    grid = np.full((60, 40), 0.0)
    grid[:, :] = -2.0
    grid[5:15, 15:25] = 0.0              # the takeoff pad around (0, 0)
    grid[21:28, 18:23] = 0.0             # the target pad around (1.35, 0.05), 0.7 x 0.5 m
    c.map_from_grid(grid, (-1.0, -2.0), 0.1)
    c.current_ground_z = 0.0
    c.tracker.set_path([(0.05, 0.05, 0.8), (1.35, 0.05, 0.72)])
    d, hop, _ = c.decide_and_steer((0.02, 0.0), 1.15, np.array([0.3, 0.0, -0.2]), 10.0)
    new, info = apply_residual(c, d, hop, np.array([1.0, 0.0, 1.0]))
    land = new['f_rl'].land if 'f_rl' in new else hop['f'].land
    assert c.ground_at(*land) > -1.0, (info, land)
    assert info['shield'] >= 1


def test_mlp_policy_matches_a_direct_forward(tmp_path):
    rng = np.random.default_rng(1)
    W0, b0 = rng.normal(size=(16, OBS_DIM)), rng.normal(size=16)
    W1, b1 = rng.normal(size=(16, 16)), rng.normal(size=16)
    Wm, bm = rng.normal(size=(3, 16)), rng.normal(size=3)
    p = tmp_path / 'p.npz'
    np.savez(p, W0=W0, b0=b0, W1=W1, b1=b1, Wmu=Wm, bmu=bm)
    x = rng.normal(size=OBS_DIM)
    ref = np.tanh(Wm @ np.maximum(W1 @ np.maximum(W0 @ x + b0, 0) + b1, 0) + bm)
    assert np.allclose(MlpPolicy(str(p))(x), ref, atol=1e-5)
