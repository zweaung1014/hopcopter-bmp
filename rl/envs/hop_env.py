"""Gymnasium env: one step per steering apex (docs/RL_hopping.md, section 4, as amended).

The agent sees the controller's own view (JumpLib/rl_policy.observe, 58 numbers) and the critic
additionally sees privileged truth (estimate errors, physics, noise level): the observation is
their concatenation and the actor's feature extractor slices off the first OBS_DIM (rl/train.py).

Reward credit (fix 1 of the review): the action at apex k sets the landing attitude of touchdown k
and the apex of the climb after it, so it decides where touchdown k + 1 lands. Env step k runs to
apex k + 1, where touchdown k + 1 is predicted from the simulator's truth (the fall marched over
the true terrain at the commanded landing attitude); that landing is scored against the aim of
decision k. Touchdown k's own stability (tilt, rates, attitude error) is scored in the same step.
"""

import math
import os
import sys

import gymnasium as gym
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..')))

from rl.hopsim import terrain  # noqa: E402
from rl.hopsim.noise import LEVEL_ORDER  # noqa: E402
from rl.hopsim.runner import Episode, load_path  # noqa: E402
from hopping_robot.JumpLib.rl_policy import OBS_DIM  # noqa: E402

PRIV_DIM = 3 + 3 + 8 + len(LEVEL_ORDER) + 1
G_FALL = 9.55
LEG = 0.366

# Reward weights (the report lists them). Every per-hop term is a cost or a bounded bonus, so a
# longer episode never pays: the first version rewarded each accurate landing (exp(-(e/0.15)^2))
# and the agent learned to stall short of the goal (timeouts 14% -> 69% in 24k steps).
W = {
    'land': -1.0 / 0.3,   # per metre of the landing decided by this action, capped at LAND_CAP
    'step': -0.05,        # per hop
    'advance': 0.5,       # per waypoint the tracker advances (bounded by the path)
    'retry': -0.5,
    'tilt': -0.5,         # per 10 deg of touchdown tilt beyond 20 deg
    'rate': -0.2,         # per 100 deg/s of touchdown body rate beyond 150 deg/s
    'att': -0.1,          # per deg of touchdown attitude error beyond 2 deg
    'action': -0.05,      # |a|^2
    'shield': -0.1,       # per shield intervention
    'goal': 5.0, 'tumble': -20.0, 'gap': -20.0, 'hold': -10.0,
}
LAND_CAP = 2.0


def random_course(rng):
    """A random flat course: 3-6 hops of 0.8-1.8 m with turns of up to 120 deg, apex 0.7-0.85."""
    n = int(rng.integers(3, 7))
    x, y, hd = 0.05, 0.05, rng.uniform(-math.pi, math.pi)
    pts = [(x, y, 0.8)]
    for _ in range(n):
        hd += math.radians(rng.uniform(-120, 120)) if len(pts) > 1 else 0.0
        L = rng.uniform(0.8, 1.8)
        x, y = x + L * math.cos(hd), y + L * math.sin(hd)
        pts.append((round(x, 2), round(y, 2), round(rng.uniform(0.7, 0.85), 3)))
    return {'name': 'random', 'scenario': 'flat', 'start': (0.0, 0.0), 'waypoints': pts}


TRAIN_COURSES = ['flat_out', 'flat_back', 'low_wall_out', 'low_wall_back', 'stairs', 'lilypads']


class HopEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, levels=('N0', 'N0v', 'N1', 'N2'), controller='R1', courses_mix=None, seed=0,
                 action_scale=1.0, max_hops=40, eval_courses=None):
        super().__init__()
        self.levels = list(levels)
        self.controller = controller
        self.mix = courses_mix or {'random': 0.5, 'planned': 0.4, 'in_place': 0.1}
        self.action_scale = action_scale
        self.max_hops = max_hops
        self.rng = np.random.default_rng(seed)
        self.planned = {n: load_path(n) for n in TRAIN_COURSES}
        self.eval_courses = eval_courses
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (OBS_DIM + PRIV_DIM,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (3,), np.float32)
        self.ep = None

    # ---- course and episode ----

    def _course(self):
        r = self.rng.random()
        if r < self.mix['random']:
            return random_course(self.rng)
        if r < self.mix['random'] + self.mix['planned']:
            p = self.planned[TRAIN_COURSES[int(self.rng.integers(len(TRAIN_COURSES)))]]
            return {'name': p['name'], 'scenario': p['scenario'], 'start': p['start'][:2],
                    'waypoints': [tuple(w) for w in p['waypoints']]}
        return {'name': 'in_place', 'scenario': 'flat', 'waypoints': None, 'duration': 12.0}

    def set_levels(self, levels):
        self.levels = list(levels)

    def set_action_scale(self, s):
        self.action_scale = float(s)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        options = options or {}
        course = options.get('course') or self._course()
        level = options.get('level') or self.levels[int(self.rng.integers(len(self.levels)))]
        self.level = level
        self.ep = Episode(course, 'C1', level, seed=int(self.rng.integers(2 ** 31)), policy='external',
                          max_hops=self.max_hops)
        self.n_steps = 0
        self.prev = None
        ok = self._advance()
        if not ok:                       # ended before the first steering apex (rare): restart
            return self.reset(options=options)
        return self._obs(), {}

    def _advance(self):
        """Run ticks until the next steering apex (True) or the episode's end (False)."""
        e = self.ep
        while e.outcome is None:
            if e.step_tick():
                return True
        return False

    # ---- observation ----

    def _priv(self):
        e = self.ep
        sim, cyc = e.sim, e.cycle
        p = e.phys
        lvl = np.zeros(len(LEVEL_ORDER))
        lvl[LEVEL_ORDER.index(self.level)] = 1.0
        v_est = cyc.world_velocity()
        return np.concatenate([
            np.clip((cyc.pos - sim.pos) / 0.1, -5, 5),
            np.clip((v_est - sim.vel_world) / 0.5, -5, 5),
            [(p.get('mass_scale', 1.0) - 1) / 0.03, (p.get('leg_k', 1355.0) / 1355.0 - 1) / 0.05,
             (p.get('motor_k_scale', 1.0) - 1) / 0.03, (p.get('motor_tau_scale', 1.0) - 1) / 0.15,
             (p.get('gain_scale', 1.0) - 1) / 0.05, (p.get('latency', 0.004) - 0.005) / 0.003,
             (p.get('friction', 0.9) - 0.75) / 0.15, (p.get('limit_solref', (0.002, 0.5))[1] - 0.5) / 0.1],
            lvl, [len(e.hops) / 40.0]]).astype(np.float32)

    def _obs(self):
        return np.concatenate([self.ep.residual.last_obs, self._priv()]).astype(np.float32)

    # ---- the true landing of the hop just launched ----

    def _true_landing(self):
        """Where the current fall's foot meets the true terrain: the CoM's ballistic fall (g'
        9.55) at the commanded landing attitude, marched every 2 ms."""
        e = self.ep
        sim = e.sim
        p = sim.pos.copy()
        v = sim.vel_world.copy()
        z_axis = e.cycle._z_land_cmd
        for _ in range(1000):
            foot = p - LEG * z_axis
            if foot[2] <= terrain.world_z(e.scenario, foot[0], foot[1]):
                return foot[:2]
            p = p + v * 0.002
            v[2] -= G_FALL * 0.002
        return foot[:2]

    # ---- step ----

    def step(self, action):
        e = self.ep
        d, _, _ = e._ext_pending
        n_td = len(e.hops)
        land_before = e.ctrl.tracker.land
        new = e.finish_tick(action, self.action_scale)
        info_s = e.residual.last_info
        aim = None
        if d is not None and d.mode in ('track', 'retry', 'goal', 'idle'):
            aim = np.array([d.aim_x, d.aim_y])
        a = np.asarray(action, dtype=float)
        r = W['step'] + W['action'] * float(a @ a) + (W['shield'] if info_s['shield'] > 0 or info_s['clamped_tilt'] else 0.0)
        ok = self._advance()
        e = self.ep
        # touchdown k (this fall): stability of the landing this action commanded
        for h in e.hops[n_td:n_td + 1]:
            r += W['tilt'] * max(0.0, h['tilt'] - 20.0) / 10.0
            r += W['rate'] * max(0.0, h['omega'] - 150.0) / 100.0
            r += W['att'] * max(0.0, h['att_err'] - 2.0)
        # progress the decision made at the next apex reports
        if ok:
            d2, _, _ = e._ext_pending
            if d2 is not None:
                if d2.mode == 'retry':
                    r += W['retry']
                adv = max(0, e.ctrl.tracker.land - land_before) if d2.mode in ('track', 'goal') else 0
                r += W['advance'] * min(adv, 2)
            # touchdown k + 1: the landing this action decided, predicted from the truth now
            if aim is not None:
                err = float(np.linalg.norm(self._true_landing() - aim))
                r += max(W['land'] * err, -LAND_CAP)
        terminated = e.outcome in ('tumble', 'gap', 'hold', 'goal')
        truncated = e.outcome in ('timeout', 'done')
        if e.outcome in W:
            r += W[e.outcome]
        self.n_steps += 1
        info = {'outcome': e.outcome, 'level': self.level, 'shield': info_s['shield'],
                'apex_rl': new['apex']}
        if not ok:
            obs = np.zeros(self.observation_space.shape, np.float32)
            if e.residual.last_obs is not None:
                obs = self._obs()
            return obs, float(r), terminated, truncated or not terminated, info
        return self._obs(), float(r), False, False, info
