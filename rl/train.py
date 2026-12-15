#!/usr/bin/env python3
"""Train the apex residual with SAC (Stable-Baselines3) in hopsim, then export it for hopcopter.

The critic sees the whole observation (the controller's view + privileged truth); the actor only
the controller's view: SB3's SAC builds one features extractor class for both, so AsymSACPolicy
overrides make_actor to give the actor a slicing extractor (review fix: the plan's
`features_extractor_class` alone cannot do this).

Curriculum (callback): the action scale ramps 0.3 -> 1.0 over the first 30% of steps; the noise
levels start at N0/N0v and add N1, N2 at 20%, N3 at 50%.

    PYTHONPATH= .venv/bin/python rl/train.py --steps 300000 --out rl/runs/exp1
"""

import argparse
import json
import os
import sys
import time

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')      # one BLAS thread per env process (20 processes share the CPU)

import numpy as np  # noqa: E402
import torch as th  # noqa: E402
from gymnasium import spaces  # noqa: E402
from stable_baselines3 import SAC  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback  # noqa: E402
from stable_baselines3.common.torch_layers import BaseFeaturesExtractor  # noqa: E402
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor  # noqa: E402
from stable_baselines3.sac.policies import SACPolicy  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..')))

from rl.envs.hop_env import HopEnv  # noqa: E402
from hopping_robot.JumpLib.rl_policy import OBS_DIM  # noqa: E402


class ActorSlice(BaseFeaturesExtractor):
    """The actor's features: the first OBS_DIM numbers (what the controller knows)."""

    def __init__(self, observation_space: spaces.Box):
        super().__init__(observation_space, OBS_DIM)

    def forward(self, obs):
        return obs[:, :OBS_DIM]


class AsymSACPolicy(SACPolicy):
    def make_actor(self, features_extractor=None):
        return super().make_actor(ActorSlice(self.observation_space).to(self.device))


def make_env(rank, seed):
    def f():
        th.set_num_threads(1)
        return HopEnv(levels=('N0', 'N0v'), seed=seed + 1000 * rank, action_scale=0.3)
    return f


class Curriculum(BaseCallback):
    def __init__(self, total, log_path):
        super().__init__()
        self.total = total
        self.stage = None
        self.scale = None
        self.log_path = log_path
        self.t0 = time.time()
        self.outcomes = []
        self.rets = []

    def _levels(self, frac):
        if frac < 0.2:
            return ('N0', 'N0v')
        if frac < 0.5:
            return ('N0', 'N0v', 'N1', 'N2')
        return ('N0', 'N0v', 'N1', 'N2', 'N3')

    def _on_step(self):
        frac = self.num_timesteps / self.total
        scale = min(1.0, 0.3 + 0.7 * frac / 0.3)
        levels = self._levels(frac)
        if levels != self.stage:
            self.training_env.env_method('set_levels', levels)
            self.stage = levels
        if self.scale is None or abs(scale - self.scale) >= 0.02:
            self.training_env.env_method('set_action_scale', scale)
            self.scale = scale
        for info in self.locals.get('infos', []):
            if 'episode' in info:
                self.outcomes.append(info.get('outcome'))
                self.rets.append(info['episode']['r'])
        if self.n_calls % 200 == 0 and self.rets:
            o = self.outcomes[-200:]
            row = {'steps': self.num_timesteps, 'wall_s': round(time.time() - self.t0, 1), 'scale': round(scale, 3),
                   'levels': list(levels), 'ep_return': float(np.mean(self.rets[-200:])),
                   'outcomes': {k: o.count(k) for k in set(o)}}
            with open(self.log_path, 'a') as f:
                f.write(json.dumps(row) + '\n')
            print(row, flush=True)
        return True


def export(model, path):
    """The deterministic actor as numpy weights for JumpLib.rl_policy.MlpPolicy."""
    actor = model.policy.actor
    out = {}
    i = 0
    for layer in actor.latent_pi:
        if isinstance(layer, th.nn.Linear):
            out[f'W{i}'] = layer.weight.detach().cpu().numpy().astype(np.float32)
            out[f'b{i}'] = layer.bias.detach().cpu().numpy().astype(np.float32)
            i += 1
    out['Wmu'] = actor.mu.weight.detach().cpu().numpy().astype(np.float32)
    out['bmu'] = actor.mu.bias.detach().cpu().numpy().astype(np.float32)
    out['obs_dim'] = np.array(OBS_DIM)
    np.savez(path, **out)


def check_export(model, path, env):
    """The numpy policy must match SB3's deterministic actor."""
    from hopping_robot.JumpLib.rl_policy import MlpPolicy
    pol = MlpPolicy(path)
    obs, _ = env.reset(seed=0)
    a_sb3, _ = model.predict(obs, deterministic=True)
    a_np = pol(obs[:OBS_DIM])
    return float(np.max(np.abs(a_sb3 - a_np)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=int, default=300000)
    ap.add_argument('--envs', type=int, default=16)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default=os.path.join(HERE, 'runs', 'exp1'))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    th.set_num_threads(4)
    venv = VecMonitor(SubprocVecEnv([make_env(i, args.seed) for i in range(args.envs)]))
    hp = dict(learning_rate=3e-4, buffer_size=1_000_000, batch_size=256, gamma=0.97, tau=0.005,
              train_freq=1, gradient_steps=4, learning_starts=5000, ent_coef='auto',
              policy_kwargs=dict(net_arch=[256, 256]))
    with open(os.path.join(args.out, 'config.json'), 'w') as f:
        json.dump({'steps': args.steps, 'envs': args.envs, 'seed': args.seed, 'sac': hp}, f, indent=1)
    model = SAC(AsymSACPolicy, venv, seed=args.seed, verbose=0, device='cpu', **hp)
    cb = Curriculum(args.steps, os.path.join(args.out, 'train_log.jsonl'))
    t0 = time.time()
    model.learn(total_timesteps=args.steps, callback=cb)
    print(f'trained {args.steps} steps in {time.time() - t0:.0f} s')
    model.save(os.path.join(args.out, 'sac_model'))
    npz = os.path.join(args.out, 'policy.npz')
    export(model, npz)
    err = check_export(model, npz, HopEnv(seed=123))
    print(f'exported {npz}; numpy vs SB3 max action difference {err:.2e}')
    venv.close()


if __name__ == '__main__':
    main()
