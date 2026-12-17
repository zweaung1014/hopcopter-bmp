# rl/: hopsim and the RL apex residual (docs/RL_hopping.md)

Run everything from the repo root with the isolated venv: `PYTHONPATH= .venv/bin/python ...`
(see `requirements.txt`).

| Path | What |
|---|---|
| `hopsim/sim.py` | The Gazebo hopcopter in MuJoCo: body, preloaded leg spring, CrazySim motors, 1 ms physics; `randomize()` is the per-episode physics spread |
| `hopsim/firmware.py` | Port of the SITL firmware's attitude path (`controller_pid.c`, legacy mixer, PID reset at zero thrust) |
| `hopsim/terrain.py` | The scenarios of `scenarios.hpp` (flat, low_wall, stairs, lilypads) as maps and MJCF geoms |
| `hopsim/noise.py` | Odometry noise levels N0v–N3 and the two state paths: raw (10 Hz poses, differentiated) and a Kalman estimator (IMU + delayed poses). Re-exports `JumpLib/odom_noise.py`, which Gazebo's `odom_noise` node runs too |
| `hopsim/runner.py` | One episode: sim + state path + the classical `HopCycle` (+ an RL policy); truth-based metrics; hopcopter's per-tick CSV for `calibrate_hops.py` |
| `paths/*.json`, `tools/make_plans.py` | Real planner paths, captured from `ballistic_planner_node` without Gazebo (ROS sourced, system python) |
| `envs/hop_env.py` | Gymnasium env, one step per steering apex, with the lagged landing credit and the asymmetric critic's observation |
| `train.py` | SAC (SB3) with the asymmetric critic and the curriculum; exports `policy.npz` for `JumpLib/rl_policy.py` |
| `tune_c2.py` | Tunes C2's guards at N1 into `c2_tuning.json` |
| `evaluate.py`, `report.py` | The evaluation matrix and its tables, paired tests and plots |
| `gazebo/run.py`, `gazebo/report.py` | The Gazebo matrix (S5): headless episodes from scratch, scored from Gazebo's truth (ROS sourced, system python); tables, the sim-to-sim gap against hopsim (`.venv`) |

The deployable part (observation, residual, shield, numpy MLP) is
`ros2_ws/src/hopping_robot/hopping_robot/JumpLib/rl_policy.py`; hopcopter runs it with
`controller_mode:=rl rl_policy_path:=<policy.npz>`.
