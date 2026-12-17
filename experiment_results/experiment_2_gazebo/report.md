# Experiment 2: the RL residual and the classical controllers in Gazebo

*2026-12-16, branch `rl-hopping` (on 84ac74f3, with uncommitted changes). Simulator: Gazebo
Harmonic SITL, the full pipeline (firmware, cflib, map, planner, hopcopter). Plan:
`docs/RL_hopping.md` §8. Experiment 1 (hopsim) is in `../experiment_1/report.md`.*

## Question

Does experiment 1's result hold in Gazebo? That is the pre-registration's requirement: hopsim
decides the claim, and Gazebo must agree in direction. Experiment 2 runs the same four controllers
and the same policy (`experiment_1/training/policy.npz`, unchanged) on the same courses, with the
same noise model.

## Verdict

**Gazebo does not support the claim.** R1's failure rate leans the same way as in hopsim, but its
landings go the other way.

| Level | Failure R1 / C2 | C2 − R1 [95% CI] | Landing p95 R1 / C2 [m] | R1 / C2 [95% CI] | hopsim R1 / C2 p95 |
|---|---|---|---|---|---|
| N0 | 0.08 / 0.12 | +4 pp [−12, +20] | 0.520 / 0.317 | 1.64 [0.58, 2.66] | (+10 cm worse) |
| N1 | 0.32 / 0.36 | +4 pp [−8, +16] | 1.627 / 0.872 | 1.87 [0.73, 3.17] | 0.63 |
| N2 | 0.40 / 0.44 | +4 pp [−8, +16] | 2.096 / 1.164 | 1.80 [0.75, 2.59] | 0.85 |

The intervals are the paired bootstrap over (course, seed), with 25 pairs per level.

1. **Failures: same direction, too small to mean anything.** At each level R1 fails in one fewer
   episode out of 25 than C2, and every confidence interval includes zero. That one episode is
   always on the stairs (see 4).
2. **Landings: the opposite of hopsim.** In hopsim R1's landing p95 was 0.63× C2's at N1. In Gazebo
   it is 1.6–1.9× C2's at every level. The intervals include 1, but the point estimates are all on
   the wrong side.
3. **At N0 R1 does harm, as in hopsim, and more so.**
   - Its median landing error on flat ground is 0.178 m against C2's 0.045 m (hopsim: 0.104 against
     0.025).
   - Its landing p95 is 20 cm worse than C2's. The pre-registration allows 2 cm; hopsim was 10 cm
     worse.
   - It lands short: by 14 cm on average on flat_out and by 25 cm on the lilypads. The classical
     controllers land within 2 cm.
   - It also lands off to one side (+6 cm, against 0 for the classical controllers), with 2.5× the
     sideways spread.
   - Its residual lowers almost every apex: a_apex averages −0.41 at N0 and −0.66 at N2, which is
     −0.10 m and −0.17 m.
   - When hopping in place, it drifts 13× as far as the classical controllers (0.039 m against
     0.003 m).
4. **R1's one win is the stairs, and it is the reverse of hopsim.** At N0 R1 reaches the stairs
   goal 4/5 times; C0 does 3/5, C2 2/5 and C1 1/5. In hopsim, R1 was the one that failed the
   stairs at N0 (0.57 against C1's 0.07). The likely reason is the classical failure described
   under *Other findings*: lower hops survive that failure more often.
5. **An estimator (C1) still matters most, by far.** C0, on the raw noisy pose, fails 25/25 at both
   N1 and N2. The other three controllers fail 8–11/25.

So the RL residual, trained in hopsim, does not transfer as a stability gain. Its landing bias is
larger in Gazebo than in hopsim, and nothing shows that it fails less.

![Failure rate and landing p95 against noise](figures/degradation_gazebo.png)

## Setup

- **Courses** (one world each; the goal is sent after at least 2 apex decisions):

  | Course | World | Goal |
  |---|---|---|
  | in_place | `crazysim_flat` (new: low_wall's world without the wall) | none: 20 s of hopping in place |
  | flat_out | `crazysim_flat` | (4, 0) |
  | low_wall_out | `crazysim_low_wall` | (4, 0) |
  | stairs | `crazysim_stairs` | (4, −2) |
  | lilypads | `crazysim_lilypads`, spawned at z 3.4 | (11.75, 0) |

- **Controllers:** as in experiment 1.
  - C0: `velocity_source diff`, fed the raw noisy pose.
  - C1: `velocity_source odom`, fed the estimator.
  - C2: C1 with `landing_tilt_max_deg` 12 and `apex_margin` 0.10, from `rl/c2_tuning.json`.
  - R1: C1 with `controller_mode rl` and experiment 1's policy.
- **Noise:** the `odom_noise` node applies hopsim's noise model (`JumpLib/odom_noise.py`, now
  shared by both simulators) to Gazebo's `/cf_0/odom` and IMU.
  - Measured against Gazebo's truth, the estimate is off by 3.5 cm and 0.18 m/s (RMS) at N1, and by
    8 cm and 0.28 m/s at N2.
  - The noise reaches only hopcopter's odometry. The firmware's attitude loop is unchanged.
- **Scoring:** from Gazebo's truth, with hopsim's rules.
  - Touchdown: the IMU's specific force above 25 m/s².
  - Foot position: the base position plus the leg along the body axis.
  - Failure is any one of:
    - tumble: tilt above 60°;
    - gap: landing 0.3 m or more below both the takeoff ground and the aimed ground;
    - hold: the tracker held;
    - stall: no touchdown for 5 s.
  - Timeout: 40 steered hops, or 120 s after the goal.
- **Runs:** 5 courses × 4 controllers × 3 levels × 5 seeds = 300 episodes.
  - Each episode starts headless from scratch.
  - The whole matrix took 3.0 h at a real-time factor of 0.99.
  - One episode crashed hopcopter (stairs, C2, N0, seed 4; see *Bug found*). It was re-run and
    reached the goal. No errors are left in the data.
- **Not run:** the plan's N-real level (FAST-LIO and an ESKF in the loop).

## Results

### Failures by course (failed / run)

| Level | Ctl | in_place | flat_out | low_wall_out | stairs | lilypads |
|---|---|---|---|---|---|---|
| N0 | C0 | 0/5 | 0/5 | 0/5 | 2/5 | 0/5 |
| N0 | C1 | 0/5 | 0/5 | 0/5 | 4/5 | 0/5 |
| N0 | C2 | 0/5 | 0/5 | 0/5 | 3/5 | 0/5 |
| N0 | R1 | 0/5 | 0/5 | 0/5 | 1/5 | 1/5 |
| N1 | C0 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 |
| N1 | C1 | 0/5 | 0/5 | 0/5 | 5/5 | 4/5 |
| N1 | C2 | 0/5 | 0/5 | 0/5 | 4/5 | 5/5 |
| N1 | R1 | 0/5 | 0/5 | 0/5 | 3/5 | 5/5 |
| N2 | C0 | 5/5 | 5/5 | 5/5 | 5/5 | 5/5 |
| N2 | C1 | 0/5 | 1/5 | 0/5 | 5/5 | 5/5 |
| N2 | C2 | 0/5 | 0/5 | 1/5 | 5/5 | 5/5 |
| N2 | R1 | 0/5 | 1/5 | 0/5 | 4/5 | 5/5 |

- C1, C2 and R1 handle the open courses (in place, flat, low wall) at every noise level.
- Every controller fails the lilypads from N1 up, almost always by falling into a gap.
- Every controller fails the stairs most of the time from N1 up.

### Per touchdown, pooled

| Level | Ctl | Landing p50 / p95 [m] | Touchdown tilt p95 [°] | Touchdown body rate p95 [°/s] | Apex RMS [m] | Drift in place [m] |
|---|---|---|---|---|---|---|
| N0 | C1 | 0.058 / 0.813 | 9.7 | 209 | 0.018 | 0.003 |
| N0 | C2 | 0.056 / 0.317 | 8.9 | 197 | 0.016 | 0.003 |
| N0 | R1 | 0.235 / 0.520 | 10.6 | 217 | 0.028 | 0.039 |
| N1 | C1 | 0.195 / 1.127 | 9.8 | 199 | 0.050 | 0.141 |
| N1 | C2 | 0.212 / 0.872 | 8.9 | 165 | 0.058 | 0.122 |
| N1 | R1 | 0.298 / 1.627 | 10.8 | 216 | 0.054 | 0.101 |
| N2 | C1 | 0.460 / 1.274 | 12.5 | 157 | 0.113 | 0.390 |
| N2 | C2 | 0.446 / 1.164 | 10.7 | 163 | 0.114 | 0.362 |
| N2 | R1 | 0.330 / 2.096 | 10.8 | 185 | 0.101 | 0.291 |

- **Touchdowns.** As in hopsim, R1 touches down with a little more tilt and body rate than C2.
- **Drift in place.** R1 drifts least at N1 and N2. This is the one hopsim result that carries
  over cleanly.
- **R1's residual:**
  - mean actions are a_along ≈ 0, a_across −0.01 to −0.09, a_apex −0.41 to −0.66;
  - the shield clips 25–34% of steered hops.

`tables.md` has every column: retries, hops to goal, the estimate's error, and outcomes by course.

### Sim-to-sim

Across the 60 cells (course × level × controller), the failure rates in Gazebo and hopsim
correlate at 0.91, and Gazebo averages 1 pp above hopsim. The correlation is inflated by the many
cells that are 0 or 1 in both. The cells where the two simulators disagree are the ones that
decide this experiment:

| Cell | Gazebo | hopsim | |
|---|---|---|---|
| stairs N0, C1 / C2 / C0 | 0.80 / 0.60 / 0.40 | 0.07 / 0.20 / 0.00 | classical much worse in Gazebo |
| stairs N0, R1 | 0.20 | 0.57 | R1 better in Gazebo |
| lilypads N0, C0 / C1 / C2 | 0 / 0 / 0 | 0.50 / 0.50 / 0.47 | classical better in Gazebo |
| lilypads N1, R1 | 1.00 | 0.47 | R1's hopsim gain gone |

Gazebo has 5 runs per cell and hopsim 40, so any single Gazebo cell can be off by ±0.4.

![Gazebo against hopsim, per cell](figures/sim_to_sim.png)

## Other findings

**The classical controllers fail the stairs in Gazebo even on truth (9/15 at N0).**

- *Tumble at (0.6, −1.5).*
  1. The robot hops toward waypoints 2–4 while its landings stay near the first risers: the foot
     lands at x 0.5–1.0 m on the floor, while the target apex grows to 1.4–1.8 m.
  2. One landing then loses its bounce, so the push never arms (`unarmed`, climb apex ≈ 0).
  3. The "apex" is detected 2 cm above the ground, and the solve answers with a pump hop that needs
     29–39° of landing tilt.
  4. hopcopter commands the 20° cap (12° for C2) from there, and the robot tips over.
- *Hold.* The clearance re-check returns `blocked` at waypoint 4 or 5 for three apexes in a row,
  from a foot that is off the waypoint, so the tracker holds.
- *Why R1 passes.* Its lower apexes reach the steps with less speed.
- *Status.* This is classical behaviour that predates the RL work: the refactored hop controller
  is replay-tested against the pre-refactor code to 1e-9. It is the most useful thing this
  experiment found for the classical controller.

**The lilypads defeat every controller under noise.** A gap failure means the robot lands on the
floor 2 m below, having fallen off a pad's edge. At N1 and N2 the steering errors (0.2–0.7 m
median) are as large as the pads.

## Bug found and fixed

hopcopter crashed once, with `AttributeError: 'Takeoff' object has no attribute 'alpha_leg'` in
`_log_apex_decision`.

- **Cause.** When an arrival is too slow to fly even a hop in place, `HopController` returns a
  `'stall'` solve with a bare `Takeoff` (no launch). The apex-decision logger then read the launch
  angles from it, the exception stopped the 100 Hz control timer, and hopcopter exited.
- **Fix** (`hopcopter.py`). The logger leaves the launch and flight fields blank for a stall.
- **Verified.**
  - The real logger, run on a stall result, writes a row the same width (86 fields) as a flown
    hop's.
  - The 199 unit tests pass.
- **Effect on these results.** None: the one crashed episode was re-run, and the matrix's other
  runs never reached this path.

## Limitations

- **5 runs per cell.** Gazebo can only show direction here. The pre-registration says as much: "it
  has too few runs for the margins".
- **N0's 5 seeds differ only by timing jitter.** At N0 there is no noise draw, and the start is not
  jittered.
- **No N-real.** FAST-LIO plus an ESKF in the loop has not been run. N1 and N2 are a model of its
  error, not its error.
- **One policy, one training seed,** trained only in hopsim. A Gazebo-trained or domain-randomized
  policy might transfer differently.
- **Retries replace crashed episodes.** One episode was replaced. Under the fixed code it would have
  run on instead of crashing, so it may have ended differently.

## Reproduce

Run with ROS sourced (system python). There must be no other Gazebo, cf2 or cflib processes: the
runner refuses to start if there are.

```bash
cd ~/hopcopter-bmp && source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
python3 rl/gazebo/run.py --out experiment_results/experiment_2_gazebo/data \
    --courses in_place flat_out low_wall_out stairs lilypads --levels N0 N1 N2 --seeds 5 --retries 1
```

The report and figures use the repo's `.venv`:

```bash
PYTHONPATH= .venv/bin/python rl/gazebo/report.py experiment_results/experiment_2_gazebo --hopsim experiment_results/experiment_1/data
```

Files:
- `data/episodes.csv`, `touchdowns.csv` and `apexes.csv`.
- `tables.md` and `summary.json`.
- `figures/`.
- `run_stdout.txt`.
- Per-run logs and hopcopter's CSVs are under `rl/runs/gazebo/<run_id>/` (gitignored).
