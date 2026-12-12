# Plan: a reinforcement-learning hop controller, compared with the classical one under noisy odometry

Written 2026-12-11 on branch `rl-hopping` (identical to `main` at `b0476e2e`). No code has changed
yet. The decisions in "Decisions for you" are taken as recommended unless you change them.

## Summary

- **What "classical" is.** hopcopter does not steer with a position PID while it hops. The x/y/z
  PIDs in `RPYT_commands` only matter with `flight_enable`, which is never set. Each hop has three
  parts:
  - At every apex it predicts the touchdown from one state estimate (position and velocity).
  - It solves the takeoff toward the next waypoint (`HopModel`) and commands the landing
    attitude that produces that takeoff. The firmware's attitude PID tracks that roll and pitch.
  - The push is cut closed-loop on height and vertical speed.

  So noise matters in three places: the apex snapshot, the push cutoff, and the phase detector
  that decides when the apex happens.
- **Recommendation.**
  - Learn a **hop-level policy**: one decision per apex (the landing attitude and the push's
    target apex), first as a **bounded residual on the classical solve**.
  - Train it in a fast **MuJoCo copy of the Gazebo robot** (`hopsim`), calibrated against Gazebo
    logs, with odometry noise fitted to FAST-LIO.
  - Evaluate both controllers in hopsim (thousands of episodes) and in Gazebo, with injected noise
    and with FAST-LIO in the loop.
- **A fair baseline.** Under noise, the classical code differentiates the pose over 5–20 ms, which
  turns centimetres of pose noise into m/s of velocity noise. An RL policy given a decent velocity
  estimate would "win" against that for a trivial reason. So the comparison has two classical
  baselines:
  - as it is today;
  - "classical+": the same controller on the same filtered state the RL policy sees.

  RL has to beat classical+.

| Stage | What | Where | Verified by |
|---|---|---|---|
| S0 | Measure FAST-LIO's error as hopcopter would see it; fit the noise model | Linux box, Gazebo | `data/data_lio/`, the ESKF's output against Gazebo |
| S1 | Noise injection and a shared state path in hopcopter; classical degradation curve in Gazebo | hopcopter, hopcopter_perception | Gazebo runs at N0–N3 |
| S2 | `hopsim`: the MuJoCo robot, a firmware PID port, and the classical controller running in it | `rl/hopsim/` | calibration gate against Gazebo logs |
| S3 | The RL environment, obs/action/reward, SAC training with a curriculum | `rl/`, `JumpLib/rl_policy.py` | training curves; hopsim eval |
| S4 | hopsim evaluation matrix and ablations | `rl/` | pre-registered metrics |
| S5 | The policy in hopcopter; Gazebo evaluation; sim-to-sim gap | hopcopter | Gazebo eval matrix |
| S6 | (optional) In-flight policy at 100 Hz | `rl/`, hopcopter | as S4–S5 |
| S7 | Results write-up | `docs/RL_hopping_results.md` | — |

Order: S0 → S1 → S2 → S3 → S4 → S5. S0–S1 need the Linux machine with Gazebo. S2–S4 run
anywhere: this Mac's M4 is enough for MLP policies.

---

## 1. The classical controller, and where noise enters

Everything below is in `ros2_ws/src/hopping_robot/hopping_robot/hopcopter.py` and `JumpLib/`.
State comes from `/cf_0/odom` (Gazebo ground truth, 200 Hz) and `/cf_0/imu` (1 kHz). In the sim
today the controller never sees FAST-LIO: FAST-LIO only feeds the mapper.

| Piece | Inputs | When | What noise does to it |
|---|---|---|---|
| Phase detector `JumpingStateTrackerOnboard` | IMU `az` (stance/liftoff edges at ±2 g); `Diff_Z.data_rate`, the pose z differentiated over 2 ticks (20 ms) of wall time (apex = sign change) | every tick | White pose noise σ_z gives σ_ż ≈ 70 σ_z: 1 cm → 0.7 m/s. The apex test (`-0.04 < ż_prev·ż ≤ 0`) then fires early or not at all. A missed apex means no steering decision for that hop (3 → 2). |
| Push cutoff `PushController` | `pos_z`, `dvel_z` (pose differentiated between odom stamps, 5 ms), tilt | every tick of the climb | σ_v ≈ 280 σ_z: 1 cm → 2.8 m/s. The cut `(z−z_lo)+v²/2g′+… ≥ H` fires on the first upward spike, so the apex comes out low. |
| Touchdown prediction `march_touchdown` | apex position, filtered z, odom twist rotated to world, map | once per apex | A horizontal velocity error δv moves the predicted landing by δv·t_fall (≈0.4 s) and changes v_in, so the stance model picks the wrong landing tilt. |
| Takeoff solve `HopModel.solve` + `limit_tilt` + clearance re-check | foot P, v_in, waypoint, map | once per apex | It inherits the apex errors. It commits once and never corrects during the fall. |
| Heading `face_heading`, `tilt_rp` | orientation | every tick | Small effect: attitude error < 1° on FAST-LIO. |
| Firmware attitude loop | the SITL plugin feeds the Gazebo pose to the Kalman filter (`mm_pose.c`) | 500 Hz | Unaffected by our noise in the sim. This is a limitation, see Risks. |

Two facts from the logs bound the problem (CHANGELOG, LiDAR pipeline):
- **FAST-LIO in the sim:** position RMSE 1.3–3.1 cm (9.5 cm drift in the maze); attitude under 1°
  (one 2° transient); touchdown velocity error 0.04 m/s RMS, max 0.30. It publishes one pose per
  scan (10 Hz), 20–50 ms late, with no velocity. A slow scan once let the height jump 1.1 m.
- **On hardware:** the reference code's FAST-LIO mode most likely flew on zero velocity
  (docs/hardware_plan.md on branch `hardware`). That alone explains "works with Vicon, not with
  FAST-LIO". The `hardware` branch already fixes it: `hopcopter_state` runs an ESKF that fuses
  FAST-LIO's poses with the IMU at 200 Hz, and hopcopter gets `velocity_source: odom`. S1 brings
  that path into the sim, so both controllers get a real state estimate.

**What to expect from RL.** RL is not more robust to noise by itself. It can beat a model-based
controller here in two ways:
1. It sees a short history of estimates instead of one apex snapshot, so it learns to filter them.
2. It is trained across the noise it will meet, so it learns actions that degrade gracefully: for
   example less landing tilt, or a higher apex, when the arrival is uncertain.

Classical+ gets point 1's input, so the comparison isolates what learning adds. If classical+ is
already stable at FAST-LIO's noise level, that is a result too: RL then targets the harder noise
levels N2–N3.

## 2. What the RL policy replaces, and what stays

Stays, for both controllers:
- the planner, `/ballistic_trajectory` and `HopPlan`;
- `WaypointTracker` (which waypoint each hop aims at);
- the phase detector (made noise-tolerant in S1, shared by both);
- the yaw logic (`face_waypoint`, `yaw_gate`);
- the firmware.

The policy replaces the takeoff decision at the apex. Four levels were considered; only the first
two are in scope:

| Level | Decides | Rate | Verdict |
|---|---|---|---|
| **L-A residual** (recommended first) | Δ landing attitude and Δ target apex on top of the classical solve | once per apex | Starts at classical performance and needs ~10⁵–10⁶ hops. The bounds keep it safe in Gazebo. |
| L-B full | landing attitude (tilt, azimuth) and target apex directly | once per apex | Ablation: does the classical prior help? |
| L-C in-flight (S6) | roll/pitch offsets every tick of the fall, plus push on/off in the climb | 100 Hz inside the hop phases | It can correct during the fall as better estimates arrive. Needs 10–100× more samples. |
| L-D end-to-end RPYT | roll, pitch, yaw rate and thrust every tick, no phases | 100 Hz | Not recommended. One hop is ~90 ticks of credit assignment, and the policy would have to rediscover the stance map and the firmware's quirks (motors stop below PWM 1000; zero thrust resets the PIDs). The sim-to-sim gap and safety are worst here. |

The roll/pitch/yaw/thrust commands you suggested as actions are what L-A already sets, once per
hop: the landing roll/pitch, and the thrust through the push's target apex (the push controller
turns that into thrust ticks). L-C sets the same commands per tick.

## 3. The decision process (L-A)

**Step.** One step per steering apex (3 → 1, after warm-up), from that apex to the next one.

**Episode.**
- Length: a path of 3–10 waypoints, or 40 hops at most.
- Ends early on:
  - a tumble (tilt over 60°, or body or propeller contact);
  - a foot off the map or in a gap;
  - a `hold`.
- Succeeds when the robot reaches the goal and makes 2 in-place hops within 0.15 m of it.

**Observation.** Everything comes from the noisy estimator, never from truth. It is expressed in
the hop frame (x toward the target waypoint, z up), so the policy does not depend on position or
heading.

| Group | Features |
|---|---|
| Target | the target waypoint relative to the apex (x, y); its ground minus the takeoff ground; its target apex; the next waypoint relative to the target, and its apex (zeros at the goal) |
| State at the apex | height above the takeoff ground; velocity (3); roll and pitch; heading error; body rates (3, gyro) |
| History | 8 samples of (z, v_x, v_y, v_z) over the last climb, 25 ms apart, relative to the apex sample |
| Classical prior | the predicted foot P and v_in (3); the commanded landing axis (tilt, azimuth in the hop frame); target apex; `tilt_needed`; solve mode (one-hot: push, leg, pump, capped, blocked); clearance raise |
| Last hop | landing error against its waypoint (as measured); apex error against its target; the last action |
| Terrain (curriculum step 5) | 16 heights along the line from P to the target, minus the takeoff ground |

Size: about 60 numbers, normalized by running statistics frozen after training.

**Asymmetric critic.** The critic also gets privileged truth that the actor never sees:
- the true state and the noise realization;
- the true touchdown;
- the randomized physics parameters.

This is the standard way to learn a policy that acts well on noisy observations.

**Action** (in [−1, 1], scaled):

| Action | L-A residual | L-B full |
|---|---|---|
| landing axis, along the hop | Δ ±6° | tilt component ±20° |
| landing axis, across the hop | Δ ±6° | ±20° |
| target apex | Δ ±0.25 m | 0.5–1.5 m |

**Shield.** The action passes through the same guards the classical solve uses, so the policy
cannot command what the classical controller would refuse:
- `limit_tilt` at 20°;
- the apex is clamped to `[clearance_apex + apex_clear_margin, pump_apex_max]`;
- a hop the shield changes is flagged in the log.

**Reward per hop.** It is computed from truth: hopsim always has it, and Gazebo logs `/cf_0/odom`.
Terms are listed with their initial weights; each one is logged on its own so the weights can be
tuned.

| Term | Formula | Weight |
|---|---|---|
| Landing accuracy | −‖foot touchdown − aimed waypoint‖ [m] | 2.0 |
| Reach bonus | +1 if within 0.15 m, +0.3 if within the tracker's `reach` | — |
| Progress | +(distance to goal before − after), along the path [m] | 0.5 |
| Apex tracking | −\|apex − target apex\| [m] | 1.0 |
| Landing tilt | −(actual touchdown tilt / 20°)² | 1.0 |
| Attitude tracking | −(touchdown attitude error / 2°)², error against the commanded axis | 0.3 |
| Body rates | −(‖ω‖ at touchdown / 100 °/s)² − (‖ω‖ at the apex / 50 °/s)² | 0.5 |
| Energy | −push time / 0.2 s | 0.1 |
| Smoothness | −‖a_t − a_{t−1}‖² | 0.05 |
| Terminal | −10 on a tumble; −5 on a gap or rim landing (`td_kind` edge); −3 on a hold; +5 at the goal | — |

**Stability.** "Stable" means hops that repeat:
- small touchdown tilt and body rates;
- apexes on target;
- landings that do not scatter.

Hopping in place gets the same reward with the hold point as its waypoint. Hopping in place to
avoid risk does not pay, because of the progress term, the 40-hop limit and the goal bonus.

## 4. The training simulator `hopsim` (S2)

**Why not Gazebo.**
- It runs at real time at best (RTF ≤ 1), one robot per instance, ~0.9 s per hop: about 4000 hops
  an hour.
- L-A needs 10⁵–10⁶ hops, which is 25–250 hours of Gazebo.
- So Gazebo is for evaluation and an optional last fine-tune only.

**What hopsim is.** A MuJoCo model (`pip install mujoco`, on macOS and Linux) of exactly what Gazebo
simulates. Every number is from `models/crazyflie/model.sdf.jinja`:
- **Body.** `base_link` (80.09 g), the LiDAR (265 g, fixed) and four props (0.76 g each), with
  their inertias. Total 0.3609 kg with the leg.
- **Leg.** A prismatic joint along body z:
  - stiffness 1355 N/m, spring reference −30 mm (preload), damping 0.03 N·s/m;
  - travel limits 0–0.2 m; leg mass 12.77 g, at −0.144 m;
  - a foot contact with friction μ (randomized).
- **Motors.** CrazySim's MulticopterMotorModel:
  - ω = 0.04076521·PWM + 380.8359, zero below PWM 1000;
  - first-order lag, τ 12.5 ms up and 25 ms down;
  - F = 28e-8 ω², moment constant 0.005964552, rotor drag.
- **Firmware.** A Python port of the parts of `controller_pid.c` that act while hopping:
  - attitude PID (6, 3, 0) and rate PID (250, 500, 2.5), both at 500 Hz, with their integration
    limits;
  - the legacy commander: roll/pitch angles, yaw rate, raw thrust;
  - quad-X power distribution and the PWM clamp;
  - the PID reset at zero thrust.

  Its attitude estimate is the true attitude plus noise; the firmware's Kalman filter is not
  ported.
- **Command path.** Commands at 100 Hz, with a command-to-motor latency fitted to stage 2's 21 ms
  cut latency.
- **Sensors.** The base IMU at 1 kHz, the odometry at 200 Hz, then the noise model (§5).
- **Physics.** 1 ms steps, as in the worlds. The leg's natural frequency is √(1355/0.36) ≈ 61 rad/s,
  well inside that.
- **Terrain.** The scenario maps as boxes or a heightfield, taken from `scenarios.hpp`, exported
  to `.npy` once by a small tool or read from the planner's `snapshot_*.json`.

**The classical controller runs in hopsim unchanged.**
- `waypoint_tracker`, `push_controller`, `takeoff_solver`, `touchdown` and `heading` are already
  ROS-free.
- The glue in hopcopter.py is not: `_decide_and_steer`, `_solve_hop`, `_predict_touchdown`,
  `_lookahead_axis`, the phase logic in `RPYT_commands`, and the map lookups.
- S2 moves that glue into a ROS-free `JumpLib/hop_controller.py`, which hopcopter then calls. Its
  outputs must not change, and two checks enforce that:
  - a replay test: the inputs logged in `apex_decisions_*.csv` must reproduce the logged commands
    to 1e-9;
  - an unchanged Gazebo run on low_wall.

  This is the one refactor of existing code this plan makes. Without it, the two copies of the
  classical controller would drift apart.

**Calibration gate.** hopsim is usable only once the classical controller in hopsim matches its own
Gazebo statistics. hopsim writes the per-tick `attitude_*.csv` and `apex_decisions_*.csv` formats,
so `calibrate_hops.py` reports on both unchanged.

| Quantity | Gazebo value (stages 0–4) | Gate |
|---|---|---|
| g′ of the idle fall, level | 9.55 | ±1% |
| η in place | 0.767 | ±0.02 |
| k2 (stance model) | 2.46–2.55 | within the range |
| push accel at 30000 | 7.55 m/s² | ±5% |
| push kick | 6.69 m/s² | ±10% |
| apex − target, pushes cut at the target | ±3 cm in place | same |
| landing error, hops under 2 m | ≤ ~0.1 m | median within 2 cm of Gazebo's |
| touchdown attitude against the command | median < 0.1° | same order |

If MuJoCo's contact cannot reach η or k2, the gap is closed by tuning the contact (solref/solimp,
foot damping). Their spread then goes into the domain randomization.

**Domain randomization** (per episode):
- mass ±5%;
- leg stiffness ±10%, preload ±5 mm, damping ×[0.5, 2];
- motor constant ±5%, motor τ ±20%;
- attitude gains ±10%;
- command latency 0–20 ms;
- friction 0.6–1.2;
- IMU noise;
- the noise model's parameters (§5).

**Throughput target:** ≥ 100 hops/s on 10 cores, using `mj_step` with `nstep=10` per control tick.
The apex solve (~4–6 `HopModel.solve` calls) dominates. It is measured in S2; if it is too slow,
the solve is cached or vectorized.

An event-level surrogate (`HopModel.forward` as the simulator) would train in minutes, but the
classical controller is exact in its own model. It would only show the value of noise handling,
not of unmodelled dynamics, so it is optional pre-training at most.

## 5. The odometry noise model (S0, S1)

hopcopter's state input becomes `truth → noise model → (optional ESKF) → /cf_0/odom_noisy`. The
same model runs in hopsim (Python) and in Gazebo (a node). Its components:

| Component | Model | N1 (FAST-LIO-like) starting value, refit in S0 |
|---|---|---|
| Position drift | random walk per axis | 9.5 cm over 14 m in the maze; the short courses' rate from S0 |
| Position noise | white noise low-passed at τ 0.1 s | σ 1.5 cm horizontal, 1 cm vertical |
| Correction sawtooth | 10 Hz correction steps, as the ESKF output shows | from S0 |
| Attitude | small-angle noise, low-passed | σ 0.5°, rare 2° transients |
| Velocity | consistent with the position noise, plus a burst at each touchdown that decays over 0.1 s | 0.04 m/s RMS, bursts up to 0.3 m/s |
| Latency | delay | 20–50 ms raw; ESKF output ~0–5 ms |
| Outliers | a jump of 0.1–1 m with probability p per hop, recovering over 0.3 s | p from S0 (one 1.1 m jump seen, before the every-3rd-point fix) |
| IMU (stance detector) | white noise and bias | the LiDAR IMU's datasheet noise (`LIDAR_IMU_NOISE`): on hardware the stance IMU is the Mid-360's |

**Noise levels.**

| Level | What it is |
|---|---|
| N0v | Vicon-like: σ 1 mm, 100 Hz, 5 ms latency |
| N0 | Gazebo truth: today's sim |
| N1 | FAST-LIO-like, fitted in S0 |
| N2 | 2× N1 |
| N3 | 4× N1, plus outliers at 1 in 30 hops |
| N-real | Gazebo only: the real FAST-LIO in the loop, through the ESKF |

Two state paths are tested: "raw" (10 Hz poses, hopcopter differentiates them, today's code) and
"ESKF" (200 Hz pose and velocity). Raw is what the classical controller as-is would face; ESKF is
what hardware will use.

S0 fits N1 on the Linux machine:
- the error between the ESKF output and Gazebo truth, from runs with FAST-LIO;
- `data/data_lio/` and `lio_report.py`, for FAST-LIO itself;
- `state_check`, offline.

## 6. Training (S3)

- **Algorithm.** SAC with the asymmetric critic. Each step costs a whole hop, so the off-policy
  sample efficiency matters. PPO is the fallback and an ablation.
  - Networks: 2×256 MLP for the actor, 2×256 for the critic.
  - γ 0.95 per hop (a horizon of ~20 hops); automatic entropy tuning.
  - Library: Stable-Baselines3 on PyTorch (CPU is enough). The policy is exported as plain numpy
    weights (`.npz`), so the ROS side needs no PyTorch.
- **Paths to fly.**
  - Random hop sequences inside the planner's envelope: hops 0.3–2.4 m, turns 0–150°, apexes
    0.6–1.5 m, landing tilt ≤ 20° under the stance model.
  - Real plans replayed from `data/data_ballistic_planner/vis_planned_path/snapshot_*.json`.
- **Curriculum.**
  1. in place, flat, N0;
  2. straight paths on flat ground;
  3. turns;
  4. noise ramped N0 → N3, with domain randomization on;
  5. terrain: low_wall, stairs, slope, lilypads, slanted_pads, with the terrain features and the
     clearance shield.
- **Runs.** 5 seeds per configuration, with checkpoints chosen on a held-out set of validation
  paths, never on the test set.
- **Ablations (S4).**
  - residual (L-A) against full (L-B);
  - with and without the history features;
  - with and without the asymmetric critic;
  - trained at N0 only against trained across N0–N3 (does noise training itself matter?).

## 7. hopcopter integration (S1, S5)

New parameters, defaults unchanged:

| Parameter | Values | Meaning |
|---|---|---|
| `controller_mode` | `classical` (default), `rl_residual`, `rl_full` | which decides the takeoff at the apex |
| `rl_policy_path` | path to `.npz` | the policy's weights and its observation normalization |
| `odom_topic` | `/cf_0/odom` (default) | the state the controller uses; truth is still logged from `/cf_0/odom` |
| `velocity_source` | `differentiated` (default, today) or `odom` | the `hardware` branch's name, so the two merge cleanly |

- **New node** `odom_noise` (hopcopter_perception): it publishes `/cf_0/odom_noisy` from
  `/cf_0/odom` at level `N0v`–`N3` with a seed.
- **FAST-LIO in the sim.** For N-real, `hopcopter_state` and `lio_imu_fusion.hpp` are taken from
  the `hardware` branch, so the sim runs the same ESKF the robot will.
- **Phase detector (shared).** The apex test uses the estimator's vertical speed in place of the
  2-tick pose difference, and the push cutoff uses `velocity_source`. This is classical+; with the
  defaults, hopcopter behaves exactly as today.
- **Policy call.** It runs in `_decide_and_steer`, after `_solve_hop`. `JumpLib/rl_policy.py`
  (pure numpy) builds the observation and runs the MLP; hopsim imports the same file. A unit test
  checks that the same input gives the same observation and action in both.
- **Logs.** New `apex_decisions_*.csv` columns: `controller_mode`, `rl_d_along_deg`,
  `rl_d_across_deg`, `rl_d_apex`, `shielded`. New `truth_*` columns hold the truth whenever the
  controller runs on noisy odometry.

## 8. The comparison (S4, S5)

**Controllers.**

| Name | What it is |
|---|---|
| C0 | classical, as it is today |
| C1 | classical+ (the shared estimator and phase detector) |
| C2 | C1 with its guards retuned for noise: landing tilt cap and apex margin, hand-tuned at N1; the fairest classical |
| R1 | RL residual |
| R2 | RL full |
| R3 | in-flight policy (if S6 runs) |

**Scenarios.**
- in place for 60 s;
- flat: (4, 0) and back;
- a flat zigzag with turns of 60°, 90° and 120°;
- low_wall: (4, 0) and back;
- stairs: (4, −2);
- lilypads: falling into a gap is a failure.

**Runs.**
- hopsim: every controller × noise level N0v–N3 × scenario, 200 episodes each.
- Gazebo: C0, C1 and R1 at N0, N1, N2 and N-real, on in place, flat and low_wall, 5 runs each:
  4 × 3 × 3 × 5 = 180 runs of ~5 min, scripted headless.

**Metrics.** Stability comes first; all are computed from truth.
- **Success:** the goal reached with no tumble and no hold. Also the tumble rate, and retries and
  holds per path.
- **Landing error** against the waypoint: median, p95 and max, by hop length.
- **Apex:** error against the target (RMS).
- **Touchdown:** tilt (mean, max), attitude error against the command, body rate; and peak tilt in
  flight.
- **In place:** drift radius (RMS from the hold point) and the hop-to-hop spread of apex height.
- **Cost:** hops and time to goal; energy per hop (J/kg).

**The headline plot** is each metric against the noise level, one line per controller. The slope
of that degradation is what "more stable under noisy odometry" means.

**Pre-registered success criterion**, fixed before the test runs:

RL is more stable if, at N1 and N2, against C2:
1. its tumble + hold rate is at least 20% lower, with non-overlapping 95% Wilson intervals;
2. its landing p95 is at least 20% lower (bootstrap 95% CI);
3. at N0 it is no more than 10% worse than C2 on either.

hopsim decides the claim; Gazebo must agree in direction (it has too few runs for the margins).

`compare_controllers.py` (repo root, `.venv`) reads the CSVs of both simulators and writes the
tables and plots into `docs/RL_hopping_results.md`.

## 9. Stages in detail

**S0: measure the noise (Linux, Gazebo).**
1. Cherry-pick `hopcopter_state` and the ESKF from `hardware`, and run them on the sim's FAST-LIO.
2. Fly the in-place, flat and low_wall courses.
3. Fit N1 (§5) from the ESKF output against `/cf_0/odom`, and from `data/data_lio/`.

Done when: the parameters are in `rl/noise/n1.yaml`, with plots of the fit.

**S1: noise in the loop, and classical+ (Gazebo).**
1. Add `odom_noise`, the four parameters (§7), the shared estimator and the phase detector change.
2. Run C0 and C1 at N0–N3 and N-real.

Done when:
- hopcopter with default parameters is unchanged, by the replay test and a low_wall run;
- the degradation curves of C0 and C1 exist.

**Stop here and look.** If C1 is already stable at N1, the "FAST-LIO problem" was the velocity
plumbing, and RL has to earn its place at N2–N3 or on hardware's harder noise.

**S2: hopsim.**
1. Extract `JumpLib/hop_controller.py` (with the replay test).
2. Build the MuJoCo model and the firmware port.
3. Export the terrain maps and write the CSV writers.

Done when: the calibration gate (§4) passes on in place, flat and low_wall, and throughput is
≥ 100 hops/s.

**S3: train.**
1. Write the Gymnasium environment around hopsim, and `rl_policy.py`.
2. Train SAC through the curriculum.

Done when: R1 at N0 matches C1 within 10%, and R1 at N1 beats C1 on the validation paths.

**S4: hopsim evaluation and ablations.** The full matrix of §8 and the ablations of §6.

**S5: Gazebo.** Integrate the policy (§7) and run the Gazebo matrix. Report the sim-to-sim gap:
each controller's metric in Gazebo against hopsim. If R1 loses in Gazebo what it gained in hopsim:
1. widen the randomization along the parameters where hopsim and Gazebo differ most;
2. optionally fine-tune a few thousand hops in Gazebo, with the residual bounds halved.

**S6 (optional): the in-flight policy.**
- During the fall: roll/pitch offsets of ±3° about the apex command, at 100 Hz.
- In the climb: push on/off.
- PPO with many parallel hopsim environments, initialized to output zero, so it starts at R1.

**S7: write-up.** `docs/RL_hopping_results.md`, plus CHANGELOG and CLAUDE.md entries for the new
parameters and files.

## 10. Files (planned)

| Path | New/changed | What |
|---|---|---|
| `ros2_ws/src/hopping_robot/hopping_robot/JumpLib/hop_controller.py` | new | the classical hop cycle, ROS-free (moved from hopcopter.py) |
| `ros2_ws/src/hopping_robot/hopping_robot/JumpLib/rl_policy.py` | new | observation, action, shield, numpy MLP |
| `ros2_ws/src/hopping_robot/hopping_robot/hopcopter.py` | changed | calls hop_controller; the four parameters; RL and truth logging |
| `ros2_ws/src/hopping_robot/test/test_hop_controller_replay.py`, `test_rl_policy.py` | new | replay parity; observation/action parity |
| `ros2_ws/src/hopcopter_perception/src/odom_noise.cpp` (or Python) | new | the noise node |
| `ros2_ws/src/hopcopter_perception/…/hopcopter_state.cpp`, `lio_imu_fusion.hpp` | from `hardware` | the ESKF, for N-real |
| `rl/hopsim/` | new | MuJoCo model, firmware port, sensors, noise model, terrain |
| `rl/envs/`, `rl/train.py`, `rl/eval.py`, `rl/configs/` | new | Gymnasium environment, SAC/PPO, the eval matrix |
| `rl/requirements.txt` | new | mujoco, gymnasium, stable-baselines3, torch, numpy, pandas |
| `compare_controllers.py` | new | tables and plots for §8 |

The planner, `hopcopter-ballistic-planning/`, the firmware and the Gazebo model are not touched.

## 11. Risks

- **Sim-to-sim gap.** The policy can exploit hopsim's contact model. The guards against it:
  - the calibration gate;
  - the residual bounds and the shield;
  - domain randomization;
  - the Gazebo matrix as the final word.
- **The firmware's attitude in SITL uses Gazebo truth** (`mm_pose.c`), so attitude noise reaches
  only hopcopter, not the firmware's loop. On hardware with FAST-LIO the firmware gets FAST-LIO
  attitude at 10 Hz. A later step can feed noisy poses through the SITL plugin; until then, the
  results apply to the hop controller's input noise only.
- **The policy may buy stability with accuracy,** for example by flying flatter or higher than
  planned. The metrics keep both, and the results show the trade-off (stability against landing
  error) per controller.
- **The planner assumes the classical controller's capability.** The RL controller flies the same
  plans; it does not change them.
- **Reward hacking.** Hopping in place, or stopping short of the goal. The progress term, the hop
  limit and the retry/hold metrics catch it.
- **Hardware is out of scope.** The plan reuses the `hardware` branch's names and ESKF so that a
  policy that wins in the sim can move there next. Hardware brings its own noise: a real IMU, the
  bidirectional ESCs, and different constants.

## Decisions for you

| | Question | Recommended |
|---|---|---|
| D1 | Action level | L-A residual first, L-B as ablation, L-C later; not end-to-end RPYT |
| D2 | Training simulator | MuJoCo hopsim with the calibration gate (Gazebo is too slow to train in) |
| D3 | Refactor the classical hop cycle into `JumpLib/hop_controller.py` | Yes, with a replay parity test, so hopsim and hopcopter run the same classical code |
| D4 | FAST-LIO in the sim's control loop | Take `hopcopter_state` (ESKF) from `hardware` |
| D5 | RL library | Stable-Baselines3 (SAC, PPO); policy exported as numpy |
| D6 | Where to train | This Mac (M4, CPU) or the Linux box; Gazebo runs on the Linux box only |
| D7 | Success criterion | As pre-registered in §8, against C2 (the noise-tuned classical) |
