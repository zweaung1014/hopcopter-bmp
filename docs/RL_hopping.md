# Plan: a reinforcement-learning hop controller, compared with the classical one under noisy odometry

Written 2026-12-11 on branch `rl-hopping` (identical to `main` at `b0476e2e`). Revised 2026-12-12
after a review, and implemented in hopsim as **experiment 1**
(`experiment_results/experiment_1/report.md`). The decisions in "Decisions for you" are taken as
recommended unless you change them.

**Result (experiment 1, hopsim):**

- **N1:** R1 fails less than the noise-tuned classical C2: 0.144 against 0.237.
- **N2:** R1 also fails less: 0.225 against 0.300. Landing p95 is 0.63× C2's at N1.
- **N0:** R1 regresses on the stairs. It fails 0.57 there, against 0.07 for C1, and its landing
  p95 is 10 cm worse.

So the pre-registered criterion fails on N2 landing p95 and on the N0 landing check. The next step
is a tread-aware shield or a residual gated by the estimator's uncertainty, before Gazebo.

### Review fixes (2026-12-12)

| # | Issue in the first version | Fix (section) |
|---|---|---|
| 1 | The reward credited each action with the wrong landing: the action at apex k sets touchdown k's attitude, which launches hop k+1, so it decides touchdown k+1, not k | Score touchdown k+1, predicted from truth at apex k+1 (§3) |
| 2 | The shield reused `limit_tilt`, which guards the takeoff direction, not a changed landing axis, and never checked where the changed hop lands | Clamp the landing axis' tilt directly; invert the stance model and re-run `HopModel.forward`, clearance and landability on the policy's hop (§3) |
| 3 | C2 was in the comparison but never built, tuned or run | A tuning stage (grid at N1, separate seeds) and C2 in the Gazebo matrix (§8, §9) |
| 4 | "Non-overlapping Wilson intervals" needs a ~70% reduction at n = 200; pooling unstated; "10% worse" at N0 is undefined near 0% | Paired bootstrap on the difference, pooled over scenarios, absolute margin at N0 (§8) |
| 5 | A replay test from `apex_decisions_*.csv` cannot reach 1e-9: the CSV is 4-decimal and lacks the map, tracker and orientation | An in-process golden test against the pre-refactor code (§4) |
| 6 | `velocity_source` values and the odom parameter did not match the `hardware` branch | `'diff'`/`'odom'` and `topics.odom` (§7) |
| 7 | The raw path's velocity was undefined | Differentiated 10 Hz poses, as hopcopter would on FAST-LIO (§5) |
| 8 | `nstep=10` per control tick skips the firmware's 500 Hz loop | Motors every 1 ms, firmware every 2 ms (§4) |
| — | Minor: push accel gate (SDF 7.98, Gazebo 7.59–7.63); k2 omitted 2.70; the 40-hop limit is a truncation, not a deterrent; reach bonuses' stacking; no missed-apex rule; SB3 needs a custom policy for the asymmetric critic; no Gazebo batch runner; observation size | In place below |

Two latent crashes in the classical code were found while extracting it (§4): an AttributeError in
`HopModel.solve` when the flattest launch's apex is below the target ground, and a TypeError in
`limit_tilt` after an in-place solve with no takeoff (a near-ground false apex). Either would stop
hopcopter's control timer. Both are fixed, with tests.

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
- Length: a path of 3–10 waypoints, or 40 steered hops at most. The limit is a **truncation**
  (bootstrapped, `TimeLimit.truncated`), not a terminal penalty, so it does not deter stalling by
  itself; the reward must (below).
- Ends early on:
  - a tumble (tilt over 60°, or body or propeller contact);
  - a foot in a gap (on ground 0.3 m below both the takeoff and the aimed waypoint);
  - a `hold`.
- Succeeds when the robot reaches the goal and makes 2 consecutive in-place hops within 0.25 m of
  it (0.15 m in the first version: at N2 the classical controller's in-place hops at the goal
  scatter 0.3–0.5 m, so 0.15 m measured the noise rather than arrival).
- **Missed apex.** A hop whose apex the phase detector misses (3 → 2) has no decision; the env step
  simply continues to the next steering apex, and that step's reward includes the missed hop's
  touchdown. The tracker's own one-decision-per-touchdown rule is unchanged.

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

Size: about 70 numbers, 86 with the terrain features, normalized by running statistics frozen
after training.

*As implemented in experiment 1* (`JumpLib/rl_policy.py`, `observe`): 58 numbers with fixed
scales instead of running statistics: velocity, height and fall time; the target, its climb and
planned apex, and the lookahead waypoint; v_in; the classical landing axis, apex, `tilt_needed`,
redirection, solve and decision modes, retries and clearance raise; the body tilt; the last
landing's and apex's errors and the last push time; and a 4 × 4 terrain patch around the target.
The climb history (8 samples) is left for a later experiment.

**Asymmetric critic.** The critic also gets privileged truth that the actor never sees:
- the true state and the noise realization;
- the true touchdown;
- the randomized physics parameters.

This is the standard way to learn a policy that acts well on noisy observations. In
Stable-Baselines3 one `features_extractor_class` builds both the actor's and the critic's
extractors, so it cannot slice the observation differently for each. `rl/train.py` subclasses
`SACPolicy` and overrides `make_actor` to give the actor an extractor that keeps the first 58
numbers; the critic sees all 78 (the 58, estimate errors in position and velocity, 8 physics
parameters, the noise level one-hot and episode progress).

**Action** (in [−1, 1], scaled):

| Action | L-A residual | L-B full |
|---|---|---|
| landing axis, along the hop | Δ ±6° | tilt component ±20° |
| landing axis, across the hop | Δ ±6° | ±20° |
| target apex | Δ ±0.25 m | 0.5–1.5 m |

**Shield.** The first version passed the action through `limit_tilt`, but `limit_tilt` rotates a
*takeoff direction* until the landing tilt it needs fits; it cannot guard a landing axis the policy
changed, and nothing checked where the changed hop would land. The shield (`apply_residual`) now:
1. clamps the landing axis' tilt to `landing_tilt_max` (20°) directly, keeping its azimuth;
2. clamps the apex to `[0.4 m, pump_apex_max]`, and for a hop to a waypoint raises it to the
   clearance re-check's least apex on the cached map (+ `apex_clear_margin`);
3. inverts the stance model to find the takeoff the changed axis launches
   (z_land = slerp(a, d_out, 1/k2), so d_out lies k2 times as far along the same great circle),
   re-runs `HopModel.forward`, and requires the predicted landing on finite, seen ground no more
   than 0.3 m below both the takeoff's and the target's, and within 0.5 m of the target;
4. if that fails, halves the residual (up to three times), then falls back to the classical hop.

A hop the shield changes is flagged in the log (`rl_shield`).

**Reward per hop.** It is computed from truth: hopsim always has it, and Gazebo logs `/cf_0/odom`.
Terms are listed with their initial weights; each one is logged on its own so the weights can be
tuned.

**Credit (fix 1).** The action at apex k sets the landing attitude of touchdown k (which, through
the stance, launches the next hop) and the target apex of the climb after it. So it decides where
touchdown **k+1** lands, which happens after apex k+1, outside the step k → k+1. The landing term
of step k is therefore the landing of touchdown k+1, **predicted from truth at apex k+1** (the
true CoM's fall at g′ 9.55 and the commanded landing attitude, marched over the true terrain);
touchdown k's own tilt, rates and attitude error are scored in step k as before. (The alternative,
lagged transitions that wait for touchdown k+1, is equivalent but needs a delayed replay buffer.)

*As implemented in experiment 1* (`rl/envs/hop_env.py`, `W`), every per-hop term is a cost or a
bounded bonus:

| Term | Value |
|---|---|
| Landing (touchdown k+1 against decision k's aim) | −err/0.3 per metre, floored at −2 |
| Per hop | −0.05 |
| Waypoint advanced | +0.5 each (at most 2 per step) |
| Retry | −0.5 |
| Touchdown tilt | −0.5 per 10° beyond 20° |
| Touchdown body rate | −0.2 per 100 °/s beyond 150 °/s |
| Touchdown attitude error | −0.1 per degree beyond 2° |
| Action | −0.05‖a‖² |
| Shield intervention | −0.1 |
| Terminal | +5 goal; −20 tumble or gap; −10 hold |

The first training run used a positive landing term (exp(−(e/0.15)²) per hop) and the agent
learned to stall short of the goal: timeouts rose from 14% to 69% of episodes in 24k steps. With
only costs per hop, a longer episode never pays; the terminal penalties exceed the discounted
remaining cost (~−6 at γ 0.97), so ending an episode early by crashing does not pay either. The
table below is the first version's design, kept for reference: its reach bonuses would have
stacked (+1.3 within 0.15 m), and its progress term needs the path geometry the env does not
expose.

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
avoid risk does not pay, because of the per-hop cost and the goal bonus (the 40-hop limit is a
truncation and does not deter it).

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
  - a golden test, in-process (fix 5): the pre-refactor methods are kept verbatim in
    `test/reference_apex_decision.py`, and `test_hop_controller_replay.py` drives both on the same
    randomized apexes (flat, low_wall, stairs, pads and poles maps, hand-made and LiDAR) and
    compares every output to 1e-9. A replay of `apex_decisions_*.csv` cannot do this: it is
    rounded to 4 decimals and lacks the map, the tracker state and the orientation. A sweep over
    ~43k decisions found no difference;
  - an unchanged Gazebo run on low_wall (not yet run).

  This is the one refactor of existing code this plan makes. Without it, the two copies of the
  classical controller would drift apart.

**Calibration gate.** hopsim is usable only once the classical controller in hopsim matches its own
Gazebo statistics. hopsim writes the per-tick `attitude_*.csv` and `apex_decisions_*.csv` formats,
so `calibrate_hops.py` reports on both unchanged.

| Quantity | Gazebo value (stages 0–4) | Gate |
|---|---|---|
| g′ of the idle fall, level | 9.55 | ±1% |
| η in place | 0.767 | ±0.02 |
| k2 (stance model) | 2.46–2.55; 2.70 after a near-vertical arrival | within the range |
| push accel at 30000 | 7.59–7.63 m/s² from the IMU (the SDF's motor model gives 7.98; spin-up lag costs the rest) | ±5% of the IMU value |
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

*As implemented in experiment 1* (`rl/hopsim/sim.py`, `randomize`), narrower: mass ±3%, leg
stiffness ±5%, motor constant ±3%, motor τ ±15%, attitude gains ±5%, command latency 2–8 ms,
friction 0.6–1.0, leg-stop damping ratio 0.4–0.6 (η 0.75–0.78); start position ±3 cm, heading
±5°, drop height ±5 cm. A leg-stop damping ratio below ~0.35 makes the stop rebound and the robot
tumble in place even at N0, so that range is not a fair perturbation of Gazebo's robot.

**Calibration as measured** (hopsim's classical controller in place, through `calibrate_hops.py`):
g′ 9.568 (Gazebo 9.552); η 0.768 with the leg stop's damping ratio 0.5 (Gazebo 0.770; 0.745 at
1.0); push specific force 7.75 m/s² from the IMU (Gazebo 7.63); apex − target median −1.3 cm
(Gazebo +0.5 cm). Landing miss by hop length on flat and low_wall courses: median 0.079 m for
1.0–1.5 m hops (Gazebo 0.085) and 0.145 m for 1.5–2.5 m (Gazebo 0.135). Not measured: k2, the push
kick and the touchdown attitude error (they need hopsim to write the `apex_decisions` format).

**Throughput target:** ≥ 100 hops/s on 10 cores. Not `mj_step` with `nstep=10` per control tick
(fix 8): the firmware's attitude loop runs at 500 Hz and the motors' lag at 1 ms, so hopsim steps
the motors every 1 ms and the firmware every 2 ms around single `mj_step`s. Measured: ~15–20 hops/s
per core with the estimator path, so 20 cores give the target; SB3's lockstep `SubprocVecEnv`
reaches ~60 hops/s in training, because each batch waits for its slowest env's reset.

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

- **Raw** (fix 7): each noisy pose is published when it arrives (after its latency), and the odom
  twist is the difference of the last two poses over their stamps, rotated into the body frame.
  FAST-LIO publishes no velocity, so this is the honest stand-in for today's controller on it.
  Between poses the controller sees the last one (the phase detector's 2-tick difference reads 0).
- **ESKF**, in hopsim (`rl/hopsim/noise.py`, `EstimatorPath`): a constant-acceleration Kalman
  filter per axis, driven by the IMU averaged to 200 Hz (with a per-episode bias and scale error)
  and rotated to the world at the estimated attitude, and corrected by each delayed pose after
  rolling back to its stamp and replaying the IMU since. Its attitude is the truth within the pose
  sensor's attitude error. It stands in for the `hardware` branch's C++ ESKF, which is not run.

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
| `controller_mode` | `classical` (default), `rl` (the residual; `rl_full` later) | which decides the takeoff at the apex |
| `rl_policy_path` | path to `.npz` | the policy's weights (experiment 1 uses fixed observation scales, no normalization file) |
| `topics.odom` | `/cf_0/odom` (default) | the state the controller uses (the `hardware` branch's name); truth is still logged from `/cf_0/odom` |
| `velocity_source` | `diff` (default, today) or `odom` | the `hardware` branch's names and values (fix 6), so the two merge cleanly |

Implemented 2026-12-12 in hopcopter.py (defaults unchanged). With `velocity_source: odom` the
phase detector and the push use the odometry's twist (rotated to the world) instead of
differentiating the pose. The apex CSV gains `rl_a_along`, `rl_a_across`, `rl_a_apex`, `rl_shield`.
Not done: `truth_*` columns and the `odom_noise` node.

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
- Gazebo: C0, C1, C2 and R1 (fix 3: C2 is the baseline the criterion names, so it must run there
  too) at N0, N1, N2 and N-real, on in place, flat and low_wall, 5 runs each:
  4 × 4 × 3 × 5 = 240 runs of ~5 min. This needs a batch runner that does not exist yet: Gazebo
  headless (`-s`) with the world started unpaused, the cflib server, the bridges, the map, planner
  and hopcopter launched per run, the goal published once the robot hops, and everything stopped
  after success, failure or a timeout.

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
1. its failure rate (tumble + gap + hold) is lower, with the paired 95% bootstrap CI of the
   difference (C2 − R1) above zero and the point estimate at least 20% of C2's rate;
2. its landing p95 is at least 20% lower, with the 95% bootstrap CI of the ratio below 1;
3. at N0 it is no worse than C2 by more than an absolute margin: 2 percentage points of failure
   rate and 2 cm of landing p95.

(Fix 4. Non-overlapping Wilson intervals are a much stricter test than intended: at n = 200 and a
10% failure rate they need RL at ≤ 3%, a 70% reduction. "10% worse" at N0 is undefined when both
rates are near 0.)

**Pooling.** Each noise level is tested on its own, pooled over the scenarios, with episodes
resampled within each (scenario, seed) pair: both controllers run the same seed (the same physics
draw, start jitter and noise realization), so the bootstrap resamples the seeds and keeps the
pairs. Two levels × two criteria are four tests; each must pass at its own 95%, which keeps the
family's chance of a false "pass" below 5%.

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

**S4b: tune C2** (fix 3). A grid over the landing tilt cap (12°, 16°, 20°) × an apex margin added
to every waypoint (0, 0.05, 0.10 m) at N1, on flat, zigzag, low_wall, stairs and lilypads, 12
tuning seeds each (separate from the evaluation's seeds). Pick the highest success, then the
lowest median landing error. `rl/tune_c2.py` writes `rl/c2_tuning.json`.

**S5: Gazebo.** Integrate the policy (§7), write the batch runner (§8), and run the Gazebo matrix. Report the sim-to-sim gap:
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
