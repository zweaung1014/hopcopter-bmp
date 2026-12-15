# Experiment 1: RL residual vs the classical hop controller, jump stability under odometry noise

*2026-12-12, branch `rl-hopping` (on 702f39e4, with uncommitted changes). Simulator: hopsim (MuJoCo), not
Gazebo. Plan: `docs/RL_hopping.md`.*

## Question

Does an RL residual on top of hopcopter's classical apex decision (R1) make hopping more stable
than the classical controller? We compare against three classical versions:

- **C0**, today's controller on raw poses;
- **C1**, the same controller fed by a state estimator;
- **C2**, C1 with guards tuned for noise.

We measure stability per episode (failures: tumble, gap or hold) and per touchdown:

- landing error;
- touchdown tilt and body rate;
- apex error;
- in-place drift.

Each controller runs at five odometry noise levels (N0 truth … N3 four times FAST-LIO's noise,
plus outliers).

## Verdict

**In short:** with realistic noise (N1, N2), the RL residual fails less and lands closer than
every classical controller. With perfect state (N0, N0v), it is no better, and on the stairs much
worse. Each touchdown is also somewhat less stable: higher body rate and larger apex errors. The
pre-registered criterion **fails**, on two counts:

- landing p95 at N2;
- the "do no harm at N0" landing check.

**1. RL fails less at FAST-LIO-like noise (N1, N2), with C0 out of the running.**

| Level | R1 failure rate | C2 failure rate | R1 − C2 failure rate [95% CI] |
|---|---|---|---|
| N1 | 0.144 | 0.237 | −9.4 pp [−12.8, −5.9] |
| N2 | 0.225 | 0.300 | −7.5 pp [−10.6, −4.7] |

- **Landing p95:** R1 is 0.63× C2 at N1 [0.54, 0.81]; at N2 it is 0.85× [0.74, 1.00].
- **Where the gain comes from:** mostly the two hard courses. At N1:
  - lilypads fail 0.47 against C2's 0.95;
  - stairs fail 0.68 against 0.95.
- **Holds nearly disappear:**

  | Level | R1 holds | C1 holds | C2 holds |
  |---|---|---|---|
  | N1 | 0 | 0.062 | 0.056 |
  | N2 | 0.037 | 0.097 | 0.087 |

  R1 retries 0.03 times per episode at N1, against C1's 0.22.
- **Goals come sooner:** on courses it completes, it takes fewer hops (6.1 against 7.0–7.5 at N1;
  10.0 against 14.5–15.3 at N2).
- **C0 is out of the comparison:** it fails ~100% from N1 up, because differentiated 10 Hz poses
  give the phase detector and the push no usable velocity. Feeding the same controller an
  estimator (C1) is by far the largest single gain in this experiment: 0.997 → 0.219 failures at
  N1.

**2. With perfect state (N0, N0v), RL trades one course for another and lands worse on average.**

- **Pooled failure:** the same as classical: 0.072 for R1, 0.072 for C1, 0.084 for C2.
- **The pooled number hides a trade:**
  - R1 **solves lilypads** (0.00 failures against 0.50);
  - R1 **breaks the stairs** (0.57 against C1's 0.07 and C2's 0.20).

  On the stairs the policy saturates. On the first steered hop it pushes the landing tilt +6°
  along the hop and the apex −0.25 m. The shield halves this to ¼, but the first landing still
  misses its 0.3 m tread by 0.32 m (C1: 0.06 m), and the robot tumbles off the step edge.

  The shield cannot catch this, because:
  - the landing stays within its 0.5 m radius;
  - the lower tread is only 0.18 m down, not the 0.3 m it treats as a gap.
- **Landing error, all courses (N0):**

  | | R1 | C1 |
  |---|---|---|
  | p50 | 0.117 m | 0.092 m |
  | p95 | 0.395 m | 0.291 m |

- **Landing error, flat and low_wall courses only (N0):** R1 has the tighter tail, p95 0.209 m
  against 0.294 m, but a worse median, 0.109 m against 0.084 m. The policy biases every hop to
  hop lower (apex −0.1 to −0.2 m on flat ground). That costs a few cm on easy hops and saves the
  bad ones.

**3. Per-touchdown stability: mixed.**

| Metric (95th percentile, all courses) | Level | R1 | C1 | C2 |
|---|---|---|---|---|
| Touchdown tilt | N0 | 13.4° | 15.4° | 12.0° |
| Touchdown tilt | N2 | 14.0° | 17.5° | 12.3° |
| Touchdown body rate | N0 | 188 °/s | 171 °/s | 166 °/s |
| Touchdown body rate | N1 | 175 °/s | 155 °/s | 150 °/s |
| Touchdown body rate | N2 | 157 °/s | 127 °/s | 126 °/s |

- **Tilt:** R1 lands less tilted than C1. C2's 12° cap gives it the least tilt.
- **Body rate:** R1's is higher at N0–N2. Its touchdowns spin faster, and the hops are lower and
  shorter, with more redirection per hop.
- **Apex RMS:**
  - N0: 0.057 m, against C1's 0.027 m;
  - N3: 0.197 m, against C1's 0.219 m.
- **In-place drift (20 s):**
  - N0: R1 drifts more, 0.07 m against 0.03 m. The residual also acts when hopping in place, where
    the classical controller is already near perfect.
  - N2: less, 0.28 m against 0.39–0.41 m.
  - N3: less, 0.97 m against 1.21–1.27 m.

**4. At N3, nothing works.** Every controller fails 0.74–0.79 of its episodes. R1 against C2:
+3.7 pp [−0.3, +7.8], not significant. With 6 cm position noise and outliers, the courses' 0.3 m
treads and pads are out of reach for any of these controllers.

**Pre-registered criterion** (docs/RL_hopping.md, section 8; R1 against C2, paired bootstrap):

| Condition | Result | Pass |
|---|---|---|
| N1 failure rate lower, by ≥ 20% relative, CI above 0 | 0.237 → 0.144 (−39%), CI [+5.9, +12.8] pp | ✅ |
| N1 landing p95 ratio ≤ 0.8, CI upper < 1 | 0.63 [0.54, 0.81] | ✅ |
| N2 failure rate lower, by ≥ 20% relative, CI above 0 | 0.300 → 0.225 (−25%), CI [+4.7, +10.6] pp | ✅ |
| N2 landing p95 ratio ≤ 0.8, CI upper < 1 | 0.85 [0.74, 1.00] | ❌ |
| N0 failure rate within 2 pp of C2 | 0.072 against 0.084 | ✅ |
| N0 landing p95 within 2 cm of C2 | 0.395 against 0.292 m (+10 cm) | ❌ |
| **Overall** | | **fail** |

**What to do next:**

- **Fix the stairs regression first.** Either:
  - shield landings by the *tread* they hit, not a 0.3 m drop;
  - or gate the residual by the state's uncertainty (zero action when the estimator's covariance
    is small).
- **Repeat with 3 training seeds.** This experiment has one.
- **Then repeat in Gazebo** (S5 in the plan).

The training curve (below) shows the policy stopped improving after N3 entered the curriculum. A
curriculum that stops at N2, or a longer run, is worth one try.

## Results

All values come from the simulator's truth, never the controller's estimate. Each cell pools 320
episodes (8 courses × 40 seeds). All four controllers see the same seeds, so they get the same
physics draw, start and noise.

![Degradation, all controllers](figures/degradation.png)

![Degradation, estimator-fed controllers only](figures/degradation_estimator.png)

![Paired comparison, R1 against C2](figures/paired_R1_vs_C2.png)

### Per touchdown on the flat and low_wall courses (flat_out, flat_back, zigzag, low_wall_out, low_wall_back; C1, C2 and R1 complete them at N0–N1)

| Level | Controller | Tilt p50 / p95 [deg] | Body rate p50 / p95 [deg/s] | Landing error p50 / p95 [m] |
|---|---|---|---|---|
| N0 | C1 | 5.2 / 15.9 | 53 / 172 | 0.084 / 0.294 |
| N0 | C2 | 4.8 / 12.1 | 52 / 163 | 0.077 / 0.299 |
| N0 | R1 | 4.9 / 13.0 | 64 / 185 | 0.109 / 0.209 |
| N1 | C1 | 6.1 / 17.7 | 36 / 157 | 0.222 / 0.583 |
| N1 | C2 | 5.6 / 12.1 | 38 / 151 | 0.211 / 0.481 |
| N1 | R1 | 5.5 / 13.7 | 56 / 174 | 0.177 / 0.362 |
| N2 | C1 | 7.6 / 18.2 | 25 / 127 | 0.458 / 1.031 |
| N2 | C2 | 7.1 / 12.3 | 26 / 132 | 0.407 / 1.058 |
| N2 | R1 | 5.8 / 14.3 | 35 / 165 | 0.359 / 0.827 |

### Outcomes on the two hard courses

| Course, level | C1 | C2 | R1 |
|---|---|---|---|
| lilypads, N0 | 20 goal / 14 gap / 6 tumble | 21 / 15 / 4 | **40 goal** |
| stairs, N0 | 37 goal / 3 tumble | 32 / 8 | **17 goal / 23 tumble** |
| lilypads, N1 | 6 goal / 3 gap / 31 tumble | 2 / 6 / 32 | **21 goal** / 5 gap / 14 tumble |
| stairs, N1 | 4 goal / 20 hold / 16 tumble | 2 / 18 hold / 20 tumble | **13 goal** / 27 tumble |

### Training

![Training curve](figures/training.png)

**Run:**

- 400 000 hops on 20 parallel envs in 6055 s (101 min).
- Exported policy against SB3's deterministic action: 6.7e-8 max difference.

**What the curve shows:**

- The return climbed while the noise was N0/N0v.
- It dropped as N1/N2 entered at 80k, recovered, then fell again when N3 entered at 200k. It did
  not improve over the last 200k hops.
- Over the last 200 training episodes (all levels mixed):
  - 127 goal; 21 done (in place);
  - 15 tumble; 33 hold; 2 gap; 2 timeout.

### Full tables

Generated by `rl/report.py`; also in `tables.md`.

#### Pooled over courses, by noise level

| Level | Controller | Episodes | Failure rate [95% CI] | Tumble/gap | Hold | Timeout | Landing p50 / p95 [m] | Touchdown tilt p95 [deg] | Touchdown rate p95 [deg/s] | Attitude err p95 [deg] | Apex RMS [m] | In-place drift [m] | Retries/ep | Shielded |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| N0 | C0 | 320 | 0.062 [0.041, 0.095] | 0.062 | 0.000 | 0.000 | 0.086 / 0.301 | 15.4 | 172 | 1.29 | 0.023 | 0.025 | 0.04 | 0.000 |
| N0 | C1 | 320 | 0.072 [0.048, 0.106] | 0.072 | 0.000 | 0.000 | 0.092 / 0.291 | 15.4 | 171 | 1.37 | 0.027 | 0.025 | 0.04 | 0.000 |
| N0 | C2 | 320 | 0.084 [0.059, 0.120] | 0.084 | 0.000 | 0.000 | 0.085 / 0.292 | 12.0 | 166 | 1.21 | 0.033 | 0.025 | 0.01 | 0.000 |
| N0 | R1 | 320 | 0.072 [0.048, 0.106] | 0.072 | 0.000 | 0.000 | 0.117 / 0.395 | 13.4 | 188 | 1.21 | 0.057 | 0.069 | 0.01 | 0.194 |
| N0v | C0 | 320 | 0.263 [0.217, 0.313] | 0.175 | 0.087 | 0.025 | 0.380 / 1.187 | 16.8 | 141 | 0.95 | 0.056 | 0.406 | 0.63 | 0.000 |
| N0v | C1 | 320 | 0.059 [0.038, 0.091] | 0.059 | 0.000 | 0.000 | 0.091 / 0.268 | 15.3 | 179 | 1.31 | 0.055 | 0.027 | 0.02 | 0.000 |
| N0v | C2 | 320 | 0.081 [0.056, 0.116] | 0.081 | 0.000 | 0.000 | 0.077 / 0.241 | 11.9 | 166 | 1.17 | 0.057 | 0.027 | 0.01 | 0.000 |
| N0v | R1 | 320 | 0.078 [0.053, 0.113] | 0.078 | 0.000 | 0.000 | 0.133 / 0.404 | 13.4 | 189 | 1.22 | 0.065 | 0.072 | 0.01 | 0.199 |
| N1 | C0 | 320 | 0.997 [0.983, 0.999] | 0.647 | 0.350 | 0.000 | 0.956 / 2.930 | 43.6 | 298 | 59.74 | 0.446 | 1.005 | 1.93 | 0.000 |
| N1 | C1 | 320 | 0.219 [0.177, 0.267] | 0.156 | 0.062 | 0.000 | 0.240 / 0.867 | 16.1 | 155 | 1.10 | 0.050 | 0.170 | 0.22 | 0.000 |
| N1 | C2 | 320 | 0.237 [0.194, 0.287] | 0.181 | 0.056 | 0.000 | 0.224 / 0.834 | 12.0 | 150 | 0.98 | 0.052 | 0.170 | 0.21 | 0.000 |
| N1 | R1 | 320 | 0.144 [0.110, 0.186] | 0.144 | 0.000 | 0.000 | 0.203 / 0.522 | 13.9 | 175 | 1.13 | 0.065 | 0.129 | 0.03 | 0.213 |
| N2 | C0 | 320 | 0.994 [0.978, 0.998] | 0.625 | 0.369 | 0.000 | 1.156 / 3.225 | 40.5 | 305 | 54.53 | 0.458 | 1.315 | 1.98 | 0.000 |
| N2 | C1 | 320 | 0.309 [0.261, 0.362] | 0.212 | 0.097 | 0.072 | 0.492 / 1.360 | 17.5 | 127 | 1.07 | 0.095 | 0.405 | 0.98 | 0.000 |
| N2 | C2 | 320 | 0.300 [0.252, 0.352] | 0.212 | 0.087 | 0.066 | 0.444 / 1.284 | 12.3 | 126 | 0.93 | 0.099 | 0.386 | 0.85 | 0.000 |
| N2 | R1 | 320 | 0.225 [0.183, 0.274] | 0.188 | 0.037 | 0.000 | 0.377 / 1.086 | 14.0 | 157 | 1.25 | 0.101 | 0.279 | 0.25 | 0.248 |
| N3 | C0 | 320 | 1.000 [0.988, 1.000] | 0.662 | 0.338 | 0.000 | 1.338 / 3.392 | 46.4 | 342 | 60.53 | 0.455 | 1.571 | 1.77 | 0.000 |
| N3 | C1 | 320 | 0.741 [0.690, 0.786] | 0.234 | 0.506 | 0.069 | 0.896 / 2.348 | 20.8 | 163 | 1.84 | 0.219 | 1.209 | 3.02 | 0.000 |
| N3 | C2 | 320 | 0.787 [0.739, 0.829] | 0.219 | 0.569 | 0.056 | 0.914 / 2.396 | 12.6 | 149 | 1.43 | 0.225 | 1.266 | 2.83 | 0.000 |
| N3 | R1 | 320 | 0.750 [0.700, 0.794] | 0.231 | 0.519 | 0.059 | 0.895 / 2.435 | 19.5 | 158 | 2.19 | 0.197 | 0.968 | 2.71 | 0.574 |

#### Failure rate by course

| Level | Controller | flat_back | flat_out | in_place | lilypads | low_wall_back | low_wall_out | stairs | zigzag |
|---|---|---|---|---|---|---|---|---|---|
| N0 | C0 | 0.00 | 0.00 | 0.00 | 0.50 | 0.00 | 0.00 | 0.00 | 0.00 |
| N0 | C1 | 0.00 | 0.00 | 0.00 | 0.50 | 0.00 | 0.00 | 0.07 | 0.00 |
| N0 | C2 | 0.00 | 0.00 | 0.00 | 0.47 | 0.00 | 0.00 | 0.20 | 0.00 |
| N0 | R1 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.57 | 0.00 |
| N0v | C0 | 0.03 | 0.00 | 0.00 | 0.97 | 0.05 | 0.07 | 0.97 | 0.00 |
| N0v | C1 | 0.00 | 0.00 | 0.00 | 0.30 | 0.00 | 0.00 | 0.17 | 0.00 |
| N0v | C2 | 0.00 | 0.00 | 0.00 | 0.38 | 0.00 | 0.00 | 0.28 | 0.00 |
| N0v | R1 | 0.00 | 0.00 | 0.00 | 0.07 | 0.00 | 0.00 | 0.55 | 0.00 |
| N1 | C0 | 1.00 | 1.00 | 0.97 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| N1 | C1 | 0.00 | 0.00 | 0.00 | 0.85 | 0.00 | 0.00 | 0.90 | 0.00 |
| N1 | C2 | 0.00 | 0.00 | 0.00 | 0.95 | 0.00 | 0.00 | 0.95 | 0.00 |
| N1 | R1 | 0.00 | 0.00 | 0.00 | 0.47 | 0.00 | 0.00 | 0.68 | 0.00 |
| N2 | C0 | 1.00 | 0.97 | 0.97 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| N2 | C1 | 0.05 | 0.03 | 0.00 | 1.00 | 0.17 | 0.20 | 1.00 | 0.03 |
| N2 | C2 | 0.00 | 0.03 | 0.00 | 1.00 | 0.15 | 0.17 | 0.97 | 0.07 |
| N2 | R1 | 0.00 | 0.00 | 0.00 | 0.95 | 0.03 | 0.10 | 0.72 | 0.00 |
| N3 | C0 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| N3 | C1 | 0.80 | 0.70 | 0.03 | 1.00 | 0.82 | 0.88 | 1.00 | 0.70 |
| N3 | C2 | 0.82 | 0.78 | 0.03 | 1.00 | 0.95 | 0.93 | 1.00 | 0.80 |
| N3 | R1 | 0.65 | 0.82 | 0.03 | 1.00 | 0.93 | 0.82 | 0.95 | 0.80 |

#### Median landing error by course [m]

| Level | Controller | flat_back | flat_out | in_place | lilypads | low_wall_back | low_wall_out | stairs | zigzag |
|---|---|---|---|---|---|---|---|---|---|
| N0 | C0 | 0.072 | 0.060 | – | 0.122 | 0.026 | 0.111 | 0.068 | 0.217 |
| N0 | C1 | 0.073 | 0.061 | – | 0.128 | 0.026 | 0.117 | 0.067 | 0.204 |
| N0 | C2 | 0.052 | 0.025 | – | 0.135 | 0.058 | 0.106 | 0.064 | 0.136 |
| N0 | R1 | 0.099 | 0.104 | – | 0.108 | 0.088 | 0.131 | 0.292 | 0.120 |
| N0v | C0 | 0.351 | 0.303 | – | 0.362 | 0.359 | 0.382 | 0.646 | 0.358 |
| N0v | C1 | 0.094 | 0.084 | – | 0.106 | 0.034 | 0.109 | 0.060 | 0.178 |
| N0v | C2 | 0.058 | 0.045 | – | 0.106 | 0.038 | 0.096 | 0.058 | 0.129 |
| N0v | R1 | 0.119 | 0.114 | – | 0.125 | 0.090 | 0.141 | 0.279 | 0.138 |
| N1 | C0 | 0.874 | 1.065 | – | 1.574 | 0.756 | 0.890 | 0.757 | 1.018 |
| N1 | C1 | 0.213 | 0.188 | – | 0.263 | 0.191 | 0.231 | 0.362 | 0.289 |
| N1 | C2 | 0.196 | 0.178 | – | 0.198 | 0.197 | 0.224 | 0.333 | 0.256 |
| N1 | R1 | 0.212 | 0.181 | – | 0.249 | 0.176 | 0.159 | 0.318 | 0.167 |
| N2 | C0 | 1.114 | 1.100 | – | 1.671 | 1.236 | 1.198 | 0.900 | 1.136 |
| N2 | C1 | 0.487 | 0.394 | – | 0.608 | 0.478 | 0.446 | 0.724 | 0.465 |
| N2 | C2 | 0.411 | 0.394 | – | 0.379 | 0.454 | 0.431 | 0.726 | 0.378 |
| N2 | R1 | 0.374 | 0.348 | – | 0.446 | 0.422 | 0.356 | 0.489 | 0.339 |
| N3 | C0 | 1.529 | 1.338 | – | 1.898 | 1.504 | 1.179 | 1.158 | 1.333 |
| N3 | C1 | 0.852 | 0.801 | – | 1.453 | 0.950 | 0.931 | 1.136 | 0.806 |
| N3 | C2 | 0.883 | 0.856 | – | 1.153 | 0.981 | 0.915 | 1.085 | 0.872 |
| N3 | R1 | 0.838 | 0.831 | – | 1.121 | 0.957 | 0.851 | 1.240 | 0.817 |

#### Paired comparisons (bootstrap over (course, seed) pairs, 2000 resamples)

| Level | A | B | Pairs | Failure A | Failure B | A − B [95% CI] | Landing p95 A / B [m] | B / A [95% CI] |
|---|---|---|---|---|---|---|---|---|
| N0 | C1 | R1 | 320 | 0.072 | 0.072 | +0.000 [-0.041, +0.041] | 0.291 / 0.395 | 1.36 [1.22, 1.57] |
| N0v | C1 | R1 | 320 | 0.059 | 0.078 | -0.019 [-0.056, +0.019] | 0.268 / 0.404 | 1.51 [1.28, 1.81] |
| N1 | C1 | R1 | 320 | 0.219 | 0.144 | +0.075 [+0.044, +0.109] | 0.867 / 0.522 | 0.60 [0.50, 0.68] |
| N2 | C1 | R1 | 320 | 0.309 | 0.225 | +0.084 [+0.050, +0.122] | 1.360 / 1.086 | 0.80 [0.72, 0.94] |
| N3 | C1 | R1 | 320 | 0.741 | 0.750 | -0.009 [-0.053, +0.031] | 2.348 / 2.435 | 1.04 [0.95, 1.14] |
| N0 | C2 | R1 | 320 | 0.084 | 0.072 | +0.013 [-0.025, +0.050] | 0.292 / 0.395 | 1.36 [1.20, 1.56] |
| N0v | C2 | R1 | 320 | 0.081 | 0.078 | +0.003 [-0.031, +0.038] | 0.241 / 0.404 | 1.68 [1.41, 2.05] |
| N1 | C2 | R1 | 320 | 0.237 | 0.144 | +0.094 [+0.059, +0.128] | 0.834 / 0.522 | 0.63 [0.54, 0.81] |
| N2 | C2 | R1 | 320 | 0.300 | 0.225 | +0.075 [+0.047, +0.106] | 1.284 / 1.086 | 0.85 [0.74, 1.00] |
| N3 | C2 | R1 | 320 | 0.787 | 0.750 | +0.037 [-0.003, +0.078] | 2.396 / 2.435 | 1.02 [0.92, 1.13] |

#### Pre-registered criterion (R1 against C2)

```
{
 "N1": {
  "failure_rate_lower": true,
  "landing_p95_lower": true
 },
 "N2": {
  "failure_rate_lower": true,
  "landing_p95_lower": false
 },
 "N0": {
  "failure_within_2pp": true,
  "landing_p95_within_2cm": false
 },
 "pass": false
}
```

## Parameters

### Simulator (hopsim, `rl/hopsim/`)

| Item | Value |
|---|---|
| Physics | MuJoCo 3.17.0, 1 ms steps, implicitfast integrator, gravity 9.80665 |
| Robot | From `model.sdf.jinja`: base 80.09 g, LiDAR 265 g, 4 props 0.76 g, leg 12.77 g; total 0.3609 kg |
| Leg | Prismatic, stiffness 1355 N/m, spring reference −0.03 m (40.6 N preload), damping 0.03, travel 0–0.2 m; foot tip 0.3715 m below the base |
| Contact | Foot sphere r 5 mm; terrain solref (0.002, 1.0); leg stop solref (0.002, 0.5) (calibrated to Gazebo's η); friction 0.9 |
| Motors | CrazySim: ω = 0.04076521·PWM + 380.8359, 0 below PWM 1000; τ 12.5 ms up / 25 ms down; F = 28e-8 ω²; moment constant 0.005964552 |
| Firmware | Port of the SITL attitude path: attitude PID 6/3/0 and rate PID 250/500/2.5 at 500 Hz, yaw-rate mode, legacy mixer, PID reset at zero thrust; motors every 1 ms |
| Command latency | 4 ms nominal |
| Sensors | Base IMU 1 kHz; odometry 200 Hz |
| Speed | ~15–20 hops/s per core with the estimator path |

**Calibration against Gazebo** (hopsim's classical controller hopping in place, measured with the
repo's `calibrate_hops.py` on hopsim's own per-tick CSV; Gazebo values from the logged runs):

| Quantity | Gazebo | hopsim |
|---|---|---|
| g′ of the idle fall, level | 9.552 | 9.568 |
| η in place | 0.770 | 0.768 |
| Push specific force at PWM 30000 (IMU) | 7.63 m/s² | 7.75 m/s² |
| Apex − target, median | +0.005 m | −0.013 m |
| Landing miss, 1.0–1.5 m hops, median | 0.085 m (n 14) | 0.079 m (n 45) |
| Landing miss, 1.5–2.5 m hops, median | 0.135 m (n 16) | 0.145 m (n 21) |

Not calibrated: the stance model's k2, the push's horizontal kick and the touchdown attitude
error (hopsim does not write the `apex_decisions` format they need).

### Domain randomization (per episode, every controller, same draw for the same seed)

Mass ×(1 ± 0.03); leg stiffness ×(1 ± 0.05); motor constant ×(1 ± 0.03); motor time constants
×(1 ± 0.15); attitude gains ×(1 ± 0.05); command latency 2–8 ms; friction 0.6–1.0; leg-stop
damping ratio 0.4–0.6 (η ≈ 0.75–0.78). Start ±3 cm, heading ±5°, drop height 1.34 ± 0.05 m above
the start ground.

### Odometry noise levels (`rl/hopsim/noise.py`)

| Level | Pose rate | Position noise σ (horiz. / vert.) | Drift (horiz. / vert.) | Latency | Attitude σ | Outliers | IMU noise / bias / scale |
|---|---|---|---|---|---|---|---|
| N0 | 200 Hz truth, true twist | 0 | 0 | 0 | 0 | — | — |
| N0v (Vicon-like) | 100 Hz | 1 / 1 mm | 0 | 5 ms | 0.1° | — | 0.02 m/s² / 0.02 / 0.2% |
| N1 (FAST-LIO-like) | 10 Hz | 15 / 10 mm | 5 / 3 mm/√s | 20–50 ms | 0.5° | — | 0.05 / 0.05 / 1% |
| N2 | 10 Hz | 30 / 20 mm | 10 / 6 mm/√s | 20–50 ms | 1.0° | — | 0.1 / 0.1 / 2% |
| N3 | 10 Hz | 60 / 40 mm | 20 / 12 mm/√s | 20–50 ms | 2.0° | a 0.1–1 m jump ~1 per 30 hops, recovering over 0.3 s | 0.2 / 0.2 / 4% |

N1 takes the CHANGELOG's FAST-LIO measurements in the sim (position RMSE 1.3–3.1 cm, attitude
under 1°, 10 Hz, 20–50 ms late). It has **not** been refit from an ESKF run against Gazebo truth
(stage S0 of the plan needs Gazebo with FAST-LIO in the loop).

**State paths.** *Raw* (C0): each noisy pose as it arrives; the twist is the difference of the
last two poses. *Estimator* (C1, C2, R1): a constant-acceleration Kalman filter per axis, driven
by the IMU averaged to 200 Hz and corrected by each delayed pose (roll back to its stamp, replay
the IMU); attitude within the pose sensor's error of the truth. It stands in for the `hardware`
branch's ESKF.

### Controllers

| Name | What it is |
|---|---|
| C0 | Classical, as today: the phase detector and the push differentiate the pose (`velocity_source: diff`), on the raw path |
| C1 | Classical+: the same controller on the estimator's pose and velocity (`velocity_source: odom`) |
| C2 | C1 with guards tuned for noise at N1: landing tilt cap **12°** (from 20°), **+0.10 m** on every waypoint's target apex (grid 12/16/20° × 0/0.05/0.10 m, 5 courses × 12 tuning seeds; landing median 0.240 → 0.208 m, success 0.65 at every setting) |
| R1 | C1 plus the RL residual at each steering apex (below) |

All four share the planner's paths, the waypoint tracker, the push controller, the yaw logic and
the firmware. The classical code is hopcopter's own (`JumpLib/hop_controller.py`).

### Courses

| Course | Scenario | Hops | Notes |
|---|---|---|---|
| in_place | flat | — | 20 s of hopping in place at the start |
| flat_out / flat_back | flat | 3 | (0, 0) ↔ (4, 0), the planner's plan |
| zigzag | flat | 5 | 1.3 m hops with turns of 60°, −90°, 120°, −60° |
| low_wall_out / low_wall_back | low_wall | 3 | over the 0.4 m wall |
| stairs | stairs | 9 | (0, 0) → (4, −2), one hop per 0.18 m step |
| lilypads | lilypads | 7 | 2 m platforms and pads; a fall between pads is a failure |

The plans are the real planner's (`ballistic_planner_node`, momentum-aware, on the known maps),
captured without Gazebo by `rl/tools/make_plans.py`.

### The RL policy (R1)

| Item | Value |
|---|---|
| Decision | One per steering apex, after the classical decision |
| Action | a ∈ [−1, 1]³: landing axis tilted along the hop ±6°, across ±6°, target apex ±0.25 m |
| Shield | Tilt clamped to 20°; apex within [0.4, 1.5] m and above the clearance re-check's need; the changed hop's predicted landing (stance model inverted, `HopModel.forward`) on seen ground ≤ 0.3 m below takeoff and target and within 0.5 m of the target, else the action is halved up to 3 times, then dropped |
| Observation (actor) | 58 numbers from the controller's own estimate, map and plan (`JumpLib/rl_policy.observe`) |
| Critic extra | 20 numbers: estimate errors (position, velocity), the 8 physics parameters, noise level, progress |
| Algorithm | SAC (Stable-Baselines3 2.9.2), asymmetric critic via a custom `SACPolicy.make_actor` |
| Networks | 2 × 256 ReLU, actor and twin critics |
| Hyperparameters | lr 3e-4, γ 0.97 per hop, τ 0.005, batch 256, buffer 1e6, 4 gradient steps per 20 env steps, 5000 warm-up steps, automatic entropy |
| Training | 400 000 hops, 20 parallel envs, seed 0, one run |
| Curriculum | Action scale 0.3 → 1.0 over the first 30%; noise N0/N0v, then + N1/N2 from 20%, + N3 from 50% |
| Training courses | 50% random flat courses (3–6 hops of 0.8–1.8 m, turns ≤ 120°), 40% the planned courses above, 10% in place |
| Reward | landing of the hop this action decided, −err/0.3 per m (floor −2); −0.05 per hop; +0.5 per waypoint advanced; −0.5 per retry; touchdown tilt beyond 20° −0.5/10°; body rate beyond 150 °/s −0.2/(100 °/s); attitude error beyond 2° −0.1/°; −0.05‖a‖²; −0.1 per shield intervention; +5 goal, −20 tumble or gap, −10 hold |
| Export | `policy.npz` (numpy), checked against SB3's deterministic action |

### Evaluation

| Item | Value |
|---|---|
| Matrix | 4 controllers × 5 noise levels × 8 courses × 40 seeds = 6400 episodes |
| Pairing | Seed s gives every controller the same physics draw, start jitter and noise seed |
| Episode end | Goal (2 consecutive goal hops within 0.25 m of the goal); tumble (tilt > 60° or body contact); gap (landing ≥ 0.3 m below takeoff and target); hold (tracker gave up after 2 retries); timeout (40 steered hops, or 120 s); in place: 20 s |
| Failure | tumble, gap or hold |
| Truth only | Every metric comes from the simulator's state, never the controller's estimate |
| Statistics | Wilson 95% intervals for rates; paired bootstrap (2000 resamples of (course, seed) pairs) for R1 − C2 and R1 − C1 |

## Limitations

**hopsim only.** No episode here ran in Gazebo. hopsim matches Gazebo on these quantities
(Parameters, calibration table):
- g′, η and push force;
- in-place apex;
- landing miss on 1–2.5 m hops.

The following were not checked:
- the stance model's k2;
- the push's horizontal kick;
- the touchdown attitude error;
- a Gazebo run of the same course for each controller (the plan's S5 matrix).

**Noise levels not fit to measurements.**
- N1 comes from the CHANGELOG's FAST-LIO numbers, not from an ESKF fit to Gazebo truth (stage S0).
- The estimator is a per-axis Kalman filter standing in for the `hardware` branch's ESKF.
- In hopsim, the firmware's attitude loop runs on the true attitude.

So C0's collapse at N1 reflects hopsim's raw path. It says the 10 Hz differentiated pose is
unusable. It does not say how the real `diff` path fares on FAST-LIO.

**One training seed, one policy.** The R1 numbers come from one SAC run. Seed variance is
unknown; the plan asks for 3.

**C2's tuning barely mattered.**
- Every grid point scored success 0.62–0.65 on the tuning seeds.
- The chosen setting (12°, +0.10 m) lowers touchdown tilt by construction.
- It fails slightly more often than C1 at N0–N1.

So C1 and C2 are about equally strong baselines.

**Changes from the plan:**
- Goal tolerance is 0.25 m, not 0.15 m: at 0.15 m, a correct landing at N2 rarely counts.
- The in-place course runs 20 s.

These apply to every controller alike.

## Reproduce

```bash
cd ~/hopcopter-bmp
# classical baselines (4800 episodes, ~23 min on 20 cores)
PYTHONPATH= .venv/bin/python rl/evaluate.py --controllers C0 C1 C2 \
    --out experiment_results/experiment_1/data_parts/classical --seeds 40 --jobs 20
# training (~100 min on 20 cores)
PYTHONPATH= .venv/bin/python rl/train.py --steps 400000 --envs 20 --out rl/runs/exp1
# RL evaluation on the same seeds (1600 episodes, ~3 min)
PYTHONPATH= .venv/bin/python rl/evaluate.py --controllers R1 --policy rl/runs/exp1/policy.npz \
    --out experiment_results/experiment_1/data_parts/rl --seeds 40 --jobs 20
# tables, tests and figures
PYTHONPATH= .venv/bin/python rl/report.py experiment_results/experiment_1
```

C2's tuning came from `rl/tune_c2.py`, which wrote `rl/c2_tuning.json`; a copy is in
`training/c2_tuning.json`.

## Files

| Path | What |
|---|---|
| `report.md` | This report |
| `tables.md`, `summary.json` | Every table and the paired tests, as `rl/report.py` writes them |
| `figures/` | `degradation.png`, `degradation_estimator.png`, `paired_R1_vs_C2.png`, `training.png` |
| `data/episodes.csv` | One row per episode (6400) |
| `data/touchdowns.csv` | One row per true touchdown |
| `data/apexes.csv` | One row per true climb apex |
| `data/metrics_by_level.csv`, `data/metrics_by_course.csv` | The aggregates behind the tables |
| `data_parts/{classical,rl}/` | The two evaluation runs before merging, with their `eval_config.json` |
| `training/` | `policy.npz` (the evaluated policy), `config.json`, `train_log.jsonl`, `train_stdout.txt`, `c2_tuning.json` |
