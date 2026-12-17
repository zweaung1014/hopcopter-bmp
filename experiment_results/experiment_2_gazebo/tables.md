Episodes: 300 scored, 0 runner errors left out.

### Pooled over courses, by noise level

| Level | Ctl | n | Failure [95% CI] | tumble / gap / hold / stall / timeout | Landing p50 / p95 [m] (n) | TD tilt p95 [deg] | TD rate p95 [deg/s] | Apex RMS [m] | In-place drift [m] | Retries/ep | Hops to goal | Est. pos / vel RMS | Shielded |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| N0 | C0 | 25 | 0.08 [0.02, 0.25] | 1 / 0 / 1 / 0 / 0 | 0.053 / 0.264 (116) | 9.6 | 209 | 0.078 | 0.003 | 0.08 | 14.7 | – m / – m/s | – |
| N0 | C1 | 25 | 0.16 [0.06, 0.35] | 1 / 0 / 3 / 0 / 0 | 0.058 / 0.813 (109) | 9.7 | 209 | 0.018 | 0.003 | 0.24 | 13.9 | – m / – m/s | – |
| N0 | C2 | 25 | 0.12 [0.04, 0.30] | 2 / 0 / 1 / 0 / 0 | 0.056 / 0.317 (112) | 8.9 | 197 | 0.016 | 0.003 | 0.08 | 14.3 | – m / – m/s | – |
| N0 | R1 | 25 | 0.08 [0.02, 0.25] | 1 / 1 / 0 / 0 / 0 | 0.235 / 0.520 (102) | 10.6 | 217 | 0.028 | 0.039 | 0.04 | 14.9 | – m / – m/s | 0.32 |
| N1 | C0 | 25 | 1.00 [0.87, 1.00] | 22 / 0 / 2 / 1 / 0 | 1.465 / 1.530 (6) | 29.7 | 358 | 0.585 | 0.819 | 0.16 | – | 0.025 m / 5.44 m/s | – |
| N1 | C1 | 25 | 0.36 [0.20, 0.55] | 1 / 4 / 4 / 0 / 0 | 0.195 / 1.127 (85) | 9.8 | 199 | 0.050 | 0.141 | 0.48 | 11.7 | 0.035 m / 0.18 m/s | – |
| N1 | C2 | 25 | 0.36 [0.20, 0.55] | 0 / 5 / 4 / 0 / 0 | 0.212 / 0.872 (79) | 8.9 | 165 | 0.058 | 0.122 | 0.32 | 12.4 | 0.035 m / 0.19 m/s | – |
| N1 | R1 | 25 | 0.32 [0.17, 0.52] | 2 / 3 / 3 / 0 / 0 | 0.298 / 1.627 (79) | 10.8 | 216 | 0.054 | 0.101 | 0.28 | 13.1 | 0.036 m / 0.18 m/s | 0.34 |
| N2 | C0 | 25 | 1.00 [0.87, 1.00] | 19 / 2 / 4 / 0 / 0 | 2.300 / 2.584 (5) | 35.8 | 417 | 0.625 | 1.148 | 0.24 | – | 0.050 m / 6.04 m/s | – |
| N2 | C1 | 25 | 0.44 [0.27, 0.63] | 1 / 4 / 6 / 0 / 0 | 0.460 / 1.274 (73) | 12.5 | 157 | 0.113 | 0.390 | 0.72 | 24.2 | 0.081 m / 0.29 m/s | – |
| N2 | C2 | 25 | 0.44 [0.27, 0.63] | 0 / 6 / 4 / 1 / 0 | 0.446 / 1.164 (74) | 10.7 | 163 | 0.114 | 0.362 | 0.64 | 22.7 | 0.082 m / 0.28 m/s | – |
| N2 | R1 | 25 | 0.40 [0.23, 0.59] | 3 / 4 / 3 / 0 / 0 | 0.330 / 2.096 (74) | 10.8 | 185 | 0.101 | 0.291 | 0.40 | 18.3 | 0.083 m / 0.27 m/s | 0.25 |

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

### Median landing error by course [m]

| Level | Ctl | flat_out | low_wall_out | stairs | lilypads |
|---|---|---|---|---|---|
| N0 | C0 | 0.043 | 0.050 | 0.109 | 0.045 |
| N0 | C1 | 0.040 | 0.051 | 0.166 | 0.055 |
| N0 | C2 | 0.045 | 0.044 | 0.116 | 0.049 |
| N0 | R1 | 0.178 | 0.123 | 0.246 | 0.378 |
| N1 | C0 | 1.441 | 1.528 | – | – |
| N1 | C1 | 0.094 | 0.140 | 0.541 | 0.195 |
| N1 | C2 | 0.162 | 0.137 | 0.286 | 0.294 |
| N1 | R1 | 0.161 | 0.238 | 0.335 | 0.504 |
| N2 | C0 | 2.300 | – | – | – |
| N2 | C1 | 0.341 | 0.347 | 0.809 | 0.232 |
| N2 | C2 | 0.255 | 0.391 | 0.806 | 0.397 |
| N2 | R1 | 0.287 | 0.387 | 0.287 | 0.686 |

### Outcomes by course

| Level | Ctl | Course | Outcomes |
|---|---|---|---|
| N0 | C0 | flat_out | 5 goal |
| N0 | C1 | flat_out | 5 goal |
| N0 | C2 | flat_out | 5 goal |
| N0 | R1 | flat_out | 5 goal |
| N0 | C0 | in_place | 5 done |
| N0 | C1 | in_place | 5 done |
| N0 | C2 | in_place | 5 done |
| N0 | R1 | in_place | 5 done |
| N0 | C0 | lilypads | 5 goal |
| N0 | C1 | lilypads | 5 goal |
| N0 | C2 | lilypads | 5 goal |
| N0 | R1 | lilypads | 4 goal, 1 gap |
| N0 | C0 | low_wall_out | 5 goal |
| N0 | C1 | low_wall_out | 5 goal |
| N0 | C2 | low_wall_out | 5 goal |
| N0 | R1 | low_wall_out | 5 goal |
| N0 | C0 | stairs | 3 goal, 1 tumble, 1 hold |
| N0 | C1 | stairs | 3 hold, 1 tumble, 1 goal |
| N0 | C2 | stairs | 2 tumble, 2 goal, 1 hold |
| N0 | R1 | stairs | 4 goal, 1 tumble |
| N1 | C0 | flat_out | 4 tumble, 1 hold |
| N1 | C1 | flat_out | 5 goal |
| N1 | C2 | flat_out | 5 goal |
| N1 | R1 | flat_out | 5 goal |
| N1 | C0 | in_place | 5 tumble |
| N1 | C1 | in_place | 5 done |
| N1 | C2 | in_place | 5 done |
| N1 | R1 | in_place | 5 done |
| N1 | C0 | lilypads | 4 tumble, 1 stall |
| N1 | C1 | lilypads | 4 gap, 1 goal |
| N1 | C2 | lilypads | 5 gap |
| N1 | R1 | lilypads | 3 gap, 2 hold |
| N1 | C0 | low_wall_out | 4 tumble, 1 hold |
| N1 | C1 | low_wall_out | 5 goal |
| N1 | C2 | low_wall_out | 5 goal |
| N1 | R1 | low_wall_out | 5 goal |
| N1 | C0 | stairs | 5 tumble |
| N1 | C1 | stairs | 4 hold, 1 tumble |
| N1 | C2 | stairs | 4 hold, 1 goal |
| N1 | R1 | stairs | 2 tumble, 2 goal, 1 hold |
| N2 | C0 | flat_out | 4 tumble, 1 hold |
| N2 | C1 | flat_out | 4 goal, 1 hold |
| N2 | C2 | flat_out | 5 goal |
| N2 | R1 | flat_out | 4 goal, 1 hold |
| N2 | C0 | in_place | 5 tumble |
| N2 | C1 | in_place | 5 done |
| N2 | C2 | in_place | 5 done |
| N2 | R1 | in_place | 5 done |
| N2 | C0 | lilypads | 3 tumble, 2 gap |
| N2 | C1 | lilypads | 4 gap, 1 hold |
| N2 | C2 | lilypads | 5 gap |
| N2 | R1 | lilypads | 4 gap, 1 hold |
| N2 | C0 | low_wall_out | 3 hold, 2 tumble |
| N2 | C1 | low_wall_out | 5 goal |
| N2 | C2 | low_wall_out | 4 goal, 1 stall |
| N2 | R1 | low_wall_out | 5 goal |
| N2 | C0 | stairs | 5 tumble |
| N2 | C1 | stairs | 4 hold, 1 tumble |
| N2 | C2 | stairs | 4 hold, 1 gap |
| N2 | R1 | stairs | 3 tumble, 1 hold, 1 goal |

### R1 against the classical controllers (paired bootstrap over (course, seed), 2000 resamples)

| Level | A | B | Pairs | Failure A / B | B − A [95% CI] | Landing p95 A / B [m] | B / A [95% CI] |
|---|---|---|---|---|---|---|---|
| N0 | C2 | R1 | 25 | 0.12 / 0.08 | -0.04 [-0.20, +0.12] | 0.317 / 0.520 | 1.64 [0.58, 2.66] |
| N0 | C1 | R1 | 25 | 0.16 / 0.08 | -0.08 [-0.28, +0.08] | 0.813 / 0.520 | 0.64 [0.43, 2.26] |
| N1 | C2 | R1 | 25 | 0.36 / 0.32 | -0.04 [-0.16, +0.08] | 0.872 / 1.627 | 1.87 [0.73, 3.17] |
| N1 | C1 | R1 | 25 | 0.36 / 0.32 | -0.04 [-0.16, +0.08] | 1.127 / 1.627 | 1.44 [0.61, 2.94] |
| N2 | C2 | R1 | 25 | 0.44 / 0.40 | -0.04 [-0.16, +0.08] | 1.164 / 2.096 | 1.80 [0.75, 2.59] |
| N2 | C1 | R1 | 25 | 0.44 / 0.40 | -0.04 [-0.16, +0.08] | 1.274 / 2.096 | 1.65 [0.70, 2.29] |

### R1's residual on steered hops (mean action in [−1, 1]; scale ±6°, ±6°, ±0.25 m)

| Level | Steered apexes | a_along | a_across | a_apex | Shielded | Dropped |
|---|---|---|---|---|---|---|
| N0 | 157 | +0.01 | -0.09 | -0.41 | 0.32 | 0.00 |
| N1 | 124 | +0.05 | -0.05 | -0.45 | 0.34 | 0.01 |
| N2 | 165 | +0.02 | -0.01 | -0.66 | 0.25 | 0.00 |

### Sim-to-sim: Gazebo against hopsim (experiment 1), same course, level and controller

| Level | Ctl | Course | Failure Gazebo (n) | Failure hopsim (n) | Landing p50 Gazebo / hopsim [m] |
|---|---|---|---|---|---|
| N0 | C0 | flat_out | 0.00 (5) | 0.00 (40) | 0.043 / 0.060 |
| N0 | C1 | flat_out | 0.00 (5) | 0.00 (40) | 0.040 / 0.061 |
| N0 | C2 | flat_out | 0.00 (5) | 0.00 (40) | 0.045 / 0.025 |
| N0 | R1 | flat_out | 0.00 (5) | 0.00 (40) | 0.178 / 0.104 |
| N0 | C0 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N0 | C1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N0 | C2 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N0 | R1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N0 | C0 | lilypads | 0.00 (5) | 0.50 (40) | 0.045 / 0.122 |
| N0 | C1 | lilypads | 0.00 (5) | 0.50 (40) | 0.055 / 0.128 |
| N0 | C2 | lilypads | 0.00 (5) | 0.47 (40) | 0.049 / 0.135 |
| N0 | R1 | lilypads | 0.20 (5) | 0.00 (40) | 0.378 / 0.108 |
| N0 | C0 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.050 / 0.111 |
| N0 | C1 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.051 / 0.117 |
| N0 | C2 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.044 / 0.106 |
| N0 | R1 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.123 / 0.131 |
| N0 | C0 | stairs | 0.40 (5) | 0.00 (40) | 0.109 / 0.068 |
| N0 | C1 | stairs | 0.80 (5) | 0.07 (40) | 0.166 / 0.067 |
| N0 | C2 | stairs | 0.60 (5) | 0.20 (40) | 0.116 / 0.064 |
| N0 | R1 | stairs | 0.20 (5) | 0.57 (40) | 0.246 / 0.292 |
| N1 | C0 | flat_out | 1.00 (5) | 1.00 (40) | 1.441 / 1.065 |
| N1 | C1 | flat_out | 0.00 (5) | 0.00 (40) | 0.094 / 0.188 |
| N1 | C2 | flat_out | 0.00 (5) | 0.00 (40) | 0.162 / 0.178 |
| N1 | R1 | flat_out | 0.00 (5) | 0.00 (40) | 0.161 / 0.181 |
| N1 | C0 | in_place | 1.00 (5) | 0.97 (40) | – / – |
| N1 | C1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N1 | C2 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N1 | R1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N1 | C0 | lilypads | 1.00 (5) | 1.00 (40) | – / 1.574 |
| N1 | C1 | lilypads | 0.80 (5) | 0.85 (40) | 0.195 / 0.263 |
| N1 | C2 | lilypads | 1.00 (5) | 0.95 (40) | 0.294 / 0.198 |
| N1 | R1 | lilypads | 1.00 (5) | 0.47 (40) | 0.504 / 0.249 |
| N1 | C0 | low_wall_out | 1.00 (5) | 1.00 (40) | 1.528 / 0.890 |
| N1 | C1 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.140 / 0.231 |
| N1 | C2 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.137 / 0.224 |
| N1 | R1 | low_wall_out | 0.00 (5) | 0.00 (40) | 0.238 / 0.159 |
| N1 | C0 | stairs | 1.00 (5) | 1.00 (40) | – / 0.757 |
| N1 | C1 | stairs | 1.00 (5) | 0.90 (40) | 0.541 / 0.362 |
| N1 | C2 | stairs | 0.80 (5) | 0.95 (40) | 0.286 / 0.333 |
| N1 | R1 | stairs | 0.60 (5) | 0.68 (40) | 0.335 / 0.318 |
| N2 | C0 | flat_out | 1.00 (5) | 0.97 (40) | 2.300 / 1.100 |
| N2 | C1 | flat_out | 0.20 (5) | 0.03 (40) | 0.341 / 0.394 |
| N2 | C2 | flat_out | 0.00 (5) | 0.03 (40) | 0.255 / 0.394 |
| N2 | R1 | flat_out | 0.20 (5) | 0.00 (40) | 0.287 / 0.348 |
| N2 | C0 | in_place | 1.00 (5) | 0.97 (40) | – / – |
| N2 | C1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N2 | C2 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N2 | R1 | in_place | 0.00 (5) | 0.00 (40) | – / – |
| N2 | C0 | lilypads | 1.00 (5) | 1.00 (40) | – / 1.671 |
| N2 | C1 | lilypads | 1.00 (5) | 1.00 (40) | 0.232 / 0.608 |
| N2 | C2 | lilypads | 1.00 (5) | 1.00 (40) | 0.397 / 0.379 |
| N2 | R1 | lilypads | 1.00 (5) | 0.95 (40) | 0.686 / 0.446 |
| N2 | C0 | low_wall_out | 1.00 (5) | 1.00 (40) | – / 1.198 |
| N2 | C1 | low_wall_out | 0.00 (5) | 0.20 (40) | 0.347 / 0.446 |
| N2 | C2 | low_wall_out | 0.20 (5) | 0.17 (40) | 0.391 / 0.431 |
| N2 | R1 | low_wall_out | 0.00 (5) | 0.10 (40) | 0.387 / 0.356 |
| N2 | C0 | stairs | 1.00 (5) | 1.00 (40) | – / 0.900 |
| N2 | C1 | stairs | 1.00 (5) | 1.00 (40) | 0.809 / 0.724 |
| N2 | C2 | stairs | 1.00 (5) | 0.97 (40) | 0.806 / 0.726 |
| N2 | R1 | stairs | 0.80 (5) | 0.72 (40) | 0.287 / 0.489 |

Across the 60 cells: failure rate correlation 0.91, mean Gazebo − hopsim +0.01.
