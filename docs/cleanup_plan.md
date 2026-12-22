# Cleanup plan: less bloat, same behaviour

Proposal, 2026-12-17. Nothing has been changed yet. Each item has an ID (A-04 and so on). The
evidence and the verifier's verdict for each are in the audit notes:
`/tmp/claude-1000/s/657971490312/scratchpad/audit_details.md`.

## The rule

After the cleanup, all of these must stay identical:
- topics, services, QoS and parameters (names, types, defaults);
- every value that is published, commanded or logged, bit for bit;
- the files written (names, CSV columns, number formats);
- console text;
- timer periods and callback order;
- the 195 tests.

A change that would alter any of these goes under "Needs your OK" and is made only if you say so.
A change I cannot prove identical is dropped, not adjusted until it passes.

## Before tomorrow's test (whatever you decide below)

1. **Rebuild before the test.** `ros2_ws/install` holds a build of `rl-hopping`, not of
   `hardware`. Its hopcopter has no Start gate, stop or watchdogs, and it hard-codes the sim's
   PWMs. 1000/30000 are reverse thrust on your ESCs. At the end I will do a clean rebuild of the
   six packages.
2. **A crash bug that is already in the code (B-23).** `HopModel.solve()` (takeoff_solver.py:254)
   reads `.v_leg` from `forward()`'s `None` when no leg angle reaches the target. When that
   happens at an apex, hopcopter exits, and its shutdown cuts the motors mid-air. `rl-hopping`
   has the fix: the robot hops in place instead.
3. **Planner crash (C1-25).** If the first `/goal_pose` lies inside the robot's own 0.1 m cell, the
   planner segfaults. Until that is fixed, do not send a goal at the robot's current position.
4. **Mount guard is off.** `hardware.yaml` has `measured: true`, but the Mid-360's xyz is still
   the sim's 0.4 m placeholder. So the launch no longer refuses an unmeasured mount.

## What changes

| Area | Lines now → after | What goes |
|---|---|---|
| hopcopter.py | 1,744 → ~1,420 | Legacy code: the `trajectory` class, 3 unused differentiators and `condition_log`. The branches behind two flags that never change. LJC/IPJM/LSE objects that only hold values. Unused imports, including the whole cflib chain. 4 copy-pasted CSV openers become 1 helper. |
| JumpLib, RisLib, tests | 3,711 → ~2,350 | 5 RisLib modules that nothing imports (833 lines). Unused PID classes. JSTO's write-only timers (184 → ~35 lines). LJC's dead planning methods and LSE's batch estimator. A duplicate `slerp`. 20 tracked `.pyc`/`.DS_Store` files. Tests: docstring trims only. |
| planner core (A*) | 2,075 → ~1,810 | Dead accessors and fields. `plan()` repeating `reconstruct()`. Code duplicated between the two searches, between the two feasible-interval functions, and between the two centreline walks. |
| planner node, checkers, msgs | 2,638 → ~2,520 | Unreachable guards, write-only fields, 11-argument writers, repeated marker, back-off and arc-clearance code. |
| LiDAR mapper, map publisher | 3,043 → ~2,810 | Dead counters and accessors. The percentile, JSON writer and `wall_stamp` copies become shared. The publisher reuses `world_z`. |
| robot state (hopcopter_state, lio_anchor, fusion, Vicon) | 2,230 → ~2,130 | Comments, dead `reset()`/`replays()`, 2 unused includes. The rest waits until after the test, because no offline check runs these nodes. |
| tf_transform_broadcast, root scripts | ~1,110 → ~1,000 | Banners, the dead `latest_csv`, and graph_results' 3 copy-pasted blocks (become 1 loop). |
| **Total** | **~16,550 → ~14,050 (−15%)** | |

About 40 comments contradict the code, and they get fixed. Examples: "/cf_1/pose is not logged on
the robot", the hardware.yaml mount comment, the NaN rule for `upper_bound`, and k2 "as hopcopter
builds it".

**Comment style.** Keep:
- units, frames and sign conventions;
- what a constant is, and where it was measured (as a short pointer such as "stage 0",
  "CHANGELOG" or a docs/ file);
- every gotcha that CLAUDE.md calls intentional.

Cut history ("used to", "was 0.2"), comments that restate the code, essays, and repeats.
For example:

```python
# Before
# CoM height at touchdown with the leg fully extended (stage 0 measured 0.367). It used
# to be the filtered z at the first touchdown, 0.420, which made LSE predict landings short
# After
# CoM height at touchdown, leg fully extended [m] (stage 0 measured 0.367)
```

## Speedups (bit-identical only)

The gains are estimates. They will be measured before and after.

| Where | What | Gain |
|---|---|---|
| A* search (2–25 s per plan) | Stop recomputing per-cell and per-angle values (hypot, atan2, tan, grid_to_world, the speed bin, cone cosines). Reuse one visit array instead of building a new hash set per expansion. Same expansions, in the same order. | ~15–25% |
| mapper, per scan | Look up neighbour buckets once per bucket; skip `hypot` when one axis already fails | ~15–30% of ~11 ms |
| mapper_check | Stop marching rays that can no longer hit anything | ~30–50% of ~1 min |
| hopcopter apex | `limit_tilt` hoists the stance work that depends only on the arrival; `clearance_apex` uses scalars | 0.5–2.5 ms of a 5–15 ms apex tick |
| hopcopter 100 Hz tick | Compute /cf_1/pose's Euler angles once per message; check for a zero quaternion with scalars | ~15–25% of the tick's Python time |

Bigger wins exist, but they change outputs, so they are not part of this cleanup:
- The energy heuristic and threads from docs/faster_planning.md: 2.4–8×, but they change the
  printed expansion counts. origin/main already has them through FASTER-implementation.
- A faster root-finder in the takeoff solve: it changes the last digits of the solved angles.

## How I'll prove nothing changed

- **Baseline.** Build `hardware` HEAD in a separate worktree, and record every check below.
- **Comment-only edits.** The Python AST must be identical (docstrings aside). The C++ token
  stream must be identical once comments are stripped. YAML, XML and .msg files must parse to the
  same content.
- **Code edits.** Each one is gated by a before/after comparison that must be identical:
  - planner: `ballistic_parity_test` (byte-identical) and `ballistic_plan_check`. A temporary
    hex-float dump of every hop and search counter on all 9 maps. A node run (map publisher,
    fixed pose, goals) that compares every message and file.
  - mapper: `mapper_check` stdout, `--json` and `--map-out` for every flag variant, plus a
    hex-float dump of the cells.
  - JumpLib: the 195 tests, plus old-vs-new runs on 10k random inputs (`float.hex` equal).
  - hopcopter.py: a replay harness that drives the real node with recorded messages and a fake
    clock. It runs 4 configurations: sim; sim without prints; odom velocity; and the robot YAML
    with Start. It compares every published message, every CSV byte and every console line.
  - state fusion and Vicon: `state_check`, plus a hex-float dump of the filter state.
- **Timings** are masked in these diffs. Everything else must match exactly.
- **End.** Do a clean rebuild from the cleanup branch, rerun everything, and diff against the
  baseline. An optional smoke test is a headless sim hop course; it is not bit-comparable,
  because Gazebo is not deterministic.

Bit-identity is shown on this x86-64 laptop. If the robot computer is ARM, its compiler may fuse
multiply-adds differently in code that moves. If so, tell me, and the planner and mapper hot-path
refactors stay out.

## Needs your OK (off unless you say)

| ID | Change | My take |
|---|---|---|
| B-23 | Port rl-hopping's fix for the solve() crash above | Yes, before the test |
| A-28 | Drop the per-tick debug prints ("At RPYT_commands" 100×/s, plus 3 PID warnings per tick) | Yes (they only affect the sim console) |
| A-11 | Remove the legacy PID block entirely | Only together with an explicit stop on a NaN pose. Today the crash in its `round()` is the only thing that stops the node on a NaN height |
| B-6 | IIR2Filter: 157 → ~30 lines, bit-identical for finite input | After the test: it feeds every touchdown prediction |
| A-34 | Delete tf_transform_broadcast. Nothing launches it, and its LiDAR TF is for the removed 15° sensor | Yes |
| A-40 | Delete graph_results.py, which plots logs from the removed RRT* pipeline | Yes |
| C1-24 | Drop /trajectory_start_position, which has no subscriber | Yes, unless you use it in RViz |
| C1-26 | Drop ballistic_path_*.csv, which repeats the snapshot JSON | Yes |
| A-27 | Drop the /cf_1/imu subscription. Nothing publishes it; it is wired to motorPower | Yes |
| A-29, C1-27 | Remove unused package.xml dependencies (tutorial_interfaces; the lint test_depends) | Yes |
| C1-20 | Drop compatibility with old snapshots from the PNG renderer | Yes |

Not recommended: dropping the mapper's variance/hits layers (D1-21), changing the data-dir edge
cases (A-45, D1-40), and gating the floor fit (D2-24).

## Docs (off unless you say)

The cleanup itself fixes the CLAUDE.md lines it would make wrong, such as mentions of deleted
classes. Beyond that, I propose:
- **CLAUDE.md**: 398 → ~150 lines. It is loaded into every Claude session, so this saves about
  19 KB each time (~30 KB → ~11 KB).
  - Keep every rule and gotcha.
  - Replace measurements and run instructions with pointers to CHANGELOG and README.
  - Fix ~12 stale facts. For example: hopcopter-ballistic-planning/ is an empty gitlink here,
    lab_flat is missing, and the data-dir claim is wrong.
- **CHANGELOG.md**: delete the 148 lines about the deleted RRT*/local-planner packages (git keeps
  them). Condensing the rest is editorial work, and safer after the test.
- **docs/**: delete 3 stale files. attitude_tracking_plan.md was never implemented,
  crazyswarm2_crazysim_setup.md is obsolete, and simulation_setup.md belongs to another project.
- **README**: fix stale facts: 20 `~/CrazySim` paths, the RRT* description, and the OMPL/PCL
  prerequisites.

## How it's done

- **Branch.** Work on a new branch `cleanup` off `hardware`, with one commit per package per tier
  (comments first, then code). Any piece can then be reverted, and `hardware` stays as it is.
  Anything not verified by the time you test is simply not on the branch.
- **Merges.** origin/main (FASTER), rl-hopping and lisong-framework edit the same files:
  hopping_astar.cpp, ballistic_planner_node.cpp, plan_check_main.cpp, hopcopter.py and
  takeoff_solver.py. Expect merge conflicts there. Keeping comment commits separate from code
  commits makes them easier to resolve. The signatures other branches call stay unchanged: JSTO's
  kwargs, IIR2Filter, LSE.estimation_now, slerp/tilt_of and HopModel's constructor.
- **Untouched:**
  - the firmware, cflib, crazyswarm2, nlp_goal_interface and the leftover packages;
  - hopcopter-ballistic-planning/ and the FAST-LIO patch;
  - the numbers in scenarios.hpp;
  - the reference search and its Python-parity machinery;
  - HopModel's numerics.
