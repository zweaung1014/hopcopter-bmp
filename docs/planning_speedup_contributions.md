# Which change made planning faster?

Three changes went in together:

- **FASTER replanning:** `replan.mode:=faster`.
- **The energy guess:** `search.energy_heuristic`, the h in f = g + h.
- **Threads:** `search.threads` = 6.

This note measures how much each one contributes. The background for each change is in
[measures_taken_to_make_planning_faster.md](measures_taken_to_make_planning_faster.md).

## Answer

1. **The energy guess contributes the most.** It cuts each search ~9–14× on stairs and cliff_gap,
   and has the largest effect on time to goal (52 % of the total saving).
2. **Threads come second.** They make each search ~3× faster (39 % of the saving).
3. **FASTER contributes the least (10 %).** It does not make the search faster at all; it
   only changes *when* the planner searches.
   - With slow searches it made things **worse**: plans arrived too late to splice in and were
     discarded.
   - With fast searches it is worth about as much as the guess, because the robot no longer
     stops at each frontier.

## How it was measured

- **Benchmark:** `replan_loop_check`, offline, with `--wall-time`, so each search took its real
  measured time instead of the modelled 5 ms + 0.6 ms/expansion.
  - It ran on a scratch copy of `replan_loop_check_main.cpp` with environment switches for
    `threads` and `energy_heuristic`.
  - It was built with the package's own flags and linked against the same `ballistic_core` and
    `elevation_mapper_core`. No repo code was changed.
- **Configurations:** all 8 combinations of {stop, faster} × {distance, energy guess} ×
  {1, 6 threads}, on all 9 worlds, with `--timeout 900`.
- **Metric:** time from the goal being given to arriving, summed over the 8 worlds that pass.
- **slanted_pads is excluded.** It fails in every configuration: no plan, 443 hops in place,
  then the timeout. This failure is pre-existing and not caused by any of these settings.
- **Run date:** 2026-11-25, on the dev machine with nothing else running.

## Time to goal (s)

| Replanning | Guess | Threads | low_wall | flat | stairs | slope_30deg | cliff_gap | maze | lilypads | winding_corridor | **Sum** |
|---|---|---|---|---|---|---|---|---|---|---|---|
| stop | distance | 1 | 6.9 | 5.8 | 29.3 | 15.9 | 27.1 | 16.3 | 12.8 | 22.8 | **136.9** (old setup) |
| stop | distance | 6 | 4.3 | 4.0 | 24.0 | 12.4 | 21.9 | 14.9 | 11.8 | 18.5 | 111.8 |
| stop | energy | 1 | 5.1 | 3.1 | 20.4 | 13.3 | 17.5 | 14.9 | 10.2 | 18.5 | 103.0 |
| stop | energy | 6 | 4.3 | 3.1 | 17.6 | 12.4 | 16.5 | 12.9 | 10.2 | 17.7 | 94.7 |
| faster | distance | 1 | 6.9 | 5.8 | 42.8 | 15.9 | 31.6 | 14.6 | 12.0 | 18.1 | 147.7 |
| faster | distance | 6 | 4.3 | 4.0 | 14.8 | 11.5 | 21.9 | 13.1 | 10.4 | 16.0 | 96.0 |
| faster | energy | 1 | 5.1 | 3.1 | 13.8 | 12.4 | 15.7 | 14.0 | 10.3 | 16.0 | 90.4 |
| faster | energy | 6 | 4.3 | 3.1 | 12.9 | 10.6 | 13.0 | 11.4 | 10.3 | 16.0 | **81.6** (today) |

Overall: 136.9 → 81.6 s, −55.3 s (−40 %).

## Each change's share of the 55.3 s

The changes interact: FASTER only helps once searches are fast. Because of that, the order in
which the changes are added matters, so each change's share is averaged over all 6 orders (a
Shapley split).

| Change | Alone, on the old setup | Removed from today's setup | **Share** |
|---|---|---|---|
| Energy guess | −33.9 s | +14.4 s | **28.5 s (52 %)** |
| Threads | −25.1 s | +8.8 s | 21.3 s (39 %) |
| FASTER | **+10.8 s** (worse) | +13.1 s | 5.5 s (10 %) |

**Why FASTER alone was worse.** With searches of 3.5 s or more, the stairs took 42.8 s
instead of 29.3 s.
- A FASTER job starts from a hand-over waypoint A, one or more hops ahead, and must finish before
  the robot's apex into A.
- Searches this slow often missed that apex, so their plans were discarded.
- The robot flew to the plan's end and stopped anyway, having used CPU and time on a plan it never
  flew.

**Where FASTER helps once searches are fast.** It helps where the robot would otherwise stop at a
frontier:

| World | stop → faster (energy, 6 threads) |
|---|---|
| stairs | 17.6 → 12.9 s |
| cliff_gap | 16.5 → 13.0 s |
| maze | 12.9 → 11.4 s |
| winding_corridor | 17.7 → 16.0 s |

## Search time

FASTER does not change how long a search takes. The tables below separate the guess from the
threads.

**Median search time (ms), stop mode:**

| Guess, threads | stairs | cliff_gap |
|---|---|---|
| distance, 1 | 3574 | 6100 |
| distance, 6 | 1234 | 2717 |
| energy, 1 | 380 | 441 |
| energy, 6 | **69** | **79** |

**Longest search time (ms), faster mode.** These are searches from a moving start, so they are
harder:

| Guess, threads | stairs | cliff_gap |
|---|---|---|
| distance, 1 | 3675 | 8113 |
| distance, 6 | 1287 | 3331 |
| energy, 1 | 2086 | 3352 |
| energy, 6 | 628 | 938 |

**Searches that are the same in every configuration (s):**

| Search | distance, 1 thread | energy, 1 thread | distance, 6 threads | energy, 6 threads |
|---|---|---|---|---|
| low_wall, first plan | 3.24 | 1.95 | 0.90 | 0.53 |
| flat, first plan | 2.15 | 0.35 | 0.55 | 0.10 |
| slanted_pads, failed search | 6.67 | 6.66 | 2.04 | 1.99 |

What these show:

- **The guess's effect depends on the map.** It helps most where the cheapest route is far from
  straight-line distance: climbs (stairs) and long energy-heavy hops (cliff_gap).
- **The guess cannot help a search that fails.** It only rules out states whose f is above the
  plan's cost C. With no plan, there is no C, so every reachable state is expanded. Only the
  threads help there.
- **Threads give a fixed factor of ~3–3.6×.** They split each expansion's ~530 landing checks.
- **The two multiply.** On the stairs the median search went from 3574 to 69 ms, ~52×.

## Caveats

- **Offline only.** There was no Gazebo, FAST-LIO or mapper competing for the CPU. In Gazebo,
  6 threads gave 2.5–2.7× (CHANGELOG) instead of ~3.6× here. In the real sim the threads' share
  would therefore be smaller and the guess's larger.
- **Single runs.** Each configuration ran once per world, so small differences (±1 s) are noise.
- **The configurations ran different searches.** Faster runs searched from different starts at
  different times, so only the "same in every configuration" searches compare one-to-one.
- **Plans are identical.** The guess and the threads do not change the plan, because the guess is
  still admissible and consistent and the threads merge in serial order. The time-to-goal
  differences come only from how long searches take and when they happen.

## Reproducing

The scratch benchmark lived in the session scratchpad and may be gone. To rebuild it:

1. Copy `hopcopter_perception/src/replan_loop_check_main.cpp` and `sim_world.hpp`.
2. Make `p = ballistic::robot_params()` non-const.
3. Set `p.threads` from `BENCH_THREADS` and `p.energy_heuristic` from `BENCH_EH`.
4. Build with the flags in `build/hopcopter_perception/CMakeFiles/replan_loop_check.dir/flags.make`.
5. Run each world with `--wall-time --timeout 900`, adding `--stop` for stop mode.
