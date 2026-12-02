# Measures taken to make planning faster

Replanning on the move (`replan.mode:=faster`, docs/faster_replanning_plan_v2.md) only works if
a search finishes before the robot reaches the hand-over waypoint A. In Gazebo on 2026-11-16,
searches took 8–32 s and the robot hopped in place for up to 50 s waiting for them. On
2026-11-17 the following changes were made (CHANGELOG.md, "Replanning on the move stalled in
Gazebo"). **None of them changes a plan**: `ballistic_parity_test` stays byte-identical and
`ballistic_plan_check --lidar-maps` gives the same output. They only change how long a search
takes, or how the search shares the machine.

| # | Change | Parameter | Effect |
|---|---|---|---|
| 1 | A better guess for the rest of the cost (energy heuristic) | `search.energy_heuristic` (on) | 1.4–3.6× fewer expansions |
| 2 | Landing checks of one expansion run on several threads | `search.threads` (6) | 2.5–2.7× faster |
| 3 | Searches run at a lower CPU priority | `search.nice` (5) | not faster; keeps FAST-LIO's pose from jumping |
| 4 | The scheduler uses the worker carefully | (faster mode) | no wasted or repeated searches |

Together: searches on the move went from 8–32 s to 0.01–1.8 s, and a plan from a standstill
takes 0.4–3 s. docs/faster_planning.md has the full analysis, measurements and the options not
yet implemented.

## Why a search takes time

A search costs roughly

  **expansions × landing cells checked per expansion × time per check**

- **A state** is (cell, arrival speed): 0.1 m cells × ~11 speed bins (3.75–6.25 m/s).
- **Expanding a state** checks every landing cell that speed can reach: a disk of radius
  1.9–3.9 m on a 0.14–0.20 m lattice, ~530 cells on average. Each check works out the feasible
  takeoff angles (energy, apex rule, friction cones, leg angle), walks the arc over the terrain for
  clearance, and tries up to 5 takeoff angles with their stance, landing tilt and push.
- **Measured on this laptop** (Core Ultra 7 155H, one thread, before the changes): ~0.6 µs per
  check, ~0.34 ms per expansion. The sim made it 1.5–3× slower, because Gazebo and FAST-LIO share
  the CPU.
- **Expansions per search** ranged from a few hundred to 56,021 (the known cliff_gap map, start to
  goal, the worst of 49 benchmark searches). Typical: 3,000–20,000.

The number of expansions depends on how far the goal is, how much climbing the plan needs, how
far the real route bends from the straight line, and above all on how good A\*'s guess for the
rest of the cost is (§1). A search that **fails** is the worst case: proving a target unreachable
means expanding every reachable state, whatever the guess.

**On a smaller computer**, budget roughly *expansions × ~0.3 ms ÷ thread speed-up × how much
slower one of its cores is than this laptop's* (not measured on any embedded board). To measure
it: `ballistic_plan_check` (offline), the node's log (expansions and ms per search), and
`replan_loop_check --cpu-factor N` (does faster mode still keep the robot moving if searches are
N× slower?).

## 1. A better guess for the rest of the cost (`search.energy_heuristic`)

### How A\* chooses what to expand

A\* keeps a list of waiting states. Each has

  **f = g + h**

- **g:** the real cost of the path from the start to this state. Each hop costs
  `X + w·(injection + speed lost)`: its length plus `w_energy` times the energy it spends. **This
  always included the energy and did not change.**
- **h:** a guess for the cost from this state to the goal. It must never be **above** the real
  remaining cost, so f means "every plan through here costs at least f".

A\* always expands the state with the **lowest f**, and stops when the lowest item in the list is a
finished plan (it reached the goal, so h = 0 and f is its real cost, C).

### Why A\* expands everything with f below C

A\* must not only find a plan but be sure that nothing cheaper exists. A waiting state with f below
C says "plans through here cost at least f", and that might be less than C, so it has to be
checked. A state with f above C cannot beat the plan, so it never needs checking.

A\* never compares anything with C, and does not know C until the end. Picking the lowest f does
it automatically: the finished plan only reaches the top of the list once everything with a lower
f has been picked. States above C are still in the list when the search stops, never picked.

Think of sealed envelopes, each with "at least £X" written on it, while you hold a ticket for
£45.30. An envelope saying "at least £12.40" might hold a cheaper ticket, so it must be opened.
One saying "at least £47.80" can stay shut. Opening an envelope is an expansion: ~500 landing
checks. **The guess h is the number written on the envelope.**

### What was wrong with the old guess

The old guess was the **straight-line distance** to the goal. The cost counts distance **plus
energy**, but the guess counted distance only: it measured a different, smaller thing than the
cost it was predicting. Energy is 45–83 % of a plan's cost (83 % on the stairs, where each 0.3 m
hop up a tread costs 2.84, of which 2.54 is energy), so the guess was far too low. In A\* terms it
was still admissible and consistent, so the plans were correct, but it was **loose**.

What a loose guess does, step by step, on a floor with a staircase up to the goal:

1. **Along the route, f rises.** Each step up a stair raises g by distance + climbing energy
   (~+2.6 in the demo below) but lowers the old guess only by the distance covered (~−0.25). The
   route's f goes up ~2.4 per stair.
2. **Off the route, f stays low.** A floor state behind or beside the start has paid little so far,
   and its old guess leaves out the energy it still owes, mainly the whole climb.
3. **So A\* turns back.** Soon those floor states have a lower f than the next state on the route.
   A\* picks the lowest f, so it expands them, although they lead nowhere useful. After a few stairs
   the route's f is above every floor state's, and A\* expands nearly the whole floor before the
   route becomes the lowest again.

### The new guess

`energy_bound_pairs()` (`hopping_astar.cpp:272`) works out, from the robot's parameters at startup,
a least energy every hop must spend for its length X and rise Z. The result is a set of pairs
(κ, c) such that every hop the robot can fly costs at least `κ·X + c·Z`. Added up along any path,
the rest of the cost is at least

  **h = max over the pairs of κ·d + c·(z_goal − z)**     (d = straight-line distance)

which `heuristic()` (`hopping_astar.cpp:257`) computes; the straight line (κ = 1, c = 0) is one of
the pairs. On flat ground, for example, every metre of hop costs at least 1.58, where the old guess
counted 1.0.

The new guess counts **the same things the cost counts**: distance and the least energy still to
spend, including the climb still owed. So:

- **Along the route, f stays about flat.** A step up a stair raises g by ~2.6 and lowers the guess
  by ~2.6, because the climb was counted in advance.
- **Off the route, f is high.** A floor state is charged for the climb it still owes, so its f is
  above the route's.
- **So A\* keeps following the route.** The floor states sit in the list, never the lowest, and
  are still there when the plan reaches the top. Nothing marks them "ignore"; the search simply
  ends first.

**Why the plan does not change:** the new guess is still never above the real remaining cost (no
generated hop cost less than its bound in 18 M checks on LiDAR maps). If it were, a good state
could get an f above C and be skipped wrongly. The rule is: make the guess as close to the real
remaining cost as possible, counting what the cost counts, without ever going above it.

### Worked example (the interactive demo)

A grid walker on a floor with a pillar and a staircase to the goal, with the planner's two cost
parts (1 per metre, plus 0.9 per metre of energy on the flat, plus 12 per metre climbed; risers
0.18 m, the goal 2.16 m up). The best plan costs C = 45.3, and the start is 9.5 m from the goal.

| | Old guess, h = d | New guess, h = 1.9·d + 12·Δz |
|---|---|---|
| Route's f, start → goal | rises 9.5 → 45.3 | stays 44.0 → 45.3 |
| A floor state 1 m behind the start (g ≈ 1.9) | h ≈ 10.5, f ≈ 12.4: below C, expanded | h ≈ 45.9, f ≈ 47.8: above C, never expanded |
| Largest f of any floor state | ~17, so the whole floor is below C | — |
| States expanded | **845** of 892 reachable | **237** (3.6× fewer) |
| Plan | cost 45.3 | the same plan |

With the new guess a floor state's f is `25.9 + 1.9·(a + d)`, where a is the walk from the start to
it, d its distance to the goal, and 25.9 the climb it still owes. On the straight line between
start and goal, a + d = 9.5 and f = 44.0. Off it, every metre of detour adds 1.9, so only states
with less than ~0.7 m of detour fit below C = 45.3: a thin oval around the line. Everything else
on the floor is ruled out by its f alone, without being expanded.

Demo page: https://claude.ai/artifact/8bEonSZRE2GbZa7jukCTvP (private to the owner).

### Measured

- 1.4–3.6× fewer expansions on the LiDAR maps of five worlds (slope 14,269 → 6,166), the same paths.
- Offline over 49 searches: 2.4× faster in total (known flat 2.2 → 0.33 s, known maze 11.6 →
  3.4 s, stairs snapshots median 3.2 → 1.6 s).
- Only with `search.momentum_aware`: the reference search (`ballistic_parity_test`) keeps the
  straight line.

## 2. Threads (`search.threads`, 6)

The A\* loop itself is still sequential: pick the lowest f, expand it, put its successors in the
list, repeat. Only one search runs at a time. **What runs in parallel is the inside of one
expansion.**

- **What is split:** expanding a state checks each of its ~500 landing cells. Each check depends
  only on the state being expanded and the map, not on the other landing cells, so they are
  independent.
- **How:** a fixed `WorkerPool` (`hopping_astar.cpp:34`, the calling thread is worker 0) shares the
  landing cells out among the threads. Each landing cell writes its successors into its own slot,
  and each worker keeps its own counters (one cache line each, so the threads do not slow each
  other down).
- **The merge:** the slots are appended in the original landing-cell order (`:983`), so the
  successors enter the list in exactly the order the single-threaded search would push them. The
  tie-breaking, and so the plan, stays byte-identical.
- **When:** only for expansions with at least 64 landing cells; smaller ones run on one thread,
  where starting threads would cost more than it saves.
- **Measured:** 2.5–2.7× faster in the sim (slope 9.5 → 3.8 s, cliff_gap 15.0 → 6.0 s offline),
  with identical expansions. Not 6×: the open list and the hash maps stay serial, the merge costs
  something, and Gazebo, FAST-LIO and the mapper need cores too. More than 6 threads did not help
  on this laptop (the rest are hyper-threads and efficiency cores).

## 3. Lower priority for searches (`search.nice`, 5)

This does not make a search faster; it keeps the search from hurting the map. The search thread
(and its workers, which inherit it) runs at nice 5 (`lowerPriority()`, `ballistic_planner_node.cpp:751`),
behind FAST-LIO, the mapper and Gazebo.

**Why:** in one cliff_gap run, a 6-thread search at full priority starved FAST-LIO. A late scan
drops IMU samples (FAST-LIO's IMU queue is only 10 deep), its pose jumped 1.0 m, the map put the
platform 0.86 m too low, the gap jump came up short, and the robot fell in. Behind the sensors,
FAST-LIO stayed within 8 cm in 15 of 16 runs. Searches take seconds anyway, so giving way costs
little.

## 4. The scheduler does not waste the worker (faster mode, `replan_core.cpp`)

These do not make one search faster, but they keep the one search worker busy with useful work:

- **The newest map only.** One search at a time; maps that arrive during a search are skipped, not
  queued, so the worker never falls behind on old maps. A result is re-checked on the newest map
  before it goes out.
- **Cancel only useless searches** (`set_cancel`, `cancel_if_moot`): when its plan has changed (a
  cut, a DELETE, a newer plan) or the robot hops in place. A search that is merely late runs on:
  its time sets the next choice of A. Cancelling late searches had kept the time estimate too
  short, so each search picked an A too close and was cancelled again a hop later.
- **No repeats.** A result identical to the active plan is not published again (one slope run had
  sent the same splice five times).

## Results (headless Gazebo, LiDAR map, `replan.mode:=faster`, time from goal to arrival)

| World | Threads + nice (2 runs) | + energy guess (2 runs) |
|---|---|---|
| slope_30deg | 26, 26 s | 18, 16 s |
| cliff_gap | 52, 41 s | 32, 23 s |
| maze | 31, 30 s | 28, 19 s |
| low_wall | 10, 14 s | 7, 8 s |

All 16 runs reached their goal. `replan_loop_check` (offline): slope 47.0 → 14.2 s, cliff_gap
42.3 → 15.7, stairs 38.9 → 22.1, lilypads 20.3 → 11.3, maze 20.1 → 13.8, low_wall 7.8 → 6.0.

## Analysed but not implemented (docs/faster_planning.md)

- **E2, lazy landing checks:** check a landing cell only when A\* needs it. Exact; with the energy
  guess, 49–85× fewer checks on open maps. Needs batching to combine with threads.
- **E3, cheaper checks:** landing lattices as tables, a clearance early-out, tangents instead of
  angles. Exact, ~1.1×.
- **E5, fail fast:** a budget per search, not retrying a target that failed on the same map, one
  search for all targets. Matters because a failed search expands everything reachable, and only
  the threads help it today.
- **I1, weighted A\* (ε = 1.2):** multiply the guess by ε. ~15× in total with the rest, but no
  longer exact: plans cost +0.3 % on average, +4.2 % at worst.
- **Coarser model** (bigger cells, fewer takeoff angles): faster, with plans that cost more. The
  knobs to reach for first on a weaker CPU.
