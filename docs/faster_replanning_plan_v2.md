# Replanning on the move, FASTER-style: plan v2

Status: implemented 2026-11-17 on branch `FASTER-implementation` (§11), behind
`replan.mode:=faster`; checked offline, not yet flown in Gazebo. Supersedes
`faster_replanning_plan.md` (attempt 1).

## 1. Why a second plan

Attempt 1 (branch `FASTER-attempt-1`, commit `fa5c5bae`) changed **where plans go**, not only when
they are made:
- **Before:** while the goal was unseen, each plan went to the seen cell nearest the goal.
- **Attempt 1:** each plan ended at an "exit", scored by a 2D route to the goal that treated unseen
  cells as open ground.

In Gazebo on slope_30deg, that route crossed the ramp's 1.1 m side wall through a strip of unseen
cells along its edge. The robot went along the flat strip beside the ramp to the foot of the 2 m
platform, a dead end, instead of up the ramp. The maze also stopped working. The working tree was
reverted to `b0476e2e` (the planner before attempt 1) on 2026-11-17.

FASTER (Tordesillas et al., T-RO 2021) is about **when** to plan, **from where**, and **what to
keep** when a plan is late. v2 takes only that and leaves the planner's choices alone.

## 2. The rule

**The planner chooses the same targets and plans the same hops as today. Only the timing
changes.**
- **Same target:** the goal if it is seen and standable. Otherwise the frontier: a cheap flood over
  seen, standable cells (steps that climb at most 0.9 m) finds the reachable cell nearest the goal,
  with up to `frontier.max_attempts` candidates 0.5 m apart. That's `frontier_candidates()`, as in
  `ballistic_planner_node.cpp` today.
- **Same search:** the hop A* over seen ground, with the same heuristic, costs and checks, ending in
  a stop at the target.
- **Worst case equals today.** If no new plan arrives in time, the robot flies the current plan to
  its end, stops at the frontier, and the planner plans from there, exactly as now.

## 3. Today's loop (for reference)

1. A goal comes in. The planner plans from the robot's position to the target (above) and publishes
   the plan. The robot flies it.
2. The robot hops in place on the plan's last waypoint (`ApexDecision` mode `goal`):
   - on the goal: done;
   - on a frontier: DELETE, wait for the in-place hop, plan from there.
3. On every map update the rest of the flown plan is re-checked:
   - if a later hop fails, the plan is cut before it, and a search from the cut waypoint runs on a
     worker thread while the robot flies the good hops (`replan.cut`);
   - if the next landing fails, or the robot holds, DELETE and plan from the in-place hop.
4. "The goal is measured now" also triggers a DELETE and a fresh plan.

The robot therefore stops at every frontier, and waits there for a whole search.

## 4. What FASTER adds

| FASTER | Hopper (v2) |
|---|---|
| Plan while executing, every iteration | On every map update (2 Hz), a job runs on a worker thread, one at a time, while the robot flies. |
| Start from a point A ahead, reached after the plan is ready (α·Δt) | A is the first waypoint at or after the one the robot is flying to (`land_index`) whose outgoing hop is decided after the job should be done. hopcopter decides the hop out of waypoint j at the apex of the flight into j, about (j − land_index + 1) hop periods after the last apex. The job should take 1.25 × the last search time (FASTER's α), plus a 0.1 s margin. |
| Start from the state at A | The search starts at A with the planned arrival into A (`set_start_arrival`): its speed and its direction. This is the only change to the search. Unset, the search is byte-identical. |
| Whole: A to the goal | From A to the same target today's planner would choose from A (§2). |
| Committed = old Committed up to A + new plan from A | A splice: the new plan keeps the current one's waypoints 0..A. HopPlan's `base_path_id` and `splice_index` say so, and hopcopter adopts it without re-syncing (`WaypointTracker.splice`). |
| Late or failed: keep the old Committed | The robot keeps flying the current plan. A result that comes after the apex that decides A's hop is discarded. |
| Safe stop F | The current plan's own end: it is already a stop on seen ground. No separate braking branch. |

**Never stopping.** If each plan from A arrives in time, it replaces the tail before the robot
reaches it. Its end moves to the new frontier as the map grows, so the robot never reaches a stop.

**No plan from A.** If no plan from A exists (for example, the moving start allows no hop the
standstill would allow), nothing changes: the robot stops at the plan's end and today's
standstill plan follows.

## 5. Details

1. **Target selection, shared.** Move the node's target choice (goal, else frontier candidates)
   into a function both paths call. From A, the flood starts at A. From a standstill, nothing
   changes.
2. **Hand-over A.** As above. If no waypoint is left on the plan, there's nothing to plan on the
   move; the end-of-plan standstill handles it. While hopping in place on the plan's end, A is that
   waypoint (a standstill start, as today).
3. **Gates**, as in attempt 1:
   - **stale:** the plan changed while the job ran (a cut, a DELETE, a newer splice): discard;
   - **late:** the robot decided past A first: discard;
   - **re-check:** a newer map arrived while the job ran: re-check, then cut or discard;
   - **unchanged:** same waypoints from A on: publish nothing;
   - **discarded plan from a standstill:** plan again at once (the bug found in attempt 1's first
     Gazebo run).
4. **Splices refused.** hopcopter refuses a splice once it has committed past A. The planner sees
   that in `ApexDecision`'s `path_id` and `land_index`, and reverts to the plan the robot flies.
5. **Kept as they are:**
   - the re-check of the flown plan and the cut;
   - DELETE for a hold or a bad next landing;
   - planning from a standstill at a frontier the robot reached (now only when no plan came in
     time).
6. **The goal becomes measured.** Today that is a DELETE and a fresh plan. In v2 the next job from
   A simply targets the goal: a splice, no stop.
7. **`replan.mode`.** `stop` keeps today's behaviour exactly; `faster` turns on v2. The default
   stays `stop` until v2 passes in Gazebo.

## 6. What to reuse from `FASTER-attempt-1`

**Port:**
- `HoppingAStarPlanner::set_start_arrival` (moving start) and its plan_check case;
- `FasterScheduler` in `replan_core.*`, without exits: hand-over, gates, history and revert,
  release at A, and the standstill-discard fix;
- HopPlan's `base_path_id`, `splice_index` (and `safe_index`, set to the plan's last waypoint, or
  dropped);
- hopcopter's marker/HopPlan pairing and `WaypointTracker.splice`, with its 5 tests;
- `replan_loop_check`, the offline closed loop, and `sim_world.hpp`.

**Drop:**
- `cost_to_go.*`;
- exits (`ExitParams`, `exit_cost`, `ended_at_exit`) and the cost-to-go heuristic;
- `faster.heuristic_weight`;
- `plan_stop` (the braking branch);
- the route drawing in the snapshot.

## 7. Steps

Each step is checked before the next.

1. **Revert** (done 2026-11-17). Parity byte-identical to the pre-attempt baseline, plan_check
   and mapper_check outputs unchanged, 179 hopping_robot tests pass.
2. **Moving start.** Port `set_start_arrival`. Checks:
   - parity byte-identical;
   - from waypoint 1 of the pinned low_wall plan, with its arrival, the search reproduces that
     plan's own tail;
   - plan_check passes.
3. **Shared target selection** (refactor only). Check: every plan_check and `--lidar-maps` output
   identical.
4. **Scheduler without exits.** Port the scheduler: jobs run from A to the shared target, with the
   gates of §5. Check in plan_check:
   - its first plan from a standstill is identical to today's on each LiDAR map;
   - a plan, then a splice from A, keeps waypoints 0..A;
   - the hand-over table;
   - a discarded standstill plan is followed by a new one.
5. **Splices end to end:** HopPlan fields, hopcopter adoption, tracker tests (184).
6. **Offline closed loop:** `replan_loop_check`, `faster` against `--stop`, on every world, with
   today's search times.
7. **Gazebo:** low_wall, slope_30deg (look-out hop), maze, lilypads, slanted_pads. Compare with
   `replan.mode:=stop`.

## 8. Pass criteria

- **The targets are today's.** On each world, the targets of the faster mode's plans are the
  frontier cells or goal that `stop` mode would choose from the same start. slope_30deg goes up
  the ramp.
- **No world gets worse.** Every world reached with `stop` is reached with `faster`, the maze
  included.
- **Fewer stops.** Fewer hops in place from goal to arrival, most of all where the map grows ahead
  of the robot (lilypads, slanted_pads).
- **Splices fly.** In Gazebo, `refused` and `late` are rare in `replans_*.csv`, and
  `tilt_needed_deg` after a splice stays within the 20° landing cap.

## 9. Risks

- **The arrival at A differs from the plan.** hopcopter lands off its waypoints by a few cm and
  re-solves each takeoff. The braking tilt guard covers small differences. Watch the retries after
  splices.
- **Slow searches.** With today's 0.5–9 s searches, A lies several hops ahead, and some plans come
  late. The robot then stops at the frontier as today: no worse, but less gained. The other agent's
  speed work matters most here.
- **Frontier switching.** Plans from different A's may pick frontier cells on different sides of
  an obstacle, and the robot could zigzag. Decide after the sim (§10).

## 10. Open choices

- **Churn rule:** accept a new plan only if its end is no farther from the goal than the current
  plan's end, unless the current plan fails its re-check. Off until the sim shows zigzag.
- **Braking at the frontier:** each plan ends in a stop, so its last hop or two are shaped to
  brake. With timely replans the robot never flies them. A FASTER-style braking branch would avoid
  the shaping, but it changes how the search ends. Not in v2 unless the sim shows it's needed.

## 11. Implementation and results (2026-11-17)

**What was built** (attempt 1's pieces where they fit, §6):
- `HoppingAStarPlanner::set_start_arrival` (moving start) and `set_cancel` (a search gives up
  soon after its flag turns true; momentum-aware search only). Unset, nothing changes: parity
  byte-identical.
- `plan_targets()` (frontier.hpp): the node's target choice, moved out of the node; both modes
  call it.
- `replan_core.hpp`: `run_job` = today's search from A (with A's arrival when moving) to
  `plan_targets()` from A, spliced after base[0..A]; `FasterScheduler` from attempt 1 without
  exits, its standstill-discard fix included.
- The node's `replan.mode` (default `stop`), `faster.*` timing parameters, HopPlan
  `base_path_id`/`splice_index`, A drawn in the plan PNG.
- hopcopter's splice adoption and `WaypointTracker.splice` (184 tests), and
  `replan_loop_check`.

**Departure from the plan: cancelling searches.** The first offline run showed one search blocking
the next. On slope_30deg a DELETE came while a 9 s search from A ran; the standstill plan after
it could start only when that search ended, 4.4 s later than in stop mode. The maze and cliff_gap
lost a hop the same way. The scheduler now cancels a running search whose plan changed, or that
the robot no longer needs (it hops in place). Cancelling every search that would be late made
things worse: the search-time estimate then never learned a search's real length, A stayed too
close, and on the stairs five searches in a row were cancelled a hop later (85 s instead of 26).
A late search therefore runs on. A cancelled one only raises the estimate to the time it ran.

**Offline checks.**
- `ballistic_parity_test` byte-identical to before attempt 1.
- `ballistic_plan_check --lidar-maps`: every earlier case gives the same output as before
  (including "LiDAR map stairs: FAIL", a landing off the real height, which failed before). The
  new cases pass:
  - the moving start reproduces the pinned low_wall plan's tail;
  - the hand-over table;
  - a plan, then a splice: the plan is today's, the splice keeps waypoints 0..A, and its target
    is today's target from A;
  - planning again after a discarded standstill plan;
  - a standstill job on each LiDAR map gives today's plan exactly. On slope_30deg the target is up
    the ramp (3.45, −1.95, terrain 1.70 m).
- `mapper_check` unchanged.
- A node smoke test (fake hopcopter, isolated ROS domain) reached its goal through four splices,
  none refused.

**Closed loop** (`replan_loop_check`, modelled search times; time from goal to arrival, hops in
place after the robot first moved):

| World | `--stop` | faster |
|---|---|---|
| flat | 5.8 s (0) | 5.8 s (0) |
| low_wall | 7.8 s (0) | 7.8 s (0) |
| stairs | 50.5 s (35) | **38.9 s (24)** |
| slope_30deg | 47.0 s (23) | 47.0 s (23) |
| cliff_gap | 42.3 s (24) | 42.3 s (24) |
| maze | 21.0 s (8) | **20.1 s (7)** |
| lilypads | 24.0 s (9) | **20.3 s (8)** |
| slanted_pads | not reached | not reached |

slanted_pads is reached in neither mode: today's search finds no plan from the start on its LiDAR
map (plan_check's "no plan" too). No splice was refused, and no landing or arc met the real
terrain wrongly. Every plan's target was the one stop mode would choose, and slope_30deg goes up
the ramp.

**Reading.**
- **Never worse, sometimes better.** The gain is largest where the map grows ahead of the robot
  (stairs, lilypads).
- **Today's searches are slow.** They take 2–13 s, so A is often past the end of a frontier plan
  and the robot still stops there. Faster searches (the other agent's work) are what turns most of
  those stops into splices.
- **Results are sensitive to timing.** Without cancellation, stairs took 26.4 s and lilypads 14.7 s
  but slope 51.4 s: when a plan starts changes the map it sees, and so its route.
- **Not yet done:** Gazebo runs (§7 step 7), then making `faster` the default.

## 12. Gazebo runs and the fixes they needed (2026-11-17)

The first runs in Gazebo (maze, slope_30deg) stalled: each plan waited on a search of 8–32 s
(~2.2 ms per expansion with Gazebo and FAST-LIO on the CPU), and on the slope the map changed
during the search, the re-check discarded the plan, and the next search took as long. Fixed
without changing any plan (CHANGELOG, Fixed): the search uses 6 threads and the energy bound in
its heuristic (docs/faster_planning.md E4, E1), and runs at nice 5 so FAST-LIO keeps its CPU (a
starved FAST-LIO jumped 1.0 m in one cliff_gap run and the robot fell into the gap). The scheduler
also no longer deletes a plan over the arc of the hop hopcopter has already decided, and does not
republish a released plan equal to the active one.

Headless Gazebo (`gz sim -s`, Play by service, the README's goals and look-out hops), four runs
per world: slope_30deg, cliff_gap, maze and low_wall reached their goals in all 16, in 16–32 s
with everything on (table in the CHANGELOG). Searches on the move take 0.01–1.8 s, so most plans
now go out as splices while the robot flies.

