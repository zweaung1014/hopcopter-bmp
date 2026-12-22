# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

Perception-informed autonomous navigation for **Hopcopter**, a Crazyflie-based monopedal
hopping robot, simulated in Gazebo Harmonic and driven by a ROS 2 Humble pipeline. A goal
pose (typed as a ROS command or spoken in natural language) is turned into a global path of
physically feasible parabolic hops by a hopping-aware **A\* ballistic planner** over a 2.5D
elevation map, and the `hopcopter` node flies the robot along it by commanding
roll/pitch/yaw/thrust through a hop cycle. **The robot HOPS** — it is airborne between
waypoints and the controller works in phases, so almost every timing question ("when is a
waypoint chosen?") resolves to "at a particular jumping state."

**This branch (`hardware`) also runs it on the real robot** (docs/hardware_plan.md; README,
"Running on Hardware"): Vicon, or FAST-LIO fused with the IMU, for the state
(`hopcopter_state`), the real Mid-360, crazyswarm2 over the radio, and an operator gate (Start,
emergency stop, watchdogs). The sim's values stay the code's defaults; the robot's are in YAML
files and `hardware.launch.py`.

### How planning works

The shipped pipeline plans on a **2.5D elevation map** — a grid of elevations where each move
is a physically feasible parabolic hop. `ballistic_motion_planner/` (C++ ROS 2 node) is the
live planner; it was ported from the standalone Python implementation in
`hopcopter-ballistic-planning/`, which **remains in this repo as reference context only**: it
is not built, launched, or imported by the simulation, and nothing in `ros2_ws/` depends on
it. Read its own `CLAUDE.md` (thorough, 579 lines) and `docs/planner.md` before changing the
algorithm. Do not "fix", refactor, or wire up the standalone copy unless explicitly asked.

The elevation map comes from one of two sources, both on `/elevation_map`:
- `elevation_map_publisher/` publishes a **known**, hand-made map of each world (the known-map
  mode, for controller work);
- `hopcopter_perception/` builds it from the **LiDAR**: Gazebo's Mid-360 → FAST-LIO →
  `lidar_elevation_mapper` (docs/lidar_mapping_plan.md). The known map then goes on
  `/elevation_map_known`, as the ground truth the LiDAR map is scored against.

An earlier 2D pipeline (an OMPL RRT\* global planner plus a PCL landing-point local planner) has
been **removed** — do not reintroduce it.

## Repository layout

Everything is one flat git repo — there are **no submodules**. `crazyflie-firmware/`,
`crazyflie-lib-python/`, `crazyflie-clients-python/`, and `ros2_ws/src/crazyswarm2/` are
vendored upstream trees, checked in and locally modified (notably the Gazebo model and world
under `crazyflie-firmware/tools/crazyflie-simulation/`, and crazyswarm2's `crazyflie_server.py`,
which takes a `<name>/ext_pose`, with the robot's `config/crazyflies_hw.yaml`). The project's own
code is:

| Path | What it is |
|---|---|
| `ros2_ws/src/ballistic_motion_planner/` | C++ hopping-aware A* planner (`ballistic_planner_node`) |
| `ros2_ws/src/hopcopter_msgs/` | `HopPlan` / `PlannedHop` messages: each planned hop's takeoff |
| `ros2_ws/src/elevation_map_publisher/` | C++ publisher of the known 2.5D `/elevation_map` (`elevation_map_publisher_node`); the scenarios' maps in a header (`scenarios.hpp`) |
| `ros2_ws/src/hopcopter_perception/` | The LiDAR pipeline: `lidar_sim_adapter`, `gz_truth_tf`, `lio_anchor`, `lidar_elevation_mapper`, FAST-LIO's config, the bridge YAML, `lidar_mapping.launch.py`, `mapper_check`. On the robot: `hopcopter_state`, `vicon_scan_deskew`, `state_check`, `hardware.launch.py`, `config/{hardware.yaml,fast_lio_hw.yaml,mid360_hw.json}`, and `patches/` (FAST-LIO's) |
| `ros2_ws/src/hopping_robot/` | Python hop controller (`hopcopter`) + `JumpLib`/`RisLib`; `config/hopcopter_hw.yaml` (the robot's parameters) |
| `ros2_ws/src/nlp_goal_interface/` | Python Claude-powered goal parser (`nlp_goal_node`) |
| `ros2_ws/src/tf_transform_broadcast/` | Python TF broadcaster |
| `ros2_ws/src/tutorial_interfaces/`, `pc2tocustom/` | Livox custom point messages (legacy path, not in the live pipeline) |
| `crazyflie-firmware/tools/crazyflie-simulation/simulator_files/gazebo/` | SITL launch scripts, world, and the robot model **jinja template** |
| `hopcopter-ballistic-planning/` | Reference-only standalone Python 2.5D ballistic planner (the port source) |

## Build and run

```bash
cd ~/hopcopter-bmp/ros2_ws
source /opt/ros/humble/setup.bash
colcon build                                          # full workspace
colcon build --packages-up-to ballistic_motion_planner   # the planner and hopcopter_msgs (builds Release by default)
source install/setup.bash                             # required in EVERY terminal
```

Python packages (`hopping_robot`, `nlp_goal_interface`, `tf_transform_broadcast`) are
`ament_python`; changes still need a `colcon build` + re-source because the nodes run from
`install/`.

Running the simulation takes **seven terminals**, each sourced as above; `README.md` has the
exact commands in order (Gazebo SITL → cflib server → IMU/odom `ros_gz_bridge` →
`elevation_map_publisher` → `ballistic_planner_node` → `hopcopter`). With the LiDAR map it takes
five: Gazebo with `-H`, the cflib server, `ros2 launch hopcopter_perception lidar_mapping.launch.py
scenario:=<world>` (in place of the bridges and the map publisher), the planner and hopcopter.
FAST-LIO and the Livox driver are overlays outside the repo: source `/opt/ros/humble` →
`~/ws_livox/install` → `~/fastlio_ws/install` → `ros2_ws/install` (FAST_LIO_ROS2 at `18418bc`;
on the robot with `hopcopter_perception/patches/fast_lio_ros2_hopcopter.patch` applied). On the
real robot it takes four terminals: `crazyflie_server` with `crazyflies_hw.yaml` and
`teleop:=False`, `ros2 launch hopcopter_perception hardware.launch.py state:=vicon|lio
map:=known|lidar`, and the planner and hopcopter with `--params-file` their `*_hw.yaml` (README,
"Running on Hardware"). `state:=` picks everything the robot relies on, the map included:
`vicon` runs no FAST-LIO, `lio` uses no Vicon.
Nothing starts moving
until **Play** is pressed in the Gazebo GUI. A goal then goes in either by publishing
`/goal_pose` directly or by running `nlp_goal_node`.

There is **no test suite for the simulation**. The `test/` directories in the Python packages
contain the stock ament flake8/pep257/copyright linters, plus hopping_robot's
`test_waypoint_tracker.py`, `test_push_controller.py`, `test_takeoff_solver.py`, `test_touchdown.py` and `test_heading.py`. Run them with
`cd ros2_ws/src/hopping_robot && /usr/bin/python3 -B -m pytest -p no:cacheprovider test/test_waypoint_tracker.py test/test_push_controller.py test/test_takeoff_solver.py test/test_touchdown.py test/test_heading.py test/test_operator_gate.py`.
They cover waypoint decisions, the braking tilt guard, the push cutoff, and the takeoff solve
(each solved hop lands on its target, also under an independent step integration; the guards; the
clearance re-check, also on a LiDAR map's composed field and with its edge allowance), and the
heading helpers (docs/yawfix_report.md), and the robot's operator gate (Start, the latched stop,
the watchdogs, the firmware parameter lists), 195 tests in all. The planner has two
offline executables (no ROS graph): `ros2 run ballistic_motion_planner ballistic_parity_test`
(the reference search against the Python port; its output must stay byte-identical) and
`ballistic_plan_check` (the momentum-aware search on 15 cases: landing tilts, the expected plans,
and the controller's leg-angle guard and push capacity with real speeds for η 0.71–0.85; then 5
partial LiDAR maps; ~2 min, exits 1 on a failure; `--lidar-maps <dir>` also plans on the maps
`mapper_check --map-out <dir>` writes and checks each landing against the real terrain).
`ros2 run hopcopter_perception mapper_check` flies a simulated Mid-360 along each world's
known-map plan and scores the map it builds (~1 min, exits 1 on a failure; it also reports
phantom cells, and `--shift 0.03` moves the lattice off the worlds' faces).
`ros2 run hopcopter_perception state_check` checks `hopcopter_state`'s pieces offline (under a
second, exits 1 on a failure): the LIO + IMU fusion on a simulated hopping flight (with and
without FAST-LIO's velocity, the IMU unclipped and clipped at 8 g; the velocity at each apex and
0.15 s after each liftoff), the Vicon packet parser, and scans placed on Vicon poses
(`scan_deskew.hpp`: every point within 3 mm of its surface while the robot hops, against one pose
per scan and a 5 ms clock error; the gap, wait and too-old guards). Everything else is verified by running
the sim and inspecting the CSVs it writes (below).

### Analysis scripts (run from the repo root, not the workspace)

```bash
python graph_results.py              # latest data/data_rrt_star/ path, XY plot (historical RRT* runs)
```

> `visualize_local_planner.py` and `local_planner_description` are leftovers from the removed
> RRT*/local-planner pipeline and only apply to historical `data/data_local_planner/` logs.

Both default to the newest CSV in the relevant `data/` subdirectory. Note their axis
convention: **+x is drawn vertically up, +y horizontally left.**

For the live pipeline, `python visualize_rpy.py` plots commanded vs actual attitude and
`python calibrate_hops.py` reports g′, η per stance, the odom twist frame, push thrust, cutoff
latency, `/cf_1/pose` error, and the push cutoff's lead, apex error and capacity. It also shows each
steered hop against the takeoff solve and the plan, landing error against hop length, and refits
the stance model (stage 4). Both read hopcopter's newest per-tick
`data/data_ballistic_planner/position_attitude_tracking/attitude_*.csv` and need pandas (the repo
`.venv`, not `/usr/bin/python3`). Per-apex decisions go to `hop_tracking/apex_decisions_*.csv`.

## Architecture

```
/elevation_map ──▶ ballistic_planner ──▶ hopcopter ──▶ /cf_1/cmd_vel_legacy
  (2.5D GridMap)     ▲                     (roll/pitch/yaw/thrust)
                     │
                /goal_pose  ← ros2 topic pub, or nlp_goal_node
```

**1. `ballistic_planner_node`** (`ballistic_motion_planner/src/ballistic_planner_node.cpp`)
subscribes to the 2.5D `/elevation_map` (`grid_map_msgs/GridMap`, transient_local), the robot
pose (`topics.pose`: `/cf_1/pose`; on the robot `/hopcopter/pose`, `config/planner_hw.yaml`), and
`/goal_pose`. On each goal it runs a hopping-aware **A\*** search over the elevation
map (each move a physically feasible parabolic hop) and publishes the path **once** on a
hand-made map. On a LiDAR map it re-checks the rest of the plan on every map update. When a hop
fails, it cuts the plan before it and searches on from there in the background while the robot
flies the good hops (`replan.cut`, docs/replan_cut_plan.md); a bad next landing still replans from
a hold (3b below). The path travels as a `Marker` SPHERE_LIST (id=400) on `/ballistic_trajectory`
(**waypoints travel as marker points, not a `nav_msgs/Path`**), with the robot's position at
planning time on `/trajectory_start_position`. Per-waypoint z is the **`target_apex`** of the
hop that lands on that waypoint — the planned apex height above that hop's takeoff ground
(`apex_drop + Z`) — and `output.hover_offset` (0.8 m) for the start point, which no hop lands
on. It is a relative height, not a world z. Just before the marker pair, with the same stamp,
it publishes `hopcopter_msgs/HopPlan` on `/ballistic_hop_plan`: each hop's heading, leg angle
α_leg, v_h, target apex and injection, its expected arrival velocity, and the landing attitude
and tilt that redirect the robot into the next hop. hopcopter logs every commanded takeoff and
landing against it. The node works entirely in the world frame and does not use TF or the LiDAR (only the map built
from it).

By default (`search.momentum_aware`, with the robot's parameters from
`ballistic::robot_params()`) the search models the robot that flies the plan: a vertical push,
so the leg alone supplies v_h and hops keep α_leg ≥ 42°; at most 4 J/kg and one 30000 push per
hop; a 20° cap on every landing's tilt under the stance model (k2 2.469; hopcopter now uses
stage 4's refit, which needs less tilt for the same turn), with the start
a vertical arrival and a stop required at the goal; and 4 "banking" angles per hop besides the
least-injection one. Off, it is the reference port, unchanged. `PlannerParams`' own defaults
are the reference planner's, which `ballistic_parity_test` uses; the node's are the robot's. Each plan also writes `snapshot_<stamp>.json` to
`data/data_ballistic_planner/vis_planned_path/`. The node then starts
`scripts/visualize_planned_path.py` in the background, which renders `planned_path_<stamp>.png`
with the same layout as the reference `main.py`, plus a side view of each hop (arc, inflated
terrain and clearance from the planner's own `arc_samples`). Turn this off with `output.render_png:=false`.

**2. `hopcopter`** (`hopping_robot/hopping_robot/hopcopter.py`) follows the path one waypoint
per hop. It consumes the marker (id=400) into a `WaypointTracker` (`JumpLib/waypoint_tracker.py`,
pure Python, unit-tested in `test/test_waypoint_tracker.py`). At each steering apex (3 → 1), at
most once per real touchdown, the tracker decides from the predicted **foot** landing point P
(LSE's CoM prediction minus the leg along the planned landing attitude) where the next hop aims:
- **track:** P is within `reach` (0.8 m) of the waypoint this flight was aimed at, so aim at the
  next one with its `target_apex`;
- **retry:** P missed it, so aim at it again; after two retries, **hold**;
- **goal:** on the last waypoint, hop in place there;
- **idle:** no path yet, hop in place at the start.

A new path re-syncs to the waypoint nearest P, and the tracker catches up past waypoints the
robot overshot. A DELETE keeps the current path unless no ADD follows within 0.5 s. There is no
distance pop and no counter, so a missed apex costs one hop. Hops in place use `desired_rel_z`
(0.8 m), a ROS parameter that can change mid-run
(`ros2 param set /hopcopter desired_rel_z 1.0`).

The chosen target apex is what the next climb's push aims at, which is how hop height follows
the plan (warm-up hops use `desired_rel_z`). `PushController` (`JumpLib/push_controller.py`,
unit-tested in `test/test_push_controller.py`) arms one push per real stance (IMU above 5 g for
10 ms, climbing faster than 1 m/s, never in flight) at PWM 30000 (0.81 g, below hover). It cuts the
push as soon as the coast will reach the target:
`(z − z_lo) + v²/(2g′) + v·(a_T/g′)·t_lead ≥ H`, where z_lo is the liftoff CoM height
(`leg_length`), v the differentiated-pose vertical speed, g′ 9.55, and t_lead 0.026 s (thrust
still arriving after the cut, plus half a tick). A push is capped at 0.4 s. In place it lands
within ±3 cm of the target. `JumpingHeightController` is no longer used. The push target is the
apex above the ground the hop takes off from (the cached elevation map).

The takeoff itself is solved at the apex (`JumpLib/takeoff_solver.py`, `HopModel`, unit-tested in
`test/test_takeoff_solver.py`; stage 4). The push is level, so the leg alone supplies the
horizontal speed: it launches at √η·|v_in| along a direction the stance model (fcn1) reaches from
the landing attitude. The solve finds the leg launch whose landing hits the next waypoint at its
target apex, from the predicted foot touchdown P and arrival velocity v_in. Its forward model
includes the stance's CoM shift, the push's horizontal kick while the body is still tilted after
liftoff, the finite push's slower climb, and the g′ of a fall steered to the next landing tilt.
Its constants were measured in stages 0–4: k1 1.5; k2 2.53, or 2.70 after a near-vertical arrival;
η 0.77–0.81, growing with the redirection; kick 6.69 m/s². See `CHANGELOG.md`.

Guards on the solved takeoff:
- the leg alone overshooting the apex takes the steep no-push root;
- a hop the leg cannot fly above 40° of leg angle hops in place first, high enough to fly it next
  time (the tracker counts that as a retry);
- a hop from off its waypoint re-checks the planner's clearance on the cached map and flies at the
  least apex that clears;
- `HopModel.limit_tilt` (braking tilt guard) rotates a takeoff that needs more than 20° of landing
  tilt toward continuing the arrival.

**Sim and robot.** hopcopter's inputs and constants are parameters whose defaults are the sim's:
`topics.odom`/`topics.imu`/`topics.cmd`, `velocity_source` (`diff`: the odometry's pose
differentiated, the sim; `odom`: the state's twist, the robot), `thrust.idle/push/off` and
`thrust.apex_reset`, `push.*`, `model.*` (HopModel), `g_fall`, `leg_length`, `mass`, `state.*`
(JSTO), `energy.motor_model`, `data_dir`, `debug_prints`. `config/hopcopter_hw.yaml` sets the
robot's. With `start.mode` `button` (the robot), `JumpLib/operator_gate.py` (unit-tested in
`test/test_operator_gate.py`) sends only `thrust.off` until Start: gamepad button 1 or
`/hopcopter/start`, refused until the state is fresh, `lio_anchor`'s latched
`/hopcopter/anchor_ready` has come, and `crazyflie_server` has listened for 1 s. Start sets
`firmware.on_start` (`sensfusion6.gc=0`) through `crazyflie_server`'s parameters, then idles for
the drop. Button 0, `/hopcopter/stop`, Ctrl-C or a watchdog (no state for 50 ms, a 0.3 m jump in
one tick, a 75° tilt, a gamepad silent for 0.5 s) sends `thrust.off` and `firmware.on_stop`, and
latches until hopcopter restarts. It also sends `/cf_1/ext_pose` at 10 Hz (the base's
orientation, position 0, as the reference did). In the sim (`auto`) none of it acts.

`LinearJumpingController.jumping_planning` (and its `velocity_gain` 0.85) is no longer used.
Control runs on a 100 Hz timer (`RPYT_commands`) around `JumpingStateTrackerOnboard`
(`JumpLib/jumping_tools.py`), whose `jumping_state` is the clock for the whole system:

- **1 — falling/ballistic:** idle thrust, attitude held at the landing attitude the solve commands.
- **2 — stance:** foot down, inverted-pendulum swing, unpowered.
- **3 — climbing:** powered thrust; a new hop begins here.

After the apex (3 → 1) it predicts the touchdown: the odom twist rotated to world frame, the fall at
the landing tilt's g′ marched over the cached map (`JumpLib/touchdown.py`, every 0.05 m or 0.1 s, also checking each surface it passes the far rim of) to
where the foot first meets the ground, so a pad between the apex and a gap's floor is not missed. It then decides the waypoint,
solves the takeoff, and commands the landing attitude as roll/pitch. Each decision is a row in
`hop_tracking/apex_decisions_*.csv`, with the planned (HopPlan) and commanded values side by side.

**3. `elevation_map_publisher_node`** (`elevation_map_publisher/`) publishes the **known** 2.5D
map on `/elevation_map` (`grid_map_msgs/GridMap`, transient_local so late subscribers still get
it). The scenario is selectable by parameter: `low_wall`, `flat`, or `stairs`,
`slope_30deg`, `cliff_gap`, `maze`, which mirror the reference maps (all but the slope
and maze edited so the robot can plan them), `lilypads` (2 m platforms and pads, no reference file; spawn with `-z 3.4`), and `slanted_pads`
(the same platforms with seven 12–20° sloped pads in a forced zigzag; `-z 3.4`). Each has a Gazebo twin `worlds/crazysim_<scenario>.sdf`,
placed so the reference START is world (0, 0). The README's "Other worlds" table has the goals. `ballistic_planner_node`
cannot plan without it. `hopcopter` caches it too: the ground under each predicted touchdown and
takeoff, and the clearance re-check. With the LiDAR pipeline (3b) it publishes on
`/elevation_map_known` instead (`topic:=`), as the mapper's ground truth.

**3b. `hopcopter_perception`** (the LiDAR map; docs/lidar_mapping_plan.md has the design and
CHANGELOG.md the reasons for its parameters):
- **Sensors.** The model's LiDAR is a Livox Mid-360 mounted upside down 0.4 m above the base
  (frame `cf_0/lidar`, rolled 180°): 10 Hz, 512 × 40 rays over −52…+7°. Its IMU is a second
  `imu` sensor at the same pose, at 1 kHz. The base_link IMU is unchanged.
- **`lidar_sim_adapter`.** The finite points outside 0.3 m go to `/lidar/points` (the mapper's)
  and every 3rd of them to `/lio/points` (FAST-LIO's). The IMU is averaged to 200 Hz on `/lio/imu`
  (a real IMU's anti-aliasing; Gazebo's instantaneous samples alias a stance), and can be clipped
  at the sensor's range.
- **FAST-LIO** (`fastlio_mapping`, `config/fast_lio_sim.yaml`) publishes `camera_init → body`.
- **Hold and release.** `sitl_singleagent.sh -H` holds the robot with a DetachableJoint (a hidden
  static parent model) until `lio_anchor` publishes `/cf_0/release`. `lio_anchor` does that once
  FAST-LIO has run for 1 s, after publishing the static `world → camera_init` from one held pose
  (T(world ← imu, Gazebo) · T(camera_init ← imu, FAST-LIO)⁻¹). It logs FAST-LIO against Gazebo
  to `data/data_lio/`. `gz_truth_tf` puts Gazebo's pose in TF (`world → cf_0/base_link →
  cf_0/lidar`).
- **`lidar_elevation_mapper`** looks each cloud's pose up in TF at its stamp:
  - on FAST-LIO, the raw scan read as `body`;
  - with `pose_source:=gazebo`, the scan in `cf_0/lidar` on Gazebo's pose.

  It ignores points on vertical faces where a cell has ground hits, and credits a hit that would
  raise a cell to the neighbour whose edge it came from (docs/lidar_map_quality_plan.md, Fix 2).
  It publishes `/elevation_map` at 2 Hz with layers `elevation` (NaN = no usable height),
  `upper_bound` (NaN = no ray bounds it), `variance` and `hits`. Foot contacts from hopcopter
  (`/hopcopter/foot_contact`) are near-certain heights, and the first one fills a 0.6 m start disk.
  It scores itself against `/elevation_map_known` (`data/data_elevation_map/`).
- **The map contract.** A map with an `upper_bound` layer is a LiDAR map:
  - an unseen cell with a bound is terrain at the bound for the clearance tests (planner and
    hopcopter) but never a landing;
  - an unseen, unbounded cell is OBSTACLE;
  - landings keep 0.3 m from unseen cells, and 0.1 m further from steep edges that drop 0.3 m or
    more (none on the stairs);
  - an edge is a jump over 0.153 m per cell: 60° less `standable.lidar_steep_noise` (0.02), in the
    planner and in hopcopter's clearance re-check, so the stairs' 0.18 m risers stay edges under
    the map's noise. A hand-made map keeps the exact 60° (0.173 m);
  - a hand-made map (no layer) keeps every finite cell landable.

  On a LiDAR map the planner also refuses an unmeasured start, makes frontier plans to goals not
  yet seen, and cuts the plan when the map invalidates it (or, for a bad next landing, holds and
  replans; `/hopcopter/apex_decision` tells it which hops remain and when the robot hops in place).
- **Clocks.** The perception nodes run on sim time (`/clock` from the bridge); the planner,
  hopcopter and `elevation_map_publisher` on wall time, as before. On the robot everything is on
  wall time; without PTP the Livox driver stamps each packet with the host's clock.
- **On the robot** (`hardware.launch.py`, docs/hardware_plan.md):
  - livox_ros_driver2 (`/livox/lidar` CustomMsg, `/livox/imu` in g, `config/mid360_hw.json`);
    the mount's static TFs from `config/hardware.yaml` (`hopcopter/base_link` → `livox_frame` →
    `hopcopter/livox_imu`, FAST-LIO's body); `joy_node`; and, by `state:=`:
    - `vicon` (Vicon only, no FAST-LIO): **`vicon_scan_deskew`** places each point of the raw
      `/livox/lidar` on the Vicon pose (`/hopcopter/pose`) at its own time, interpolated, times
      the mount (`include/hopcopter_perception/scan_deskew.hpp`), and publishes
      `/hopcopter/cloud_world` in `world`; the mapper reads it with its rays from `livox_frame`.
      A point at LiDAR time t uses the pose at t + `vicon.scan_time_offset` (both stamps are the
      host's receive time); a scan across a Vicon gap over `vicon.scan_max_gap` (50 ms) is
      dropped. Built only when `~/ws_livox` is sourced (it reads the Livox CustomMsg);
    - `lio` (FAST-LIO only, no Vicon): FAST-LIO with `config/fast_lio_hw.yaml` (Livox
      CustomMsg, so it undistorts each scan; patched by `patches/`), anchored by `gravity`; the
      mapper on `/cloud_registered_body`.
  - **`hopcopter_state`** publishes `/hopcopter/odom` (the pose in the world, the twist in
    base_link axes: `/cf_0/odom`'s conventions), `/hopcopter/pose`, `/hopcopter/imu` (the
    Livox IMU in m/s² in base_link axes: `/cf_0/imu`'s) and TF `world → hopcopter/base_link`.
    `mode:=vicon`: Vicon Tracker's UDP object stream (port 51001,
    `include/hopcopter_perception/vicon_udp.hpp`), the velocity over 20 ms of Vicon frames.
    `mode:=lio`: FAST-LIO's pose fused with the IMU at 200 Hz
    (`include/hopcopter_perception/lio_imu_fusion.hpp`, an error-state filter that replays the
    IMU after each late pose), with the IMU's lever arm; silent once FAST-LIO is for 0.3 s.
  - **`lio_anchor`** has two more modes: `gravity` (up from the IMU at the hold, z = 0 at a
    floor plane fitted below the robot or `gravity.base_height` under the base, x along its
    heading) and `none` (no anchor: ready at once; the hardware launch's `state:=vicon`). In `lio`
    mode the truth is Gazebo's (the sim); the hardware launch no longer uses it.
    Every mode publishes the latched `/hopcopter/anchor_ready` that hopcopter's Start waits for.

**4. `nlp_goal_node`** (`nlp_goal_interface/`) is a terminal REPL that calls the Anthropic
API with two tools (`extract_coordinates`, `approach_object`) and publishes the result on
`/goal_pose`. It needs `ANTHROPIC_API_KEY` in the environment; the model comes from
`NLP_GOAL_MODEL`. Its `SCENE_OBJECTS` table (chair, prius) is **hand-mirrored from
`crazysim_default.sdf`** and silently goes stale if the world moves.

**5. `tf_transform_broadcast`** publishes `world → crazyflie_0/base_link` from `/cf_1/pose`
plus the static sensor frames. It is **not** required by the ballistic pipeline (the planner
and controller work in the world frame) but is kept for RViz and legacy consumers.

## Things that will bite you

- **Two namespaces for one robot.** `cf_0` is the **Gazebo** side (`/cf_0/lidar/points`,
  `/cf_0/imu`, `/cf_0/odom`, bridged by `ros_gz_bridge`); `cf_1` is the **crazyswarm2/cflib**
  side (`/cf_1/pose`, `/cf_1/cmd_vel_legacy`, `/cf_1/imu`), named by
  `ros2_ws/src/crazyswarm2/crazyflie/config/crazyflies.yaml`. `hopcopter` subscribes to both
  and the mismatch is intentional — do not "normalize" it. On the robot `/hopcopter/*` takes
  `cf_0`'s place, and `cf_1` stays (`crazyflies_hw.yaml` names the real Crazyflie `cf_1`).
- **Sim defaults, robot YAMLs.** Do not change a code default for the robot: set it in
  `hopcopter_hw.yaml`, `planner_hw.yaml`, `hardware.yaml` or `fast_lio_hw.yaml`. The sim must
  keep running from the defaults (docs/hardware_plan.md, D6).
- **The robot's ESCs are bidirectional:** PWM 32750 is zero thrust and 0 is off. Its idle is
  33750 and its push 44750 (`hopcopter_hw.yaml`); the sim's 1000 and 30000 would be reverse
  thrust there. On the robot crazyswarm2 runs with `teleop:=False`: its teleop node reads the
  same `/joy` and would publish its own `cmd_vel_legacy`.
- **Run logs go to `$HOPCOPTER_DATA_DIR`**, by default `~/hopcopter-bmp/data` (hopcopter's
  `data_dir`, the planner's `output.data_dir`, the perception nodes' `data_dir`, and the
  scripts). They used to be hardcoded to `/home/zweminhtetaung/hopcopter-bmp/data`.
- **Edit the model template, not the model.** The robot's SDF is generated at launch by
  `jinja_gen.py` from `models/crazyflie/model.sdf.jinja` into `/tmp/crazyflie_0.sdf`. Changes
  to `model.sdf` are discarded. The LiDAR is an upside-down Mid-360 (the 15°-pitched 2048 × 64
  sensor of CHANGELOG 2.4.0 is gone). `jinja_gen.py` passes the environment to the template:
  `LIDAR_IMU_RATE`, `LIDAR_IMU_NOISE`, `LIDAR_RATE` and `LIDAR_RANGE_NOISE` change the sensors.
- **FAST-LIO's IMU queue is 10 deep, on the thread that processes scans.** A scan slower than
  50 ms can drop a touchdown's IMU samples, and the pose jumps. That is why the adapter sends
  FAST-LIO every 3rd point: keep its scans fast (median 18 ms) if you change the LiDAR or the
  config. Likewise keep the LiDAR IMU averaged: raw 200 Hz Gazebo samples alias the stance.
- **`CHANGELOG.md` records why parameters have their values.** Consult it before retuning the
  ballistic planner or the hop controller; several defaults look arbitrary and are not.
- **hopcopter sends zero thrust for one tick at every apex, on purpose.** The firmware resets its
  attitude PIDs whenever the thrust setpoint is 0 (`controller_pid.c`). Without the reset, the
  integrators wound up while the idle motors could not level the body after a short push, and the
  fall then overshot its landing attitude by 1–1.5°, which put continuing hops 0.1–0.3 m short.
- **Pitch signs in the per-tick CSV.** `act_pitch_deg` is the negative of the convention of
  `des_pitch_deg` and of hopcopter's commands: a body tracking its command logs
  `act_pitch_deg ≈ -des_pitch_deg`. Roll has one convention. Since the yaw fix, `act_*`/`cf_*` are
  intrinsic ZYX angles (the firmware's); older logs hold scipy's extrinsic `'zyx'`, the same to
  second order at heading 0 only.
- **Yaw (docs/yawfix_report.md).** The SITL firmware's Kalman pose update (`mm_pose.c`) is patched
  to the body-frame residual: with the vendored order, roll/pitch corrections from the Gazebo pose
  were rotated by the heading and inverted past ±90°, which flipped the robot whenever it yawed.
  hopcopter turns to face each hop's target (`face_waypoint`), only while the push is on
  (`yaw_gate`), and converts the world-frame landing axis to roll/pitch every tick at the current
  heading. Do not command yaw during tilted falls at idle thrust: a motor below PWM 1000 stops.
- **Two parameter sets in the planner.** The node's defaults (`robot_params()`: mass 0.3609,
  η 0.77, 4 J/kg, robot_radius 0.15, bottom_clearance 0.2, side_clearance 0.03, momentum-aware)
  are not `PlannerParams`' defaults (the reference planner's, for `ballistic_parity_test`, where
  one gate serves as both clearances). Change a node default in `robot_params()`, and keep the
  parity test's configuration as it is. hopcopter's `robot_radius`, `bottom_clearance` and
  `side_clearance` (its clearance re-check) must match `robot_params()`, and its
  `lidar_steep_noise` the node's `standable.lidar_steep_noise`.
- **The SITL firmware and Gazebo plugin are built binaries.** `cf2` and
  `libgz_crazysim_plugin.so` live in `crazyflie-firmware/sitl_make/build` (gitignored); after
  changing firmware or plugin source, run `make -C crazyflie-firmware/sitl_make/build`. In
  SITL, `stabilizer.c` has the supervisor calls commented out (edited 2025-10-15, first built
  2026-10-29). The IMU fixes in `sensors_sitl.c` and `crazysim_plugin.cpp` (see `CHANGELOG.md`)
  keep the supervisor's tumble check from locking the motors if it is ever turned back on.
- `data/` and `ros2_ws/*.txt` fill with timestamped run logs, and `data/**/*.csv` is
  gitignored. `ros2_ws/src/convert_pc2*.py`, `pc2tocustom`, and `tutorial_interfaces` are
  leftovers from a Livox-format experiment and are not part of the running pipeline.
