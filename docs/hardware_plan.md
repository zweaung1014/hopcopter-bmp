# Plan: run the 2.5D pipeline on the real Hopcopter

Written 2026-12-02 on branch `hardware` (identical to `main` at `b0476e2e`). D1, D2, D3 and D6
were answered on 2026-12-02 (see "Decisions"); the rest are taken as recommended unless changed.

## Status (2026-12-02): the code is in; nothing has run on the robot

All the code this plan needs is written: H1's, and the code of H5–H6 (FAST-LIO's hardware
config, the `vicon` and `gravity` anchors, `hopcopter_state`'s `lio` fusion). What remains is
H0 and H2–H7 on the robot. README, "Running on Hardware" has the commands.

Verified here, without the robot:
- The sim's checks: the pytest suite (195 tests: the 179, plus 16 for the operator gate),
  `ballistic_parity_test` (its sources are untouched), `ballistic_plan_check` and `mapper_check`
  (0 failures each). hopcopter starts with the sim's defaults unchanged.
- `state_check` (new, offline): the `lio` fusion on a simulated hopping flight, and the Vicon
  parser.
- On a ROS graph with fake inputs:
  - `hopcopter_state` on fake Vicon packets (pose, heading, body-frame velocity, the IMU rotated
    and in m/s²);
  - the `gravity` anchor with a fitted floor and with `base_height`, then `hopcopter_state` in
    `lio` mode on it (the base where it was held, at the held tilt; nothing published 0.3 s
    after FAST-LIO stops);
  - hopcopter with `hopcopter_hw.yaml` against a fake `crazyflie_server`: thrust.off until
    Start; Start sets gc 0, then idle; a stale state stops the motors within 50 ms, sets gc 1
    and latches; Ctrl-C sends off and gc 1 and exits cleanly;
  - `hardware.launch.py state:=vicon map:=known` (and its refusal of `map:=lidar` while the
    mount is unmeasured).
- The FAST-LIO patch applies to `~/fastlio_ws` (`git apply --check` only: that workspace is
  untouched) and compiles with its build flags.

Not verified: a full sim run on low_wall (H1's last criterion; it needs Gazebo).

Where the code differs from the design below:
- **D8 (time):** without PTP, livox_ros_driver2 stamps each packet with the host's clock when it
  arrives, so every stamp is host time already. PTP only makes them the sample times.
- **The gravity anchor without a visible floor** takes z = 0 `gravity.base_height` below the
  base (`gravity_floor:=base_height`: the robot stands on its foot while it anchors) instead of
  from the first foot contact, so the world frame never moves after Start.
- **The Vicon receiver** is in `hopcopter_state` (C++, `vicon_udp.hpp`), not ported into RisLib.
- **Firmware parameters:** the static ones are set by `crazyflie_server` at connect, from
  `crazyflies_hw.yaml`. hopcopter sets only `firmware.on_start` (gc 0) and `firmware.on_stop`
  (gc 1), and Start waits until `crazyflie_server` has listened for 1 s.
- **hopcopter's parameters** are `topics.odom`/`topics.imu`/`topics.cmd` (not `topics.state`),
  `velocity_source: odom` (the state's velocity instead of the pose differentiated per tick), and
  `yaw_kp: 0` as well as `face_waypoint: false` until the yaw test.

**What the answers changed:**
- **The Mid-360 is mounted upright** (D1). Upright, its lowest ray is 7° below horizontal, so from
  0.77 m (the sensor at touchdown, with the sim's 0.4 m mast) it first meets the floor 6.3 m away,
  and 12.8 m away at a 0.8 m apex. A 0.4 m box 2 m away lies entirely below that ray. FAST-LIO
  still works (it sees the walls), but the elevation map near the robot never fills in, so the
  planner gets no landable cells beyond the start disk. **The LiDAR map needs a new mount**:
  upside down as in the sim (recommended; the mapper was tuned for it), or tilted down. The
  controller work does not depend on it, so it comes first (stages H2–H4 on Vicon and a known
  map), and the remount happens before H5.
- **Vicon first, LIO later** (D2), switched by one launch argument, `state:=vicon|lio` (D2 below).
- **The stance IMU is `/livox/imu`** through `hopcopter_state` (D3).
- **The sim stays runnable** (D6).

## Goal

Today the pipeline runs in Gazebo: the LiDAR, both IMUs, the robot's pose and the hold-and-release
all come from the simulator. The goal is the same pipeline on the real robot:
1. the Mid-360 scans the lab through `livox_ros_driver2`;
2. FAST-LIO estimates the LiDAR's pose;
3. `lidar_elevation_mapper` builds `/elevation_map` from FAST-LIO's scans;
4. `ballistic_planner_node` plans on it;
5. hopcopter flies the plan through crazyswarm2 and the Crazyradio.

**What does not change:**
- the planner's search, the takeoff solver, the push controller, the waypoint tracker;
- the mapper's algorithm and the map contract;
- the `/ballistic_trajectory` + `/ballistic_hop_plan` contract and `/elevation_map`;
- the commands on `/cf_1/cmd_vel_legacy`.

The inputs, the start-up, the thrust levels and the model's constants change.

## Where the hardware facts come from

The reference repo is `zweaung1014/rislab-hopcopter`. Its `main` branch is the simulation; the
hardware code is on the **`hardware-local-planning`** branch (head `3fef691f`, 2026-04-17). That
branch ran the old RRT* pipeline on the real robot.

| What | Reference (hardware-local-planning) |
|---|---|
| LiDAR driver | `ros2 launch livox_ros_driver2 msg_MID360_launch.py`: `/livox/lidar` (`livox_ros_driver2/msg/CustomMsg`, frame `livox_frame`) and `/livox/imu` (`sensor_msgs/Imu`, acceleration **in g**) |
| LIO | `ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml`: `/Odometry` (`camera_init` → `body`), `/cloud_registered`, `/Laser_map`. RRT* planned in `camera_init` from `/Laser_map` and `/Odometry` (`rrt_star.cpp:315-340, 657`) |
| Controller state | `self.vicon` flag (`hopcopter.py:150`): Vicon over UDP (`UdpRigidBodiesViCON`, port 51001, rigid body 1) or FAST-LIO's `/Odometry` |
| Stance IMU | `/livox/accgyro` (`sensor_msgs/Imu`, m/s²; `acc_z_up_limit` 19.6). Nothing in the repo publishes it |
| Commands | `/cf_1/cmd_vel_legacy` → `ros2 launch crazyflie launch.py backend:=cflib` |
| Attitude correction | `/cf_1/ext_pose` (`PoseStamped`, 10 Hz, position 0, orientation from Vicon or FAST-LIO) "for IMU correction" (`hopcopter.py:196`) |
| Firmware params | via `/crazyflie_server/set_parameters`, names `cf_1.params.<group>.<name>`: `sensfusion6.gc` 1 at start, 0 at the drop, 1 at exit; `stabilizer.kpxy` 45000, `kpz` 20000, `kdxy` 135, `kdz` 80, `exfreq` 0; `powerDist.mt` 2950 |
| Thrust | bidirectional motors: 32750 is zero thrust; idle 32750+1000, push 32750+12000; 0 when not started |
| Operator | gamepad (`PygameJoystick`): Circle starts (gc 0, `ready_to_drop`), the robot is dropped by hand; Cross is the emergency stop |
| Model constants | `InPlaneJumpingModel(1.688, 2.769)`, g 9.6, fall g 9.0, leg length from the first touchdown, apex 0.6 m |
| crazyswarm2 | a separate `~/ws_crazyswarm2` on the robot computer, with its own `crazyflies.yaml` (gc, gains, radio URI). The repo's copy stayed the sim one |
| Data | `/home/hopcopter/rislab-hopcopter/data/...`: the robot computer's user is `hopcopter` |
| Outcome | "test was successful on april 17 with vicon. not with fastlio" (`849b287a`) |

Three findings from reading it against this repo:
- **FAST-LIO's `/Odometry` carries no velocity.** `publish_odometry` in FAST_LIO_ROS2 fills only the
  pose and its covariance (checked at `18418bc` here). The reference read
  `msg.twist.twist.linear` as the robot's velocity, so in FAST-LIO mode it most likely flew on
  zero velocity. Hopping in place works without velocity; steering does not. That fits the
  outcome above. FAST-LIO also publishes only once per scan (10 Hz).
- **The reference treats the Livox frame as the robot's own.** It sent FAST-LIO's orientation to
  the firmware as the robot's attitude, and its RRT* filtered the ground by z in `camera_init`.
  Both assume an upright Mid-360 aligned with the body, which is how the real robot is mounted
  (D1). The sim here mounts it **upside down, 0.4 m above the base** (`model.sdf.jinja:244`), as
  recommended by D1 of [lidar_mapping_plan.md](lidar_mapping_plan.md), because an upright
  Mid-360 first sees the ground about 6 m away. The 2.5D map was only ever tested on that mount.
- **This repo's crazyswarm2 has no `ext_pose` topic.** Its `crazyflie_server.py` takes external
  poses only on `/poses` (`NamedPoseArray`, `crazyflie_server.py:324`). The reference's
  `/cf_1/ext_pose` came from the separate workspace.

## What is simulation-only today

| Piece | Where | Why it cannot run on hardware |
|---|---|---|
| Gazebo bridge (`/clock`, `/cf_0/imu`, `/cf_0/odom`, `/cf_0/lidar/points`, `/cf_0/lidar_imu`, `/cf_0/release`) | `hopcopter_perception/config/bridge_sim.yaml` | no Gazebo |
| `lidar_sim_adapter` | `hopcopter_perception/src/lidar_sim_adapter.cpp` | fixes gpu_lidar artifacts a real Mid-360 does not have |
| `gz_truth_tf`, `lio_anchor` (anchors on Gazebo's `cf_0/lidar`) | `lio_anchor.cpp:85` | no ground truth. Anchoring without mocap was left "Not done" in lidar_mapping_plan.md |
| Hold and release (`sitl_singleagent.sh -H`) | Gazebo DetachableJoint | the robot is held by hand |
| FAST-LIO config | `fast_lio_sim.yaml` | `lidar_type` 5 assumes every point's time is 0; a real scan spans 100 ms and must be undistorted. Identity extrinsic. `use_sim_time` |
| Mapper input and geometry | `lidar_mapping.launch.py` | reads the raw scan as `body` (instantaneous scans); takes its extent from `/elevation_map_known` |
| hopcopter state | `hopcopter.py:167, 173` | `/cf_0/odom` (Gazebo truth, 200 Hz) and `/cf_0/imu` (1 kHz) |
| hopcopter start | `hopcopter.py:115, 128, 1093` | starts armed and dropping; waits for `/cf_1/pose` |
| Thrust | `hopcopter.py:127, 1329-1348`; `push_controller.py:12` | PWM 1000/30000 and CrazySim's motor model; the real ESCs are bidirectional |
| Zero thrust at each apex | `hopcopter.py:1330` | resets the SITL firmware's PIDs; unverified on the robot's firmware ([next_steps_after_stage4.md](next_steps_after_stage4.md) §5) |
| Planner start | `ballistic_planner_node.cpp:185` | `/cf_1/pose` is the firmware's estimate; on the robot the firmware gets only an orientation, so its position is meaningless |
| crazyflies.yaml | `crazyswarm2/crazyflie/config/crazyflies.yaml:4` | `udp://0.0.0.0:19850` (SITL) |
| Data paths | `hopcopter.py:390, 408, 428`, `ballistic_planner_node.cpp:205`, `lidar_elevation_mapper_node.cpp:95`, `lio_anchor.cpp:92`, the scripts | `/home/zweminhtetaung/...` |
| Constants | `HopModel`, `PushController`, the planner's `robot_params()` | measured in the sim (stages 0–4) |

## Target pipeline

```
Mid-360 ─▶ livox_ros_driver2 ─▶ /livox/lidar, /livox/imu ─▶ FAST-LIO ─▶ /Odometry, TF camera_init→body,
                                        │                              /cloud_registered_body
          hardware anchor: TF world→camera_init ─────────────────────────┤
          Vicon (optional) ─────────────┐                                ▼
                                        ▼                     lidar_elevation_mapper ─▶ /elevation_map
                              hopcopter_state ─▶ /hopcopter/odom, /hopcopter/imu ─▶ hopcopter
                                        └──────▶ /hopcopter/pose ─▶ ballistic_planner ◀── /goal_pose
hopcopter ─▶ /cf_1/cmd_vel_legacy, /cf_1/ext_pose, set_parameters ─▶ crazyflie_server ─▶ Crazyradio
joy_node ─▶ /joy ─▶ hopcopter (start, emergency stop)
```

## Topics: simulation → hardware

| Role | Simulation | Hardware |
|---|---|---|
| LiDAR | `/cf_0/lidar/points` → adapter → `/lio/points`, `/lidar/points` | `/livox/lidar` (CustomMsg) straight into FAST-LIO |
| LiDAR IMU | `/cf_0/lidar_imu` → adapter → `/lio/imu` | `/livox/imu` (200 Hz, in g; FAST-LIO rescales it) |
| Mapper's cloud | `/lidar/points` read as `body` | `/cloud_registered_body` (frame `body`, undistorted, stamped at scan end) |
| world → camera_init | `lio_anchor` on Gazebo's pose | hardware anchor: gravity and the floor, or the Vicon pose (D4) |
| Robot state | `/cf_0/odom` | `/hopcopter/odom` from `hopcopter_state` (same conventions: world pose, twist in the body frame) |
| Stance IMU | `/cf_0/imu` (m/s², base axes) | `/hopcopter/imu` (the Livox IMU in m/s², rotated to base axes) or `/livox/accgyro` (D3) |
| Planner start | `/cf_1/pose` | `/hopcopter/pose` |
| Known map | `/elevation_map_known` (scenario) | none, or a measured lab course (optional) |
| Release | `/cf_0/release` | the operator lets go after pressing Start |
| Clock | `/clock` for perception | wall time everywhere; LiDAR stamps on the host clock through PTP (D8) |
| Commands | `/cf_1/cmd_vel_legacy` → `udp://0.0.0.0:19850` | same topic → `radio://0/<channel>/2M/<address>` |
| Attitude correction | the SITL plugin feeds Gazebo's pose | `/cf_1/ext_pose` (10 Hz, as the reference) |
| Gamepad | none | `/joy` |

## Design

### 1. Sensors and FAST-LIO

- `hardware.launch.py` starts `livox_ros_driver2_node` itself (CustomMsg, frame `livox_frame`) with
  a config JSON kept in this repo (`hopcopter_perception/config/mid360_hw.json`: the robot's host
  and LiDAR IPs). `driver:=false` leaves it to a separate terminal.
- New `config/fast_lio_hw.yaml`. It keeps what the sim learned and uses the real sensor's handler:
  - `lidar_type` 1 (Livox CustomMsg, per-point times, so FAST-LIO undistorts each scan);
  - `point_filter_num` 3 and `blind` 0.3 m, as in the sim and the shipped Mid-360 config;
  - `filter_size_surf`/`map` 0.1 m and `acc_cov` 3.0 (the sim's touchdown findings), retuned in H5;
  - the Mid-360's own IMU–LiDAR extrinsic (the shipped `extrinsic_T`), `extrinsic_est_en` false;
  - `scan_bodyframe_pub_en` true (the mapper's input), `use_sim_time` false.
- Two small FAST-LIO patches (D5): the IMU subscription's depth from 10 to 400, so a slow scan
  cannot drop a touchdown's IMU samples; and the state's velocity in `/Odometry`'s twist.
- No hardware adapter is needed: a real scan is not instantaneous, the IMU is already filtered,
  and FAST-LIO drops the blind zone.

### 2. Start-up and the world frame

The robot is held still, then dropped by hand, as the reference did:
1. Hold the robot still, facing the direction that should become world +x.
2. The hardware anchor waits for FAST-LIO (1 s and 5 scans, as `lio_anchor` does now) and publishes
   the static `world → camera_init`:
   - **`gravity` mode (no mocap):** "up" from the mean of the IMU during the hold. The floor is a
     plane fitted to the hold's scans below the sensor; it gives z = 0 and checks "up" (they must
     agree within 3°). The origin is the point on the floor below the base, and x is the base's
     heading. This is the "camera_init levelled by gravity, the start ground at 0" that
     lidar_mapping_plan.md left open.
   - **`vicon` mode:** T(world ← base, Vicon) · T(base ← IMU, mount) · T(camera_init ← IMU, FAST-LIO)⁻¹,
     the sim's formula with Vicon in Gazebo's place. World is then Vicon's frame, and goals are
     Vicon coordinates. It logs FAST-LIO against Vicon to `data/data_lio/`, as the sim logs it
     against Gazebo.
   - With the upright mount the floor fit has no floor to fit (it is 6 m away), so until the
     remount `gravity` mode takes z = 0 from the first foot contact instead. `vicon` mode does not
     need the floor.
3. It publishes a latched `/hopcopter/anchor_ready`. hopcopter refuses Start until it has arrived
   and the state is fresh.
4. The operator presses Start (Circle). hopcopter sets `sensfusion6.gc` 0, commands idle thrust and
   sets `ready_to_drop`. The operator lets go. The first touchdown ends `ready_to_drop`, as now. The
   mapper's start disk comes from that first foot contact, as now.

### 3. The robot's state: `hopcopter_state` (new node)

The controller needs the base's pose and velocity at 100 Hz or more. That is what `/cf_0/odom`
gave it. FAST-LIO gives a pose at 10 Hz, without velocity, about 20–50 ms late. The push cutoff
alone needs the vertical speed every tick of a 0.1–0.4 s push. A new C++ node in
`hopcopter_perception` publishes the hardware's `/cf_0/odom` and `/cf_0/imu`:
- `/hopcopter/odom`: base_link pose in world, twist in base_link axes. These are `/cf_0/odom`'s
  conventions, so `_world_velocity()` and everything after it is unchanged.
- `/hopcopter/pose` for the planner, and TF `world → base_link` for RViz.
- `/hopcopter/imu`: the Livox IMU in m/s², rotated into base_link axes (`/cf_0/imu`'s
  conventions), unless D3 picks `/livox/accgyro`.

Two modes (D2), chosen by the launch argument `state:=vicon|lio`:
- **`vicon`:** the Vicon rigid body (the reference's UDP receiver, ported into `RisLib`) is the
  base. Velocity is the two-sample difference of the pose, which is what the push controller
  already uses in the sim.
- **`lio`:** FAST-LIO's pose fused with the Livox IMU at 200 Hz. The IMU propagates position,
  velocity and attitude. Each FAST-LIO pose corrects them at its own stamp, from buffered IMU
  samples, and the samples since are integrated again. The base's pose and velocity include the
  IMU's lever arm (0.4 m above the base in the sim's mount), which matters in a stance's
  rotation.

The mount (base_link → livox_frame, and the Mid-360's IMU offset) is one set of parameters. The
hardware YAML starts with the measured upright mount and changes with the remount; the sim's
launch keeps (0, 0, 0.4) m, rolled 180°.

### 4. The mapper on hardware

No change to the algorithm. Its parameters in the hardware launch:
- Since 2026-12-22, `state:=` also picks the map's pose. With `state:=vicon` FAST-LIO does not
  run: `vicon_scan_deskew` places each point of the raw `/livox/lidar` on the Vicon pose at its
  own time, and the mapper reads `/hopcopter/cloud_world` (in `world`, rays from `livox_frame`).
  The rest of this section is the `state:=lio` path.
- `cloud_topic:=/cloud_registered_body`. The cloud is in `body`, so the transform is
  `world → camera_init → body` at the scan's end stamp, the same chain as the sim's `lio` mode.
- `map.size_x/size_y/origin_x/origin_y` from parameters: the lab's extent, for example
  12 × 8 m from (−2, −4). With no `/elevation_map_known` it does not score.
- Optional, to score the map: a tape-measured lab course as a new `elevation_map_publisher`
  scenario on `/elevation_map_known`.

**The known map on hardware** (`map:=known`): for the controller stages, before the remount, the
planner and hopcopter use a hand-made map on `/elevation_map`, as the sim's known-map mode does.
That needs a lab scenario in Vicon coordinates: a flat floor covering the Vicon volume (the
existing `flat` is 5 × 5 m from (−0.5, −2.5)), plus any measured boxes. FAST-LIO and the mapper
need not run.
- If the robot sees itself beyond `blind` (the leg, the mast), add a body-frame crop box to the
  mapper. Check in RViz first.
- The rules hardened against gpu_lidar's mixed pixels stay. A real Mid-360's artifacts differ
  (multipath, reflective surfaces, its non-repetitive pattern), so H5 checks them on a recorded
  bag before any flight.

### 5. hopcopter on hardware

The sim's numbers stay the code's defaults. The hardware's go in
`hopping_robot/config/hopcopter_hw.yaml` (D6):
- **Inputs:** `topics.state` (`/hopcopter/odom`), `topics.imu` (`/hopcopter/imu`),
  `wait_for_cf_pose` false. Stamps that were sim time (`_sim_stamp`) become the state's stamps.
- **Thrust:** `thrust.idle` 33750, `thrust.push` 44750, `thrust.off` 0 (the reference's), and
  `thrust.apex_reset` false until H2 shows what a zero-thrust tick does on the robot's firmware
  (D9). `push.accel` becomes a measured parameter instead of CrazySim's motor model. The Gazebo
  motor-model energy bookkeeping is off.
- **Model constants:** `leg_length`, the fall's g′, and `HopModel`'s k1, k2, η and kick become
  parameters. They start from the reference's hardware values where it had them (k1 1.688, k2
  2.769, fall g 9.0) and are re-measured in H3–H4.
- **Start and safety:** Start (Circle) and emergency stop (Cross) from `/joy`, with the button
  indices as parameters (D7), plus a `std_srvs/Trigger` start for runs without a gamepad. The
  emergency stop sends `thrust.off` and latches. A stale state (no message for 50 ms) or a jump
  of more than 0.3 m in one tick triggers it too. On exit hopcopter sends `thrust.off` several
  times and sets gc back to 1, as the reference did.
- **Firmware parameters:** the reference's list, in the YAML, set at start through
  `/crazyflie_server/set_parameters`.
- **`/cf_1/ext_pose`:** 10 Hz, position 0, the base's world orientation, as the reference sent.
- **Heading:** `face_waypoint` false at first. The yaw fix was partly a SITL firmware patch, and
  the robot's firmware is different. Turn it on after a hop-in-place yaw test.
- **Data:** `data_dir` parameter, default `~/hopcopter-bmp/data`.

### 6. The planner

- `topics.pose` parameter: default `/cf_1/pose` (sim), `/hopcopter/pose` on hardware.
- `output.data_dir` parameter instead of the hardcoded path.
- `config/planner_hw.yaml` for the robot constants that calibration changes (`physics.eta`,
  `push.accel`, `push.g_coast`, `stance.k2`, `robot.leg_length`). The search is not touched;
  `ballistic_parity_test` stays byte-identical.

### 7. crazyswarm2

- New `crazyflie/config/crazyflies_hw.yaml`: the radio URI, the firmware parameters, and logging
  kept light (the radio also carries 100 Hz setpoints and 10 Hz ext_pose).
- Add `<name>/ext_pose` (`PoseStamped` → `send_extpose`) to the vendored `crazyflie_server.py`,
  so the robot computer needs no second crazyswarm2 workspace.
- Launch: `ros2 launch crazyflie launch.py backend:=cflib crazyflies_yaml_file:=<that file>
  gui:=False teleop:=False mocap:=False`. With `teleop:=False`, crazyswarm2's own teleop node,
  which publishes `cmd_vel_legacy`, does not run; `hardware.launch.py` starts `joy_node`.

### 8. Paths

Every `/home/zweminhtetaung/hopcopter-bmp/data` becomes a parameter whose default is
`~/hopcopter-bmp/data` (resolved from `$HOME`), overridable by `HOPCOPTER_DATA_DIR`. The same
checkout then logs correctly on this laptop and on the robot computer.

### Running on hardware (implemented: README, "Running on Hardware")

Four terminals plus the goal, each sourced `/opt/ros/humble` → `~/ws_livox/install` →
`~/fastlio_ws/install` → `ros2_ws/install`:
1. `ros2 launch crazyflie launch.py backend:=cflib crazyflies_yaml_file:=... gui:=False teleop:=False mocap:=False`
2. `ros2 launch hopcopter_perception hardware.launch.py state:=vicon|lio map:=lidar|known`:
   driver, FAST-LIO, anchor, `hopcopter_state`, the mapper (or the known map), `joy_node`
3. `ros2 run ballistic_motion_planner ballistic_planner_node --ros-args --params-file .../planner_hw.yaml`
4. `ros2 run hopping_robot hopcopter --ros-args --params-file .../hopcopter_hw.yaml`
5. Hold the robot still, wait for "anchored", press Start, let go, wait for the warm-up hops,
   send the goal.

## Stages

Vicon first (D2): the controller comes up on Vicon and a known map (H2–H4). The LiDAR map follows
(H5), and the LIO state comes last (H6). The remount (D1) is listed in H5, but if it changes more
than the sensor's orientation (a different mast, height or mass), do it before H3, so the
calibration is done once on the final robot. Flipping the sensor in place barely moves the CoM.

| Stage | What | Pass |
|---|---|---|
| H0 | Robot computer: clone to `~/hopcopter-bmp`; Livox-SDK2, `~/ws_livox`, `~/fastlio_ws` at `18418bc` with the D5 patches; static IP for the Mid-360's NIC; PTP (D8); Crazyradio; `ros-humble-joy`; the Vicon UDP stream. Measure the mount (D1) and the Vicon rigid body's origin against base_link | driver, FAST-LIO and the crazyflie_server start; `ros2 topic hz /livox/lidar /livox/imu` 10 / 200 Hz; the Vicon receiver prints the robot's pose |
| H1 | Code: paths, parameters, hardware YAMLs, crazyswarm2 `ext_pose`, the Vicon receiver, `hopcopter_state` in `vicon` mode, `hardware.launch.py` with `map:=known` and the lab scenario. No behavior change in the sim | the 179 pytest tests, `ballistic_parity_test` byte-identical, `ballistic_plan_check`, `mapper_check`; one sim run on low_wall reaches the goal |
| H2 | Bench, propellers off then tethered: command path, thrust levels, firmware params, gc, ext_pose, Start, emergency stop, watchdog, the zero-thrust tick (D9) | every stop path cuts the motors; the measured idle and push thrust go into the YAMLs |
| H3 | Hop in place on Vicon and the known map, tethered at first: warm-up hops only. Recalibrate (`calibrate_hops.py`, adapted to the hardware CSV: no motor PWMs, no `/cf_1/pose`) | apex within ±5 cm of `desired_rel_z` over 20 hops; landing prediction median < 2 cm |
| H4 | Steered hops and goals on the known map, on Vicon; refit k2 and η (stage 4's method). Then `face_waypoint` | the Test 1/2 criteria of [next_steps_after_stage4.md](next_steps_after_stage4.md): no hold, miss ≤ 0.35 m, tilt ≤ 20° |
| H5 | Remount the LiDAR (D1). FAST-LIO's hardware config, the `vicon` anchor and the mapper, first on bags of the robot carried by hand, then live; then goals on the LiDAR map, still on Vicon state: flat, a 0.2 m box, a 0.4 m wall | FAST-LIO against Vicon: RMSE ≤ 5 cm, attitude ≤ 1°, no jumps at touchdowns. Map against tape-measured boxes: heights ±3 cm, edges within one cell. Goals: the H4 criteria (2026-12-22: on Vicon state the map now comes from `vicon_scan_deskew`, not FAST-LIO, and no mode runs FAST-LIO and Vicon together, so FAST-LIO against Vicon needs an opt-in first) |
| H6 | `hopcopter_state` in `lio` mode and the `gravity` anchor. Hop in place on LIO with Vicon logged as the reference, then goals | LIO-state velocity against Vicon's; the H3 and H4 criteria on LIO |
| H7 | README "Running on hardware", CLAUDE.md, CHANGELOG | a run from fresh terminals using the README |

Record a bag in every stage from H3 on (`/livox/lidar`, `/livox/imu`, `/Odometry`,
`/cloud_registered_body`, `/tf`, `/tf_static`, `/hopcopter/*`, the Vicon pose,
`/cf_1/cmd_vel_legacy`, `/joy`, `/elevation_map`, `/ballistic_*`, `/goal_pose`). The LiDAR and
IMU are worth recording before the remount too: they let FAST-LIO and the `lio` fusion be tuned
offline against Vicon, as the sim stages replayed their bags.

## Decisions

D1, D2, D3 and D6 were answered on 2026-12-02; the others stand as recommended until changed.

| | Decision | Answer or recommendation |
|---|---|---|
| D1 | The real LiDAR mount | **Answered: upright.** Measure it (base_link → livox_frame) in H0. For the LiDAR map, remount it before H5: upside down as in the sim (recommended; the mapper's rules were tuned on that view), or tilted down. Upright, the floor is first seen 6.3 m away. Until then the hardware runs on the known map |
| D2 | The controller's state source | **Answered: Vicon first, LIO later.** One launch argument switches it, `state:=vicon\|lio`, instead of a flag inside hopcopter.py as in the reference. hopcopter always reads `/hopcopter/odom`, so switching needs no code edit or rebuild; the anchor's mode follows the same argument, so the two cannot disagree; each run's CSVs record the source; and `state:=lio` can still log Vicon as the reference |
| D3 | The stance IMU | **Answered: `/livox/imu`**, through `hopcopter_state` (×9.81, rotated to base axes). Check what `/livox/accgyro` was with `ros2 topic info -v /livox/accgyro` on the robot; switch only if it turns out to be the Crazyflie's own IMU |
| D4 | The world frame without mocap | Gravity and the floor plane at the hold; origin below the base; x along its heading. Alternative: z from the first foot contact (the map waits for it) |
| D5 | FAST-LIO changes | Two small patches (IMU queue depth, velocity in `/Odometry`), shipped as a patch file in this repo and applied to `~/fastlio_ws` in H0. The overlays stay (lidar_mapping_plan.md D8). Alternative: vendor FAST_LIO_ROS2 into `ros2_ws/src` |
| D6 | The simulation on this branch | **Answered: keep it runnable.** The sim's values stay the code's defaults, and the hardware's are in YAMLs and the hardware launch. `main`'s algorithm work then merges cleanly, and the sim checks keep passing |
| D7 | The gamepad | ROS `joy_node` and `/joy`. It is installed here (pygame is not), and the reference's own porting plan chose it. Alternative: RisLib's `PygameJoystick`, as the reference's final code used |
| D8 | Time sync | PTP (`linuxptp`) on the LiDAR's NIC, so the Mid-360's stamps are host time. Without it the pipeline still works, because every LIO consumer uses the LiDAR's clock, but the logs and RViz mix two clocks |
| D9 | The zero-thrust tick at each apex | Off on hardware until H2 shows that the robot's firmware resets its attitude PIDs at zero thrust and does nothing else (no supervisor lock, no reversed ESC) |

## Risks

1. **The mount (D1).** Upright, the LiDAR cannot see the ground near the robot, and the planner
   never gets a landable cell beyond the start disk. The remount is the one hardware change this
   plan needs. If it moves the robot's mass or CoM, H3–H4's calibration has to follow it.
2. **FAST-LIO through real touchdowns.** The sim passed with the IMU clipped at ±16 and ±32 g;
   real impacts at 200 Hz may be worse. H5 checks it on hand-carried and dropped bags before any
   hopping. Fallback: Point-LIO (lidar_mapping_plan.md D2).
3. **`lio`-mode control** depends on the new fusion node. If it is not good enough in H6, the
   push cutoff loses precision first. Mocap remains the fallback.
4. **The sim's constants do not transfer.** Bidirectional ESCs, a real leg and a real stance:
   H3–H4 recalibrate before any goal. The reference's hardware numbers are only a start.
5. **The radio** carries 100 Hz setpoints, 10 Hz ext_pose and parameter sets on one Crazyradio.
6. **Planning time** on the robot computer. It is 4–20 s here; replans hop in place meanwhile.
7. **Safety.** Apexes reach 1 m and more: a tether and a net, and every stop path tested in H2
   before the first free hop.

## Later (not in this plan)

- Point-LIO, if FAST-LIO fails H5's touchdown check.
- Feeding FAST-LIO's position to the firmware's own estimator as extpos.
- Replanning on the move; automating the look-out hop.
- `nlp_goal_node`'s `SCENE_OBJECTS` (chair, prius) are the sim world's; a lab version later.
