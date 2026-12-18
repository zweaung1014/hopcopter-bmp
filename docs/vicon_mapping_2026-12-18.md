# Vicon-anchored LiDAR mapping: first runs (2026-12-18)

The first test of `hardware.launch.py state:=vicon map:=lidar`. The robot was placed in front of
the obstacle (a water tank), then right of it, then left of it. Each position had its own launch,
so each made its own map. The aim was to confirm that all the maps land in one world frame. They
don't. This page records the setup, what the logs show, and what to check next.

## Setup

- **Vicon Tracker** runs on the lab PC (Windows). Its UDP Object Stream sends every tracked object
  to port 51001: System tab → Local Vicon System → Properties, Show Advanced → UDP Object Stream.
  Leave Object Per Port off.
- **Network:** the stream reaches the robot's computer only on the **NETGEAR13** Wi-Fi.
  - On RISLAB no packets arrived, although the lab PC has RISLAB addresses too (192.168.13.49
    wired, 192.168.12.233 Wi-Fi).
  - The packets come from 192.168.10.2, the lab PC's "Ethernet 2".
  - The robot computer's wired port is 192.168.1.5, the Mid-360's link. A Wi-Fi network that hands
    out 192.168.1.x addresses would clash with it.
- **Objects in the stream:** `hopcopter_larry` (the robot) and `water_tank` (the obstacle). Both
  have ItemID 0, so `vicon.item_id` can't pick the robot. `config/hardware.yaml` sets
  `vicon.object: "hopcopter_larry"`. `hopcopter_state` received it at 99.7–100 Hz.
- **The tank's position** was read separately, by listening on port 51001 before a launch, at
  about (0.25, −0.94, 0.81) m. This is the Vicon object's origin, by default the centre of its
  markers, not necessarily the centre or top of the tank.
- **Per position:**
  - the launch, held still until "Anchored … scoring against Vicon", then 20–30 s of scanning, then
    Ctrl-C;
  - then `plot_elevation_map.py`;
  - in the second session, a `ros2 bag record` running alongside.

## Runs and data

Two sessions of three positions each: 15:24 / 15:27 / 15:29, then 15:37 / 15:39 / 15:40 with bags.

| Data | Where | In git |
|---|---|---|
| Maps (snapshots every 10 s and the final one) and PNGs | `data/data_elevation_map/snapshot_2026-12-18_*` | no (ignored) |
| FAST-LIO against Vicon, the whole run | `data/data_lio/lio_2026-12-18_*.csv` | no (ignored) |
| Bags, second session | `data/rosbag2_2026_12_18-15_37_53`, `…15_38_51`, `…15_39_53` (139–207 MB each) | no (ignored, and over GitHub's 100 MB limit) |
| Each node's console output | `~/.ros/log/*` from 15:24–15:41 | no |

The bags hold:
- `/tf`, `/tf_static`, `/hopcopter/pose`, `/hopcopter/odom`, `/hopcopter/imu`;
- `/livox/imu`, `/Odometry`, `/cloud_registered`, `/cloud_registered_body`, `/elevation_map`,
  `/path`.

They don't hold the raw `/livox/lidar` or the tank's Vicon pose. Every scan is still there in
`/cloud_registered_body` (FAST-LIO's body frame), so the maps can be rebuilt offline with a
different mount or anchor.

## Findings

### 1. Vicon is used, and the robot's position is right

The anchor (`lio_anchor`, mode `lio`) placed FAST-LIO on Vicon's pose of the LiDAR's IMU at each
hold. These are the robot positions it used in the second session:

| Run | Vicon x, y, z (m) | Vicon yaw | FAST-LIO at the start |
|---|---|---|---|
| 15:37 | 0.07, 1.69, 1.05 | 4.8° | same to within 5 mm |
| 15:39 | −1.05, 1.32, 1.05 | 50.1° | same |
| 15:40 | 0.92, 1.36, 1.05 | 1.8° | same |

- In the first session FAST-LIO stayed within 2.2 cm of Vicon over every run (`err` in
  `data_lio`).
- The robot did not move during any run (first and last Vicon poses agree to within 3 mm).
- Between positions the robot moved about 1 m in Vicon x, and y changed by only 0.4 m.
- The plots don't draw the robot. A robot that seems to stay at y ≈ 2 is this small change in y,
  or the gap the map leaves under the robot.

So odometry and anchoring are not the problem.

### 2. The maps are wrongly placed around the robot

These are from the final snapshot of each run in the second session, with the floor taken as the
median elevation and "tall" meaning more than 0.3 m above it:

| Run | Floor (median) | Tall cells | Their centre (x, y) | Highest |
|---|---|---|---|---|
| 15:37 | 0.49 m | 95 | (3.11, 2.39) | 2.25 m |
| 15:39 | 0.43 m | 75 | (1.83, 2.82) | 2.11 m |
| 15:40 | 0.44 m | 157 | (3.81, 2.17) | 1.86 m |

- The floor is about 0.45 m above Vicon's z = 0. It should be near 0 if Vicon's origin is on the
  floor.
- The tall objects move by metres between runs, and none of them is near the tank's Vicon
  position. The tall cells may include walls or people as well as the tank. This is a crude
  measure, but in a consistent frame the same objects would land at the same place.
- The operator saw the tank where it should be **relative to the robot** in each map, but moving in
  the world.

A map that is correct around the robot but placed wrongly in the world means a wrong transform
between the Vicon-tracked base and the LiDAR. The prime suspects, in `config/hardware.yaml`:

- **`mount.rpy_deg: [180, 0, 0]`** (LiDAR upside down). If the LiDAR is mounted differently, every
  scan is rotated or mirrored around the robot.
- **`mount.xyz: [0, 0, 0.4]`** is still the placeholder (hardware_instructions.md, section 8).
- **`vicon.offset_xyz` / `offset_rpy_deg`** are zeros. This assumes the Vicon object's origin and
  axes are base_link's. If its axes in Tracker don't point along the robot's x/y/z, the heading and
  tilt are wrong.
- The Euler convention of the UDP stream (`vicon_udp.hpp`: R = Rx·Ry·Rz, the reference code's)
  has not been checked on this Tracker.

## Next steps

1. Write down how the LiDAR is mounted (upside down, upright or tilted) and measure base_link → LiDAR.
2. In Tracker, check where `hopcopter_larry`'s origin is and which way its axes point relative to
   the robot. Set `vicon.offset_*` to match.
3. With the launch running, rotate the robot by hand about each axis. In RViz (Fixed Frame
   `world`), `hopcopter/base_link` should turn the same way by the same amount.
4. Rebuild the three maps offline from the bags with the corrected mount and offsets:
   `/cloud_registered_body` placed with the corrected world → body transform. Compare where the
   tank lands with its Vicon position.
5. In the next session, record the tank in the bag as well, or save its Vicon pose by hand, so
   every run has its own reference.
