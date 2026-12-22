# Hardware instructions: LiDAR mapping

A reminder of how to run the elevation map on the real Mid-360, look at it in RViz2, and save it as
a PNG. No radio or propellers are needed: carry the robot (or the LiDAR) by hand.
For flying, see the README, "Running on Hardware", and [hardware_plan.md](hardware_plan.md).

There are two ways to build the map, picked by `state:=`, and each relies on one source only:

| | Section | Places the scans with | Needs Vicon? | Runs FAST-LIO? |
|---|---|---|---|---|
| `state:=lio` | 3 | FAST-LIO, anchored by gravity and the floor | no | yes |
| `state:=vicon` | 3b | the Vicon pose of the robot, point by point | yes | no |

## 1. Every new terminal

```bash
source ~/hopcopter-bmp/ros2_ws/install/setup.bash
```

This also loads ROS, the Livox driver and FAST-LIO. "Package 'hopcopter_perception' not found" means
this line was missed. Don't activate a Python venv.

## 2. Before launching

- **LiDAR connected:** `ping 192.168.1.175` answers. This PC's wired IP must be 192.168.1.5.
- **Mount setting matches how the LiDAR is really held**, in
  `ros2_ws/src/hopcopter_perception/config/hardware.yaml`:

  | LiDAR | `rpy_deg` | Nearest floor it sees |
  |---|---|---|
  | Upside down (as in simulation) | `[180.0, 0.0, 0.0]` | about 0.6 m away, all around |
  | Upright | `[0.0, 0.0, 0.0]` | about 6 m away: no usable floor unless tilted by hand |

- `measured: true` in the same file, or the launch refuses to run.

## 3. Run the mapping on FAST-LIO (no Vicon)

**LiDAR upside down.** Hold it level and still, about 1 m above open floor:

```bash
ros2 launch hopcopter_perception hardware.launch.py state:=lio map:=lidar joy:=false \
  robot_config:=$HOME/hopcopter-bmp/ros2_ws/src/hopcopter_perception/config/hardware.yaml
```

**LiDAR upright.** Stand the robot on its foot on the floor, and add `gravity_floor:=base_height`:

```bash
ros2 launch hopcopter_perception hardware.launch.py state:=lio map:=lidar joy:=false \
  gravity_floor:=base_height \
  robot_config:=$HOME/hopcopter-bmp/ros2_ws/src/hopcopter_perception/config/hardware.yaml
```

Then:
1. Keep still until the log says **"Anchored ... by gravity"**.
2. Walk slowly around the area for about 30 s. Keep hands and body out of the LiDAR's view. If it is
   upright, tilt it 30-45° toward the floor.
3. Stop with Ctrl-C. This also saves a last snapshot.

World +x is the robot's heading when it anchored, and +y is to its left. The map covers x from -2 to
10 m and y from -4 to 4 m. To change that, add for example
`map_size_x:=10.0 map_size_y:=10.0 map_origin_x:=-5.0 map_origin_y:=-5.0`.

`robot_config:=` reads the YAML in `src/` directly, so editing it needs no rebuild.

## 3b. Mapping on Vicon (no FAST-LIO)

Vicon Tracker must be streaming the robot's object (`vicon.object` in `hardware.yaml`). Then:

```bash
ros2 launch hopcopter_perception hardware.launch.py state:=vicon map:=lidar joy:=false \
  robot_config:=$HOME/hopcopter-bmp/ros2_ws/src/hopcopter_perception/config/hardware.yaml
```

- There is no anchor and no waiting: the world is Vicon's frame from the start, and the map is in
  it.
- `vicon_scan_deskew` places each LiDAR point with the robot's Vicon pose at the moment that point
  was measured, and the mount. Every 10 s it logs how many scans it placed and how many it dropped.
- Check the Vicon stream: `ros2 topic hz /hopcopter/pose` should read about 100 Hz. A scan during
  a Vicon gap longer than 50 ms is dropped (`vicon.scan_max_gap`).
- The map's level comes from Vicon alone, so fix the Tracker object's tilt first
  (`vicon.offset_rpy_deg`, [elevation_map_accuracy_2026-12-21.md](elevation_map_accuracy_2026-12-21.md), "Still to do").

**Line up the clocks (once, and after changing the network or the computer).** The LiDAR's and
Vicon's timestamps both come from this computer, but each arrives with its own delay. A point is
placed with the Vicon pose at its time + `vicon.scan_time_offset` (`hardware.yaml`, 0 by default).
A wrong offset only matters while the robot moves: at 1 m/s, 5 ms puts points 0.5 cm off, and
turning makes far points worse.
1. Launch as above, and open RViz (section 5) with `/hopcopter/cloud_world`, Decay Time 3 s.
2. Hold the robot about 2 m in front of a wall or a big box, and turn it left and right by about
   30°, quickly, for 10 s.
3. With the right offset the wall stays one thin line. With a wrong one it smears or doubles.
4. Try `scan_time_offset` 0, 0.005, 0.010, 0.020 and -0.005 (relaunch after each edit; no
   rebuild) and keep the one with the thinnest wall. Vicon's delay is probably the longer one,
   so expect a small positive value.

## 4. Save the map as a PNG

While running, the mapper saves a `.json` snapshot every 10 s in `~/hopcopter-bmp/data/data_elevation_map/`.
To turn the newest one into a PNG, saved next to it:

```bash
ros2 run hopcopter_perception plot_elevation_map.py
ros2 run hopcopter_perception plot_elevation_map.py --show              # also open a window
ros2 run hopcopter_perception plot_elevation_map.py <snapshot.json>     # an older snapshot
```

Colour = measured height. Hatched = not measured, only "nothing here is taller than this".
Black = never seen.

## 5. RViz2

In a second, sourced terminal:

```bash
rviz2
```

Set **Global Options > Fixed Frame** to `world` (on FAST-LIO it exists only after "Anchored";
until then use `camera_init`. On Vicon it exists at once). Then **Add > By topic**:

| Topic | Display | Settings | Shows |
|---|---|---|---|
| `/elevation_map` | GridMap | Height and Color Layer `elevation`; Durability `Transient Local` | **the elevation map** |
| `/cloud_registered` | PointCloud2 | Size 0.02 m; Color Transformer `AxisColor` (Z); Decay Time 5 | the LiDAR points (FAST-LIO) |
| `/hopcopter/cloud_world` | PointCloud2 | the same | the LiDAR points (Vicon) |
| `/Odometry` | Odometry | Keep 1 | FAST-LIO's pose (FAST-LIO only) |

Also **Add > By display type > TF** for the frames. Save the layout with File > Save Config As.

Don't add `/livox/lidar` (the raw LiDAR): RViz can't display Livox's message format. Check that the
sensor is sending with the topic rates instead:

```bash
ros2 topic hz /livox/lidar    # about 10 Hz
ros2 topic hz /livox/imu      # about 200 Hz
```

## 6. Is the map good?

- The floor is a wide, flat area near 0 m, without stray bumps.
- A box measured by tape is within ±3 cm of its real height, its edges within one cell.
- Walls in `/cloud_registered` are thin, not doubled. If they are doubled, FAST-LIO lost track: move
  more slowly and relaunch.
- On Vicon, walls in `/hopcopter/cloud_world` are thin too. If they smear only while the robot
  turns, tune `vicon.scan_time_offset` (section 3b). If they are off even when it is still, check
  the mount and the Vicon offsets in `hardware.yaml`.

## 7. Compare the map with Vicon

With `state:=vicon` (section 3b), the map is built on Vicon alone, in Vicon's frame, so Vicon's
numbers compare directly with the map's.

**Obstacles in the map** (the newest snapshot, or add a snapshot's path):

```bash
ros2 run hopcopter_perception map_obstacles.py
```

For each obstacle: its x/y extent, centre and top height [m]. It also writes `<snapshot>.csv` next
to the snapshot, with every cell's x, y and height. A box top the LiDAR can't see is not counted, so
the centre leans toward the side that faces the robot; the extent is more reliable.

**Objects in Vicon** (stop `hardware.launch.py` first: both read the same UDP port):

```bash
ros2 run hopcopter_perception vicon_objects.py
ros2 run hopcopter_perception vicon_objects.py --seconds 10    # average longer
```

For every object Tracker streams: x, y, z [m]. That is the object's origin in Tracker (by default
the centre of its markers), not its edges or exactly its top. "no packets" means Tracker isn't
streaming to this computer.

## 8. If something goes wrong

| Problem | Fix |
|---|---|
| `Package 'hopcopter_perception' not found` | Source (section 1). If it is still missing, build (below) |
| `measured is false` | Set `measured: true` in `hardware.yaml` |
| "No floor yet" | Hold it higher, over clear floor. If upright, use `gravity_floor:=base_height` |
| "Hold the robot still" | Hold it steadier; it keeps retrying |
| "more than one publisher" | An earlier launch is still running: stop it, then relaunch |
| Map nearly empty | The LiDAR can't see the floor: turn it upside down, or tilt it |
| `executable 'vicon_scan_deskew' not found` | Build with `~/ws_livox/install` sourced (below) |
| "Scan dropped: no Vicon pose after it" | `hopcopter_state` isn't getting Vicon: is Tracker streaming the object? Or `scan_time_offset` is far off |
| "Scan dropped: ... ms without a Vicon pose" | Vicon is dropping frames: `ros2 topic hz /hopcopter/pose`; keep the markers in view |

Build only what the mapping needs (a full `colcon build` currently fails on `crazyflie`, which can't
find `libusb`):

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/ws_fastlio_original/install/setup.bash
cd ~/hopcopter-bmp/ros2_ws
colcon build --packages-up-to hopcopter_perception
```

## 9. Still to do before flying

- [ ] Mount the LiDAR upside down (or tilted down). Upright, it can't see where it will land.
- [x] Measure the mount (Crazyflie centre to LiDAR origin) and set `xyz` in `hardware.yaml`: 0.12 m
      (and `vicon.offset_xyz` -0.17 m), measured 2026-12-21.
- [ ] Set `rpy_deg` to match the final mount.
- [ ] Fix the `libusb` error, then build `crazyflie` and `ballistic_motion_planner`.
- [ ] Apply the FAST-LIO patch (README, "Running on Hardware") in `~/ws_fastlio_original` and rebuild it.
- [ ] Check the map against a tape-measured box.
- [ ] Tune `vicon.scan_time_offset` for mapping on Vicon (section 3b).
