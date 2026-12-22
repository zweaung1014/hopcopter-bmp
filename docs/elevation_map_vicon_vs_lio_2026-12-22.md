# Elevation maps on Vicon and on LIO, still and moving (2026-12-22)

Five mapping runs in the Vicon room, made the afternoon of 2026-12-22. They compare the two
hardware pipelines and check whether moving the robot spoils the map:
- `state:=vicon` places each scan on the Vicon pose (`vicon_scan_deskew`, no FAST-LIO);
- `state:=lio` places each scan on FAST-LIO's pose, anchored by gravity (no Vicon).

These are the first runs of the Vicon-only pipeline. The earlier runs that day (14:50–14:57) still
ran the old launch file, because a failed `colcon build` had left `install/` out of date (fixed in
commit `b7718456`).

**Summary**
- **All five maps are good.** Once LIO's frame is accounted for, every run puts the room's
  obstacles in the same place with the same shape. In every run, 89–94% of the Vicon map's
  obstacle cells have a matching cell within 0.1 m.
- **LIO's "yaw problem" is its frame, not an error.** A LIO map's origin is the floor below the
  robot's start, and its +x is the way the robot faced at the start. Rotated and shifted onto the
  Vicon map, runs 3–5 line up with it. A LiDAR and an IMU cannot measure where Vicon's axes are.
- **Vicon and LIO agree on positions,** with the tank's centre within 3–6 cm of its Vicon position
  in every run. **LIO's floor is level** (0.1–0.3°). **Vicon's is still tilted 2.2–2.3°**, about
  15 cm low at 4.5 m from the robot.
- **The tank's walls read 0.70–0.73 m above the floor around them in every run.** On LIO's level
  floor that is also their height in the map. This supports the 2026-12-21 estimate that the tank
  reads 0.62–0.65 m in Vicon maps only because of the tilt.
- **Moving costs a little quality and adds coverage.** 5.5% (Vicon) and 3.0% (LIO) of the cells
  changed by more than 5 cm after the still start, against 0.7% and 1.3% in the still runs. Most
  changes are cells raised 2–5 m from the robot. Run 2 has three times as many pinholes, and run
  4 has 20 phantom cells taller than 1.5 m. Both moving runs also mapped an obstacle at the start
  spot, most likely the person who moved the robot.
- **The Vicon pipeline used only about half the scans:** 5–6.5 per second, against LIO's 10. The
  saved files don't say why. The launch terminal's `vicon_scan_deskew` lines do.

## The experiments

The same scene for all runs: the water tank and the room's other objects, unchanged. Each run was
launched with

```bash
ros2 launch hopcopter_perception hardware.launch.py state:=vicon|lio map:=lidar joy:=false \
  robot_config:=$HOME/hopcopter-bmp/ros2_ws/src/hopcopter_perception/config/hardware.yaml
```

and plotted with `plot_elevation_map.py`. The mapper saves a snapshot every 10 s, each holding
every scan up to that moment.

| Run | Time | `state:=` | What was done | Snapshots | Final snapshot |
|---|---|---|---|---|---|
| 1 | 15:49 | `vicon` | Robot still for the whole run | 3 | `snapshot_2026-12-22_15-49-06_2.json` |
| 2 | 15:50 | `vicon` | Started still, then moved around | 4 | `snapshot_2026-12-22_15-50-11_3.json` |
| 3 | 15:51 | `lio` | Robot still for the whole run, same spot as runs 1–2 | 4 | `snapshot_2026-12-22_15-51-22_3.json` |
| 4 | 15:52 | `lio` | Started still at the same spot, then hopping | 5 | `snapshot_2026-12-22_15-52-16_4.json` |
| 5 | 15:53 | `lio` | Robot still, at a different spot and turned in yaw | 5 | `snapshot_2026-12-22_15-53-34_4.json` |

All files are in `data/data_elevation_map/`.

- `hardware.yaml` as on 2026-12-21: `mount.xyz` `[0, 0, 0.12]`, `vicon.offset_xyz`
  `[0, 0, -0.17]`, `vicon.offset_rpy_deg` zero, `scan_time_offset` 0.
- The map window is the same in every run: x −2…10 m, y −4…4 m, 0.1 m cells, in each run's own
  world frame.
- Vicon's `water_tank` (from `vicon_objects.py` at about 14:57, the same afternoon): **x +0.165,
  y −1.515**, heading +179.9°, so its sides run along x and y.
- The robot's Vicon pose was not recorded for these runs. Section 2a estimates it from the maps.
  At 14:57 the robot stood at (+0.08, +1.47), heading −89.5°.

## How the maps were compared

- **Floor.** A plane fitted to the floor cells (cells within 0.15 m of the map's median, outliers
  removed). Its tilt is the floor's slope. How far floor cells sit from the plane is the floor's
  spread, and it would grow if the scans were smeared.
- **Obstacles.** Cells more than 0.15 m above the fitted floor. Heights quoted for obstacles are
  above that local floor, so the Vicon map's tilt doesn't lower them.
- **LIO into Vicon's frame.** Each map's obstacle cells were rotated and shifted onto run 1's
  obstacle cells, searching heading, x and y for the best match. As a check, run 2 matched onto run
  1 comes back at 1.2° and 4 cm instead of zero. That is the method's precision.
- **Still against moving.** Each run's first snapshot (10 s in, the robot still) against its last
  one.

## 1. Are the maps good?

![The five final maps, each in its own frame](figures/elevation_map_2026-12-22/maps_as_saved.png)

Yes. In every map:
- the floor is flat and continuous: all have a spread of 6 mm (run 2: 8 mm), and 92–97% of floor
  cells lie within 5 cm of the plane;
- the tank is a square outline about 1 m wide with an empty middle, as on 2026-12-21: the LiDAR sees
  its walls, not its top;
- the other objects (the 0.4 m object at (−1, −2.8) and the row of objects along x ≈ 2.6, in
  Vicon's frame) have sharp edges.

In runs 1 and 2 the tank sits on its Vicon position. In runs 3–5 it sits about 3 m in front of the
start, roughly along the start heading, as section 2a explains.

## 2. Vicon against LIO

### 2a. The frame

![LIO maps moved into Vicon's frame, over run 1's obstacles](figures/elevation_map_2026-12-22/lio_in_vicon_frame.png)

`lio_anchor`'s gravity mode makes the world frame out of the start pose (`lio_anchor.cpp`, gravity
mode). z points up from the IMU's gravity and is 0 at the fitted floor, the origin is below the
robot, and +x is the robot's heading. This frame is fixed at the "Anchored" moment, so turning
afterwards doesn't change it. Vicon's frame is the room's, set in Tracker.

Matching each LIO map onto the Vicon map gives the start pose in Vicon's frame:

| Run | Start x, y (Vicon) | Start heading | LIO cells within 0.1 m of a Vicon cell | Vicon cells within 0.1 m of a LIO cell |
|---|---|---|---|---|
| 3 | (+0.18, +1.48) | −88° | 89% | 94% |
| 4 | (+0.13, +1.50) | −87° | 71% | 93% |
| 5 | (−0.90, +0.98) | −59° | 67% | 89% |

- Runs 3 and 4 started where the robot stood at 14:57, (+0.08, +1.47) at −89.5°, to within
  10 cm and 2.5°. The robot was set down again between the sessions, so a few cm is expected. So the obstacle that is in −y from the robot in Vicon's frame
  is in +x in LIO's: the robot faced −y.
- Run 5 started 1.2 m away and turned 29°, yet its map lines up just as well. A heading or
  position error in LIO would have rotated or shifted its obstacles.
- The last column says every LIO map contains the Vicon map's obstacles. Runs 4 and 5 also have
  cells the Vicon map lacks: run 4 from hopping (section 3), run 5 because it saw the objects'
  other sides from its spot.

### 2b. Position

| | Tank wall cells x | Tank wall cells y | Centre | From Vicon |
|---|---|---|---|---|
| Vicon | | | (+0.17, −1.52) | |
| Run 1 | −0.35…+0.65 | −2.05…−1.05 | (+0.15, −1.55) | 4 cm |
| Run 2 | −0.35…+0.65 | −2.05…−1.05 | (+0.15, −1.55) | 4 cm |
| Run 3 | −0.39…+0.63 | −1.99…−1.06 | (+0.12, −1.52) | 5 cm |
| Run 4 | −0.36…+0.65 | −1.97…−1.03 | (+0.14, −1.50) | 3 cm |
| Run 5 | −0.28…+0.70 | −2.06…−1.05 | (+0.21, −1.56) | 6 cm |

The centre is the middle of the outline, good to about half a cell (5 cm). The LIO rows come after
the move into Vicon's frame, which used the tank among the other obstacles, so they don't check
LIO's position independently. That would need the robot's Vicon pose at each LIO start: run
`vicon_objects.py` before each LIO run. In `state:=lio` nothing else reads the Vicon port.

### 2c. Floor

![Floor height against distance from the start](figures/elevation_map_2026-12-22/floor_vs_distance.png)

| Run | Floor tilt | Floor at the robot | Floor 4–5 m away |
|---|---|---|---|
| 1 (Vicon) | 2.31° (−1.46° in x, +1.79° in y) | 0.00 m | −0.15 m |
| 2 (Vicon) | 2.21° | 0.00 m | −0.14 m |
| 3 (LIO) | 0.19° | +0.02 m | +0.01 m |
| 4 (LIO) | 0.20° | +0.02 m | +0.02 m |
| 5 (LIO) | 0.32° | +0.02 m | +0.01 m |

- **Vicon's tilt is unchanged from 2026-12-21.** The new pipeline copies the Tracker object's
  "level", as the FAST-LIO-on-Vicon one did, and the tilt is the same size as on 2026-12-21
  (1.5–2° in each direction). The spirit-level test is still the next step.
- **LIO's floor is level** because "up" comes from gravity, measured during the hold.
- **LIO drifts up slowly.** Its floor rose 0.8–1.2 cm over each 30–40 s run, about 0.3 mm/s. At
  14:50, FAST-LIO's height drifted 2 cm in 32 s against Vicon with the robot still, so this is
  the pose drifting, not the map. It is small for a run of a minute.

### 2d. Height

The tank's wall cells read **0.70–0.73 m** (median) above the floor around them in all five runs.
On LIO's level floor that is also their height in the map (0.72 m in run 3). The Vicon maps put
them about 0.61 m, because the tilted floor is about 9 cm low under the tank. The 2026-12-21 report
estimated 0.70 m with the tilt corrected, and LIO confirms it. A tape measurement would still
settle it.

### 2e. Coverage and scans used

| Run | Scans in the map | Scans per second after the first 10 s | Measured cells | Bounded cells |
|---|---|---|---|---|
| 1 (Vicon, still) | 123 | 4.7 | 1867 | 706 |
| 2 (Vicon, moving) | 198 | 5.8–6.6 | 2004 | 728 |
| 3 (LIO, still) | 357 | 10.0 | 1996 | 1509 |
| 4 (LIO, hopping) | 416 | 10.0 | 2166 | 1628 |
| 5 (LIO, other spot) | 452 | 10.0 | 1777 | 1788 |

- **The Vicon runs used about half the Mid-360's 10 scans per second.** `vicon_scan_deskew`
  drops a scan when the poses have a gap over 50 ms in it, don't reach its end within 0.5 s, or
  don't go back as far as its start. Each 10 s it logs how many it placed and why it dropped the
  rest, but those lines weren't saved. The mapper also skips a cloud whose TF hasn't come within
  1 s.
  The maps still came out good: the scans it placed were placed well. But a dropped scan is lost
  data, and a gap over 50 ms would also stop hopcopter (`watchdog.state_timeout`).
- **The LIO maps reach further ahead.** The window is fixed in each world frame. In Vicon's, the
  robot stands at y = 1.5 facing −y, so the window ends 5.5 m in front of it. In LIO's, the robot
  is at the origin facing +x, so the window reaches 10 m ahead. That is why the LIO maps show the
  objects 6–8 m away and have twice as many bounded cells. It says nothing about quality.

## 3. Still against moving

![What changed after the first, still 10 seconds](figures/elevation_map_2026-12-22/changes_after_10s.png)

| Run | Cells in both snapshots | Changed > 5 cm | Changed > 20 cm | Removed | New | Pinholes, first → last |
|---|---|---|---|---|---|---|
| 1 Vicon, still | 1790 | 12 (0.7%) | 4 | 31 | 77 | 59 → 40 |
| 2 Vicon, moving | 1681 | 92 (5.5%) | 22 | 144 | 323 | 56 → **153** |
| 3 LIO, still | 1673 | 21 (1.3%) | 6 | 49 | 323 | 78 → 73 |
| 4 LIO, hopping | 1716 | 51 (3.0%) | 17 | 79 | 450 | 87 → 91 |
| 5 LIO, still, other spot | 1561 | 40 (2.6%) | 7 | 117 | 216 | 74 → 92 |

A pinhole is an unmeasured cell with at least 3 measured neighbours.

- **Moving changed more cells, and mostly raised them.** In run 2, 78 of the 92 changes raised a
  cell; in run 4, 34 of 51. Most are 2–5 m from the start. The mapper lets a higher hit replace a
  cell's height at once, so a scan placed a little wrong shows up as raised cells. At range, a
  small error in the pose's angle or timing moves points the most.
- **Run 2 is spotty,** as it looked. Its pinholes tripled. They come from cells removed by rays,
  which run in rows across the map (the black rows in the figure). Rays from slightly misplaced
  scans pass below the measured floor and delete it. Run 2's floor spread rose from 6 to 8–11 mm
  while moving.
- **Run 4 gained phantom tall cells.** It has 20 cells more than 1.5 m above the floor, up to 2.2 m,
  at (3.4–3.9, −1.8) and (5.6–5.8, 1.8–2.0). Run 3, from the same spot, has one. They came while
  hopping.
- **Both moving runs mapped an obstacle at the start spot,** 1.1–1.3 m tall: 20 cells in run 2,
  12 in run 4. The still runs have none there. Most likely it is the person who picked up and
  moved the robot, standing where it had stood.
- **Moving added coverage:** 323 new cells in run 2, against 77 in still run 1. Hopping in run 4
  added 450, against 323 in still run 3, whose new cells come from the LiDAR's pattern slowly
  filling in.
- **Run 5 changed more than a still run should** (2.6%, 117 cells removed, mostly 3–5 m away). The
  robot was still, so something in the scene probably moved, such as a person walking through.
  The files can't tell.

Moving on LIO (run 4) spoiled the map less than moving on Vicon (run 2): 3.0% against 5.5% of
cells changed, no rise in pinholes, but more phantom tall cells. FAST-LIO deskews each scan with
its own IMU-propagated pose, while the Vicon pipeline relies on two settings not yet tuned:
- `scan_time_offset` (still 0), which matters only while the robot moves;
- the 2.3° tilt, which stays fixed when still but rotates with the robot when it moves, smearing
  points at range.

The two runs moved differently (moved around, against hopping), so this comparison is rough.

## Still to do

1. **Find why Vicon mode drops half the scans.** Run `state:=vicon` and read `vicon_scan_deskew`'s
   10 s lines ("N scans placed … dropped: X for gaps, Y waiting for poses"). Check the Vicon rate
   in `hopcopter_state`'s "Vicon: … at X Hz" line, and the `max:` of
   `ros2 topic hz /hopcopter/pose`.
2. **Fix Vicon's tilt** (the spirit-level test, elevation_map_accuracy_2026-12-21.md, "Still to
   do"). LIO's level floor shows what the Vicon map should look like.
3. **Tune `scan_time_offset`** with the wall test (hardware_instructions.md, section 3b), then
   repeat run 2 and compare it with this one.
4. **Record the robot's Vicon pose before each LIO run** (`vicon_objects.py`). Then the LIO start
   pose can be checked against Vicon, not only against the Vicon map.
5. **Keep people out of the scans while moving the robot,** or note where they stood, so their
   cells aren't mistaken for map errors.
6. **Tape-measure the tank's height:** LIO says 0.72 m above the floor.
