# Elevation map accuracy against Vicon (2026-12-21)

How closely the LiDAR elevation map, built with `state:=vicon map:=lidar`, matches positions from
Vicon. In this mode the map is built in Vicon's frame, so the two compare directly.

> These runs placed the scans with FAST-LIO, anchored once to Vicon during the hold. Since
> 2026-12-22, `state:=vicon map:=lidar` places them with the Vicon pose itself and runs no FAST-LIO
> (`vicon_scan_deskew`; elevation_mapper_algorithm.md, section 2). With the robot held still, as
> here, the two should give the same map.

**Summary**
- **Horizontal position: good.** The water tank lands within 3–6 cm of its Vicon centre, under one
  map cell (10 cm), also with the robot turned about 35°.
- **Floor height near the robot: good** since the offset fix: 0.00–0.03 m within 1 m of the robot.
  It was +0.45 m before.
- **Floor tilt: not fixed yet.** The floor falls 3–4 cm per metre from the robot (about 1.5–2°),
  so heights a few metres away read several cm low.
- **Obstacle height: not checked yet.** It needs the tank's height measured with a tape.

## Setup

- LiDAR upside down on the robot, held still at one spot for each run. Map cells are 0.1 m.
- `hardware.yaml`: `mount.xyz` `[0, 0, 0.12]` and `vicon.offset_xyz` `[0, 0, -0.17]`, both measured.
  The Tracker object's yaw was fixed in Tracker. `vicon.offset_rpy_deg` is still zero.
- Vicon positions came from `ros2 run hopcopter_perception vicon_objects.py`, and map obstacles from
  `map_obstacles.py` (docs/hardware_instructions.md, section 7).

| Run | Snapshot | Robot (Vicon) x, y | Robot heading |
|---|---|---|---|
| 1 | `snapshot_2026-12-21_17-28-40_2.json` | (−0.17, +1.34) | −92° |
| 2 | `snapshot_2026-12-21_17-30-05_3.json` | (−1.01, +0.80) | −57° (turned ~35°) |

Vicon's `water_tank`: **x +0.031, y −1.392**, markers at z 0.824, heading −89.7°, so its sides run
along x and y.

## 1. Horizontal position

![Both maps, with the tank and robot from Vicon](figures/elevation_map_accuracy/maps_with_vicon.png)

The tank appears as a square outline about 1 m wide. The LiDAR sees its walls but not its top, so
the inside is blank (unseen).

![Tank close-up: map wall cells against the Vicon centre](figures/elevation_map_accuracy/tank_zoom.png)

| | Tank centre x | Tank centre y | Difference from Vicon |
|---|---|---|---|
| Vicon | +0.03 | −1.39 | |
| Map, run 1 | about −0.02 to +0.05 | −1.40 | ≤ 5 cm |
| Map, run 2 | about 0.00 to +0.05 | −1.40 to −1.45 | ≤ 6 cm |

The map's centre is the middle of the outline of wall cells, which is only good to about half a
cell (5 cm). Both runs put the tank in the same place, though the robot stood in a different spot
and faced a different way. A heading error would have rotated the tank around the robot, so the
yaw fix in Tracker works.

## 2. Floor height

![Floor height against distance from the robot](figures/elevation_map_accuracy/floor_vs_distance.png)

| Distance from robot | Before (15:56) | Run 1 (17:28) | Run 2 (17:30) |
|---|---|---|---|
| 0–1 m | +0.46 to +0.50 | +0.02 to +0.03 | 0.00 to +0.01 |
| 2–3 m | +0.39 to +0.40 | −0.07 to −0.09 | −0.06 to −0.09 |
| 4–5 m | +0.26 to +0.30 | −0.16 to −0.18 | −0.15 to −0.17 |

**Why the floor was 0.45 m high.** The LiDAR's position is Vicon's marker position + `vicon.offset`
+ `mount`. With offset 0 and the old placeholder mount of 0.4 m, the LiDAR was placed 0.45 m above
where it really is, and the floor moved up with it. The measured values (the Crazyflie 0.17 m below
the markers, the LiDAR 0.12 m above the Crazyflie) put it in the right place.

![The height chain before and after](figures/elevation_map_accuracy/height_chain.png)

**Why the floor still slopes.** The map's "level" comes from the Tracker object's tilt. That is
about 1.5–2° off the LiDAR's real tilt, so the floor drops with distance. A plane fitted to the
floor of every Vicon run tilts by 1.2–1.5° about x and 1.3–2.0° about y. The LIO maps, which take
"up" from gravity, are level to 0.06°.

## 3. Obstacle height

The tank's wall cells read **0.62–0.65 m**. This can't be compared with Vicon yet:
- Vicon's z (0.824 m) is the markers' height, which sit on top of the tank, not the top itself.
- The tank is 2–3 m from the robot, so the tilt lowers its cells by about 6–9 cm. Corrected, they
  would read about 0.70 m.

**Measure the tank's height with a tape.** If it is about 0.70 m, the tilt explains the whole
difference.

## Still to do

1. **Fix the tilt.** First do the spirit-level test: hold the Crazyflie level and read
   `/hopcopter/pose`.
   - If Vicon says it is tilted about 2°, the Tracker axes are off: set `vicon.offset_rpy_deg`
     ≈ `[1.4, -1.7, 0.0]` or re-level the object in Tracker.
   - If Vicon says it is level, the LiDAR's mount is off: correct `mount.rpy_deg`.
2. **Tape-measure the tank's height** and compare it with its wall cells after the tilt fix.
3. **Check the Vicon stream for gaps.** `hopcopter_state` warns "No Vicon packets" every few seconds,
   which means gaps of 200 ms or more. Mapping is unaffected, but hopcopter stops after 50 ms without
   state. Run `ros2 topic hz /hopcopter/pose` before hopping.
