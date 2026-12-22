# How the LiDAR elevation map is built (2026-12-22)

This report explains how the robot turns LiDAR scans into the 2.5D `/elevation_map` that the
planner and hopcopter read. It covers both hardware modes:
- `state:=vicon` places the scans with Vicon;
- `state:=lio` places them with FAST-LIO.

We wrote the mapping algorithm ourselves, with no mapping library. Its code:

| Part | File | ROS? |
|---|---|---|
| The mapper's core | [elevation_mapper.cpp](../ros2_ws/src/hopcopter_perception/src/elevation_mapper.cpp) | no (Eigen only), so `mapper_check` tests it offline |
| The mapper's ROS node | [lidar_elevation_mapper_node.cpp](../ros2_ws/src/hopcopter_perception/src/lidar_elevation_mapper_node.cpp) | yes |
| Placing scans on Vicon | [scan_deskew.hpp](../ros2_ws/src/hopcopter_perception/include/hopcopter_perception/scan_deskew.hpp) (no ROS; `state_check` tests it), [vicon_scan_deskew.cpp](../ros2_ws/src/hopcopter_perception/src/vicon_scan_deskew.cpp) (node) | |

The height update follows the style of ANYmal's `elevation_mapping` (Fankhauser et al.). The
code is our own.

**Summary**
- **Two jobs.** First, put every LiDAR point in the world. Then, turn those points into heights.
  `state:=` picks who does the first job. The second job is the same in both modes.
- **Placing the points.**
  - On Vicon, each point is placed with the robot's Vicon pose at the moment that point was
    measured. FAST-LIO doesn't run.
  - On LIO, FAST-LIO places them, and Vicon isn't used.
- **The map is a grid of 10 cm cells.** Each cell holds one height, the top surface, plus how
  sure we are of it (a variance).
- **Each scan updates the map in three steps:**
  1. find the points on vertical faces;
  2. trace every ray, which says how high each cell can be at most (its **upper bound**);
  3. use each point in its cell: a higher point **replaces** the height, a similar one is
     **averaged in**, a lower one is **ignored**.
- **A height is published only when it can be trusted:** 2 or more hits, and a ray has passed
  above it. Otherwise the cell is "unseen".
- **Foot contacts beat the LiDAR.** The first contact also fills a 0.6 m disk under the robot,
  which the LiDAR can't see.

## 1. The big picture

![The pipeline](figures/elevation_mapper_algorithm/pipeline.png)

For every scan, the mapper needs two things:
1. **the points, in the world frame;**
2. **where the LiDAR was** (the start of every ray).

`state:=` decides where both come from, so the map relies on the same source as the rest of the
robot:

| | `state:=vicon` | `state:=lio` |
|---|---|---|
| Who places the points | `vicon_scan_deskew`, from the Vicon pose | FAST-LIO |
| Mapper input | `/hopcopter/cloud_world` (in `world`) | `/cloud_registered_body` (in `body`) |
| Ray start | `livox_frame` | `hopcopter/lio_lidar` |
| Where "level" comes from | the Vicon Tracker object | gravity, from the IMU during the hold |
| Needs a hold before start | no | yes |

The command is the same in both modes, apart from `state:=`:
```bash
ros2 launch hopcopter_perception hardware.launch.py state:=vicon map:=lidar joy:=false \
  robot_config:=$HOME/hopcopter-bmp/ros2_ws/src/hopcopter_perception/config/hardware.yaml
```

## 2. Placing the points

### 2a. Why it can't be one pose per scan

A Mid-360 scan takes 0.1 s. In that time a hopping robot can move 20 cm and turn several
degrees. One degree of tilt moves a point 5 m away by 9 cm. So each point must be placed with
the pose **at the moment that point was measured**.

`state_check` simulates a hopping robot scanning a floor and a wall, and places every point
both ways:

| Method | Worst point, off its surface |
|---|---|
| one pose per point | 1.3 mm |
| one pose for the whole scan | 41 cm |

### 2b. On Vicon (`state:=vicon`)

`vicon_scan_deskew` reads the raw scan, `/livox/lidar`. Every point in it carries its own time:
the scan's start time (`timebase`) plus the point's offset (`offset_time`). For each point:
1. **Find the robot's pose at that time.** Vicon gives a pose every 10 ms, so the node takes the
   two Vicon frames around the point's time. It blends their positions in a straight line and
   their attitudes along the shortest rotation between them.
2. **Add the mount.** The LiDAR sits 12 cm above the base, upside down (a static TF from
   `hardware.yaml`).
3. **Move the point** from the LiDAR's frame into the world.

It publishes the scan on `/hopcopter/cloud_world`, already in `world`, stamped at the scan's
middle. The mapper then looks up `livox_frame` at that stamp for the rays' start.

It keeps the same points FAST-LIO keeps:
- the first 4 laser lines;
- not tagged as noise by the LiDAR;
- at least 0.3 m away.

**Three things can go wrong, and how each is handled:**

- **The two clocks.** The LiDAR and Vicon both stamp their data with the laptop's clock when it
  arrives, but each arrives with its own delay. If the LiDAR's delay is 5 ms longer, every point
  is placed with the pose from 5 ms too early. While hopping that moves points by up to 4.5 cm.
  `vicon.scan_time_offset` in `hardware.yaml` shifts the point times to line them up. It starts
  at 0. Tune it on the first live run (hardware_instructions.md, section 3b): turn the robot
  quickly in front of a wall, and keep the offset that makes the wall the thinnest.
- **Gaps in Vicon.** If Vicon loses the robot for more than 50 ms during a scan
  (`vicon.scan_max_gap`), the scan is dropped rather than guessed. The map misses that scan.
- **Waiting.** A scan's last points can arrive before the Vicon pose that covers them. The scan
  waits up to 0.5 s for it, and is then dropped with a warning. Scans from before the first
  Vicon pose are dropped quietly.

The node logs every 10 s how many scans it used and dropped, and why.

### 2c. On LIO (`state:=lio`)

FAST-LIO runs on the same raw scan and the LiDAR's own IMU. It corrects each scan for the motion
during it, much as 2b does, but with its own pose estimate. It then publishes the scan on
`/cloud_registered_body`, in its `body` frame (the LiDAR's IMU).

The mapper looks up world ← `body` in TF at the scan's time. That chain has two links:
- `world → camera_init`, set once by `lio_anchor` during the hold: "up" from gravity, height
  zero at the floor under the robot, x along the robot's heading;
- `camera_init → body`, FAST-LIO's pose, updated every scan.

The rays start at `hopcopter/lio_lidar`, the LiDAR's origin.

### 2d. What the mapper node does with the scans

The rest is the same in both modes:
- It keeps up to 30 scans in a queue and works through them every 10 ms.
- A scan whose TF isn't there yet waits. It is dropped once it is 1 s older than the newest
  scan.
- It warns if more than 11 scans a second arrive. That means a second node, left over from an
  earlier launch, is publishing the same topic.
- It publishes the map at 2 Hz, and saves `snapshot_<stamp>_<n>.json` every 10 s and once more
  at shutdown.

The ray start is taken once per scan, at its middle. Only the noise model and the ray tracing
use it (sections 5a and 6). For those, a few cm of motion within a scan doesn't matter.

## 3. The grid

The cells are 0.1 m, lined up with the planner's grid: a cell's centre is at origin +
(i + 0.5) × 0.1. On the robot the map is 12 × 8 m, with its corner at (−2, −4) (the launch
file's `map_size_*` and `map_origin_*`).

Each cell stores:

| What | Used for |
|---|---|
| the height and its variance | the estimate (section 5) |
| the 3 lowest ray heights that passed over it | its upper bound (section 6) |
| the 3 highest ray heights that passed over it | checking that its top was seen (section 5c) |
| hits: all of them, and since the height was last reset | the 2-hit rule (section 5c) |
| rays that passed well below its height | deleting heights that aren't there (section 6) |
| flags: `assumed`, `contact`, `face` | start disk and foot contacts (section 8), face-only cells (section 7) |
| a run of hits below the height | correcting a height that is too high (section 5b) |

## 4. One scan, in order

`integrate_scan(origin, points)` makes three passes over the scan:
1. Find the face points (section 7).
2. Trace every ray (section 6).
3. Use each point in its cell (section 5).

Rays go before points, so in one scan a point wins over a ray that just missed it.

## 5. Heights

### 5a. How noisy one point is

Each point gets its own height variance:

σ² = (`range_sigma` · sin el)² + (r · `attitude_sigma` · cos el)² + `min_sigma`²

r is the distance, and el is the ray's angle below horizontal. The three parts:
- **Range noise** (2 cm) moves the point along the ray. Only its vertical part matters, so a
  steep ray feels more of it.
- **An attitude error** (0.002 rad, about 0.1°) tilts the ray. That lifts or drops a far point by
  r times the angle, so a flat, far ray feels more of it.
- **A 1 cm floor**, so no point is trusted more than that.

For example, at 2 m and 20° below horizontal, σ = √(0.0068² + 0.0038² + 0.01²) ≈ 1.3 cm.

Only points between 0.3 m and 8 m change heights. Rays up to 30 m long still carve (section 6).

### 5b. What a point does to its cell

![One cell's update rule](figures/elevation_mapper_algorithm/cell_update.png)

Let d = (point's height − cell's height) and s = √(cell variance + point variance). Then:

| Case | Action | Why |
|---|---|---|
| empty cell, or only assumed | take the point's height | the first measurement |
| d > +3s | **replace** the height, unless it is a foot contact | a higher surface; the map wants the top |
| −3s ≤ d ≤ +3s | **average it in** (a Kalman update): h = (var_pt·h + var_cell·z)/(var_cell + var_pt); the variance shrinks, but σ stays at 1 cm or more | the same surface, measured again |
| d < −3s | **ignore** it, but count it in the "below-run" | e.g. a wall's face, under its top |

**The below-run** is how a height that is too high gets fixed. Suppose 30 points in a row land
below the height and agree with each other (spread under 1.5 cm). Then they replace it. A
wall's face never agrees with itself that well, because its points cover its whole height. A
stray high point does get fixed this way, and so does a height left behind by a bad pose.

**Why the cell's σ has a 1 cm floor.** A 10 cm cell on a slope gets points spread over more than
1 cm. Without the floor, the variance would shrink toward zero. Then the top of that spread would
look like "a higher surface", and the cell would creep up.

### 5c. When a height counts

A cell's height is published only if both hold:
- **at least 2 hits since its last reset** (`min_hits`): one stray point is never a landing;
- **its top has been seen**: the 3rd-highest ray that passed over the cell is more than 5 cm
  above the height.

The second test is for tall things. Say the LiDAR sees a 3 m pole from 1.5 m away. It only
ever hits the pole's side, so its highest hit is not the top, and only a ray passing above the
pole proves where the top is. Foot contacts and the start disk skip both tests.

## 6. Ray tracing: what empty space proves

![Ray carving](figures/elevation_mapper_algorithm/ray_carving.png)

A ray from the LiDAR to its point crossed empty space. So the ground under the ray's path is
lower than the ray. `carve()` walks each ray through the grid cell by cell and, in each cell it
crosses:

- **Only near the centre.** It uses the cell only if the ray passes within 3 cm of the cell's
  centre (seen from above). A cell stands for the ground at its centre, and a ray that clips a
  corner can miss a pad that covers the rest.
- **Not near the end.** It skips the last 0.15 m before the point, where the point's own noise
  could put the surface.
- **The bound.** It takes the ray's highest point over the cell, adds a margin (5 cm + 2 · r ·
  0.002), and stores it if it is among the 3 lowest. **The upper bound is the 3rd lowest.**
  So one or two rays that went through a surface don't pull it down.
- **Seeing the top.** It stores the ray's lowest point over the cell if it is among the 3
  highest (section 5c).
- **Deleting.** If 3 rays pass more than 10 cm below a height, nothing is there any more, so the
  height is deleted. This removes ghost heights and things that moved. Foot contacts are never
  deleted.
- **Through a surface.** Sometimes a ray passes 10 cm below a height we trust: 10 or more hits
  and its top seen, or a foot contact. That ray must have gone through the surface. Real LiDARs
  do this at the edge of an object (a "mixed pixel" measured at the background's range). The ray
  stops there, and its point is thrown away.

**Why the bound matters.** It lets the planner reason about cells it can't see. Say no ray
reached a box's top, but rays passed over it. Then the box has no height, but the bound says how
tall it can be at most. The planner and hopcopter's clearance check treat that cell as ground at
its bound, and never land on it.

## 7. Face points and edges

![Face points and edge attribution](figures/elevation_mapper_algorithm/face_edge.png)

These two rules stop surfaces from growing a cell toward the robot
(docs/lidar_map_quality_plan.md, Fix 2).

**Face points.** A point on a vertical face (a step's riser, a pole's side, a wall) sits right
on the line between two cells. Range noise pushes some of them into the floor cell in front. As
that cell's highest point, it would replace the floor's height. So before any heights change,
each point is checked against the other points of the same scan. It is a face point if some
other point is:
- within 6 cm, seen from above;
- 5–50 cm higher or lower;
- and the line between them is steeper than 60°.

To keep this fast, points are sorted into 6 cm squares, and each point is compared only with
the 9 squares around it.

What happens to a face point depends on its cell:
- **The cell has a ground height:** the face point is ignored.
- **Only faces have reached the cell** (a pole's inside, a step whose top no ray saw): the point
  is kept, but the cell is marked `face` and published as unseen. Its first ground point
  replaces it.

**Edges.** Range noise also pushes a top surface's points a few cm past its edge, onto the lower
surface beyond. So when a point would raise a well-measured cell (5+ hits) by more than 3σ, the
mapper first looks back and forward along the ray's direction, up to 3 · `range_sigma` · cos el
(about 6 cm). If a cell there is already that high, the point belongs to that cell and is
thrown away. Such points also don't break a below-run that is fixing a cell.

## 8. Foot contacts and the start disk

hopcopter publishes every touchdown's foot position on `/hopcopter/foot_contact`. The mapper
writes it into its cell as a near-certain height (σ 5 mm), marked `contact`. Nothing beats it:
- higher points don't replace it;
- rays don't delete it;
- below-runs don't move it.

The **first** contact also fills a 0.6 m disk around the foot with **assumed** ground at the
foot's height (σ 5 cm), in cells that have no height yet. The upside-down Mid-360 can't see the
floor right under the robot. Without the disk, the robot couldn't plan its first hop. Any real
point replaces an assumed height.

When the robot is only held, with hopcopter off (as in elevation_map_accuracy_2026-12-21.md), there are no
contacts and no disk.

## 9. What gets published

`/elevation_map` (`grid_map_msgs/GridMap`, transient_local) has 4 layers: `elevation`,
`upper_bound`, `variance` and `hits`. Every cell ends up in one of these states:

| Cell | `elevation` | `upper_bound` | The planner and hopcopter read it as |
|---|---|---|---|
| a trusted height (2+ hits, top seen), a contact, or assumed | h | the bound | ground: can land |
| hits and top seen, but fewer than 2 hits | NaN | the bound | unseen: ground at the bound, no landing |
| only face points, top seen | NaN | the bound | unseen: ground at the bound |
| no hits, but rays passed over | NaN | the bound | unseen: ground at the bound |
| hits, but no ray passed above them | NaN | NaN | OBSTACLE: may be taller than anything seen |
| nothing | NaN | NaN | OBSTACLE |

The `upper_bound` layer is also how the planner knows it has a LiDAR map rather than a hand-made
one (CLAUDE.md, "The map contract"). Landings keep 0.3 m away from unseen cells.

The snapshot JSON holds `elevation`, `upper_bound`, `raw` (the height, trusted or not), `hits`,
`flags`, and `known` when there is a known map to score against. The scores are in
`score_<stamp>.csv`, one row per publish.

## 10. What limits the map's accuracy

The mapper itself adds little error: about 1.3 cm per point, averaged over many points per cell.
Most of the error comes from where the points were placed:

| Source | Mode | Effect |
|---|---|---|
| The Tracker object's "level" is off | Vicon | the whole map tilts with it: 1.5° is 13 cm over 5 m |
| `scan_time_offset` is wrong | Vicon | only while moving: up to 4.5 cm for 5 ms while hopping; nothing when still |
| Vicon gaps | Vicon | scans dropped, never misplaced |
| FAST-LIO drift or a jump | LIO | the map shifts or tilts with the pose; a jump can leave a ghost height, which the below-run or the ray deletion then removes |
| The anchor's "level" from gravity | LIO | the whole map tilts with it |
| Wall points: highest hit wins | both | a wall's cell reads the highest part of the wall the LiDAR reached |

In elevation_map_accuracy_2026-12-21.md the floor tilt came from the first row. Its runs used the older
path (FAST-LIO anchored once to Vicon during the hold), which copied the Tracker's "level" in
the same way. With the robot held still, the new Vicon mode should give the same map.

Two things in that report come from the rules above:
- **The tank is an outline with an empty middle.** Its wall cells have points from the wall and
  rays passing above, so they count. Nothing ever hits the inside, so it stays unseen.
- **The wall cells read high,** because a higher point always replaces (section 5b).

## 11. Comparison to existing mappers

Checked on 2026-12-22, for ROS 2 Humble. This laptop has an NVIDIA RTX 500 Ada (4 GB), so a GPU
mapper could run here.

### The options

| Library | What it builds | On Humble? | GPU? | Status |
|---|---|---|---|---|
| ANYbotics `elevation_mapping` | a 2.5D height map around the robot | no: ROS 1, with early community ports | no | archived 2026-11-16 |
| `elevation_mapping_cupy` (ETH) | a 2.5D height map, plus optional layers (traversability, semantics, colour) | the official ROS 2 branch targets Jazzy; a fork (iit-DLSLab) runs on Humble | yes (CUDA) | maintained |
| OctoMap (`octomap_server`) + `grid_map_octomap` | 3D voxels marked free, occupied or unknown, turned into a height map | yes, from apt (installed here) | no | maintained |
| nvblox (NVIDIA Isaac ROS) | a 3D distance field and a 2D costmap | older releases only; the current one targets Jazzy | yes | maintained |
| `grid_map_pcl` | a height map from a saved point cloud file | yes, from apt | no | maintained; offline only |
| voxblox, wavemap (ETH) | 3D maps | no: ROS 1 | no | |

The two closest are ANYbotics' `elevation_mapping`, where our height rule comes from, and
`elevation_mapping_cupy`, its newer GPU version. OctoMap is the closest that runs on the CPU on
Humble.

### What our planner needs

A map that looks right isn't enough. It has to give the planner what it reads (section 9):
1. **an upper bound for unseen cells**, so it can hop over a box whose top it never saw, and plan
   toward goals it hasn't seen yet;
2. **"unseen" kept apart from "measured"**: no height until its top is seen (section 5c);
3. **foot contacts** as near-certain heights, and the start disk;
4. **clean edges on 10 cm cells**, because the robot lands right next to steps and pads
   (section 7);
5. **a fixed world map**, in the frame hopcopter flies in.

### Each option against ours

**ANYbotics `elevation_mapping`**
- Better: a mature, well-tested design. It grows each cell's variance as the robot moves, to
  allow for pose drift, and it removes cells that rays show are gone.
- Worse: ROS 1 only, and archived. Its map moves with the robot, but our planner wants a fixed
  world map. It has no upper bound and no foot contacts.
- In short: we already use its main idea, the replace / average / ignore rule (section 5b).

**`elevation_mapping_cupy`**
- Better: fast on a GPU, tested on ANYmal in rough terrain, with drift handling, ray cleanup,
  and plug-in filters (smoothing, hole filling, plane finding, learned traversability).
- Worse:
  - Speed isn't our problem: our 9,600-cell map takes about 11 ms a scan on the CPU
    (`mapper_check`), and scans are 100 ms apart.
  - It needs CUDA, and on Humble a small community fork in Docker.
  - It has no upper bound and no top check. We would have to add both inside its GPU code.
  - Hole filling is wrong for us: it makes up heights in unseen cells, which our planner refuses
    to land on, on purpose.
  - It has no foot contacts, and our scoring (`mapper_check`, the score CSVs) would need
    rebuilding.
- In short: the best library option, but it solves a problem we don't have (speed) and lacks
  what we need (items 1–3).

**OctoMap + `grid_map_octomap`**
- Better: real 3D, so overhangs (a table, a bar to hop under) and "unknown" are explicit. Its
  free space comes from rays, like ours. On apt, on the CPU, widely used.
- Worse:
  - Heights come in voxel steps (5 cm voxels give 5 cm steps). Ours are continuous, with about
    1 cm of noise.
  - A noisy point on a riser fills a voxel in front of it, so edges grow (the problem of
    section 7).
  - The bound, the top check and the foot contacts would still be ours to write.
- In short: worth it only if the robot has to hop under things.

**nvblox** is built for wheeled robots' 2D costmaps ("is anything at this height?"), not for
heights to land on. It needs a GPU, and its Humble support is fading. A poor fit.

**`grid_map_pcl`** works only on a saved `.pcd` file. It can't run live, but it could turn a
saved cloud of the lab into a reference map to score ours against.

### Verdict

Writing our own was reasonable:
1. **The planner needs things no library gives:** the upper bound, the top check and foot
   contacts. These are most of the hard parts (sections 5c, 6, 8), and we would have written
   them anyway.
2. **The core height rule isn't new.** It is ANYbotics', so skipping the library cost little.
3. **Speed is fine:** 11 ms a scan on the CPU, for scans 100 ms apart.

What we gave up: years of testing on real robots, drift handling, ready-made filters, and a
community to ask. We also find our own bugs; the face and edge problems of section 7 were found
that way.

**When to look again:**
- the maps get much bigger or finer (5 cm cells, 50 m rooms), or we add cameras or semantics:
  `elevation_mapping_cupy`;
- the robot has to hop under things: a 3D map such as OctoMap.

**A cheap test:** record a rosbag of the mapper's input (`/hopcopter/cloud_world` on Vicon,
`/cloud_registered_body` on LIO) and TF from one run. Run `elevation_mapping_cupy` (the Humble
fork) on it, and compare its map with our snapshot: the tank's position, the floor and the
edges. Most of the effort would be setting up Docker and CUDA.

Sources:
[ANYbotics/elevation_mapping](https://github.com/ANYbotics/elevation_mapping),
[elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy) and
[its docs](https://leggedrobotics.github.io/elevation_mapping_cupy/),
[iit-DLSLab/elevation_mapping_gpu_ros2](https://github.com/iit-DLSLab/elevation_mapping_gpu_ros2),
[octomap_server](https://index.ros.org/p/octomap_server),
[grid_map_octomap](https://index.ros.org/p/grid_map_octomap/),
[Isaac ROS nvblox](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html),
[grid_map_pcl](https://index.ros.org/p/grid_map_pcl/),
[wavemap](https://github.com/ethz-asl/wavemap).

## Parameters

**Placing scans on Vicon** (`vicon_scan_deskew`; the first two are set from `hardware.yaml`):

| Parameter | Default | What it does |
|---|---|---|
| `time_offset` (`vicon.scan_time_offset`) | 0 s | added to each point's time before looking up its pose |
| `max_gap` (`vicon.scan_max_gap`) | 0.05 s | drop a scan across a longer Vicon gap |
| `max_wait` | 0.5 s | how long a scan waits for the Vicon pose that covers it |
| `min_range` / `max_line` | 0.3 m / 4 | the points kept, as FAST-LIO keeps them |

**The mapper.** All have ROS parameter names (`height.*`, `bound.*`, `confirm.*`, `face.*`,
`edge.*`, `start_disk_radius`). The defaults are in `MapperParams`
([elevation_mapper.hpp](../ros2_ws/src/hopcopter_perception/include/hopcopter_perception/elevation_mapper.hpp)).
CHANGELOG.md records why they have these values.

| Parameter | Default | What it does |
|---|---|---|
| `map.resolution` | 0.1 m | cell size |
| `height.min_range` / `max_update_range` | 0.3 / 8 m | the points that change heights |
| `height.range_sigma` / `attitude_sigma_deg` | 2 cm / 0.115° | the noise model (section 5a) |
| `height.min_sigma` / `min_cell_sigma` | 1 cm / 1 cm | floors on a point's and a cell's σ |
| `height.mahalanobis_threshold` | 3 | the replace / average / ignore boundary, in σ |
| `height.min_hits` | 2 | hits before a height counts |
| `bound.margin` / `end_skip` / `center_tolerance` | 5 cm / 0.15 m / 3 cm | ray tracing |
| `bound.clear_margin` / `clear_rays` | 10 cm / 3 | deleting a height that rays pass under |
| `bound.trusted_hits` | 10 | hits before a ray under a height counts as "through a surface" |
| `confirm.margin` | 5 cm | how far above a height a ray must pass to show its top |
| `face.radius` / `min_dz` / `max_dz` / `min_slope` | 6 cm / 5 cm / 50 cm / tan 60° | face points |
| `edge.sigmas` / `min_support` | 3 / 5 | edges |
| `start_disk_radius` | 0.6 m | assumed ground at the first contact |
| `tf_max_wait` / `publish_rate` | 1 s / 2 Hz | the node (section 2d) |
