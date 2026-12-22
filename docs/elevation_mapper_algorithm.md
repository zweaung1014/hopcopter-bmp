# How the LiDAR elevation mapper works (2026-12-22)

How `lidar_elevation_mapper` turns LiDAR scans into the 2.5D `/elevation_map` that the planner
and hopcopter read. We wrote the algorithm ourselves; it uses no mapping library. The core is
[elevation_mapper.cpp](../ros2_ws/src/hopcopter_perception/src/elevation_mapper.cpp) (about 470
lines, Eigen only, no ROS), so `mapper_check` can test it offline with simulated scans. The ROS
node around it is
[lidar_elevation_mapper_node.cpp](../ros2_ws/src/hopcopter_perception/src/lidar_elevation_mapper_node.cpp).
The height update follows the style of ANYmal's `elevation_mapping` (Fankhauser et al.), but the
code is our own.

**Summary**
- **The map is a grid of 10 cm cells.** Each cell stores one height, the top surface, with a
  variance: a "2.5D" map.
- **Each scan takes three steps:**
  1. Mark the points that lie on vertical faces.
  2. Trace every ray through the grid. The empty space along a ray gives each cell an **upper
     bound** and confirms heights below it.
  3. Update the cell each point lands in: a higher hit **replaces** the height, a similar one is
     **fused**, a lower one is **ignored**.
- **A height is published only when it can be trusted:** at least 2 hits, and some ray has
  passed above it. Otherwise the cell is "unseen": NaN elevation, with a bound if rays passed
  over it.
- **Foot contacts** override the LiDAR. The first contact also fills a 0.6 m disk around the
  robot, the area the LiDAR can't see.
- **`state:=` decides what places the scans.** On Vicon, each point is placed with the Vicon
  pose at its own time, and FAST-LIO doesn't run. On LIO, FAST-LIO places them. The algorithm is
  the same either way.

## 1. Where the points and the pose come from

![The pipeline](figures/elevation_mapper_algorithm/pipeline.png)

The mapper needs two things for each scan: the points in the world, and where the LiDAR was (the
rays' origin). `state:=` decides where both come from, so the map relies on the same source as
the rest of the robot.

A Mid-360 scan takes 0.1 s, and a hopping robot moves and turns a lot in that time. So each point
has to be placed with the pose at the moment that point was measured, not one pose for the whole
scan. In `state_check`'s simulated hopping, one pose per scan puts points up to 41 cm off; one
pose per point, 1.3 mm.

**On Vicon (`state:=vicon`), FAST-LIO doesn't run.** `vicon_scan_deskew` reads the raw scan
(`/livox/lidar`), in which every point carries its own time. For each point it takes the robot's
Vicon pose at that time, interpolated between the two nearest Vicon frames (100 Hz), adds the
mount, and moves the point into the world. It publishes the result on `/hopcopter/cloud_world`.
The mapper reads that, with its rays starting at `livox_frame` (the Vicon pose plus the mount).
Two details:
- The LiDAR's and Vicon's timestamps both come from the laptop's clock, but each arrives with its
  own delay. `vicon.scan_time_offset` lines them up; a 5 ms error moves points by up to about
  4.5 cm while hopping.
- A scan during a Vicon gap over 50 ms is dropped rather than guessed.

**On LIO (`state:=lio`), Vicon isn't used.** The mapper reads `/cloud_registered_body`: FAST-LIO's
copy of each scan, already corrected for the motion during the scan, in FAST-LIO's `body` frame
(the LiDAR's IMU). It looks up world ← `body` in TF at the scan's time: `lio_anchor`'s
`world → camera_init`, set once during the hold from gravity and the floor, then FAST-LIO's
`camera_init → body`. The rays start at `hopcopter/lio_lidar`, the LiDAR's origin under `body`.

Before 2026-12-22, `state:=vicon map:=lidar` used the FAST-LIO path, anchored once to Vicon during
the hold. The runs in elevation_map_accuracy.md were made that way. That is how the Tracker
object's tilt got into those maps: the anchor copied Vicon's idea of "level". On Vicon it still
does, now through every pose.

The node keeps up to 30 clouds in a queue and processes them every 10 ms. A cloud waits up to 1 s
for its TF and is then dropped. It publishes the map at 2 Hz and writes
`snapshot_<stamp>_<n>.json` every 10 s and once more at shutdown.

## 2. The grid and what each cell stores

The cells are 0.1 m, centred on the planner's lattice (centre = origin + (i + 0.5) × 0.1). On the
robot the map is 12 × 8 m with its corner at (−2, −4), set by the launch file's `map_size_*` and
`map_origin_*`.

| Per cell | Meaning |
|---|---|
| `h`, `var` | the height estimate and its variance |
| 3 lowest ray heights over it | the upper bound is the 3rd lowest |
| 3 highest ray heights over it | the height is "confirmed" once the 3rd highest is above it |
| `hits`, `fresh` | all hits used; hits since the height was last reset |
| `clear` | rays that passed well below the height |
| flags | `assumed` (start disk), `contact` (foot), `face` (only face points so far) |
| below-run | count, mean and spread of a run of hits below the height |

## 3. One scan, step by step

`integrate_scan(origin, points)` runs three passes over the scan, in this order:
1. Classify face points (section 5).
2. Carve every ray (section 4).
3. Apply each hit to its cell (below).

Carving comes before the hits, so within one scan a hit wins over a ray that grazed past it.

### 3a. How noisy one hit is

Each hit gets its own height variance:

σ² = (`range_sigma` · sin el)² + (r · `attitude_sigma` · cos el)² + `min_sigma`²

where r is the range and el the angle of the ray below horizontal. Range noise (2 cm) moves the
point along the ray, and only its vertical part matters. An attitude error (0.002 rad, about
0.1°) tilts the ray, which moves the point vertically by r times that angle. Example: at 2 m,
20° below horizontal, σ = √(0.0068² + 0.0038² + 0.01²) ≈ 1.3 cm.

Only hits between 0.3 m and 8 m update heights. Rays up to 30 m still carve.

### 3b. What a hit does to its cell

![One cell's update rule](figures/elevation_mapper_algorithm/cell_update.png)

With d = z − h and s = √(var_cell + var_hit):

| Case | Action | Why |
|---|---|---|
| empty cell, or only assumed | take the hit as the height | first measurement |
| d > +3s | **replace** the height (unless it's a foot contact) | a higher surface: we want the top |
| −3s ≤ d ≤ +3s | **Kalman fusion**: h = (var_hit·h + var_cell·z)/(var_cell + var_hit); the variance shrinks, but not below (1 cm)² | the same surface, measured again |
| d < −3s | **ignore**, but add it to the below-run | e.g. a wall's face under its top |

The below-run is the way back from a height that is too high. If 30 hits in a row land below the
estimate and agree with each other (spread under 1.5 cm), they replace it. A wall's face never
agrees with itself that well, because its hits span its whole height. A stray high outlier, or a
height left behind by a pose jump, gets corrected this way.

The 1 cm floor on a cell's own σ matters: a 10 cm cell on a slope spreads its hits by more than
that. Without the floor, the variance would collapse and the top of that spread would count as a
"higher surface", ratcheting the cell up.

### 3c. When a height counts

`elevation(i)` publishes `h` only if both of these hold:
- **at least 2 fresh hits** (`min_hits`): one lone outlier is never a landing;
- **its top has been seen**: the 3rd-highest ray that passed over the cell is more than 5 cm above
  `h`.

The second test catches tall things. A 3 m pole seen from 1.5 m away only ever gets hits on its
side. Its highest hit is not its top, and without a ray passing above it nothing proves that it
is. Foot contacts and the start disk skip both tests.

## 4. Ray carving: what empty space proves

![Ray carving](figures/elevation_mapper_algorithm/ray_carving.png)

A ray from the LiDAR to its hit crossed empty space, so the terrain under its path is lower than
the ray. `carve()` follows each ray through the grid cell by cell (a 2D DDA, clipped to the map)
and, for each cell it crosses:

- **Only cells whose centre is within 3 cm of the ray** (in xy). A 2.5D cell stands for the terrain
  at its centre, and a ray that clips a corner can miss a pad covering the rest.
- **The last 0.15 m before the hit is skipped**: the hit's own noise could put it there.
- **The bound.** The ray's highest point over the cell, plus a margin of 5 cm + 2 · r · 0.002, goes
  into the cell's 3 lowest. The **upper bound is the 3rd lowest**, so one or two rays that went
  through a surface don't pull it down.
- **Confirmation.** The ray's lowest point over the cell goes into the cell's 3 highest (section 3c).
- **Clearing.** If 3 rays pass more than 10 cm under a height, nothing is there any more: the
  height is deleted. This removes phantoms and things that moved. Foot contacts are never
  cleared.
- **Through a surface.** If a ray passes 10 cm under a height we trust (10+ hits with its top seen,
  or a contact), the ray must have gone through it: a mixed pixel at an object's silhouette, which
  real LiDARs return at the background's range. The ray stops carving there, and its hit is
  dropped.

The bound is what lets the planner reason about cells it can't see. A box's top that no ray
reached has no height, but if rays passed over it the bound says how tall it can be at most. The
planner and hopcopter's clearance check treat such a cell as terrain at its bound, never as a
landing.

## 5. Face points and edge attribution

![Face points and edge attribution](figures/elevation_mapper_algorithm/face_edge.png)

These two fixes stop surfaces from growing a cell toward the robot
(docs/lidar_map_quality_plan.md, Fix 2).

**Face points.** A hit on a vertical face (a step's riser, a pole's side, a wall) sits right on
the border of two cells, and range noise scatters some of these hits into the floor cell in
front. As the highest hit there, it would replace the floor's height. So, before any updates,
each point is checked against the other points of the same scan. A point is on a face if
another point is:
- within 6 cm in xy,
- 5–50 cm higher or lower,
- and the line between them is steeper than 60°.

Points are bucketed in 6 cm squares, so each point is compared only with the 9 buckets around it.

A face point is **ignored** in a cell that already has a ground height. In a cell that nothing
but faces has reached (a pole's inside, a step whose top no ray saw), it is stored, but the cell
is flagged `face` and published as unseen. The cell's first ground hit replaces it.

**Edge attribution.** Range noise also pushes a top surface's points a few cm past its edge, onto
the lower surface beyond it. If a hit would raise a well-established cell (5+ fresh hits) by
more than 3σ, the mapper first looks back and forward along the ray's horizontal direction, by
up to 3 · `range_sigma` · cos el (about 6 cm). If a neighbouring cell there is already that high,
the hit is credited to that neighbour and dropped. These hits also don't interrupt a below-run
that is correcting a cell.

## 6. Foot contacts and the start disk

hopcopter publishes every touchdown's foot position on `/hopcopter/foot_contact`. The mapper
writes it into its cell as a near-certain height (σ 5 mm), flagged `contact`. Nothing outranks
it: higher hits don't replace it, rays don't clear it, and below-runs don't move it.

The **first** contact also fills a 0.6 m disk around the foot with **assumed** ground at the
foot's height (σ 5 cm), in cells that have no height yet. The upside-down Mid-360 can't see the
floor right under the robot, and without these cells the robot couldn't plan its first hop. Any
real hit replaces an assumed height.

In the accuracy runs (elevation_map_accuracy.md) the robot was held still with hopcopter off, so
there were no contacts and no disk.

## 7. What gets published

`/elevation_map` (`grid_map_msgs/GridMap`, transient_local) has 4 layers: `elevation`,
`upper_bound`, `variance` and `hits`. Each cell ends up in one of these states:

| Cell | `elevation` | `upper_bound` | Planner and hopcopter read it as |
|---|---|---|---|
| confirmed height (≥ 2 hits, top seen), or contact/assumed | h | the bound | ground: landable |
| hits, top seen, but < 2 hits | NaN | the bound | unseen: terrain at the bound, never a landing |
| only face points, top seen | NaN | the bound | unseen: terrain at the bound |
| no hits, rays passed over | NaN | the bound | unseen: terrain at the bound |
| hits, but no ray has passed above them | NaN | NaN | OBSTACLE: may be taller than anything seen |
| nothing | NaN | NaN | OBSTACLE |

A map with an `upper_bound` layer is what tells the planner that this is a LiDAR map (CLAUDE.md,
"The map contract"). Landings also keep 0.3 m from unseen cells.

The snapshot JSON has `elevation`, `upper_bound`, `raw` (`h`, confirmed or not), `hits`,
`flags`, and `known` when a known map is being scored against (`score_<stamp>.csv`, one row per
publish).

## 8. Reading the accuracy report with this in mind

- **The tank is an outline with a blank middle.** Its wall cells have hits from the wall, with
  rays passing above them, so they are confirmed. The inside is never hit, so it stays unseen.
- **The wall cells read the highest hit**, because a higher hit always replaces. That is the
  height of the highest part of the wall the LiDAR reached, not a mean over the wall.
- **The floor tilt is not the mapper's doing.** Every point is placed with a pose whose "level"
  came from Vicon's Tracker object, so a 1.5° error there tilts the whole map. The mapper adds 1.3 cm or less of
  noise per hit and fuses many hits per cell.

## 9. Comparison to existing mappers

Checked on 2026-12-22. We run ROS 2 Humble. This laptop has an NVIDIA RTX 500 Ada (4 GB), so a
GPU mapper is possible here.

### The candidates

| Library | What it builds | On Humble? | GPU? | Status |
|---|---|---|---|---|
| ANYbotics `elevation_mapping` | 2.5D height map around the robot | No: ROS 1. Community ports are early work | No | archived 2026-11-16, no longer maintained |
| `elevation_mapping_cupy` (ETH) | 2.5D height map, plus optional layers (traversability, semantics, colour) | The official ROS 2 branch targets Jazzy. A fork (iit-DLSLab) runs on Humble | Yes: CUDA | maintained |
| OctoMap (`octomap_server`) + `grid_map_octomap` | 3D voxels marked free, occupied or unknown; `grid_map_octomap` turns them into a height map | Yes, from apt (already installed here) | No | maintained |
| nvblox (NVIDIA Isaac ROS) | a 3D distance field, and a 2D costmap sliced from it | Older releases only; the current one targets Jazzy | Yes | maintained |
| `grid_map_pcl` | a height map from a saved point cloud file | Yes, from apt | No | maintained; offline only |
| voxblox, wavemap (ETH) | 3D maps | No: ROS 1 interfaces | No | |

The closest are the first two. ANYbotics' `elevation_mapping` is where our height rule comes from,
and `elevation_mapping_cupy` is its modern GPU version. OctoMap is the closest option that runs on
the CPU on Humble.

### What our planner needs from a map

A good-looking map isn't enough. It has to give the planner what it reads (section 7):
1. **An upper bound for unseen cells**, so the planner can hop over a box whose top it never saw,
   and plan toward goals it hasn't seen yet.
2. **"Unseen" kept apart from "measured"**: no height until its top is confirmed (section 3c).
3. **Foot contacts** as near-certain heights, and the start disk.
4. **Clean edges on 10 cm cells**: steps and pads must not grow toward the robot (section 5),
   because the robot lands next to them.
5. **A fixed world frame**, the same one hopcopter flies in.

### Each candidate against what we have

**ANYbotics `elevation_mapping`**
- Better: a mature, well-tested design. It grows each cell's variance as the robot moves, to
  allow for pose drift. It removes cells that rays show are gone ("visibility cleanup").
- Worse: ROS 1 only, and archived. Its map moves with the robot, but our planner wants a fixed
  world map. There's no upper-bound layer and no foot contacts.
- In short: we already use its main idea, the fuse / replace / ignore rule (section 3b). Using
  the library itself would add little.

**`elevation_mapping_cupy`**
- Better: fast on a GPU, so it handles big maps and dense clouds. It has been tested on ANYmal in
  rough terrain. It has drift compensation, ray-cast cleanup, and plug-in filters (smoothing,
  hole filling, plane segmentation, learned traversability, semantic layers).
- Worse:
  - Speed isn't our problem. Our map has 9,600 cells, and our mapper takes about 11 ms a scan
    on the CPU (`mapper_check`) against 100 ms between scans.
  - It needs CUDA, and on Humble a small community fork run in Docker.
  - It has no upper bound and no "top seen" check. We would have to add both, inside its GPU
    code, or change the planner.
  - Hole filling is the wrong thing for us. It invents heights in unseen cells, and our planner
    refuses to land on unseen cells on purpose.
  - It has no foot contacts.
  - Our sim scoring (`mapper_check`, the score CSVs) would have to be rebuilt around it.
- In short: the best library option, but it solves a problem we don't have (speed) and lacks
  what we need (items 1–3).

**OctoMap + `grid_map_octomap`**
- Better: real 3D. Each voxel is free, occupied or unknown, so overhangs (a table, a bar to hop
  under) and "unknown" are explicit. Its free space comes from rays, like our carving. It's on
  apt, runs on the CPU, and is widely used.
- Worse:
  - Heights come in voxel steps: 5 cm voxels give 5 cm steps. Our heights are continuous, with
    about 1 cm of noise.
  - A noisy point on a riser marks a voxel occupied in the cell in front, so edges grow, the
    problem section 5 fixes.
  - The bound, the top check and foot contacts would still be ours to write, on top of an extra
    conversion step.
- In short: worth it only if we need overhangs.

**nvblox**: built for wheeled robots' 2D costmaps (is anything in this height band?), not for
heights to land on. It needs a GPU, and its Humble support is fading. A poor fit.

**`grid_map_pcl`**: works offline on a saved `.pcd` file and takes the lowest cluster of points
in each column as the ground. It can't run live, but it could turn a saved FAST-LIO cloud of the
lab into a reference map to score ours against.

### Verdict

Writing our own was a reasonable choice:
1. **The planner needs things no library gives:** the bound for unseen cells, the "seen from
   above" check, and foot contacts. With any library we would still have written these, and
   they are most of the hard parts (sections 3c, 4, 6).
2. **The core height rule isn't new.** It's ANYbotics' rule, so skipping the library itself
   cost little.
3. **Speed isn't a problem:** 11 ms a scan on the CPU, for scans 100 ms apart.

What we gave up:
- years of testing on real robots;
- drift handling;
- ready-made filters and traversability;
- a community to ask.

We also find and fix our own bugs. The face and edge problems of section 5 were found that way.

**When to look again:**
- the maps get much bigger or finer (5 cm cells, rooms of 50 m), or we add cameras or
  semantics: `elevation_mapping_cupy`;
- the robot has to hop under things: a 3D map such as OctoMap.

**A cheap test, if you want one:** record a rosbag of the scans the mapper reads
(`/hopcopter/cloud_world` on Vicon, `/cloud_registered_body` on LIO) and TF from one run. Then run `elevation_mapping_cupy` (the Humble fork) on it and compare its map
with our snapshot of the same data: the tank's position, the floor, the edges. Most of the
effort would be setting up Docker and CUDA.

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

All have ROS parameter names (`height.*`, `bound.*`, `confirm.*`, `face.*`, `edge.*`,
`start_disk_radius`). The defaults are in `MapperParams`
([elevation_mapper.hpp](../ros2_ws/src/hopcopter_perception/include/hopcopter_perception/elevation_mapper.hpp)),
and CHANGELOG.md records why they have these values.

| Parameter | Default | What it does |
|---|---|---|
| `map.resolution` | 0.1 m | cell size |
| `height.min_range` / `max_update_range` | 0.3 / 8 m | hits that update heights |
| `height.range_sigma` / `attitude_sigma_deg` | 2 cm / 0.115° | the hit noise model |
| `height.min_sigma` / `min_cell_sigma` | 1 cm / 1 cm | floors on a hit's and a cell's σ |
| `height.mahalanobis_threshold` | 3 | replace / fuse / ignore boundary, in σ |
| `height.min_hits` | 2 | hits before a height counts |
| `bound.margin` / `end_skip` / `center_tolerance` | 5 cm / 0.15 m / 3 cm | ray carving |
| `bound.clear_margin` / `clear_rays` | 10 cm / 3 | deleting a height that rays pass under |
| `bound.trusted_hits` | 10 | hits before a ray under a height counts as "through a surface" |
| `confirm.margin` | 5 cm | how far above a height a ray must pass to confirm it |
| `face.radius` / `min_dz` / `max_dz` / `min_slope` | 6 cm / 5 cm / 50 cm / tan 60° | face points |
| `edge.sigmas` / `min_support` | 3 / 5 | edge attribution |
| `start_disk_radius` | 0.6 m | assumed ground at the first contact |
