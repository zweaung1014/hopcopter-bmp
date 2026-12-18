// Planning on a LiDAR map that is still filling in (docs/lidar_mapping_plan.md): the start guard
// and the frontier for goals the LiDAR has not seen yet.
#pragma once

#include <utility>
#include <vector>

#include "ballistic_motion_planner/map2d5.hpp"

namespace ballistic
{

// The robot's cell holds measured terrain (an unmeasured start's height is a bound or OBSTACLE,
// and the search would plan every hop from it).
bool start_measured(const Map2D5 & map, double x, double y);

struct FrontierParams
{
  double hop_radius = 1.5;   // [m] the flood's step: standable cells this close are neighbours
  double max_rise = 0.9;     // [m] no step climbs more (an apex of ~1 m is the most one push gives)
  double min_progress = 0.3; // [m] a frontier at least this much nearer the goal than the start
  // [m] from unseen, unbounded (OBSTACLE) cells: nearer, the clearance inflation (radius + side
  // clearance + half a cell's diagonal, 0.25 m) covers the landing and no arc reaches it
  double obstacle_margin = 0.35;
};

// Standable cells a 2D flood of hop-sized steps (climbing <= max_rise) reaches from the start,
// at least min_progress nearer the goal, nearest first. It ignores clearance and energy, so the
// search may still fail on a candidate.
std::vector<std::pair<int, int>> frontier_candidates(
  const Map2D5 & map, const std::vector<uint8_t> & standable,
  std::pair<double, double> start, std::pair<double, double> goal,
  const FrontierParams & p = FrontierParams{});

}  // namespace ballistic
