// Port of hopcopter-ballistic-planning/map2d5.py: elevations [m] indexed [row][col] = [y][x];
// OBSTACLE (-1.0) is an infinitely tall column. Unlike the Python, the map has a world origin
// (its bottom-left corner; Python's is (0, 0)). Derived fields are computed on demand, no caches.
#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace ballistic
{

struct Normal
{
  double x, y, z;
};

class Map2D5
{
public:
  static constexpr double OBSTACLE = -1.0;

  Map2D5(
    double size_x, double size_y, double resolution,
    double origin_x = 0.0, double origin_y = 0.0, double default_z = 0.0);

  int rows() const {return rows_;}
  int cols() const {return cols_;}
  double resolution() const {return resolution_;}
  double size_x() const {return size_x_;}
  double size_y() const {return size_y_;}
  double origin_x() const {return origin_x_;}
  double origin_y() const {return origin_y_;}

  double & at(int row, int col) {return grid_[static_cast<size_t>(row) * cols_ + col];}
  double at(int row, int col) const {return grid_[static_cast<size_t>(row) * cols_ + col];}

  // The cells a hop may land on (row-major; empty = all, as on a hand-made map). A LiDAR map's
  // unseen cells carry their upper bound as height: flown over, never landed on.
  // edge_margin: extra distance from steep edges dropping >= edge_min_drop (a rim seen from above
  // can read wider than it is). unseen_margin (>= the body radius): distance from unseen cells,
  // which can hide a drop. steep_noise: subtracted from the edge threshold (map noise).
  void set_landable(
    std::vector<uint8_t> mask, double edge_margin = 0.0, double unseen_margin = 0.0,
    double steep_noise = 0.0, double edge_min_drop = 0.0)
  {
    landable_ = std::move(mask);
    edge_margin_ = edge_margin;
    unseen_margin_ = unseen_margin;
    steep_noise_ = steep_noise;
    edge_min_drop_ = edge_min_drop;
  }
  bool landable(int row, int col) const
  {
    return landable_.empty() || landable_[static_cast<size_t>(row) * cols_ + col];
  }
  const std::vector<uint8_t> & landable_mask() const {return landable_;}

  // (row, col) = (clamp(int(y/res)), clamp(int(x/res))): truncates toward zero, then clamps.
  std::pair<int, int> world_to_grid(double x, double y) const;
  // Cell centers: (origin + (idx + 0.5) * res).
  std::pair<double, double> grid_to_world(int row, int col) const;
  // Half-open: origin <= x < origin + size.
  bool is_within_bounds(double x, double y) const;

  // Set every cell whose CENTER lies in [x_min, x_max) x [y_min, y_max) to z.
  // Bounds are world coords; NaN means unbounded on that side (Python None).
  void paint_region(
    double z,
    double x_min, double x_max, double y_min, double y_max);

  // 1 on OBSTACLE cells (row-major).
  std::vector<uint8_t> obstacle_mask() const;

  // Terrain EDGES: both cells of any 8-neighbour pair differing by more than
  // min_grade * dist - steep_noise; OBSTACLE cells and their neighbours unless finite_only.
  std::vector<uint8_t> steep_mask(double min_grade, bool finite_only) const;

  // True within `reach` of a true source cell (strict <, matching Python).
  std::vector<uint8_t> dilate_bool(const std::vector<uint8_t> & source, double reach) const;

  // As map2d5.py ships (its edge dilation is commented out, "# TEMP"): obstacles dilated by radius
  // + clearance, steep edges block only themselves. On a LiDAR map, also not within
  // max(radius, unseen_margin) of an unseen cell, nor edge_margin of a steep edge.
  std::vector<uint8_t> standable_mask(
    double radius, double clearance, double steep_grade) const;

  // Terrain EDGES dilated sideways by radius (+ lookup_pad = res*sqrt(2)/2),
  // maxed against local ground (load-bearing). OBSTACLE -> +inf.
  std::vector<double> inflated_field(double radius, double steep_grade) const;

  // Per-cell outward unit normals from min-|.| one-sided differences (NEVER a
  // central difference). OBSTACLE cells get (0, 0, 1). n.z > 0 always.
  std::vector<Normal> surface_normals() const;

private:
  // Per-axis slope in the min-|.| sense; axis 1 = along columns (world x),
  // axis 0 = along rows (world y). OBSTACLE cells join no difference.
  std::vector<double> min_abs_slope(int axis) const;

  double size_x_, size_y_, resolution_, origin_x_, origin_y_;
  int rows_, cols_;
  std::vector<double> grid_;
  std::vector<uint8_t> landable_;
  double edge_margin_ = 0.0, unseen_margin_ = 0.0, steep_noise_ = 0.0, edge_min_drop_ = 0.0;
};

}  // namespace ballistic
