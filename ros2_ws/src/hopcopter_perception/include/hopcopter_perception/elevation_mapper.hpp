// The LiDAR elevation mapper's core (docs/lidar_mapping_plan.md), without ROS so mapper_check can
// drive it. A 2.5D grid on the planner's lattice (x = origin_x + (col + 0.5) res, [row][col] =
// [y][x]). Each cell keeps:
//  - a height, a Kalman estimate in the style of Fankhauser et al.: a hit well above replaces it,
//    one well below is ignored (a wall's face under its top) but feeds a below-run, else they fuse;
//  - an upper bound: the third-lowest ray that passed over the cell, plus a margin (one or two
//    rays through a surface do not lower it); three rays clearly below a height remove it;
//  - the rays that passed above it: a height counts once three have, else it may be the face of
//    something taller than any ray that reached it;
//  - foot contacts as near-certain heights, and at the first a disk of assumed ground.
// Face points (docs/lidar_map_quality_plan.md, Fix 2): a point forming, with another of its scan
// within face_radius, a line steeper than face_min_slope and face_min_dz..face_max_dz tall is on
// a face. It is ignored where the cell has ground hits; a cell only faces reached is never
// published as measured (unseen, at its bound, or an obstacle without one).
// Edge attribution: a hit that would raise a cell with edge_min_support hits is credited to the
// neighbour along the ray it may have come from (range noise moves points past an edge), and
// never interrupts a below-run correcting the cell.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace hopcopter_perception
{

struct MapperParams
{
  // Lattice (the planner's: cell centres at origin + (i + 0.5) res).
  double resolution = 0.1;
  double size_x = 5.0, size_y = 5.0;
  double origin_x = -0.5, origin_y = -2.5;

  // Heights.
  double min_range = 0.3;            // hits closer than this are dropped (the LIO blind radius)
  double max_update_range = 8.0;     // hits farther than this do not update heights
  double range_sigma = 0.02;         // LiDAR range noise, 1 sigma [m]
  double attitude_sigma = 0.002;     // pose attitude uncertainty, 1 sigma [rad]
  double min_sigma = 0.01;           // floor on a hit's height sigma [m]
  // Floor on a cell's own sigma, so the spread of its hits over its slope is not "a higher surface"
  double min_cell_sigma = 0.01;
  double mahalanobis_threshold = 3.0;
  // [m^2] added to a cell's variance per hit well below it, up to max_inflated_sigma. 0, not 1e-4:
  // at 1e-4 a wall's face hits sank its top (CHANGELOG); wrong estimates recover via below-runs.
  double multi_height_noise = 0.0;
  double max_inflated_sigma = 0.03;  // [m]
  // A cell's height counts once this many hits agree on it (a lone outlier never does)
  int min_hits = 2;
  double contact_sigma = 0.005;      // a foot contact's height sigma [m]

  // Upper bounds (ray carving).
  bool ray_carving = true;
  double carve_max_range = 30.0;     // rays longer than this carve nothing
  double carve_margin = 0.05;        // the bound sits this far above the ray
  double carve_end_skip = 0.15;      // the last metres before the hit, in xy, carve nothing
  double carve_clear_margin = 0.10;  // a height this many rays pass this far below is removed
  int carve_clear_rays = 3;
  // A ray clearly below a height with this many hits (and a seen top) went through a surface (a
  // mixed pixel at a silhouette): it carves nothing past that cell, and its hit is dropped.
  int trusted_hits = 10;
  // (The bound's and the confirmation's "three rays" are fixed at 3 by the storage.)
  double carve_center_tolerance = 0.03;  // a ray carves a cell only this close to its centre (xy)

  // A measured height counts only once three rays have passed confirm_margin above it.
  bool require_top_confirmation = true;
  double confirm_margin = 0.05;

  // Assumed ground around the first foot contact; 0 turns it off.
  double start_disk_radius = 0.6;

  // Face points (see the top of this file).
  bool face_filter = true;
  double face_min_dz = 0.05;      // [m] the pair's height difference, at least (noise is ~2 cm)
  double face_max_dz = 0.5;       // [m] and at most (not a floor under an overhang)
  double face_radius = 0.06;      // [m] the farthest pair, in xy
  double face_min_slope = 1.732;  // dz / dxy: tan 60 deg, the planner's steepest slope

  // Edge attribution (see the top of this file).
  bool edge_attribution = true;
  double edge_sigmas = 3.0;  // how far back and ahead along the ray, in range_sigma (horizontal)
  // Hits before a cell's estimate is protected (one that started wrong must still be raised)
  int edge_min_support = 5;
};

class ElevationMapper
{
public:
  static constexpr uint8_t kAssumed = 1;   // start disk: replaced by the first hit
  static constexpr uint8_t kContact = 2;   // a foot contact: near-certain
  static constexpr uint8_t kFace = 4;      // only face points reached this cell so far

  explicit ElevationMapper(const MapperParams & p);

  const MapperParams & params() const {return p_;}
  int rows() const {return rows_;}
  int cols() const {return cols_;}
  size_t index(int row, int col) const {return static_cast<size_t>(row) * cols_ + col;}
  bool cell_of(double x, double y, int & row, int & col) const;
  double cell_x(int col) const {return p_.origin_x + (col + 0.5) * p_.resolution;}
  double cell_y(int row) const {return p_.origin_y + (row + 0.5) * p_.resolution;}

  // One scan: hit points and the sensor origin, both in the map frame.
  void integrate_scan(const Eigen::Vector3d & origin, const std::vector<Eigen::Vector3d> & points);
  // A foot contact at (x, y) with ground height z (map frame). The first one
  // also fills the start disk.
  void add_foot_contact(double x, double y, double z);

  // What the planner reads: the height if confirmed() and not face-only, else NaN.
  double elevation(size_t i) const;
  // The third-lowest ray over the cell: NaN until three have passed, or while a measured
  // height's top is unseen (it may be taller than any ray).
  double upper_bound(size_t i) const;
  double variance(size_t i) const {return var_[i];}
  uint32_t hits(size_t i) const {return hits_[i];}
  uint8_t flags(size_t i) const {return flags_[i];}
  // The raw estimate, confirmed or not (NaN never measured), for diagnostics.
  double raw_height(size_t i) const {return h_[i];}
  bool measured(size_t i) const {return !std::isnan(h_[i]);}
  // A usable height: enough hits (min_hits) and its top seen.
  bool confirmed(size_t i) const;
  // Three rays have passed above the height (or it is a contact or assumed).
  bool top_seen(size_t i) const;

  // Counters for the log.
  long scans() const {return n_scans_;}
  long heights_cleared() const {return n_cleared_;}
  long rays_through_surfaces() const {return n_through_;}
  // Points classified as face points, in percent of all.
  double face_point_pct() const {return 100.0 * n_face_points_ / std::max(1L, n_points_);}
  long face_hits_ignored() const {return n_face_ignored_;}
  long hits_attributed() const {return n_attributed_;}
  // The last scan's face flags (one per point, 1 = on a face), for diagnostics.
  const std::vector<char> & last_faces() const {return face_;}

private:
  // Where a hit came from, for edge attribution: its xy, the ray's horizontal
  // direction (unit) and how far along it the noise may have moved it.
  struct HitRay
  {
    double x, y, ux, uy, band;
  };
  void hit(size_t i, double z, double var, bool face, const HitRay & ray);
  // A neighbour, within ray.band along the ray, whose estimate explains z.
  bool attributable(size_t i, double z, double var, const HitRay & ray) const;
  // face_[k] = 1 for the points on a vertical face (see the top of this file)
  void classify_faces(const std::vector<Eigen::Vector3d> & points);
  // false: the ray passed through a trusted surface (see trusted_hits)
  bool carve(const Eigen::Vector3d & o, const Eigen::Vector3d & p, double range);
  void reset_below(size_t i);
  // A new estimate for cell i: height z, variance var, fresh hits behind it; the clear count and
  // the below-run start over.
  void set_estimate(size_t i, double z, double var, uint16_t fresh);

  MapperParams p_;
  int rows_, cols_;
  // The three lowest rays over each cell (ub_, ascending) and the three highest (over_,
  // descending): [3 i + 2] is the bound's third-lowest and the confirmation's third-highest.
  std::vector<double> h_, var_;
  std::vector<float> ub_, over_;
  std::vector<uint32_t> hits_;
  std::vector<uint16_t> fresh_;   // hits since the height was (re)initialized
  std::vector<uint8_t> clear_;    // rays clearly below the height since then (a fused hit resets it)
  std::vector<uint8_t> flags_;
  // the current run of hits well below each estimate: count, mean, sum of squares
  std::vector<int> below_n_;
  std::vector<float> below_mean_, below_m2_;
  bool have_contact_ = false;
  long n_scans_ = 0, n_cleared_ = 0, n_through_ = 0;
  long n_points_ = 0, n_face_points_ = 0, n_face_ignored_ = 0, n_attributed_ = 0;
  std::vector<char> ray_ok_, face_;
  std::vector<std::pair<uint64_t, uint32_t>> buckets_;  // (bucket key, point), sorted
};

// The nearest-rank q-quantile of v (NaN if empty).
inline double percentile(std::vector<double> v, double q)
{
  if (v.empty()) {
    return std::nan("");
  }
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))];
}

// The map's geometry members and its layers as JSON arrays (null = none): elevation, upper_bound,
// raw, hits, flags, and known if given. The snapshot and mapper_check --json write the rest.
void write_json_layers(std::ostream & f, const ElevationMapper & m, const std::vector<double> * known);

}  // namespace hopcopter_perception
