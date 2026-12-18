#include "ballistic_motion_planner/hopping_astar.hpp"

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>

#include "ballistic_motion_planner/ballistic_physics.hpp"

namespace ballistic
{

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int kBinBits = 6;   // speed bins fit in 6 bits (v_g <= V_max ~ 7.35,
constexpr int kBinMax = 63;   // bin <= 30 at speed_bin = 0.25)
constexpr int kMaxBankBins = 8;
constexpr uint64_t kStop = ~0ull;  // momentum_aware: the terminal state, stopped at the goal

// An open-set entry, FIFO among equal f (heapq's counter)
struct Entry
{
  double f;
  uint64_t counter;
  uint64_t state;
  bool operator>(const Entry & o) const
  {
    if (f != o.f) {return f > o.f;}
    return counter > o.counter;
  }
};

// One A* search's open set, g costs and back-pointers: came_from[state] = (parent, hop); the
// start has none (Python's None)
struct Search
{
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open_set;
  std::unordered_map<uint64_t, double> g_cost;
  std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> came_from;
  uint64_t counter = 0;

  explicit Search(uint64_t start)
  {
    open_set.push({0.0, counter, start});
    g_cost[start] = 0.0;
  }

  // Each neighbour reached more cheaply through current: record it and queue it at f = g + h
  template<typename Neighbors, typename H>
  void relax(uint64_t current, double g_cur, const Neighbors & neighbors, H && h)
  {
    for (const auto & nb : neighbors) {
      const double tentative_g = g_cur + nb.edge_cost;
      const auto nit = g_cost.find(nb.state);
      if (tentative_g < (nit == g_cost.end() ? kInf : nit->second)) {
        if (nit == g_cost.end()) {
          g_cost.emplace(nb.state, tentative_g);
        } else {
          nit->second = tentative_g;
        }
        came_from[nb.state] = {current, nb.hop};
        ++counter;
        open_set.push({tentative_g + h(nb.state), counter, nb.state});
      }
    }
  }
};
}  // namespace

void validate_params(const PlannerParams & p)
{
  auto fail = [](const std::string & msg) {
      throw std::runtime_error("PlannerParams validation failed: " + msg);
    };

  // speed_bin_index needs FE_TONEAREST to round like Python's round()
  if (std::fegetround() != FE_TONEAREST) {
    fail("FP rounding mode is not FE_TONEAREST; speed binning would diverge from Python");
  }

  if (!(p.mu > 0.0)) {
    fail("MU must be positive");
  }
  if (!(p.steep_grade > p.mu)) {
    fail("steep_grade <= mu: the inflated field, not friction, would silently become "
      "the binding standability limit (plan() returns nothing on graded maps)");
  }

  if (p.bank_bins < 0 || p.bank_bins > kMaxBankBins) {
    fail("bank_bins must be in [0, " + std::to_string(kMaxBankBins) + "]");
  }

  // First-hop derived values.
  const double v_seed = seed_landing_speed(p);
  const double R1 = max_hop_radius(v_seed, p.eta, p.e_inject_max, p.mass, p.g, p.V_max);

  const double flat_disc = std::pow(p.V_max, 4) - p.g * p.g * R1 * R1;
  if (!(M_PI / 2.0 - std::atan(p.mu) <
    std::atan((p.V_max * p.V_max + std::sqrt(flat_disc)) / (p.g * R1))))
  {
    fail("mu too low: the friction cone's flat-ground floor sits above the "
      "leg-energy ceiling at the first hop's radius — no flat hop is feasible");
  }

  if (!(v_seed <= p.V_g_max)) {
    fail("h_initial implies a seed landing speed above V_g_max — the robot "
      "could not survive its own initial condition");
  }

  // Some first hop must exist: expand a flat start once with the search's own edge test (not the
  // reference's 45 deg full-radius assert, which shorter feasible hops can fail)
  const double half = std::ceil(R1) + 1.0;
  const Map2D5 flat(2.0 * half, 2.0 * half, 0.1);
  HoppingAStarPlanner probe(flat, {half, half}, {half, half}, p);
  if (probe.first_hop_count() == 0) {
    fail("no first hop: from a flat start at the seeded speed the search accepts no hop");
  }
}

PlannerParams robot_params()
{
  PlannerParams p;
  p.momentum_aware = true;
  p.mass = 0.3609;                    // hopcopter's hop_mass
  p.eta = 0.77;                       // stage 0, in place (0.71-0.81)
  p.e_inject_max = 4.0 * p.mass;      // J: about 4 J/kg per hop
  p.robot_radius = 0.15;              // the body to the propeller tips
  p.bottom_clearance = 0.2;           // D3
  p.side_clearance = 0.03;            // 3 cm from walls and obstacles
  p.clearance_active_tol = 0.05;      // LiDAR maps' roughness (docs/lidar_mapping_plan.md)
  // the inflation's reach: robot_radius + side_clearance + half a cell's diagonal
  p.clearance_start_exempt = p.robot_radius + p.side_clearance + 0.1 * std::sqrt(2.0) / 2.0;
  p.w_energy = 0.84 * 0.8 / p.mass;   // m/J: the reference trade-off per kg (0.84 at 0.8 kg)
  p.h_initial = 0.8;                  // the warm-up apex (hopcopter's desired_rel_z)
  p.min_apex = 0.7;
  p.V_g_max = std::sqrt(2.0 * p.g * 2.0);
  p.V_max = std::sqrt(p.eta * p.V_g_max * p.V_g_max + 2.0 * p.e_inject_max / p.mass);
  return p;
}

double seed_landing_speed(const PlannerParams & p)
{
  if (p.momentum_aware) {
    return std::sqrt(2.0 * p.g * p.h_initial);
  }
  // The reference: the leg alone sustains an apex of h_initial.
  return std::sqrt(2.0 * p.g * p.h_initial / p.eta);
}

HoppingAStarPlanner::HoppingAStarPlanner(
  const Map2D5 & map, std::pair<double, double> start,
  std::pair<double, double> goal, const PlannerParams & params)
: map_(map), p_(params)
{
  v_g_initial_ = seed_landing_speed(p_);
  standable_ = map_.standable_mask(p_.robot_radius, p_.side_clearance, p_.steep_grade);
  normals_ = map_.surface_normals();
  inflated_ = map_.inflated_field(p_.robot_radius + p_.side_clearance, p_.steep_grade);
  start_cell_ = map_.world_to_grid(start.first, start.second);
  goal_cell_ = map_.world_to_grid(goal.first, goal.second);
  std::tie(goal_x_, goal_y_) = map_.grid_to_world(goal_cell_.first, goal_cell_.second);
  visit_.assign(static_cast<size_t>(map_.rows()) * map_.cols(), 0);
}

int HoppingAStarPlanner::speed_bin_index(double v_g) const
{
  // Python round() is banker's rounding (half-to-even); std::nearbyint under
  // FE_TONEAREST matches it. std::round (half-away-from-zero) does NOT.
  return static_cast<int>(std::nearbyint(v_g / p_.speed_bin));
}

uint64_t HoppingAStarPlanner::make_state(int row, int col, int bin) const
{
  if (bin > kBinMax) {
    throw std::runtime_error("speed bin exceeds encoding range");
  }
  return cell_key(row, col) << kBinBits | static_cast<uint64_t>(bin);
}

std::pair<int, int> HoppingAStarPlanner::cell_of(uint64_t state) const
{
  const int cell = static_cast<int>(state >> kBinBits);
  return {cell / map_.cols(), cell % map_.cols()};
}

uint64_t HoppingAStarPlanner::cell_key(int row, int col) const
{
  return static_cast<uint64_t>(row) * map_.cols() + col;
}

size_t HoppingAStarPlanner::idx(int row, int col) const
{
  return static_cast<size_t>(row) * map_.cols() + col;
}

double HoppingAStarPlanner::start_exempt(int row, int col, double z) const
{
  return inflated_[idx(row, col)] > z + 1e-9 ? p_.clearance_start_exempt : 0.0;
}

double HoppingAStarPlanner::heuristic(int row, int col) const
{
  const auto [x1, y1] = map_.grid_to_world(row, col);
  return std::hypot(x1 - goal_x_, y1 - goal_y_);
}

std::optional<std::vector<std::pair<double, double>>> HoppingAStarPlanner::plan()
{
  n_expansions_ = 0;
  n_edge_checks_ = 0;
  n_edges_accepted_ = 0;
  n_tilt_rejects_ = 0;
  n_push_rejects_ = 0;
  recheck_failed_ = false;
  path_hops_.clear();
  path_stances_.clear();
  if (p_.momentum_aware) {
    return plan_momentum();
  }

  const uint64_t start = make_state(
    start_cell_.first, start_cell_.second, speed_bin_index(v_g_initial_));
  Search s(start);
  const auto h = [this](uint64_t state) {
      const auto [row, col] = cell_of(state);
      return heuristic(row, col);
    };
  const uint64_t goal_key = cell_key(goal_cell_.first, goal_cell_.second);

  std::vector<Neighbor> neighbors;
  while (!s.open_set.empty()) {
    const Entry e = s.open_set.top();
    s.open_set.pop();
    const uint64_t current = e.state;

    if ((current >> kBinBits) == goal_key) {
      auto path = reconstruct(current, s.came_from);
      annotate_path(path);
      return path;
    }

    // Stale-entry skip (no closed set, matching Python).
    const auto git = s.g_cost.find(current);
    const double g_cur = git == s.g_cost.end() ? kInf : git->second;
    if (e.f > g_cur + h(current)) {
      continue;
    }

    ++n_expansions_;
    generate_hop_neighbors(current, neighbors);
    s.relax(current, g_cur, neighbors, h);
  }
  return std::nullopt;  // no path found
}

template<typename Visit>
void HoppingAStarPlanner::for_each_target(
  int cur_row, int cur_col, double hop_radius, Visit && visit) const
{
  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);

  // The cells attempted in this call: stamped with a new epoch
  if (++epoch_ == 0) {
    std::fill(visit_.begin(), visit_.end(), 0u);
    epoch_ = 1;
  }
  visit_[idx(cur_row, cur_col)] = epoch_;

  // Lattice spacing widens as sqrt(radius/ref) beyond the reference radius so
  // candidate count grows ~linearly with radius, not quadratically.
  double step = p_.hop_scan_step;
  if (hop_radius > p_.hop_scan_step_ref_radius) {
    step *= std::sqrt(hop_radius / p_.hop_scan_step_ref_radius);
  }
  const double pad = step * std::sqrt(2.0) / 2.0;
  const double reach = hop_radius + pad;
  const double inner = std::max(0.0, p_.min_hop_radius - pad);
  const double inner2 = inner * inner;

  // Scanline circle fill: every point is inside the disk by construction.
  const int iy_max = static_cast<int>(std::ceil(reach / step));
  for (int iy = -iy_max; iy <= iy_max; ++iy) {
    const double y = iy * step;
    const double rad2 = reach * reach - y * y;
    if (rad2 <= 0.0) {continue;}
    const int ix_max = static_cast<int>(std::floor(std::sqrt(rad2) / step));
    for (int ix = -ix_max; ix <= ix_max; ++ix) {
      const double x = ix * step;
      if (x * x + y * y < inner2) {continue;}

      const double tx = cx + x;
      const double ty = cy + y;
      if (!map_.is_within_bounds(tx, ty)) {continue;}

      const auto [nb_row, nb_col] = map_.world_to_grid(tx, ty);
      const size_t k = idx(nb_row, nb_col);
      if (visit_[k] == epoch_) {continue;}
      visit_[k] = epoch_;

      visit(nb_row, nb_col);
    }
  }

  // Goal-snap edge: land exactly on the goal when it's in range.
  if (std::hypot(goal_x_ - cx, goal_y_ - cy) <= hop_radius &&
    visit_[idx(goal_cell_.first, goal_cell_.second)] != epoch_)
  {
    visit(goal_cell_.first, goal_cell_.second);
  }
}

void HoppingAStarPlanner::generate_hop_neighbors(
  uint64_t state, std::vector<Neighbor> & out)
{
  out.clear();

  const auto [cur_row, cur_col] = cell_of(state);
  const int v_bin = static_cast<int>(state & kBinMax);
  const double v_g_in = v_bin * p_.speed_bin;
  const double hop_radius = max_hop_radius(
    v_g_in, p_.eta, p_.e_inject_max, p_.mass, p_.g, p_.V_max);
  const double current_z = map_.at(cur_row, cur_col);

  for_each_target(cur_row, cur_col, hop_radius, [&](int nb_row, int nb_col) {
      const auto hop = validate_hop(
        cur_row, cur_col, current_z, nb_row, nb_col, v_g_in, hop_radius);
      if (hop) {
        const int bin = speed_bin_index(hop->v_g);
        out.push_back({make_state(nb_row, nb_col, bin), edge_cost(*hop, bin), *hop});
      }
    });
}

std::optional<Hop> HoppingAStarPlanner::validate_hop(
  int cur_row, int cur_col, double current_z, int nb_row, int nb_col, double v_g_in,
  double hop_radius)
{
  ++n_edge_checks_;
  const double neighbor_z = map_.at(nb_row, nb_col);

  // (a) Stance gate — also rejects OBSTACLE cells outright.
  if (!standable_[idx(nb_row, nb_col)]) {
    return std::nullopt;
  }

  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
  const double X = std::hypot(nx - cx, ny - cy);
  const double Z = neighbor_z - current_z;

  // (b) Energy band + min-apex + BEAM cones + landing-speed cap.
  const double v_s_min = std::sqrt(p_.eta) * v_g_in;
  const auto interval = feasible_alpha_interval(
    X, Z, p_.V_max, p_.g, p_.mu, normals_[idx(cur_row, cur_col)], normals_[idx(nb_row, nb_col)],
    std::atan2(ny - cy, nx - cx),
    v_s_min, p_.e_inject_max, p_.mass, p_.min_apex, p_.V_g_max);
  if (!interval) {
    return std::nullopt;
  }
  const auto [alpha_min, alpha_max] = *interval;

  // (c) Clearance floor — also chooses the flown angle.
  const auto alpha_c = clearance_floor_alpha(
    cx, cy, current_z, nx, ny, neighbor_z,
    map_, inflated_, p_.bottom_clearance, p_.arc_max_step, p_.clearance_active_tol,
    start_exempt(cur_row, cur_col, current_z));
  if (!alpha_c) {
    return std::nullopt;  // centreline leaves the map
  }
  if (*alpha_c > alpha_max) {
    return std::nullopt;  // no feasible arc clears the terrain
  }
  const double alpha_floor = std::max(alpha_min, *alpha_c);

  // Least-injection angle within what survives.
  const double alpha_s = std::min(std::max(
      std::atan(min_energy_tan(X, Z)), alpha_floor), alpha_max);

  const double v_s = takeoff_speed(X, Z, alpha_s, p_.g);
  const double v_g = landing_speed(v_s, Z, p_.g);
  const double T = std::tan(alpha_s);
  Hop hop;
  hop.alpha_s = alpha_s;
  hop.v_s = v_s;
  hop.v_g = v_g;
  hop.v_g_in = v_g_in;
  hop.e_inject = injection_energy(v_s, v_s_min, p_.mass);
  hop.apex_drop = (X * T - 2.0 * Z) * (X * T - 2.0 * Z) / (4.0 * (X * T - Z));
  hop.X = X;
  hop.Z = Z;
  hop.hop_radius = hop_radius;

  ++n_edges_accepted_;
  return hop;
}

double HoppingAStarPlanner::edge_cost(const Hop & hop, int bin) const
{
  // The hop's length, plus its injection and the momentum thrown away at the BINNED landing speed
  // the successor stores. max(0, ...) is required: negative edge costs break A*.
  const double v_g_out = bin * p_.speed_bin;
  const double ke_in = 0.5 * p_.mass * hop.v_g_in * hop.v_g_in;
  const double ke_out = 0.5 * p_.mass * v_g_out * v_g_out;
  const double e_momentum = std::max(0.0, ke_in - ke_out);

  return hop.X + p_.w_energy * (hop.e_inject + e_momentum);
}

// momentum_aware search (stage 3 of docs/follow_planner_plan.md)

size_t HoppingAStarPlanner::first_hop_count()
{
  const uint64_t start = make_state(
    start_cell_.first, start_cell_.second, speed_bin_index(v_g_initial_));
  std::vector<Neighbor> out;
  if (p_.momentum_aware) {
    momentum_neighbors(start, nullptr, out);
  } else {
    generate_hop_neighbors(start, out);
  }
  return out.size();
}

std::optional<std::vector<std::pair<double, double>>> HoppingAStarPlanner::plan_momentum()
{
  const uint64_t start = make_state(
    start_cell_.first, start_cell_.second, speed_bin_index(v_g_initial_));
  // A state's arrival direction is that of the hop in its came_from entry: the
  // cheapest path's. The start has none (a vertical arrival).
  Search s(start);
  const auto h = [this](uint64_t state) {
      const auto [row, col] = cell_of(state);
      return heuristic(row, col);
    };
  const uint64_t goal_key = cell_key(goal_cell_.first, goal_cell_.second);

  std::vector<Neighbor> neighbors;
  while (!s.open_set.empty()) {
    const Entry e = s.open_set.top();
    s.open_set.pop();
    const uint64_t current = e.state;

    if (current == kStop) {
      auto path = reconstruct(s.came_from.at(kStop).first, s.came_from);
      // Re-check with the exact arrival directions: a cheaper path found later
      // can replace a state's arrival after its hops were generated.
      annotate_path(path);
      for (const auto & st : path_stances_) {
        if (st.tilt > p_.tau_max + 1e-9) {
          recheck_failed_ = true;
          path_hops_.clear();
          path_stances_.clear();
          return std::nullopt;
        }
      }
      return path;
    }

    const double g_cur = s.g_cost.at(current);
    if (e.f > g_cur + h(current)) {
      continue;  // stale entry
    }
    ++n_expansions_;

    // came_from is never erased from, so the pointer stays valid
    const auto cf = s.came_from.find(current);
    const Hop * arr = cf != s.came_from.end() ? &cf->second.second : nullptr;

    if ((current >> kBinBits) == goal_key) {
      // Stop here if this landing can take a vertical takeoff within tau_max.
      const Stance st = stance(
        arrival_velocity(arr, (current & kBinMax) * p_.speed_bin), {0.0, 0.0, 1.0}, p_.k2);
      if (st.tilt <= p_.tau_max) {
        const auto it = s.g_cost.find(kStop);
        if (it == s.g_cost.end() || g_cur < it->second) {
          s.g_cost[kStop] = g_cur;
          s.came_from[kStop] = {current, Hop{}};
          ++s.counter;
          s.open_set.push({g_cur, s.counter, kStop});
        }
      }
    }

    momentum_neighbors(current, arr, neighbors);
    s.relax(current, g_cur, neighbors, h);
  }
  return std::nullopt;  // no path found
}

Vec3 HoppingAStarPlanner::arrival_velocity(const Hop * arrival, double v_g_in) const
{
  if (!arrival) {
    return {0.0, 0.0, -v_g_in};  // the start: hopping in place
  }
  const double c = std::cos(arrival->beta);
  return {v_g_in * c * std::cos(arrival->heading), v_g_in * c * std::sin(arrival->heading),
    -v_g_in * std::sin(arrival->beta)};
}

std::optional<HoppingAStarPlanner::Landing> HoppingAStarPlanner::momentum_interval(
  const Takeoff & t, int nb_row, int nb_col)
{
  ++n_edge_checks_;
  const double neighbor_z = map_.at(nb_row, nb_col);

  // (a) Stance gate — also rejects OBSTACLE cells outright.
  if (!standable_[idx(nb_row, nb_col)]) {
    return std::nullopt;
  }

  const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
  const double X = std::hypot(nx - t.x, ny - t.y);
  const double Z = neighbor_z - t.z;
  const double heading = std::atan2(ny - t.y, nx - t.x);

  // (b) Energy band + min-apex + BEAM cones (takeoff on the leg angle) +
  // landing-speed cap.
  const auto interval = feasible_alpha_interval_vertical_push(
    X, Z, p_.V_max, p_.g, p_.mu, normals_[idx(t.row, t.col)], normals_[idx(nb_row, nb_col)],
    heading, t.v_leg, p_.e_inject_max, p_.mass, p_.min_apex, p_.V_g_max, p_.alpha_leg_min);
  if (!interval) {
    return std::nullopt;
  }

  // (c) Clearance floor.
  const auto alpha_c = clearance_floor_alpha(
    t.x, t.y, t.z, nx, ny, neighbor_z,
    map_, inflated_, p_.bottom_clearance, p_.arc_max_step, p_.clearance_active_tol, t.exempt);
  if (!alpha_c || *alpha_c > interval->second) {
    return std::nullopt;
  }
  ++n_edges_accepted_;
  return Landing{{std::max(interval->first, *alpha_c), interval->second}, nx, ny, X, Z, heading};
}

void HoppingAStarPlanner::momentum_neighbors(
  uint64_t state, const Hop * arrival, std::vector<Neighbor> & out)
{
  out.clear();

  const auto [cur_row, cur_col] = cell_of(state);
  const int v_bin = static_cast<int>(state & kBinMax);
  const double v_g_in = v_bin * p_.speed_bin;
  const double v_leg = std::sqrt(p_.eta) * v_g_in;
  // the push check's leg speed: the bottom of this speed bin
  const double v_leg_lo = std::sqrt(p_.eta) * (v_g_in - 0.5 * p_.speed_bin);
  const double hop_radius = max_hop_radius(
    v_g_in, p_.eta, p_.e_inject_max, p_.mass, p_.g, p_.V_max);
  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const double current_z = map_.at(cur_row, cur_col);
  const Takeoff t{cur_row, cur_col, cx, cy, current_z,
    start_exempt(cur_row, cur_col, current_z), v_leg};
  // -v_in as a unit vector, which the stance turns
  const Vec3 a_in = reversed_unit(arrival_velocity(arrival, v_g_in));
  // A landing on the goal must allow a stop. Taking off vertically tilts the
  // landing by (1 - 1/k2)(90 deg - beta), so its descent angle beta must be at
  // least beta_stop.
  const double beta_stop = 0.5 * M_PI - p_.tau_max / (1.0 - 1.0 / p_.k2);

  for_each_target(cur_row, cur_col, hop_radius, [&](int nb_row, int nb_col) {
      const auto l = momentum_interval(t, nb_row, nb_col);
      if (!l) {
        return;
      }
      const double X = l->X;
      const double Z = l->Z;
      double alpha_floor = l->alpha.first;
      const double alpha_max = l->alpha.second;
      if (nb_row == goal_cell_.first && nb_col == goal_cell_.second && beta_stop > 0.0) {
        // The landing's descent angle: tan(beta) = tan(alpha) - 2Z/X.
        alpha_floor = std::max(alpha_floor, std::atan(std::tan(beta_stop) + 2.0 * Z / X));
        if (alpha_floor > alpha_max) {
          ++n_tilt_rejects_;
          return;
        }
      }

      // The least-injection angle, and bank_bins steeper ones each landing one speed bin faster:
      // spending more on a short hop can carry the energy a later hop needs
      double alphas[1 + kMaxBankBins];
      int n_alphas = 0;
      const double a0 = std::min(std::max(std::atan(min_energy_tan(X, Z)), alpha_floor), alpha_max);
      alphas[n_alphas++] = a0;
      const int b0 = speed_bin_index(landing_speed(takeoff_speed(X, Z, a0, p_.g), Z, p_.g));
      for (int k = 1; k <= p_.bank_bins; ++k) {
        // Just inside bin b0 + k, on the steep root.
        const double v_g = (b0 + k - 0.5) * p_.speed_bin + 1e-9;
        const auto iv_b = speed_tan_interval(X, Z, v_g * v_g + 2.0 * p_.g * Z, p_.g);
        if (!iv_b) {
          continue;
        }
        const double a = std::atan(iv_b->second);
        if (a > a0 && a <= alpha_max) {
          alphas[n_alphas++] = a;
        }
      }

      const double ux = (l->x - cx) / X;
      const double uy = (l->y - cy) / X;
      for (int i = 0; i < n_alphas; ++i) {
        const double a = alphas[i];
        const double T = std::tan(a);
        const double v_h = xdot_tan(X, Z, T, p_.g);
        if (!(v_h <= v_leg)) {
          continue;  // outside the interval's leg-angle bound by rounding
        }
        const double c = v_h / v_leg;
        const double s = std::sqrt(1.0 - c * c);
        const Stance st = stance_unit(a_in, {c * ux, c * uy, s}, p_.k2);
        if (st.tilt > p_.tau_max) {
          ++n_tilt_rejects_;
          continue;
        }
        // One push must make up the planned apex for any arrival speed in this
        // speed bin, so check it at the bin's bottom: the arc's v_h, from less leg.
        const double v_s = v_h / std::cos(a);  // takeoff_speed
        const double v_z_arc2 = v_s * v_s - v_h * v_h;
        const double v_z0_lo2 = v_leg_lo * v_leg_lo - v_h * v_h;
        if (v_z0_lo2 <= 0.0 ||
          0.5 * (v_z_arc2 - v_z0_lo2) > push_capacity(std::sqrt(v_z0_lo2), p_.push, p_.g))
        {
          ++n_push_rejects_;
          continue;
        }

        Hop hop;
        hop.alpha_s = a;
        hop.v_s = v_s;
        hop.v_g = landing_speed(v_s, Z, p_.g);
        hop.v_g_in = v_g_in;
        hop.e_inject = injection_energy(v_s, v_leg, p_.mass);
        hop.apex_drop = (X * T - 2.0 * Z) * (X * T - 2.0 * Z) / (4.0 * (X * T - Z));
        hop.X = X;
        hop.Z = Z;
        hop.hop_radius = hop_radius;
        hop.heading = l->heading;
        hop.alpha_leg = std::atan2(s, c);
        hop.v_leg = v_leg;
        hop.v_h = v_h;
        hop.beta = std::atan2(std::sqrt(std::max(0.0, hop.v_g * hop.v_g - v_h * v_h)), v_h);
        const int bin = speed_bin_index(hop.v_g);
        out.push_back({make_state(nb_row, nb_col, bin), edge_cost(hop, bin), hop});
      }
    });
}

std::vector<std::pair<double, double>> HoppingAStarPlanner::reconstruct(
  uint64_t state,
  const std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> & came_from)
{
  std::vector<std::pair<int, int>> cells;
  std::vector<Hop> hops;
  uint64_t s = state;
  while (true) {
    cells.push_back(cell_of(s));
    const auto it = came_from.find(s);
    if (it == came_from.end()) {break;}
    hops.push_back(it->second.second);
    s = it->second.first;
  }
  std::reverse(cells.begin(), cells.end());
  std::reverse(hops.begin(), hops.end());
  path_hops_ = std::move(hops);

  std::vector<std::pair<double, double>> path;
  path.reserve(cells.size());
  for (const auto & [r, c] : cells) {
    path.push_back(map_.grid_to_world(r, c));
  }
  return path;
}

void HoppingAStarPlanner::annotate_path(const std::vector<std::pair<double, double>> & path)
{
  if (!p_.momentum_aware) {
    // The reference model's leg launches along the arc.
    for (size_t i = 0; i < path_hops_.size(); ++i) {
      Hop & h = path_hops_[i];
      h.heading = std::atan2(
        path[i + 1].second - path[i].second, path[i + 1].first - path[i].first);
      h.alpha_leg = h.alpha_s;
      h.v_leg = h.v_s;
      h.v_h = xdot(h.X, h.Z, h.alpha_s, p_.g);
      h.beta = std::atan2(std::sqrt(std::max(0.0, h.v_g * h.v_g - h.v_h * h.v_h)), h.v_h);
    }
  }
  path_stances_.clear();
  Vec3 v_in{0.0, 0.0, -1.0};  // the start: hopping in place
  for (const auto & h : path_hops_) {
    const double c = std::cos(h.alpha_leg);
    path_stances_.push_back(stance(
        v_in, {c * std::cos(h.heading), c * std::sin(h.heading), std::sin(h.alpha_leg)}, p_.k2));
    const double v_z = std::sqrt(std::max(0.0, h.v_g * h.v_g - h.v_h * h.v_h));
    v_in = {h.v_h * std::cos(h.heading), h.v_h * std::sin(h.heading), -v_z};
  }
  path_stances_.push_back(stance(v_in, {0.0, 0.0, 1.0}, p_.k2));  // the stop at the goal
}

}  // namespace ballistic
