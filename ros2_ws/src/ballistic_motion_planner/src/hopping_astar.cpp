#include "ballistic_motion_planner/hopping_astar.hpp"

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <thread>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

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
}

// A fixed set of threads that run f(i, worker) for i in [0, n): the caller is worker 0.
// Each item goes to one worker; items are taken in chunks from a shared counter.
class WorkerPool
{
public:
  explicit WorkerPool(int threads)
  {
    for (int w = 1; w < threads; ++w) {
      workers_.emplace_back([this, w] {loop(w);});
    }
  }
  ~WorkerPool()
  {
    {
      std::lock_guard<std::mutex> lk(m_);
      stop_ = true;
    }
    cv_.notify_all();
    for (auto & t : workers_) {
      t.join();
    }
  }
  int size() const {return static_cast<int>(workers_.size()) + 1;}
  void run(size_t n, const std::function<void(size_t, int)> & f)
  {
    {
      std::lock_guard<std::mutex> lk(m_);
      f_ = &f;
      n_ = n;
      next_.store(0);
      active_ = static_cast<int>(workers_.size());
      error_ = nullptr;
      ++gen_;
    }
    cv_.notify_all();
    drain(0);
    std::unique_lock<std::mutex> lk(m_);
    done_cv_.wait(lk, [this] {return active_ == 0;});
    f_ = nullptr;
    if (error_) {
      std::rethrow_exception(error_);
    }
  }

private:
  void drain(int w)
  {
    constexpr size_t kChunk = 8;
    for (;;) {
      const size_t b = next_.fetch_add(kChunk);
      if (b >= n_) {
        return;
      }
      const size_t e = std::min(b + kChunk, n_);
      try {
        for (size_t i = b; i < e; ++i) {
          (*f_)(i, w);
        }
      } catch (...) {
        std::lock_guard<std::mutex> lk(m_);
        if (!error_) {
          error_ = std::current_exception();
        }
      }
    }
  }
  void loop(int w)
  {
    uint64_t seen = 0;
    for (;;) {
      {
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait(lk, [&] {return stop_ || gen_ != seen;});
        if (stop_) {
          return;
        }
        seen = gen_;
      }
      drain(w);
      std::lock_guard<std::mutex> lk(m_);
      if (--active_ == 0) {
        done_cv_.notify_one();
      }
    }
  }

  std::vector<std::thread> workers_;
  std::mutex m_;
  std::condition_variable cv_, done_cv_;
  const std::function<void(size_t, int)> * f_ = nullptr;
  size_t n_ = 0;
  std::atomic<size_t> next_{0};
  int active_ = 0;
  uint64_t gen_ = 0;
  bool stop_ = false;
  std::exception_ptr error_;
};

void validate_params(const PlannerParams & p)
{
  auto fail = [](const std::string & msg) {
      throw std::runtime_error("PlannerParams validation failed: " + msg);
    };

  // Banker's-rounding environment guard: speed_bin_index relies on
  // FE_TONEAREST (round-half-to-even) to match Python round().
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

  if (p.threads < 1 || p.threads > 64) {
    fail("threads must be in [1, 64]");
  }
  if (p.bank_bins < 0 || p.bank_bins > kMaxBankBins) {
    fail("bank_bins must be in [0, " + std::to_string(kMaxBankBins) + "]");
  }

  // First-hop derived values.
  const double v_s_min_1 = std::sqrt(p.eta) * seed_landing_speed(p);
  const double v_s_max_1 = std::sqrt(std::min(
      v_s_min_1 * v_s_min_1 + 2.0 * p.e_inject_max / p.mass, p.V_max * p.V_max));
  const double R1 = v_s_max_1 * v_s_max_1 / p.g;

  const double flat_disc = std::pow(p.V_max, 4) - p.g * p.g * R1 * R1;
  if (!(M_PI / 2.0 - std::atan(p.mu) <
    std::atan((p.V_max * p.V_max + std::sqrt(flat_disc)) / (p.g * R1))))
  {
    fail("mu too low: the friction cone's flat-ground floor sits above the "
      "leg-energy ceiling at the first hop's radius — no flat hop is feasible");
  }

  if (!(seed_landing_speed(p) <= p.V_g_max)) {
    fail("h_initial implies a seed landing speed above V_g_max — the robot "
      "could not survive its own initial condition");
  }

  // Some first hop must exist: expand the start once, on flat ground, with the
  // search's own edge test. (The reference checked only the 45 deg hop at the
  // start's full radius against min_apex, which a realistic injection budget or
  // the warm-up seed fails although shorter hops exist.)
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
  p.bottom_clearance = 0.2;           // was 0.3 (D3, as min_clearance)
  p.side_clearance = 0.03;            // 3 cm from walls and obstacles
  p.clearance_active_tol = 0.05;      // LiDAR maps' roughness (docs/lidar_mapping_plan.md)
  // the inflation's reach: robot_radius + side_clearance + half a cell's diagonal
  p.clearance_start_exempt = p.robot_radius + p.side_clearance + 0.1 * std::sqrt(2.0) / 2.0;
  p.w_energy = 0.84 * 0.8 / p.mass;   // m/J: the reference trade-off per kg (0.84 at 0.8 kg)
  p.h_initial = 0.8;                  // the warm-up apex (hopcopter's desired_rel_z)
  p.min_apex = 0.7;
  p.V_g_max = std::sqrt(2.0 * p.g * 2.0);
  p.V_max = std::sqrt(p.eta * p.V_g_max * p.V_g_max + 2.0 * p.e_inject_max / p.mass);
  p.threads = 6;                      // the same plan, ~2.5x sooner (Gazebo shares the CPU)
  p.energy_heuristic = true;          // the same plan, fewer expansions (faster_planning.md E1)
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
  return (static_cast<uint64_t>(row) * map_.cols() + col) << kBinBits |
         static_cast<uint64_t>(bin);
}

double HoppingAStarPlanner::start_exempt(int row, int col, double z) const
{
  // Only a takeoff inside the inflation (an obstacle or edge beside it) is
  // exempted: elsewhere the arc reads the inflated field as the reference does.
  return inflated_[static_cast<size_t>(row) * map_.cols() + col] > z + 1e-9 ?
         p_.clearance_start_exempt : 0.0;
}

double HoppingAStarPlanner::heuristic(int row, int col) const
{
  const auto [x1, y1] = map_.grid_to_world(row, col);
  const auto [x2, y2] = map_.grid_to_world(goal_cell_.first, goal_cell_.second);
  const double d = std::hypot(x1 - x2, y1 - y2);
  double h = d;
  if (!energy_pairs_.empty()) {
    const double dz = goal_z_ - map_.at(row, col);
    for (const auto & [kappa, c] : energy_pairs_) {
      h = std::max(h, kappa * d + c * dz);
    }
  }
  return h;
}

std::vector<std::pair<double, double>> energy_bound_pairs(
  const PlannerParams & p, double v_lo, double v_hi)
{
  // docs/faster_planning.md, E1. A hop of length X and rise Z from an arrival at v_in (a
  // speed bin's speed) costs X + w (e_inject + max(0, ke_in - ke_out)), and
  //  (a) e_inject + the speed lost >= (1 - eta) m v_in^2 / 2 + m g Z - delta, delta the most
  //      that rounding the landing speed to its bin can add;
  //  (b) e_inject >= m (v_s,min^2 - eta v_in^2) / 2, v_s,min the slowest takeoff reaching
  //      (X, Z) under the apex rule.
  // F(X, Z) = the least over v_in in [v_lo, v_hi] of max(0, (a), (b)) bounds every hop's
  // energy, and for each c, kappa = the least of (X + w F - c Z) / X over a grid of (X, Z)
  // (less a margin for the grid) makes kappa X + c Z <= every hop's cost. Summed along a
  // path: cost >= kappa d + c (z_goal - z), admissible and consistent.
  struct Key
  {
    double v[11];
    bool operator==(const Key & o) const {return std::equal(v, v + 11, o.v);}
  };
  static std::mutex m;
  static std::vector<std::pair<Key, std::vector<std::pair<double, double>>>> cache;
  const Key key{{p.mass, p.g, p.eta, p.w_energy, p.min_apex, p.V_g_max, p.V_max, p.speed_bin,
    p.e_inject_max, v_lo, v_hi}};
  {
    std::lock_guard<std::mutex> lk(m);
    for (const auto & [k, pairs] : cache) {
      if (k == key) {
        return pairs;
      }
    }
  }
  const double mass = p.mass, g = p.g, eta = p.eta, w = p.w_energy;
  const double delta = 0.5 * mass * (p.speed_bin * p.V_g_max + 0.25 * p.speed_bin * p.speed_bin);
  const double vmax2 = p.V_max * p.V_max;
  auto F = [&](double X, double Z) {
      double T = min_energy_tan(X, Z);
      if (const auto Ta = min_apex_tan(X, Z, p.min_apex)) {
        T = std::max(T, *Ta);
      }
      const double v2 = g * X * X * (1.0 + T * T) / (2.0 * (X * T - Z));
      if (!(v2 <= vmax2)) {
        return std::numeric_limits<double>::quiet_NaN();  // no hop reaches (X, Z)
      }
      // (a) grows with v_in and (b) shrinks: the least of their max is where they cross
      const double vc = std::clamp(
        std::sqrt(std::max(0.0, v2 - 2.0 * g * Z + 2.0 * delta / mass)), v_lo, v_hi);
      const double a = 0.5 * mass * (1.0 - eta) * vc * vc + mass * g * Z - delta;
      const double b = 0.5 * mass * (v2 - eta * vc * vc);
      return std::max({0.0, a, b});
    };
  constexpr double kStep = 0.01, kMargin = 0.005;
  const double x_max = vmax2 / g + 0.5;          // past the longest hop
  const double z_max = vmax2 / (2.0 * g) + 0.1;  // past the highest rise
  const double z_min = -6.0;                     // deeper drops only raise (X + wF - cZ) / X
  const double cs[] = {2.0, 4.0, 6.0};
  double kappa[3] = {std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
  for (double X = kStep; X <= x_max; X += kStep) {
    for (double Z = z_min; Z <= z_max; Z += kStep) {
      const double f = F(X, Z);
      if (std::isnan(f)) {
        continue;
      }
      for (int i = 0; i < 3; ++i) {
        kappa[i] = std::min(kappa[i], (X + w * f - cs[i] * Z) / X);
      }
    }
  }
  std::vector<std::pair<double, double>> pairs;
  for (int i = 0; i < 3; ++i) {
    if (kappa[i] - kMargin > 1.0) {  // else no tighter than the distance alone
      pairs.emplace_back(kappa[i] - kMargin, cs[i]);
    }
  }
  std::lock_guard<std::mutex> lk(m);
  cache.emplace_back(key, pairs);
  return pairs;
}

void HoppingAStarPlanner::set_start_arrival(const StartArrival & a)
{
  start_arrival_ = a;
  v_g_initial_ = a.v_g;
  Hop h{};
  h.heading = a.heading;
  h.v_h = a.v_h;
  h.v_g = a.v_g;
  h.beta = std::atan2(std::sqrt(std::max(0.0, a.v_g * a.v_g - a.v_h * a.v_h)), a.v_h);
  start_hop_ = h;
}

std::optional<std::vector<std::pair<double, double>>> HoppingAStarPlanner::plan()
{
  if (p_.momentum_aware) {
    return plan_momentum();
  }
  n_expansions_ = 0;
  n_edge_checks_ = 0;
  n_edges_accepted_ = 0;
  path_hops_.clear();
  path_stances_.clear();

  const uint64_t start = make_state(
    start_cell_.first, start_cell_.second, speed_bin_index(v_g_initial_));

  struct Entry
  {
    double f;
    uint64_t counter;
    uint64_t state;
    bool operator>(const Entry & o) const
    {
      if (f != o.f) {return f > o.f;}
      return counter > o.counter;  // FIFO tie-break, like heapq's counter
    }
  };
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open_set;
  uint64_t counter = 0;
  open_set.push({0.0, counter, start});

  std::unordered_map<uint64_t, double> g_cost;
  g_cost[start] = 0.0;
  // came_from[state] = (parent state, hop); start has no entry semantics of
  // Python's None — tracked by absence in parent map plus the start sentinel.
  std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> came_from;

  const uint64_t goal_cell_key =
    static_cast<uint64_t>(goal_cell_.first) * map_.cols() + goal_cell_.second;

  std::vector<Neighbor> neighbors;
  while (!open_set.empty()) {
    const Entry e = open_set.top();
    open_set.pop();
    const uint64_t current = e.state;
    const int cur_row = static_cast<int>(current >> kBinBits) / map_.cols();
    const int cur_col = static_cast<int>(current >> kBinBits) % map_.cols();

    if ((current >> kBinBits) == goal_cell_key) {
      // Reconstruct: trace back from goal to start.
      std::vector<std::pair<int, int>> cells;
      std::vector<Hop> hops;
      uint64_t s = current;
      while (true) {
        cells.emplace_back(
          static_cast<int>(s >> kBinBits) / map_.cols(),
          static_cast<int>(s >> kBinBits) % map_.cols());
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
      path_cost_ = g_cost.at(current);
      annotate_path(path);
      return path;
    }

    // Stale-entry skip (no closed set, matching Python).
    const auto git = g_cost.find(current);
    const double g_cur = git == g_cost.end() ? kInf : git->second;
    if (e.f > g_cur + heuristic(cur_row, cur_col)) {
      continue;
    }

    ++n_expansions_;
    generate_hop_neighbors(current, neighbors);
    for (const auto & nb : neighbors) {
      const double tentative_g = g_cur + nb.edge_cost;
      const auto nit = g_cost.find(nb.state);
      if (tentative_g < (nit == g_cost.end() ? kInf : nit->second)) {
        g_cost[nb.state] = tentative_g;
        came_from[nb.state] = {current, nb.hop};
        const int nb_row = static_cast<int>(nb.state >> kBinBits) / map_.cols();
        const int nb_col = static_cast<int>(nb.state >> kBinBits) % map_.cols();
        const double f = tentative_g + heuristic(nb_row, nb_col);
        ++counter;
        open_set.push({f, counter, nb.state});
      }
    }
  }
  return std::nullopt;  // no path found
}

template<typename Visit>
void HoppingAStarPlanner::for_each_target(
  int cur_row, int cur_col, double hop_radius, Visit && visit) const
{
  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);

  // The cells tried this call: stamped with a fresh mark (a set's order-free dedup).
  if (visited_.size() != static_cast<size_t>(map_.rows()) * map_.cols()) {
    visited_.assign(static_cast<size_t>(map_.rows()) * map_.cols(), 0);
    mark_ = 0;
  }
  if (++mark_ == 0) {
    std::fill(visited_.begin(), visited_.end(), 0);
    mark_ = 1;
  }
  auto attempt = [&](uint64_t key) {
      if (visited_[key] == mark_) {
        return false;
      }
      visited_[key] = mark_;
      return true;
    };
  attempt(static_cast<uint64_t>(cur_row) * map_.cols() + cur_col);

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
      const uint64_t cell_key = static_cast<uint64_t>(nb_row) * map_.cols() + nb_col;
      if (!attempt(cell_key)) {continue;}

      visit(nb_row, nb_col);
    }
  }

  // Goal-snap edge: land exactly on the goal when it's in range.
  const auto [gx, gy] = map_.grid_to_world(goal_cell_.first, goal_cell_.second);
  const uint64_t goal_key =
    static_cast<uint64_t>(goal_cell_.first) * map_.cols() + goal_cell_.second;
  if (std::hypot(gx - cx, gy - cy) <= hop_radius && visited_[goal_key] != mark_) {
    visit(goal_cell_.first, goal_cell_.second);
  }
}

void HoppingAStarPlanner::generate_hop_neighbors(
  uint64_t state, std::vector<Neighbor> & out)
{
  out.clear();

  const int cur_row = static_cast<int>(state >> kBinBits) / map_.cols();
  const int cur_col = static_cast<int>(state >> kBinBits) % map_.cols();
  const int v_bin = static_cast<int>(state & kBinMax);
  const double v_g_in = v_bin * p_.speed_bin;
  const double hop_radius = max_hop_radius(
    v_g_in, p_.eta, p_.e_inject_max, p_.mass, p_.g, p_.V_max);
  const double current_z = map_.at(cur_row, cur_col);

  for_each_target(cur_row, cur_col, hop_radius, [&](int nb_row, int nb_col) {
      auto edge = validate_and_cost(cur_row, cur_col, current_z, nb_row, nb_col, v_g_in);
      if (edge) {
        edge->second.hop_radius = hop_radius;
        out.push_back({make_state(nb_row, nb_col, speed_bin_index(edge->second.v_g)),
            edge->first, edge->second});
      }
    });
}

std::optional<std::pair<double, Hop>> HoppingAStarPlanner::validate_and_cost(
  int cur_row, int cur_col, double current_z, int nb_row, int nb_col, double v_g_in)
{
  ++n_edge_checks_;
  const double neighbor_z = map_.at(nb_row, nb_col);

  // (a) Stance gate — also rejects OBSTACLE cells outright.
  if (!standable_[static_cast<size_t>(nb_row) * map_.cols() + nb_col]) {
    return std::nullopt;
  }

  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
  const double X = std::hypot(nx - cx, ny - cy);
  const double Z = neighbor_z - current_z;

  // (b) Energy band + min-apex + BEAM cones + landing-speed cap.
  const double v_s_min = std::sqrt(p_.eta) * v_g_in;
  const auto interval = feasible_alpha_interval(
    X, Z, p_.V_max, p_.g, p_.mu,
    normals_[static_cast<size_t>(cur_row) * map_.cols() + cur_col],
    normals_[static_cast<size_t>(nb_row) * map_.cols() + nb_col],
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
  hop.hop_radius = 0.0;  // stamped by the caller

  ++n_edges_accepted_;
  return std::make_pair(edge_cost(cur_row, cur_col, nb_row, nb_col, hop), hop);
}

double HoppingAStarPlanner::edge_cost(
  int cur_row, int cur_col, int nb_row, int nb_col, const Hop & hop) const
{
  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
  const double xy_dist = std::hypot(nx - cx, ny - cy);

  // Momentum thrown away, at the BINNED landing speed (the speed the
  // successor state actually stores). The max(0, ...) is required, not
  // defensive: negative edge costs break A*.
  const double v_g_out = speed_bin_index(hop.v_g) * p_.speed_bin;
  const double ke_in = 0.5 * p_.mass * hop.v_g_in * hop.v_g_in;
  const double ke_out = 0.5 * p_.mass * v_g_out * v_g_out;
  const double e_momentum = std::max(0.0, ke_in - ke_out);

  return xy_dist + p_.w_energy * (hop.e_inject + e_momentum);
}

// ---------------------------------------------------------------------------
// momentum_aware search (stage 3 of docs/follow_planner_plan.md)
// ---------------------------------------------------------------------------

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
  n_expansions_ = 0;
  n_edge_checks_ = 0;
  n_edges_accepted_ = 0;
  n_tilt_rejects_ = 0;
  n_push_rejects_ = 0;
  recheck_failed_ = false;
  cancelled_ = false;
  path_hops_.clear();
  path_stances_.clear();

  const int start_bin = speed_bin_index(v_g_initial_);
  if (start_bin > kBinMax) {
    return std::nullopt;  // an arrival faster than the state encoding holds
  }
  const uint64_t start = make_state(start_cell_.first, start_cell_.second, start_bin);
  if (p_.energy_heuristic) {
    // Every state's speed is the start's or a landing's: a landing falls at least min_apex
    // and at most V_g_max (one bin of slack each way).
    const double v_lo = p_.speed_bin * std::min(
      std::floor(std::sqrt(2.0 * p_.g * p_.min_apex) / p_.speed_bin) - 1.0, start_bin * 1.0);
    const double v_hi = p_.speed_bin * std::max(
      std::ceil(p_.V_g_max / p_.speed_bin) + 1.0, start_bin * 1.0);
    energy_pairs_ = energy_bound_pairs(p_, std::max(v_lo, 0.0), v_hi);
    goal_z_ = map_.at(goal_cell_.first, goal_cell_.second);
  }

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
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open_set;
  uint64_t counter = 0;
  open_set.push({0.0, counter, start});

  std::unordered_map<uint64_t, double> g_cost;
  g_cost[start] = 0.0;
  // A state's arrival direction is that of the hop in its came_from entry: the
  // cheapest path's. The start has none (a vertical arrival).
  std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> came_from;

  const uint64_t goal_cell_key =
    static_cast<uint64_t>(goal_cell_.first) * map_.cols() + goal_cell_.second;

  std::vector<Neighbor> neighbors;
  while (!open_set.empty()) {
    const Entry e = open_set.top();
    open_set.pop();
    const uint64_t current = e.state;

    if (current == kStop) {
      path_cost_ = g_cost.at(kStop);
      auto path = reconstruct(came_from.at(kStop).first, came_from);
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

    const int cur_row = static_cast<int>(current >> kBinBits) / map_.cols();
    const int cur_col = static_cast<int>(current >> kBinBits) % map_.cols();
    const double g_cur = g_cost.at(current);
    if (e.f > g_cur + heuristic(cur_row, cur_col)) {
      continue;  // stale entry
    }
    ++n_expansions_;
    if (cancel_ && (n_expansions_ & 63) == 0 && cancel_->load(std::memory_order_relaxed)) {
      cancelled_ = true;
      return std::nullopt;
    }

    std::optional<Hop> arrival;
    const auto cf = came_from.find(current);
    if (cf != came_from.end()) {
      arrival = cf->second.second;
    } else if (start_hop_) {
      arrival = *start_hop_;  // the start, on the move
    }
    const Hop * arr = arrival ? &*arrival : nullptr;

    if ((current >> kBinBits) == goal_cell_key) {
      // Stop here if this landing can take a vertical takeoff within tau_max.
      const Stance st = stance(
        arrival_velocity(arr, (current & kBinMax) * p_.speed_bin), {0.0, 0.0, 1.0}, p_.k2);
      if (st.tilt <= p_.tau_max) {
        const auto it = g_cost.find(kStop);
        if (it == g_cost.end() || g_cur < it->second) {
          g_cost[kStop] = g_cur;
          came_from[kStop] = {current, Hop{}};
          ++counter;
          open_set.push({g_cur, counter, kStop});
        }
      }
    }

    momentum_neighbors(current, arr, neighbors);
    for (const auto & nb : neighbors) {
      const double tentative_g = g_cur + nb.edge_cost;
      const auto nit = g_cost.find(nb.state);
      if (tentative_g < (nit == g_cost.end() ? kInf : nit->second)) {
        g_cost[nb.state] = tentative_g;
        came_from[nb.state] = {current, nb.hop};
        const int nb_row = static_cast<int>(nb.state >> kBinBits) / map_.cols();
        const int nb_col = static_cast<int>(nb.state >> kBinBits) % map_.cols();
        ++counter;
        open_set.push({tentative_g + heuristic(nb_row, nb_col), counter, nb.state});
      }
    }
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

std::optional<Interval> HoppingAStarPlanner::momentum_interval(
  int cur_row, int cur_col, double current_z, int nb_row, int nb_col, double v_g_in,
  Counts & k) const
{
  ++k.edge_checks;
  const double neighbor_z = map_.at(nb_row, nb_col);

  // (a) Stance gate — also rejects OBSTACLE cells outright.
  if (!standable_[static_cast<size_t>(nb_row) * map_.cols() + nb_col]) {
    return std::nullopt;
  }

  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
  const double X = std::hypot(nx - cx, ny - cy);
  const double Z = neighbor_z - current_z;

  // (b) Energy band + min-apex + BEAM cones (takeoff on the leg angle) +
  // landing-speed cap.
  const auto interval = feasible_alpha_interval_vertical_push(
    X, Z, p_.V_max, p_.g, p_.mu,
    normals_[static_cast<size_t>(cur_row) * map_.cols() + cur_col],
    normals_[static_cast<size_t>(nb_row) * map_.cols() + nb_col],
    std::atan2(ny - cy, nx - cx),
    std::sqrt(p_.eta) * v_g_in, p_.e_inject_max, p_.mass, p_.min_apex, p_.V_g_max,
    p_.alpha_leg_min);
  if (!interval) {
    return std::nullopt;
  }

  // (c) Clearance floor.
  const auto alpha_c = clearance_floor_alpha(
    cx, cy, current_z, nx, ny, neighbor_z,
    map_, inflated_, p_.bottom_clearance, p_.arc_max_step, p_.clearance_active_tol,
    start_exempt(cur_row, cur_col, current_z));
  if (!alpha_c || *alpha_c > interval->second) {
    return std::nullopt;
  }
  ++k.edges_accepted;
  return Interval{std::max(interval->first, *alpha_c), interval->second};
}

void HoppingAStarPlanner::momentum_neighbors(
  uint64_t state, const Hop * arrival, std::vector<Neighbor> & out)
{
  out.clear();

  const int cur_row = static_cast<int>(state >> kBinBits) / map_.cols();
  const int cur_col = static_cast<int>(state >> kBinBits) % map_.cols();
  const int v_bin = static_cast<int>(state & kBinMax);
  const double v_g_in = v_bin * p_.speed_bin;
  const double v_leg = std::sqrt(p_.eta) * v_g_in;
  const double hop_radius = max_hop_radius(
    v_g_in, p_.eta, p_.e_inject_max, p_.mass, p_.g, p_.V_max);
  const auto [cx, cy] = map_.grid_to_world(cur_row, cur_col);
  const double current_z = map_.at(cur_row, cur_col);
  const Vec3 v_in = arrival_velocity(arrival, v_g_in);
  // A landing on the goal must allow a stop. Taking off vertically tilts the
  // landing by (1 - 1/k2)(90 deg - beta), so its descent angle beta must be at
  // least beta_stop.
  const double beta_stop = 0.5 * M_PI - p_.tau_max / (1.0 - 1.0 / p_.k2);

  // The landing cells in the serial order; each one's hops go to its own slot, and the
  // slots are merged in that order, so any thread count gives the serial result.
  targets_.clear();
  for_each_target(cur_row, cur_col, hop_radius, [&](int nb_row, int nb_col) {
      targets_.emplace_back(nb_row, nb_col);
    });
  if (slots_.size() < targets_.size()) {
    slots_.resize(targets_.size());
  }
  auto eval = [&](size_t ti, Counts & k) {
      const int nb_row = targets_[ti].first;
      const int nb_col = targets_[ti].second;
      Slot & slot = slots_[ti];
      slot.n = 0;
      const auto iv = momentum_interval(cur_row, cur_col, current_z, nb_row, nb_col, v_g_in, k);
      if (!iv) {
        return;
      }
      const auto [nx, ny] = map_.grid_to_world(nb_row, nb_col);
      const double X = std::hypot(nx - cx, ny - cy);
      const double Z = map_.at(nb_row, nb_col) - current_z;
      double alpha_floor = iv->first;
      const double alpha_max = iv->second;
      if (nb_row == goal_cell_.first && nb_col == goal_cell_.second && beta_stop > 0.0) {
        // The landing's descent angle: tan(beta) = tan(alpha) - 2Z/X.
        alpha_floor = std::max(alpha_floor, std::atan(std::tan(beta_stop) + 2.0 * Z / X));
        if (alpha_floor > alpha_max) {
          ++k.tilt_rejects;
          return;
        }
      }

      // The least-injection angle, and bank_bins steeper ones that each land one
      // speed bin faster: spending more on a short hop can carry the energy a
      // later hop needs, where the least-injection angle alone would burn it
      // with a sideways hop.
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

      const double ux = (nx - cx) / X;
      const double uy = (ny - cy) / X;
      for (int i = 0; i < n_alphas; ++i) {
        const double a = alphas[i];
        const double v_h = xdot(X, Z, a, p_.g);
        if (!(v_h <= v_leg)) {
          continue;  // outside the interval's leg-angle bound by rounding
        }
        const double c = v_h / v_leg;
        const double s = std::sqrt(1.0 - c * c);
        const Stance st = stance(v_in, {c * ux, c * uy, s}, p_.k2);
        if (st.tilt > p_.tau_max) {
          ++k.tilt_rejects;
          continue;
        }
        // One push must make up the planned apex for any arrival speed in this
        // speed bin, so check it at the bin's bottom: the arc's v_h, from less leg.
        const double v_s = takeoff_speed(X, Z, a, p_.g);
        const double v_z_arc2 = v_s * v_s - v_h * v_h;
        const double v_leg_lo = std::sqrt(p_.eta) * (v_g_in - 0.5 * p_.speed_bin);
        const double v_z0_lo2 = v_leg_lo * v_leg_lo - v_h * v_h;
        if (v_z0_lo2 <= 0.0 ||
          0.5 * (v_z_arc2 - v_z0_lo2) > push_capacity(std::sqrt(v_z0_lo2), p_.push, p_.g))
        {
          ++k.push_rejects;
          continue;
        }

        Hop hop;
        hop.alpha_s = a;
        hop.v_s = v_s;
        hop.v_g = landing_speed(v_s, Z, p_.g);
        hop.v_g_in = v_g_in;
        hop.e_inject = injection_energy(v_s, v_leg, p_.mass);
        const double T = std::tan(a);
        hop.apex_drop = (X * T - 2.0 * Z) * (X * T - 2.0 * Z) / (4.0 * (X * T - Z));
        hop.X = X;
        hop.Z = Z;
        hop.hop_radius = hop_radius;
        hop.heading = std::atan2(ny - cy, nx - cx);
        hop.alpha_leg = std::atan2(s, c);
        hop.v_leg = v_leg;
        hop.v_h = v_h;
        hop.beta = std::atan2(std::sqrt(std::max(0.0, hop.v_g * hop.v_g - v_h * v_h)), v_h);
        slot.nb[slot.n++] = {make_state(nb_row, nb_col, speed_bin_index(hop.v_g)),
          edge_cost(cur_row, cur_col, nb_row, nb_col, hop), hop};
      }
    };

  const size_t n = targets_.size();
  Counts total;
  if (p_.threads > 1 && n >= 64) {
    if (!pool_) {
      pool_ = std::make_shared<WorkerPool>(p_.threads);
    }
    struct alignas(64) Padded  // one cache line per worker: no false sharing
    {
      Counts c;
    };
    std::vector<Padded> counts(static_cast<size_t>(pool_->size()));
    pool_->run(n, [&](size_t ti, int w) {eval(ti, counts[static_cast<size_t>(w)].c);});
    for (const auto & [c] : counts) {
      total.edge_checks += c.edge_checks;
      total.edges_accepted += c.edges_accepted;
      total.tilt_rejects += c.tilt_rejects;
      total.push_rejects += c.push_rejects;
    }
  } else {
    for (size_t ti = 0; ti < n; ++ti) {
      eval(ti, total);
    }
  }
  n_edge_checks_ += total.edge_checks;
  n_edges_accepted_ += total.edges_accepted;
  n_tilt_rejects_ += total.tilt_rejects;
  n_push_rejects_ += total.push_rejects;
  for (size_t ti = 0; ti < n; ++ti) {
    const Slot & slot = slots_[ti];
    out.insert(out.end(), slot.nb, slot.nb + slot.n);
  }
}

std::vector<std::pair<double, double>> HoppingAStarPlanner::reconstruct(
  uint64_t state,
  const std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> & came_from)
{
  std::vector<std::pair<int, int>> cells;
  std::vector<Hop> hops;
  uint64_t s = state;
  while (true) {
    cells.emplace_back(
      static_cast<int>(s >> kBinBits) / map_.cols(),
      static_cast<int>(s >> kBinBits) % map_.cols());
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
  if (start_arrival_) {
    const auto & a = *start_arrival_;
    const double v_z = std::sqrt(std::max(0.0, a.v_g * a.v_g - a.v_h * a.v_h));
    v_in = {a.v_h * std::cos(a.heading), a.v_h * std::sin(a.heading), -v_z};
  }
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
