// Offline check of the momentum_aware planner (stage 3, docs/follow_planner_plan.md), with the
// node's defaults on its maps and three reference maps: every landing's tilt (the stop included)
// within tau_max; flown with chained, unbinned speeds for eta 0.71-0.85, every hop within the
// controller's 40 deg leg-angle guard and one push's capacity; the three expected plans
// unchanged; search effort against the reference search. Then partial LiDAR maps (unseen shadow
// and pit, an unmeasured start, an unseen goal): no landing on an unseen cell, every arc clears
// the bound. --lidar-maps plans on mapper_check's maps. Exits 1 on a failure.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ballistic_motion_planner/ballistic_physics.hpp"
#include "ballistic_motion_planner/frontier.hpp"
#include "ballistic_motion_planner/hopping_astar.hpp"
#include "ballistic_motion_planner/map2d5.hpp"
#include "elevation_map_publisher/scenarios.hpp"

using ballistic::Hop;
using ballistic::Map2D5;
using ballistic::PlannerParams;
using Path = std::vector<std::pair<double, double>>;

namespace
{
constexpr double kGuard = 40.0 * M_PI / 180.0;  // the controller's leg-angle guard (stage 4)

double deg(double rad) {return rad * 180.0 / M_PI;}

// elevation_map_publisher's maps: 5 x 5 m at 0.1 m, origin (-0.5, -2.5); the
// wall as grid_map stores it (float).
Map2D5 node_map(const std::string & scenario)
{
  Map2D5 m(5.0, 5.0, 0.1, -0.5, -2.5);
  if (scenario == "low_wall") {
    m.paint_region(static_cast<double>(0.4f), 2.5, 2.7, std::nan(""), std::nan(""));
  }
  return m;
}

// hopcopter-ballistic-planning/maps/<name>.py, in that repo's frame.
Map2D5 reference_map(const std::string & name)
{
  const double nan = std::nan("");
  Map2D5 m(5.0, 5.0, 0.1);
  if (name == "stairs") {
    for (int i = 0; i < 5; ++i) {
      const double x_min = 2.0 + i * 0.3;
      m.paint_region((i + 1) * 0.6, x_min, i < 4 ? x_min + 0.3 : nan, 1.0, 4.0);
    }
  } else if (name == "low_stairs") {
    m.paint_region(0.2, 2.0, 2.5, 1.5, 3.5);
    m.paint_region(0.4, 2.5, 3.0, 1.5, 3.5);
    m.paint_region(0.6, 3.0, 3.5, 1.5, 3.5);
  } else if (name == "tall_stairs") {
    m.paint_region(0.4, 2.0, 2.6, nan, nan);
    m.paint_region(0.8, 2.6, 3.2, nan, nan);
    m.paint_region(1.2, 3.2, nan, nan, nan);
  }
  return m;
}

struct Case
{
  std::string name;
  std::string map;  // node maps: low_wall, flat; reference maps: ref:<name>
  double sx, sy, gx, gy;
  Path expect;      // the plan docs/follow_planner_plan.md expects; empty: none
  bool reference_config = false;  // config.py's values (see `reference` in main)
};

struct Run
{
  std::optional<Path> path;
  std::vector<Hop> hops;
  std::vector<ballistic::Stance> stances;
  long expansions = 0;
  long tilt_rejects = 0, push_rejects = 0;
  bool recheck_failed = false;
  double ms = 0.0;
};

Run run(const Map2D5 & map, const Case & c, const PlannerParams & p)
{
  Run r;
  const auto t0 = std::chrono::steady_clock::now();
  ballistic::HoppingAStarPlanner planner(map, {c.sx, c.sy}, {c.gx, c.gy}, p);
  r.path = planner.plan();
  r.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  r.hops = planner.path_hops();
  r.stances = planner.path_stances();
  r.expansions = planner.n_expansions();
  r.tilt_rejects = planner.n_tilt_rejects();
  r.push_rejects = planner.n_push_rejects();
  r.recheck_failed = planner.recheck_failed();
  return r;
}

// Push time [s] that injects e [J/kg] from v_z0 under the planner's push model.
double push_time(double e, double v_z0, const PlannerParams & p)
{
  if (e <= 0.0) {
    return 0.0;
  }
  const double decel = p.g - p.push.accel;
  const double k = p.push.accel - (p.g - p.push.g_coast);
  const double disc = v_z0 * v_z0 - 2.0 * decel * e / k;
  if (disc < 0.0) {
    return NAN;
  }
  return (v_z0 - std::sqrt(disc)) / decel - p.push.t_offset;
}

struct Chain
{
  bool ok = true;
  std::string why;
  double min_leg = 90.0;     // deg
  double max_push = 0.0;     // injection / capacity
  double max_tilt = 0.0;     // deg, flown landings including the stop
};

// Fly the plan with chained, unbinned speeds at this eta, as the controller re-solves each takeoff:
// the planned v_h, alpha_leg = acos(v_h / v_leg), a push making up the planned apex (or the steep
// no-push root when the leg alone reaches it).
Chain chain(const PlannerParams & p, const std::vector<Hop> & hops, double eta)
{
  Chain out;
  double v_arr = ballistic::seed_landing_speed(p);
  ballistic::Vec3 v_in{0.0, 0.0, -1.0};
  for (size_t k = 0; k < hops.size(); ++k) {
    const Hop & h = hops[k];
    const double v_leg = std::sqrt(eta) * v_arr;
    char buf[160];
    if (!(h.v_h <= v_leg * std::cos(kGuard))) {
      std::snprintf(buf, sizeof(buf), "hop %zu: leg angle %.1f deg < 40", k + 1,
        h.v_h <= v_leg ? deg(std::acos(h.v_h / v_leg)) : 0.0);
      out.ok = false;
      out.why = buf;
      return out;
    }
    double alpha_leg = std::acos(h.v_h / v_leg);
    double v_h = h.v_h;
    double v_land = h.v_g;
    const double v_z0 = v_leg * std::sin(alpha_leg);
    const double v_z_arc = std::sqrt(std::max(0.0, h.v_s * h.v_s - h.v_h * h.v_h));
    if (v_z0 >= v_z_arc) {
      const auto iv = ballistic::speed_tan_interval(h.X, h.Z, v_leg * v_leg, p.g);
      alpha_leg = std::atan(iv->second);
      v_h = ballistic::xdot(h.X, h.Z, alpha_leg, p.g);
      v_land = std::sqrt(v_leg * v_leg - 2.0 * p.g * h.Z);
    } else {
      const double e = 0.5 * (v_z_arc * v_z_arc - v_z0 * v_z0);
      const double cap = ballistic::push_capacity(v_z0, p.push, p.g);
      out.max_push = std::max(out.max_push, e / cap);
      if (e > cap) {
        std::snprintf(buf, sizeof(buf), "hop %zu: push %.2f J/kg > capacity %.2f", k + 1, e, cap);
        out.ok = false;
        out.why = buf;
        return out;
      }
    }
    out.min_leg = std::min(out.min_leg, deg(alpha_leg));
    const double c = std::cos(alpha_leg);
    const auto st = ballistic::stance(
      v_in, {c * std::cos(h.heading), c * std::sin(h.heading), std::sin(alpha_leg)}, p.k2);
    out.max_tilt = std::max(out.max_tilt, deg(st.tilt));
    const double v_z = std::sqrt(std::max(0.0, v_land * v_land - v_h * v_h));
    v_in = {v_h * std::cos(h.heading), v_h * std::sin(h.heading), -v_z};
    v_arr = v_land;
  }
  const auto stop = ballistic::stance(v_in, {0.0, 0.0, 1.0}, p.k2);
  out.max_tilt = std::max(out.max_tilt, deg(stop.tilt));
  return out;
}

void print_plan(const Run & r, const PlannerParams & p)
{
  std::printf("  path:");
  for (const auto & [x, y] : *r.path) {
    std::printf(" (%.2f,%.2f)", x, y);
  }
  std::printf("\n  hop     X      Z  head  alpha a_leg  v_leg   v_h  J/kg  push_s  apex  tilt\n");
  for (size_t i = 0; i < r.hops.size(); ++i) {
    const auto & h = r.hops[i];
    const double e = h.e_inject / p.mass;
    const double v_z0 = h.v_leg * std::sin(h.alpha_leg);
    std::printf("  %3zu %5.2f %+6.2f %5.0f  %5.1f %5.1f  %5.2f %5.2f %5.2f  %6.3f  %4.2f  %4.1f\n",
      i + 1, h.X, h.Z, deg(h.heading), deg(h.alpha_s), deg(h.alpha_leg), h.v_leg, h.v_h, e,
      push_time(e, v_z0, p), h.apex_drop + h.Z, deg(r.stances[i].tilt));
  }
  std::printf("  stop tilt %.1f deg\n", deg(r.stances.back().tilt));
}
// The node's standable.* defaults (ballistic_planner_node.cpp): keep them equal.
constexpr double kLidarEdgeMargin = 0.1, kUnseenMargin = 0.3, kLidarSteepNoise = 0.02;
constexpr double kLidarEdgeMinDrop = 0.3;

// Plans on the maps mapper_check --map-out writes (docs/lidar_map_quality_plan.md, Fix 2), as the
// node would, with every landing checked against the real terrain.
struct LidarMargins
{
  const char * name;
  double edge, unseen, steep_noise, edge_min_drop;  // set_landable's standable.* margins
};

std::optional<Map2D5> load_lidar_map(const std::string & file, const LidarMargins & mg)
{
  std::ifstream f(file);
  int rows = 0, cols = 0;
  double res = 0.0, ox = 0.0, oy = 0.0;
  if (!(f >> rows >> cols >> res >> ox >> oy)) {
    return std::nullopt;
  }
  std::vector<double> el(static_cast<size_t>(rows) * cols), ub(el.size());
  for (auto * v : {&el, &ub}) {
    for (auto & x : *v) {
      std::string t;
      f >> t;
      x = t == "nan" ? NAN : std::stod(t);
    }
  }
  Map2D5 m(cols * res, rows * res, res, ox, oy);
  if (m.rows() != rows || m.cols() != cols) {
    return std::nullopt;
  }
  // The node's convertMap: a measured cell is its height and landable; an unseen
  // one is terrain at its bound, or OBSTACLE without one.
  std::vector<uint8_t> landable(el.size(), 0);
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const size_t i = static_cast<size_t>(r) * cols + c;
      if (!std::isnan(el[i])) {
        m.at(r, c) = el[i];
        landable[i] = 1;
      } else {
        m.at(r, c) = std::isnan(ub[i]) ? Map2D5::OBSTACLE : ub[i];
      }
    }
  }
  m.set_landable(std::move(landable), mg.edge, mg.unseen, mg.steep_noise, mg.edge_min_drop);
  return m;
}

struct LidarPlan
{
  bool planned = false, to_goal = false;
  double tx = 0.0, ty = 0.0;
  size_t hops = 0;
  double worst_dz = 0.0;      // landing height against the real terrain there
  double nearest_edge = 1e9;  // a landing's distance to real terrain 5 cm off its own
  double edge_drop = 0.0;     // that edge's height difference
  std::string landings;       // "(x, y) map z / real z" per hop
};

LidarPlan plan_on_lidar_map(const Map2D5 & m, const std::string & sc, const PlannerParams & p)
{
  LidarPlan out;
  const auto & g = elevation_map_publisher::scenarios().at(sc);
  const double sx = 0.0, sy = 0.0;
  if (!ballistic::start_measured(m, sx, sy)) {
    return out;
  }
  // The node's targets: the goal if standable, then two frontier cells 0.5 m apart.
  const auto standable = m.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
  const auto [rg, cg] = m.world_to_grid(g.goal_x, g.goal_y);
  const bool goal_ok = standable[static_cast<size_t>(rg) * m.cols() + cg];
  std::vector<std::pair<double, double>> targets;
  if (goal_ok) {targets.emplace_back(g.goal_x, g.goal_y);}
  for (const auto & [r, c] : ballistic::frontier_candidates(m, standable, {sx, sy}, {g.goal_x, g.goal_y})) {
    if (static_cast<int>(targets.size()) >= (goal_ok ? 1 : 0) + 2) {break;}
    const auto xy = m.grid_to_world(r, c);
    bool apart = true;
    for (const auto & t : targets) {
      apart = apart && std::hypot(t.first - xy.first, t.second - xy.second) >= 0.5;
    }
    if (apart && !(r == rg && c == cg)) {targets.push_back(xy);}
  }
  auto truth = [&](double x, double y) {
      const double z = elevation_map_publisher::world_z(sc, x, y);
      return z >= 5.0 ? INFINITY : z;
    };
  for (const auto & [tx, ty] : targets) {
    ballistic::HoppingAStarPlanner planner(m, {sx, sy}, {tx, ty}, p);
    const auto path = planner.plan();
    if (!path) {continue;}
    out.planned = true;
    out.to_goal = tx == g.goal_x && ty == g.goal_y;
    out.tx = tx;
    out.ty = ty;
    out.hops = path->size() - 1;
    for (size_t i = 1; i < path->size(); ++i) {
      const auto [x, y] = (*path)[i];
      const auto [r, c] = m.world_to_grid(x, y);
      const double zt = truth(x, y);
      out.worst_dz = std::max(out.worst_dz, std::abs(m.at(r, c) - zt));
      char buf[96];
      std::snprintf(buf, sizeof(buf), "%s(%.2f, %.2f) %.2f/%.2f", i > 1 ? ", " : "", x, y, m.at(r, c), zt);
      out.landings += buf;
      for (double rad = 0.01; rad <= 0.4; rad += 0.01) {
        bool found = false;
        for (int k = 0; k < 64 && !found; ++k) {
          const double a = 2.0 * M_PI * k / 64.0;
          const double zz = truth(x + rad * std::cos(a), y + rad * std::sin(a));
          if (std::abs(zz - zt) > 0.05) {
            found = true;
            if (rad < out.nearest_edge) {
              out.nearest_edge = rad;
              out.edge_drop = std::isfinite(zz) ? zz - zt : INFINITY;
            }
          }
        }
        if (found) {break;}
      }
    }
    break;
  }
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string lidar_dir;
  for (int a = 1; a < argc; ++a) {
    if (!std::strcmp(argv[a], "--lidar-maps") && a + 1 < argc) {
      lidar_dir = argv[++a];
    }
  }
  std::vector<Case> cases = {
    // The plans docs/follow_planner_plan.md expects (stage 3), with robot_radius 0.15, side 0.03
    // and bottom 0.2.
    {"low_wall (4,0)", "low_wall", 0, 0, 4.0, 0.0,
      {{0.05, 0.05}, {1.75, 0.05}, {3.35, 0.05}, {4.05, 0.05}}},
    {"low_wall (4,1.5)", "low_wall", 0, 0, 4.0, 1.5,
      {{0.05, 0.05}, {0.75, 0.35}, {1.95, 0.95}, {3.25, 1.25}, {4.05, 1.55}}},
    {"flat (4,0)", "flat", 0, 0, 4.0, 0.0,
      {{0.05, 0.05}, {1.35, 0.05}, {2.65, 0.05}, {4.05, 0.05}}},
    // The rest of the 13-case matrix.
    {"low_wall (4,-1.5)", "low_wall", 0, 0, 4.0, -1.5, {}},
    {"low_wall (4,2.2)", "low_wall", 0, 0, 4.0, 2.2, {}},
    {"low_wall (3.5,-2)", "low_wall", 0, 0, 3.5, -2.0, {}},
    {"low_wall (1.5,2)", "low_wall", 0, 0, 1.5, 2.0, {}},
    {"low_wall (2,-2)", "low_wall", 0, 0, 2.0, -2.0, {}},
    {"low_wall (0,2)", "low_wall", 0, 0, 0.0, 2.0, {}},
    {"low_wall (1,-1)", "low_wall", 0, 0, 1.0, -1.0, {}},
    {"flat (0.5,2)", "flat", 0, 0, 0.5, 2.0, {}},
    {"low_stairs", "ref:low_stairs", 0.5, 2.5, 4.5, 2.5, {}},
    {"stairs", "ref:stairs", 0.5, 4.5, 4.5, 2.5, {}},
    {"tall_stairs", "ref:tall_stairs", 0.5, 2.5, 4.5, 2.5, {}},
    // Search effort on the reference configuration.
    {"stairs, reference config", "ref:stairs", 0.5, 4.5, 4.5, 2.5, {}, true},
  };

  // config.py's values, as ballistic_parity_test sets them (up to the rounding of steep_grade and
  // e_inject_max, which come from PlannerParams' defaults here)
  PlannerParams reference;
  reference.h_initial = 1.0;
  reference.min_apex = 0.3;
  reference.bottom_clearance = 0.05;
  reference.side_clearance = 0.05;
  reference.V_g_max = std::sqrt(2.0 * reference.g * 2.0);
  reference.V_max = std::sqrt(reference.eta * reference.V_g_max * reference.V_g_max +
    2.0 * reference.e_inject_max / reference.mass);

  int failures = 0;
  std::vector<std::string> summary;
  for (const auto & c : cases) {
    const Map2D5 map = c.map.rfind("ref:", 0) == 0 ? reference_map(c.map.substr(4)) :
      node_map(c.map);
    PlannerParams p = c.reference_config ? reference : ballistic::robot_params();
    p.momentum_aware = true;
    PlannerParams p_ref = p;
    p_ref.momentum_aware = false;
    ballistic::validate_params(p);

    std::printf("\n== %s: (%.2f, %.2f) -> (%.2f, %.2f)\n", c.name.c_str(), c.sx, c.sy, c.gx, c.gy);
    const Run r = run(map, c, p);
    const Run legacy = run(map, c, p_ref);
    char line[256];
    std::snprintf(line, sizeof(line), "search: %ld expansions, %.0f ms (reference search %ld, %.0f ms)"
      "; tilt rejects %ld, push rejects %ld", r.expansions, r.ms, legacy.expansions, legacy.ms,
      r.tilt_rejects, r.push_rejects);
    std::printf("  %s\n", line);
    if (legacy.path) {
      double worst = 0.0;
      for (const auto & st : legacy.stances) {
        worst = std::max(worst, deg(st.tilt));
      }
      std::printf("  reference search: %zu hops, max landing tilt %.1f deg (stop %.1f)\n",
        legacy.hops.size(), worst, deg(legacy.stances.back().tilt));
    } else {
      std::printf("  reference search: no path\n");
    }
    if (!r.path) {
      std::printf("  NO PATH%s\n", r.recheck_failed ? " (failed the exact re-check)" : "");
      summary.push_back(c.name + ": no path");
      if (!c.expect.empty() || r.recheck_failed) {
        ++failures;
      }
      continue;
    }
    print_plan(r, p);

    std::vector<std::string> fails;
    for (size_t i = 0; i < r.stances.size(); ++i) {
      if (r.stances[i].tilt > p.tau_max + 1e-9) {
        fails.push_back("landing " + std::to_string(i) + " tilt " +
          std::to_string(deg(r.stances[i].tilt)));
      }
    }
    if (!c.expect.empty()) {
      bool same = r.path->size() == c.expect.size();
      for (size_t i = 0; same && i < c.expect.size(); ++i) {
        same = std::abs((*r.path)[i].first - c.expect[i].first) < 1e-6 &&
          std::abs((*r.path)[i].second - c.expect[i].second) < 1e-6;
      }
      std::printf("  expected plan: %s\n", same ? "same" : "DIFFERENT");
      if (!same) {
        fails.push_back("not the expected plan");
      }
    }
    // Flown with chained, unbinned speeds.
    double min_leg = 90.0, max_push = 0.0, max_tilt = 0.0;
    for (int i = 0; i <= 14; ++i) {
      const double eta = 0.71 + 0.01 * i;
      const Chain ch = chain(p, r.hops, eta);
      if (!ch.ok) {
        fails.push_back("eta " + std::to_string(eta).substr(0, 4) + ": " + ch.why);
        continue;
      }
      min_leg = std::min(min_leg, ch.min_leg);
      max_push = std::max(max_push, ch.max_push);
      max_tilt = std::max(max_tilt, ch.max_tilt);
    }
    std::printf("  flown, eta 0.71-0.85: leg angle >= %.1f deg, push <= %.0f%% of capacity, "
      "landing tilt <= %.1f deg\n", min_leg, 100.0 * max_push, max_tilt);
    for (const auto & f : fails) {
      std::printf("  FAIL: %s\n", f.c_str());
    }
    failures += static_cast<int>(!fails.empty());
    double worst = 0.0;
    for (const auto & st : r.stances) {
      worst = std::max(worst, deg(st.tilt));
    }
    std::snprintf(line, sizeof(line), "%s: %zu hops, max tilt %.1f, %s", c.name.c_str(),
      r.hops.size(), worst, fails.empty() ? "pass" : "FAIL");
    summary.push_back(line);
  }

  // ---- Partial LiDAR maps (stage 4 of docs/lidar_mapping_plan.md) ----
  {
    const PlannerParams p = ballistic::robot_params();
    // A scenario's known map, as elevation_map_publisher publishes it.
    auto known = [](const std::string & sc) {
        const auto & g = elevation_map_publisher::scenarios().at(sc);
        Map2D5 m(g.size_x, g.size_y, 0.1, g.origin_x, g.origin_y);
        for (int r = 0; r < m.rows(); ++r) {
          for (int c = 0; c < m.cols(); ++c) {
            const auto [x, y] = m.grid_to_world(r, c);
            const double z = static_cast<float>(elevation_map_publisher::world_z(sc, x, y));
            m.at(r, c) = z >= 5.0 ? Map2D5::OBSTACLE : z;
          }
        }
        return m;
      };
    // Mark the cells pred() selects unseen, with the bound bound(x, y), as
    // planner_node's convertMap reads a LiDAR map.
    auto unsee = [](Map2D5 & m, auto pred, auto bound) {
        std::vector<uint8_t> landable(static_cast<size_t>(m.rows()) * m.cols(), 1);
        for (int r = 0; r < m.rows(); ++r) {
          for (int c = 0; c < m.cols(); ++c) {
            const auto [x, y] = m.grid_to_world(r, c);
            if (pred(x, y, m.at(r, c))) {
              landable[static_cast<size_t>(r) * m.cols() + c] = 0;
              m.at(r, c) = bound(x, y);
            }
          }
        }
        m.set_landable(std::move(landable), kLidarEdgeMargin, kUnseenMargin, kLidarSteepNoise,
          kLidarEdgeMinDrop);
      };
    auto check_partial = [&](const std::string & name, const Map2D5 & m, double sx, double sy,
      double gx, double gy) {
        std::printf("\n== partial map: %s: (%.2f, %.2f) -> (%.2f, %.2f)\n", name.c_str(), sx, sy, gx, gy);
        Case c{name, "", sx, sy, gx, gy, {}};
        const Run r = run(m, c, p);
        std::vector<std::string> fails;
        if (!r.path) {
          fails.push_back("no path");
        } else {
          print_plan(r, p);
          for (size_t i = 1; i < r.path->size(); ++i) {
            const auto [row, col] = m.world_to_grid((*r.path)[i].first, (*r.path)[i].second);
            if (!m.landable(row, col)) {
              fails.push_back("waypoint " + std::to_string(i) + " lands on an unseen cell");
            }
          }
          for (const auto & st : r.stances) {
            if (st.tilt > p.tau_max + 1e-9) {fails.push_back("landing tilt over the cap");}
          }
        }
        for (const auto & f : fails) {std::printf("  FAIL: %s\n", f.c_str());}
        failures += static_cast<int>(!fails.empty());
        summary.push_back("partial " + name + ": " + (fails.empty() ? std::to_string(r.hops.size()) +
          " hops, pass" : std::string("FAIL")));
      };

    // low_wall seen from the start's apex: the ground behind the wall (x 2.7-3.6)
    // hidden, bounded by the rays that grazed the wall's top, 0.4 m down to 0.
    Map2D5 lw = known("low_wall");
    unsee(lw, [](double x, double, double) {return x >= 2.7 && x < 3.6;},
      [](double x, double) {return 0.4 * (3.6 - x) / 0.9 + 0.05;});
    check_partial("low_wall, shadow unseen (bound 0.45 -> 0.05)", lw, 0.0, 0.0, 4.0, 0.0);

    // low_wall as a FAST-LIO run mapped it (2026-11-07): face hits raise the cells either side of
    // the wall, which reads as a 0.4 m platform from x 2.4 to 2.8. No hop may land on x 2.3-2.9.
    Map2D5 wt = known("low_wall");
    unsee(wt, [](double x, double, double) {return x >= 2.8 && x < 3.6;},
      [](double x, double) {return x < 3.0 ? 0.45 : 0.4 * (3.6 - x) / 0.6 + 0.05;});
    for (int r = 0; r < wt.rows(); ++r) {
      for (int c = 0; c < wt.cols(); ++c) {
        const double x = wt.grid_to_world(r, c).first;
        if (x > 2.4 && x < 2.5) {wt.at(r, c) = 0.35;}
        if (x > 2.7 && x < 2.8) {wt.at(r, c) = 0.4;}
      }
    }
    {
      Case c{"wall top", "", 0.0, 0.0, 4.0, 0.0, {}};
      const Run r = run(wt, c, p);
      bool on_wall = !r.path;
      if (r.path) {
        for (const auto & [x, y] : *r.path) {on_wall = on_wall || (x > 2.3 && x < 2.9);}
        std::printf("\n== partial map: low_wall, wall widened by face hits: %zu hops%s\n", r.hops.size(),
          on_wall ? ", LANDS ON THE WALL" : ", none on the wall");
        print_plan(r, p);
      } else {
        std::printf("\n== partial map: low_wall, wall widened by face hits: NO PATH\n");
      }
      failures += on_wall;
      summary.push_back(std::string("partial low_wall, wall widened by face hits: ") +
        (on_wall ? "FAIL" : "pass"));
    }

    // lilypads from the start platform: the pit (ground at 0) hidden behind the
    // pads, bounded at 1.5 m, below every pad top (1.8-2.2).
    Map2D5 lp = known("lilypads");
    unsee(lp, [](double, double, double z) {return z < 0.5;}, [](double, double) {return 1.5;});
    check_partial("lilypads, pit unseen (bound 1.5)", lp, 0.0, 0.0, 11.75, 0.0);

    // The start guard: an unmeasured start is refused.
    Map2D5 us = known("low_wall");
    unsee(us, [](double x, double y, double) {return std::hypot(x, y) < 0.3;},
      [](double, double) {return 0.4;});
    const bool refused = !ballistic::start_measured(us, 0.0, 0.0) &&
      ballistic::start_measured(us, 1.0, 0.0);
    std::printf("\n== partial map: unmeasured start: the guard %s it\n", refused ? "refuses" : "ACCEPTS");
    failures += !refused;
    summary.push_back(std::string("partial unmeasured start: ") + (refused ? "refused, pass" : "FAIL"));

    // A goal not seen yet: flat with everything past x 2.5 unseen and unbounded
    // (OBSTACLE). The frontier is the reachable cell nearest the goal.
    Map2D5 fr = known("flat");
    unsee(fr, [](double x, double, double) {return x >= 2.5;},
      [](double, double) {return Map2D5::OBSTACLE;});
    const auto standable = fr.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
    const auto cand = ballistic::frontier_candidates(fr, standable, {0.0, 0.0}, {4.0, 0.0});
    if (cand.empty()) {
      std::printf("\n== partial map: frontier: no candidate\n  FAIL\n");
      ++failures;
      summary.push_back("partial frontier: FAIL");
    } else {
      const auto [fx, fy] = fr.grid_to_world(cand.front().first, cand.front().second);
      std::printf("\n== partial map: frontier: %zu candidates, nearest the goal (%.2f, %.2f)\n",
        cand.size(), fx, fy);
      check_partial("flat, goal unseen: frontier plan", fr, 0.0, 0.0, fx, fy);
    }
  }

  if (!lidar_dir.empty()) {
    // The margins before Fix 2 (they made up for the mapper's face smear) and the node's now.
    const LidarMargins before{"before Fix 2", 0.1, 0.3, 0.08, 0.0};
    const LidarMargins now{"node defaults", kLidarEdgeMargin, kUnseenMargin, kLidarSteepNoise,
      kLidarEdgeMinDrop};
    const PlannerParams p = ballistic::robot_params();
    std::printf("\n== Plans on mapper_check's LiDAR maps (%s)\n", lidar_dir.c_str());
    for (const auto & sc : {"flat", "low_wall", "stairs", "slope_30deg", "maze",
        "cliff_gap", "lilypads", "slanted_pads"})
    {
      const std::string file = lidar_dir + "/lidar_map_" + sc + ".txt";
      const LidarMargins sets[] = {before, now};
      for (int k = 0; k < 2; ++k) {
        const LidarMargins & mg = sets[k];
        const auto m = load_lidar_map(file, mg);
        if (!m) {
          std::printf("  %s: no map (%s)\n", sc, file.c_str());
          break;
        }
        const auto r = plan_on_lidar_map(*m, sc, p);
        std::printf("  %-16s %-13s ", sc, mg.name);
        if (!r.planned) {
          std::printf("NO PLAN\n");
        } else {
          std::printf("%s (%.2f, %.2f): %zu hops; landings within %.3f m of the real height, nearest "
            "real edge %.2f m (%+.2f m)\n", r.to_goal ? "goal" : "frontier", r.tx, r.ty, r.hops,
            r.worst_dz, r.nearest_edge, r.edge_drop);
          std::printf("    landings, map / real height: %s\n", r.landings.c_str());
        }
        if (k == 1) {
          const bool bad = r.planned && r.worst_dz > 0.05;
          failures += bad;
          summary.push_back(std::string("LiDAR map ") + sc + ": " + (!r.planned ? "no plan" :
            bad ? "FAIL (a landing off the real height)" : std::to_string(r.hops) + " hops, pass"));
        }
      }
    }
  }

  std::printf("\n== Summary\n");
  for (const auto & s : summary) {
    std::printf("  %s\n", s.c_str());
  }
  std::printf("%d case(s) failed\n", failures);
  return failures ? 1 : 0;
}
