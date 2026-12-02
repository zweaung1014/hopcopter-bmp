// Offline check of the momentum_aware planner (stage 3 of
// docs/follow_planner_plan.md). No ROS graph needed. Last, it checks the pieces of
// FASTER-style replanning (docs/faster_replanning_plan_v2.md): a search from a start on the
// move, the hand-over timing, and whole replanning steps (run_job) on partial maps and, with
// --lidar-maps, on mapper_check's maps, each the same plan today's search makes. Plans the node's maps and
// three reference maps with the node's defaults (robot_params()), and checks
// every plan:
//  - every landing's tilt, the stop at the goal included, is within tau_max;
//  - flown with chained, unbinned speeds (each leg speed from the previous
//    hop's own landing speed, not its speed bin) for eta 0.71-0.85, every hop
//    keeps the controller's 40 deg leg-angle guard, and its push stays within
//    one push's capacity;
//  - the three plans docs/follow_planner_plan.md expects come out unchanged.
// It also reports search effort against the reference search on the same
// problem. Then it plans on partial LiDAR maps (docs/lidar_mapping_plan.md,
// stage 4): low_wall with the wall's shadow unseen but bounded, lilypads with
// the pit unseen, an unmeasured start (the guard refuses it) and a goal not yet
// seen (a frontier plan). On those, no hop may land on an unseen cell, and every
// arc must clear the bound. Exits 1 if any check fails.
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
#include "ballistic_motion_planner/replan_core.hpp"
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
  bool reference_config = false;  // ballistic_parity_test's parameters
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

// Fly the plan with chained, unbinned speeds at this eta. The controller
// (stage 4) re-solves each takeoff from its measured arrival: the planned v_h
// (the planned apex and range), alpha_leg = acos(v_h / v_leg), and a push
// that makes up the planned apex. If the leg alone already reaches the apex,
// it flies the steep no-push root instead.
Chain chain(
  const PlannerParams & p, const std::vector<Hop> & hops, double eta,
  const ballistic::StartArrival * start = nullptr)
{
  Chain out;
  double v_arr = ballistic::seed_landing_speed(p);
  ballistic::Vec3 v_in{0.0, 0.0, -1.0};
  if (start) {
    // a start on the move (a splice): the planned hop into it
    v_arr = start->v_g;
    const double v_z = std::sqrt(std::max(0.0, start->v_g * start->v_g - start->v_h * start->v_h));
    v_in = {start->v_h * std::cos(start->heading), start->v_h * std::sin(start->heading), -v_z};
  }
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

// ---- Plans on LiDAR maps the mapper built (docs/lidar_map_quality_plan.md, Fix 2) ----
// mapper_check --map-out <dir> writes the map each scenario has at planning time;
// this plans on it as the node would (its map contract, its target choice) and
// checks every landing against the real terrain.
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
// ---- FASTER-style replanning (docs/faster_replanning_plan_v2.md) ----

// A LiDAR-style map: cells pred(x, y) selects are unseen, with the bound bound(x, y)
// (OBSTACLE: none), and the node's standable.* margins.
template<typename Pred, typename Bound>
void make_unseen(Map2D5 & m, Pred pred, Bound bound)
{
  std::vector<uint8_t> landable(static_cast<size_t>(m.rows()) * m.cols(), 1);
  for (int r = 0; r < m.rows(); ++r) {
    for (int c = 0; c < m.cols(); ++c) {
      const auto [x, y] = m.grid_to_world(r, c);
      if (pred(x, y)) {
        landable[static_cast<size_t>(r) * m.cols() + c] = 0;
        m.at(r, c) = bound(x, y);
      }
    }
  }
  m.set_landable(std::move(landable), kLidarEdgeMargin, kUnseenMargin, kLidarSteepNoise,
    kLidarEdgeMinDrop);
}

// Every landing of plan on measured ground, every stance within the tilt cap, the
// waypoint heights as the map reads them, and one stance more than hops.
std::vector<std::string> plan_contract(const Map2D5 & m, const ballistic::Plan & plan,
  const PlannerParams & p, size_t first_new)
{
  std::vector<std::string> fails;
  if (plan.stances.size() != plan.hops.size() + 1 || plan.path.size() != plan.hops.size() + 1 ||
    plan.ground.size() != plan.path.size())
  {
    fails.push_back("inconsistent plan sizes");
    return fails;
  }
  for (size_t i = std::max<size_t>(1, first_new); i < plan.path.size(); ++i) {
    const auto [r, c] = m.world_to_grid(plan.path[i].first, plan.path[i].second);
    if (!m.landable(r, c)) {
      fails.push_back("waypoint " + std::to_string(i) + " lands on an unseen cell");
    }
    if (std::abs(m.at(r, c) - plan.ground[i]) > 1e-9) {
      fails.push_back("waypoint " + std::to_string(i) + "'s ground is not the map's");
    }
  }
  for (size_t i = first_new; i < plan.stances.size(); ++i) {
    if (plan.stances[i].tilt > p.tau_max + 1e-9) {
      fails.push_back("stance " + std::to_string(i) + " tilt " + std::to_string(deg(plan.stances[i].tilt)));
    }
  }
  return fails;
}

// Today's stop-and-plan search from (sx, sy), as ballistic_planner_node's search() makes
// it: the first of plan_targets() that the hop A* reaches. Empty: none.
std::vector<std::pair<double, double>> todays_plan(
  const Map2D5 & m, double sx, double sy, double gx, double gy, const PlannerParams & p,
  const ballistic::FrontierParams & frontier, int attempts)
{
  const auto standable = m.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
  for (const auto & t : ballistic::plan_targets(m, standable, {sx, sy}, {gx, gy}, frontier, attempts)) {
    ballistic::HoppingAStarPlanner planner(m, {sx, sy}, t, p);
    const auto path = planner.plan();
    if (path && path->size() >= 2) {
      return *path;
    }
  }
  return {};
}

void print_job(const ballistic::JobResult & r)
{
  static const char * kinds[] = {"plan", "refused", "no whole", "no progress", "cancelled"};
  std::printf("  run_job: %s (%s), %.0f ms, %ld expansions\n", kinds[static_cast<int>(r.kind)],
    r.note.c_str(), r.ms, r.expansions);
  if (r.kind != ballistic::JobResult::Kind::kPlan) {
    return;
  }
  std::printf("  path:");
  for (size_t i = 0; i < r.plan.path.size(); ++i) {
    std::printf(" %s(%.2f,%.2f)", static_cast<int>(i) == r.plan.splice_index ? "A" : "",
      r.plan.path[i].first, r.plan.path[i].second);
  }
  std::printf("\n  end %s; tilts:", r.plan.end == ballistic::PlanEnd::kGoal ? "on the goal" : "a stop");
  for (const auto & st : r.plan.stances) {
    std::printf(" %.1f", deg(st.tilt));
  }
  std::printf("\n");
}

int faster_checks(std::vector<std::string> & summary, const std::string & lidar_dir)
{
  int failures = 0;
  const PlannerParams p = ballistic::robot_params();
  ballistic::FasterParams fp;
  ballistic::FrontierParams frontier;
  auto report = [&](const std::string & name, const std::vector<std::string> & fails,
    const std::string & ok) {
      for (const auto & f : fails) {std::printf("  FAIL: %s\n", f.c_str());}
      failures += !fails.empty();
      summary.push_back("FASTER " + name + ": " + (fails.empty() ? ok + ", pass" : std::string("FAIL")));
    };

  // A start on the move: from waypoint 1 of the pinned low_wall plan, with its planned
  // arrival, to the goal. Every landing within the tilt cap, flown with chained speeds.
  {
    std::printf("\n== FASTER: low_wall (4,0) from waypoint 1 on the move\n");
    const Map2D5 m = node_map("low_wall");
    ballistic::HoppingAStarPlanner full(m, {0.0, 0.0}, {4.0, 0.0}, p);
    const auto path = full.plan();
    std::vector<std::string> fails;
    if (!path || path->size() < 3) {
      fails.push_back("no base plan");
    } else {
      const Hop & h = full.path_hops()[0];
      const ballistic::StartArrival a{h.v_g, h.v_h, h.heading};
      ballistic::HoppingAStarPlanner on(m, (*path)[1], {4.0, 0.0}, p);
      on.set_start_arrival(a);
      const auto tail = on.plan();
      if (!tail) {
        fails.push_back("no plan from the moving start");
      } else {
        Run r;
        r.path = tail;
        r.hops = on.path_hops();
        r.stances = on.path_stances();
        print_plan(r, p);
        bool same = tail->size() + 1 == path->size();
        for (size_t i = 0; same && i < tail->size(); ++i) {
          same = std::abs((*tail)[i].first - (*path)[i + 1].first) < 1e-9 &&
            std::abs((*tail)[i].second - (*path)[i + 1].second) < 1e-9;
        }
        std::printf("  the base plan's own tail: %s; first landing tilt %.1f deg (base %.1f)\n",
          same ? "same" : "different", deg(r.stances[0].tilt), deg(full.path_stances()[1].tilt));
        for (const auto & st : r.stances) {
          if (st.tilt > p.tau_max + 1e-9) {fails.push_back("a landing over the tilt cap");}
        }
        for (int i = 0; i <= 14; ++i) {
          const Chain ch = chain(p, r.hops, 0.71 + 0.01 * i, &a);
          if (!ch.ok) {fails.push_back("eta " + std::to_string(0.71 + 0.01 * i).substr(0, 4) + ": " + ch.why);}
        }
      }
    }
    report("moving start", fails, "flies");
  }

  // The hand-over: FASTER's alpha x the last search time ahead, in hops.
  {
    std::printf("\n== FASTER: hand-over waypoint (T 0.88 s, margin 0.1 s)\n");
    ballistic::Plan plan;
    plan.path.assign(11, {0.0, 0.0});
    ballistic::Decision d;
    d.mode = "track";
    d.land_index = 3;
    std::vector<std::string> fails;
    const double cases[][4] = {  // expected search, since the apex, A - land_index, moving
      {0.125, 0.0, 0, 1}, {0.125, 0.85, 1, 1}, {0.625, 0.0, 0, 1}, {0.625, 0.85, 1, 1},
      {2.5, 0.0, 2, 1}, {2.5, 0.85, 3, 1}, {20.0, 0.0, 7, 0}};
    for (const auto & c : cases) {
      const auto h = ballistic::choose_hand_over(plan, d, c[1], 0.88, c[0], fp);
      std::printf("  search %.3f s, %.2f s after the apex: A = land_index + %d, %s\n", c[0], c[1],
        h.A - d.land_index, h.moving ? "on the move" : "from a stop");
      if (h.A - d.land_index != static_cast<int>(c[2]) || h.moving != (c[3] > 0)) {
        fails.push_back("hand-over for a search of " + std::to_string(c[0]) + " s");
      }
    }
    d.mode = "goal";
    d.land_index = 10;
    const auto h = ballistic::choose_hand_over(plan, d, 0.3, 0.88, 0.1, fp);
    if (h.A != 10 || h.moving || !h.release) {fails.push_back("hand-over while hopping in place");}
    report("hand-over", fails, "as the table in the plan");
  }

  // Two replanning steps on flat ground seen to x 2.5: from a standstill, then a splice
  // from waypoint 1 on the move. The splice keeps the base's waypoints up to A.
  {
    std::printf("\n== FASTER: flat seen to x 2.5, goal (4, 0): a plan, then a splice\n");
    Map2D5 m = node_map("flat");
    make_unseen(m, [](double x, double) {return x >= 2.5;}, [](double, double) {return 0.05;});
    ballistic::Job job;
    job.map = std::make_shared<const Map2D5>(m);
    job.sx = 0.05;
    job.sy = 0.05;
    job.gx = 4.0;
    job.gy = 0.0;
    const auto first = ballistic::run_job(job, p, fp, frontier, 2);
    print_job(first);
    std::vector<std::string> fails;
    if (first.kind != ballistic::JobResult::Kind::kPlan) {
      fails.push_back("no first plan");
    } else {
      auto f = plan_contract(m, first.plan, p, 0);
      fails.insert(fails.end(), f.begin(), f.end());
      if (first.plan.path != todays_plan(m, 0.05, 0.05, 4.0, 0.0, p, frontier, 2)) {
        fails.push_back("the first plan is not today's plan from a standstill");
      }
      ballistic::Job next = job;
      next.base = first.plan;
      next.base.stamp = 1.0;
      next.A = 1;
      next.moving = true;
      const auto second = ballistic::run_job(next, p, fp, frontier, 2);
      print_job(second);
      if (second.kind != ballistic::JobResult::Kind::kPlan) {
        std::printf("  (no splice: %s)\n", second.note.c_str());
        if (second.kind != ballistic::JobResult::Kind::kNoProgress) {fails.push_back("no splice");}
      } else {
        f = plan_contract(m, second.plan, p, 1);
        fails.insert(fails.end(), f.begin(), f.end());
        if (second.plan.splice_index != 1 || second.plan.path[0] != first.plan.path[0] ||
          second.plan.path[1] != first.plan.path[1])
        {
          fails.push_back("the splice does not keep the base up to A");
        }
        // Today's target from A: the same choice a standstill search from A would make.
        const auto standable = m.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
        const auto targets = ballistic::plan_targets(m, standable, first.plan.path[1], {4.0, 0.0},
            frontier, 2);
        if (targets.empty() || std::make_pair(second.plan.tx, second.plan.ty) != targets.front()) {
          fails.push_back("the splice's target is not today's target from A");
        }
      }
    }
    report("plan then splice", fails, "consistent");
  }

  // The scheduler: a plan from a standstill that a newer map discards (all the ground
  // 0.33 m lower, as after a FAST-LIO jump) is followed by another plan from there, which
  // goes out. (Before this case, the scheduler never planned again.)
  {
    std::printf("\n== FASTER: a plan from a standstill discarded on a newer map, then planned again\n");
    Map2D5 m = node_map("flat");
    make_unseen(m, [](double x, double) {return x >= 2.5;}, [](double, double) {return 0.05;});
    Map2D5 low = m;
    for (int r = 0; r < low.rows(); ++r) {
      for (int c = 0; c < low.cols(); ++c) {
        if (std::isfinite(low.at(r, c))) {low.at(r, c) -= 0.33;}
      }
    }
    ballistic::FasterScheduler s(p, fp, ballistic::SchedulerParams{});
    s.set_pose(0.05, 0.05);
    s.set_map(std::make_shared<const Map2D5>(m), 0.0);
    s.set_goal(4.0, 0.0, 0.0);
    std::vector<std::string> fails;
    ballistic::SchedulerOut out;
    s.tick(0.0, out);
    if (!out.job) {
      fails.push_back("no first job");
    } else {
      auto first = std::make_unique<ballistic::JobResult>(
        ballistic::run_job(*out.job, p, fp, frontier, 2));
      s.set_map(std::make_shared<const Map2D5>(low), 0.5);  // arrives while it runs
      ballistic::SchedulerOut done;
      s.job_done(std::move(first), 1.0, done);
      const std::string outcome = done.rows.empty() ? "none" : done.rows.back().outcome;
      std::printf("  first plan: %s\n", outcome.c_str());
      if (outcome.rfind("discarded", 0) != 0) {fails.push_back("the first plan was not discarded");}
      ballistic::SchedulerOut again;
      s.tick(1.1, again);
      if (!again.job || again.job->base.valid) {
        fails.push_back("no new plan from the standstill");
      } else {
        auto second = std::make_unique<ballistic::JobResult>(
          ballistic::run_job(*again.job, p, fp, frontier, 2));
        ballistic::SchedulerOut done2, pub;
        s.job_done(std::move(second), 2.0, done2);
        s.tick(2.1, pub);
        std::printf("  second plan: %s\n", done2.rows.empty() ? "none" : done2.rows.back().outcome.c_str());
        if (!pub.publish) {
          fails.push_back("the second plan did not go out");
        } else {
          auto f = plan_contract(low, *pub.publish, p, 0);
          fails.insert(fails.end(), f.begin(), f.end());
        }
      }
    }
    report("standstill plan discarded, planned again", fails, "plans again");
  }

  // The scheduler: the robot hops in place on its plan's end (a frontier stop) and lands
  // 0.6 m off that waypoint, as a hard stop did on winding_corridor beside a wall. The next
  // plan starts where the robot is, as in stop mode, and replaces the plan (no splice).
  {
    std::printf("\n== FASTER: a stop that lands off its waypoint, planned afresh from there\n");
    Map2D5 m = node_map("flat");
    make_unseen(m, [](double x, double) {return x >= 2.5;}, [](double, double) {return 0.05;});
    ballistic::FasterScheduler s(p, fp, ballistic::SchedulerParams{});
    s.set_pose(0.05, 0.05);
    s.set_map(std::make_shared<const Map2D5>(m), 0.0);
    s.set_goal(4.0, 0.0, 0.0);
    std::vector<std::string> fails;
    ballistic::SchedulerOut out, done, pub;
    s.tick(0.0, out);
    if (!out.job) {
      fails.push_back("no first job");
    } else {
      s.job_done(std::make_unique<ballistic::JobResult>(
          ballistic::run_job(*out.job, p, fp, frontier, 2)), 1.0, done);
      s.tick(1.0, pub);
    }
    if (!pub.publish) {
      fails.push_back("the first plan did not go out");
    } else {
      s.published(1.0);
      const auto & path = pub.publish->path;
      const int n = static_cast<int>(path.size()) - 1;
      const double fx = path.back().first - 0.6, fy = path.back().second;  // overshot back
      auto decide = [&](uint32_t hop, double x, double y) {
          ballistic::Decision d;
          d.path_id = 1.0;
          d.mode = "goal";
          d.land_index = n;
          d.aim_x = path.back().first;
          d.aim_y = path.back().second;
          d.has_foot = true;
          d.foot_x = x;
          d.foot_y = y;
          d.hop_number = hop;
          return d;
        };
      s.set_decision(decide(10, path.back().first, path.back().second), 2.0);  // on it
      s.set_decision(decide(11, fx, fy), 3.0);                                 // 0.6 m off
      ballistic::SchedulerOut o2;
      s.tick(3.0, o2);
      if (!o2.job || !o2.job->off_plan || o2.job->base.valid || o2.job->sx != fx || o2.job->sy != fy) {
        fails.push_back("no plan from where the robot stopped");
      } else {
        ballistic::SchedulerOut d2, p2;
        s.job_done(std::make_unique<ballistic::JobResult>(
            ballistic::run_job(*o2.job, p, fp, frontier, 2)), 3.2, d2);
        s.tick(3.2, p2);
        std::printf("  from (%.2f, %.2f): %s\n", fx, fy,
          d2.rows.empty() ? "none" : d2.rows.back().outcome.c_str());
        if (!p2.publish) {
          fails.push_back("the plan from where the robot stopped did not go out");
        } else {
          if (p2.publish->splice_index >= 0) {fails.push_back("it went out as a splice");}
          const auto [r0, c0] = m.world_to_grid(p2.publish->path.front().first,
              p2.publish->path.front().second);
          if (std::make_pair(r0, c0) != m.world_to_grid(fx, fy)) {
            fails.push_back("it does not start where the robot stopped");
          }
          auto f = plan_contract(m, *p2.publish, p, 0);
          fails.insert(fails.end(), f.begin(), f.end());
        }
      }
    }
    report("stop off its waypoint, planned afresh", fails, "plans from there");
  }

  // The scheduler: a plan from a standstill in the goal's cell (the robot hopping in place on
  // the goal after its plan was deleted) is the goal reached, not a failure to retry forever.
  {
    std::printf("\n== FASTER: a standstill on the goal is the goal reached\n");
    Map2D5 m = node_map("flat");
    ballistic::FasterScheduler s(p, fp, ballistic::SchedulerParams{});
    s.set_pose(4.03, 0.02);
    s.set_map(std::make_shared<const Map2D5>(m), 0.0);
    s.set_goal(4.0, 0.0, 0.0);
    std::vector<std::string> fails;
    ballistic::SchedulerOut out, done;
    s.tick(0.0, out);
    if (!out.job) {
      fails.push_back("no job");
    } else {
      s.job_done(std::make_unique<ballistic::JobResult>(
          ballistic::run_job(*out.job, p, fp, frontier, 2)), 0.5, done);
      if (!done.goal_reached || !s.goal_reached()) {fails.push_back("the goal was not reached");}
    }
    report("standstill on the goal", fails, "goal reached");
  }

  // Replanning steps on mapper_check's LiDAR maps, from a standstill at the start.
  if (!lidar_dir.empty()) {
    std::printf("\n== FASTER: a plan from a standstill on mapper_check's LiDAR maps\n");
    const LidarMargins now{"node defaults", kLidarEdgeMargin, kUnseenMargin, kLidarSteepNoise,
      kLidarEdgeMinDrop};
    for (const auto & sc : {"flat", "low_wall", "stairs", "slope_30deg", "maze",
        "cliff_gap", "lilypads", "slanted_pads", "winding_corridor"})
    {
      const auto m = load_lidar_map(lidar_dir + "/lidar_map_" + sc + ".txt", now);
      if (!m) {
        continue;
      }
      const auto & g = elevation_map_publisher::scenarios().at(sc);
      ballistic::Job job;
      job.map = std::make_shared<const Map2D5>(*m);
      job.gx = g.goal_x;
      job.gy = g.goal_y;
      const auto r = ballistic::run_job(job, p, fp, frontier, 2);
      std::printf("  %-13s ", sc);
      std::vector<std::string> fails;
      const auto today = todays_plan(*m, 0.0, 0.0, g.goal_x, g.goal_y, p, frontier, 2);
      if (r.kind != ballistic::JobResult::Kind::kPlan) {
        std::printf("no plan (%s)\n", r.note.c_str());
        if (!today.empty()) {fails.push_back("today's search finds a plan");}
      } else {
        double worst = 0.0;
        for (size_t i = 1; i < r.plan.path.size(); ++i) {
          const double zt = elevation_map_publisher::world_z(sc, r.plan.path[i].first, r.plan.path[i].second);
          worst = std::max(worst, std::abs(r.plan.ground[i] - (zt >= 5.0 ? INFINITY : zt)));
        }
        const double zt = elevation_map_publisher::world_z(sc, r.plan.tx, r.plan.ty);
        std::printf("%zu hops, %s at (%.2f, %.2f) (terrain %.2f m); landings within %.3f m of the "
          "real height; %.0f ms\n", r.plan.hops.size(), r.to_goal ? "goal" : "frontier", r.plan.tx,
          r.plan.ty, zt, worst, r.ms);
        fails = plan_contract(*m, r.plan, p, 0);
        if (r.plan.path != today) {fails.push_back("not today's plan from a standstill");}
      }
      report(std::string("LiDAR map ") + sc, fails, r.kind == ballistic::JobResult::Kind::kPlan ?
        std::to_string(r.plan.hops.size()) + " hops" : "no plan");
    }
  }
  return failures;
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
    // The plans docs/follow_planner_plan.md expects (stage 3), as re-planned after
    // the bottom/side clearance split (robot_radius 0.15, side 0.03, bottom 0.2).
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
    // Search effort on the reference configuration (ballistic_parity_test's).
    {"stairs, reference config", "ref:stairs", 0.5, 4.5, 4.5, 2.5, {}, true},
  };

  PlannerParams reference;  // ballistic_parity_test's configuration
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

    // low_wall as the 2026-11-07 FAST-LIO run mapped it: the face hits raised the cell
    // in front of the wall (0.35) and the one behind it (0.4), and the shadow beyond is
    // bounded at the wall's height. The wall then reads as a 0.4 m platform from x 2.4
    // to 2.8, and the planner landed on it; the robot came down on its front edge. No
    // hop may land on x 2.3-2.9 now.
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
        "cliff_gap", "lilypads", "slanted_pads", "winding_corridor"})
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

  failures += faster_checks(summary, lidar_dir);

  std::printf("\n== Summary\n");
  for (const auto & s : summary) {
    std::printf("  %s\n", s.c_str());
  }
  std::printf("%d case(s) failed\n", failures);
  return failures ? 1 : 0;
}
