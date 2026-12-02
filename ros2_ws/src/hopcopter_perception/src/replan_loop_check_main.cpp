// Offline closed-loop check of replanning on the move (docs/faster_replanning_plan_v2.md), no
// ROS graph and no Gazebo. Per scenario, an idealized hopper flies whatever the planner
// publishes while mapper_check's simulated Mid-360 builds the LiDAR map it plans on:
//  - the planner is ballistic_motion_planner's replanning core (replan_core.hpp), the same
//    FasterScheduler and run_job ballistic_planner_node runs, fed this map every 0.5 s and
//    the robot's apex decisions; each search takes 5 ms + 0.6 ms per expansion (the rate
//    measured here; --ms-per-expansion), x --cpu-factor, of simulated time, during which the
//    robot flies on. So a run repeats exactly; --wall-time uses the measured time instead;
//  - the robot hangs 1 s, drops, hops in place 6 times, then gets the scenario's goal. It
//    decides each hop at the apex before it, as hopcopter does (JumpLib/waypoint_tracker.py,
//    splice() included), lands exactly on its waypoints, and reports a foot contact at every
//    touchdown;
//  - hops take their ballistic time at g' 9.55 plus 0.06 s of stance (0.88 s in place).
// Per scenario it reports the time from the goal to arrival, the hops on the way and how
// many of them were in place (waiting for a plan), the jobs and their outcomes, and the
// search times. It fails a scenario that does not reach the goal in
// time, lands where the real terrain is more than 5 cm off the planned height, or flies an
// arc whose foot dips into the real terrain.
// Usage: replan_loop_check [scenario ...] [--stop] [--cpu-factor f] [--lead n]
//   [--ms-per-expansion ms] [--wall-time] [--timeout s] [--verbose]
// --stop: replan only from a standstill at the end of each plan (the stop-and-plan
// baseline, without its DELETE handshakes and rate limit). Exits 1 if a scenario fails.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "ballistic_motion_planner/replan_core.hpp"
#include "elevation_map_publisher/scenarios.hpp"
#include "hopcopter_perception/elevation_mapper.hpp"
#include "sim_world.hpp"

using hopcopter_perception::ElevationMapper;
using hopcopter_perception::MapperParams;

namespace
{
using sim::kG;
using sim::kLeg;
using sim::kMast;

struct Options
{
  bool stop = false;
  double cpu = 1.0;
  int lead = 0;
  double timeout = 150.0;
  // A search takes 5 ms + this per expansion (the rate measured on this machine, 0.54-0.63),
  // so a run repeats exactly; --wall-time: its measured wall time instead.
  double ms_per_expansion = 0.6;
  bool wall_time = false;
  bool verbose = false;
};

// ballistic_planner_node's convertMap, with its standable.* defaults.
std::shared_ptr<const ballistic::Map2D5> to_map(const ElevationMapper & m)
{
  const auto & p = m.params();
  auto map = std::make_shared<ballistic::Map2D5>(p.size_x, p.size_y, p.resolution, p.origin_x,
      p.origin_y);
  if (map->rows() != m.rows() || map->cols() != m.cols()) {
    std::fprintf(stderr, "map lattice mismatch\n");
    std::exit(2);
  }
  std::vector<uint8_t> landable(static_cast<size_t>(m.rows()) * m.cols(), 0);
  for (int r = 0; r < m.rows(); ++r) {
    for (int c = 0; c < m.cols(); ++c) {
      const size_t i = m.index(r, c);
      const double e = m.elevation(i);
      if (!std::isnan(e)) {
        map->at(r, c) = e;
        landable[i] = 1;
      } else {
        const double ub = m.upper_bound(i);
        map->at(r, c) = std::isnan(ub) ? ballistic::Map2D5::OBSTACLE : ub;
      }
    }
  }
  map->set_landable(std::move(landable), 0.1, 0.3, 0.02, 0.3);
  return map;
}

// hopcopter's WaypointTracker, for a robot that lands exactly where it aims.
struct Tracker
{
  ballistic::Plan plan;     // the path flown (empty: none)
  int land = -1;            // the waypoint the committed hop aims at; -1: not synced yet
  bool holding = false;

  bool has_path() const {return plan.valid && plan.path.size() >= 2;}

  // A published plan: a splice keeps the place on the path if it agrees up to `land`.
  bool receive(const ballistic::Plan & p)
  {
    if (p.splice_index >= 0 && has_path() && land >= 0 && !holding) {
      if (land >= static_cast<int>(p.path.size()) || land >= static_cast<int>(plan.path.size())) {
        return false;
      }
      for (int i = 0; i <= land; ++i) {
        if (std::hypot(p.path[static_cast<size_t>(i)].first - plan.path[static_cast<size_t>(i)].first,
          p.path[static_cast<size_t>(i)].second - plan.path[static_cast<size_t>(i)].second) > 0.01)
        {
          return false;
        }
      }
      plan = p;
      return true;
    }
    plan = p;
    land = -1;
    holding = false;
    return true;
  }
};

struct Flight
{
  Eigen::Vector2d a, b;
  double za, zb, apex;   // takeoff and landing ground; CoM rise above its touchdown height
  double t0, t_apex, t_land;
  bool decided = false, landed = false;
  int wp = -1;           // the waypoint it lands on (-1: none)
  double planned_ground = NAN;
  bool to_goal_hop = false;  // after the goal was sent
};

Flight make_flight(const sim::World & w, Eigen::Vector2d a, Eigen::Vector2d b, double apex, double t0)
{
  Flight f;
  f.a = a;
  f.b = b;
  f.za = w.z(a.x(), a.y());
  f.zb = w.z(b.x(), b.y());
  f.apex = apex;
  f.t0 = t0;
  const double z0 = f.za + kLeg, z1 = f.zb + kLeg, zt = z0 + apex;
  f.t_apex = t0 + std::sqrt(2.0 * apex / kG);
  f.t_land = f.t_apex + std::sqrt(2.0 * std::max(zt - z1, 0.01) / kG);
  return f;
}

Eigen::Vector3d com_at(const Flight & f, double t)
{
  const double T = f.t_land - f.t0;
  const double s = std::clamp((t - f.t0) / T, 0.0, 1.0);
  const Eigen::Vector2d xy = f.a + (f.b - f.a) * s;
  const double zt = f.za + kLeg + f.apex;
  const double z = t < f.t_apex ? zt - 0.5 * kG * (f.t_apex - t) * (f.t_apex - t) :
    zt - 0.5 * kG * (t - f.t_apex) * (t - f.t_apex);
  return {xy.x(), xy.y(), z};
}

struct Stats
{
  bool reached = false;
  double t_goal = 0.0, t_arrival = NAN;
  int hops = 0, in_place = 0, braked = 0;
  int waiting_first = 0;    // hops in place before the first hop that moves
  int short_hops = 0;       // hops that move less than 0.3 m
  bool moved = false;
  int published = 0, splices = 0, refused = 0, deletes = 0;
  std::map<std::string, int> outcomes;
  std::vector<double> search_ms;
  int bad_landings = 0, collisions = 0;
  double cancelled_s = 0.0;  // [s] worker time saved by cancelling searches
  std::vector<std::string> notes;
};

double percentile(std::vector<double> v, double q)
{
  if (v.empty()) {
    return NAN;
  }
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))];
}

Stats run(const std::string & sc, const Options & o)
{
  const auto & s = elevation_map_publisher::scenarios().at(sc);
  MapperParams mp;
  mp.size_x = s.size_x;
  mp.size_y = s.size_y;
  mp.origin_x = s.origin_x;
  mp.origin_y = s.origin_y;
  ElevationMapper mapper(mp);
  const sim::World w(sc);
  const auto dirs = sim::mid360_directions();
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 0.02);

  const ballistic::PlannerParams p = ballistic::robot_params();
  ballistic::FasterParams fp;
  fp.continuous = !o.stop;
  fp.lead = o.lead;
  ballistic::SchedulerParams sp;
  ballistic::FasterScheduler sched(p, fp, sp);
  ballistic::FrontierParams frontier;

  Stats st;
  Tracker tracker;
  const double spawn_z = (sc == "lilypads" || sc == "slanted_pads") ? 3.4 : 1.34128;
  const double stance = 0.06, dt = 0.01;
  // Hang 1 s, then drop: the drop is a flight from the spawn height onto (0, 0).
  Flight f = make_flight(w, {0.0, 0.0}, {0.0, 0.0}, 0.0, 1.0);
  {
    const double zt = spawn_z, z1 = f.zb + kLeg;
    f.apex = zt - (f.za + kLeg);
    f.t_apex = 1.0;
    f.t_land = 1.0 + std::sqrt(2.0 * std::max(zt - z1, 0.01) / kG);
    f.decided = false;
  }
  int warmup = 0;
  bool goal_sent = false;
  double next_takeoff = INFINITY;
  Eigen::Vector2d next_b(0.0, 0.0);
  double next_apex = 0.8;
  int next_wp = -1;
  double next_ground = NAN;
  uint32_t hop_number = 0;
  double last_stamp = 0.0;
  std::unique_ptr<ballistic::JobResult> job_result;
  double job_done_t = INFINITY, job_start_t = 0.0;
  double next_scan = 0.0, next_map = 0.5, next_tick = 0.05;
  const double t_end_cap = 400.0;
  double t_stop = t_end_cap;

  auto log = [&](double t, const std::string & m) {
      if (o.verbose) {std::printf("  [%7.2f] %s\n", t, m.c_str());}
    };

  for (double t = 0.0; t < t_stop; t += dt) {
    // -- the robot --
    if (!f.decided && t >= f.t_apex && t >= 1.0) {
      // The steering apex: decide the hop after this flight's landing (hopcopter's tracker).
      f.decided = true;
      ballistic::Decision d;
      d.hop_number = hop_number;
      const Eigen::Vector2d P = f.b;
      next_b = P;
      next_apex = 0.8;
      next_wp = -1;
      next_ground = NAN;
      if (!tracker.has_path() || tracker.holding) {
        d.mode = tracker.holding ? "hold" : "idle";
        d.land_index = tracker.holding ? tracker.land : -1;
      } else {
        const auto & path = tracker.plan.path;
        const int n = static_cast<int>(path.size()) - 1;
        if (tracker.land < 0) {
          int best = 0;
          for (int k = 1; k <= n; ++k) {
            if (std::hypot(P.x() - path[static_cast<size_t>(k)].first, P.y() - path[static_cast<size_t>(k)].second) <
              std::hypot(P.x() - path[static_cast<size_t>(best)].first, P.y() - path[static_cast<size_t>(best)].second))
            {
              best = k;
            }
          }
          if (std::hypot(P.x() - path[static_cast<size_t>(best)].first,
            P.y() - path[static_cast<size_t>(best)].second) > 0.8)
          {
            tracker.holding = true;
          } else {
            tracker.land = best;
          }
        }
        if (tracker.holding) {
          d.mode = "hold";
          d.land_index = -1;
        } else if (tracker.land == n) {
          d.mode = "goal";
          d.land_index = n;
          if (tracker.plan.end == ballistic::PlanEnd::kStop && goal_sent && !st.reached) {
            ++st.braked;
          }
        } else {
          const int W = tracker.land;
          tracker.land = W + 1;
          d.mode = "track";
          d.land_index = W + 1;
          const auto & q = path[static_cast<size_t>(W) + 1];
          next_b = {q.first, q.second};
          next_apex = tracker.plan.hops[static_cast<size_t>(W)].apex_drop +
            tracker.plan.hops[static_cast<size_t>(W)].Z;
          next_wp = W + 1;
          next_ground = tracker.plan.ground[static_cast<size_t>(W) + 1];
        }
      }
      d.path_id = tracker.has_path() ? tracker.plan.stamp : 0.0;
      d.aim_x = next_b.x();
      d.aim_y = next_b.y();
      sched.set_decision(d, t);
    }
    if (!f.landed && t >= f.t_land) {
      f.landed = true;
      ++hop_number;
      mapper.add_foot_contact(f.b.x(), f.b.y(), f.zb);
      if (f.wp >= 0 && std::isfinite(f.planned_ground) && std::abs(f.planned_ground - f.zb) > 0.05) {
        ++st.bad_landings;
        char buf[160];
        std::snprintf(buf, sizeof(buf), "landed at (%.2f, %.2f): planned ground %.3f, real %.3f",
          f.b.x(), f.b.y(), f.planned_ground, f.zb);
        st.notes.push_back(buf);
      }
      next_takeoff = t + stance;
      if (warmup < 6) {
        ++warmup;
      } else if (!goal_sent) {
        goal_sent = true;
        st.t_goal = t;
        sched.set_pose(f.b.x(), f.b.y());
        sched.set_goal(s.goal_x, s.goal_y, t);
        log(t, "goal sent");
      }
    }
    if (t >= next_takeoff) {
      next_takeoff = INFINITY;
      const Eigen::Vector2d a = f.b;
      f = make_flight(w, a, next_b, next_apex, t);
      f.wp = next_wp;
      f.planned_ground = next_ground;
      if (goal_sent && !st.reached) {
        ++st.hops;
        if ((next_b - a).norm() < 0.05) {
          ++(st.moved ? st.in_place : st.waiting_first);
        } else {
          st.moved = true;
          st.short_hops += (next_b - a).norm() < 0.3;
        }
      }
      // The arc against the real terrain, away from takeoff and landing.
      const double T = f.t_land - f.t0;
      for (int k = 1; k < 40; ++k) {
        const double tt = f.t0 + T * (0.1 + 0.8 * k / 40.0);
        const auto c = com_at(f, tt);
        if (c.z() - kLeg < w.z(c.x(), c.y()) - 0.02) {
          ++st.collisions;
          char buf[160];
          std::snprintf(buf, sizeof(buf), "the arc from (%.2f, %.2f) to (%.2f, %.2f) dips into the terrain "
            "at (%.2f, %.2f)", a.x(), a.y(), f.b.x(), f.b.y(), c.x(), c.y());
          st.notes.push_back(buf);
          break;
        }
      }
    }

    // -- the LiDAR, 10 Hz --
    if (t >= next_scan) {
      next_scan += 0.1;
      Eigen::Vector3d base;
      if (t < 1.0) {
        base = {0.0, 0.0, spawn_z};
      } else if (!f.landed) {
        base = com_at(f, t);
        if (f.t_apex == 1.0 && t < f.t_land) {  // the drop
          base = {0.0, 0.0, spawn_z - 0.5 * kG * (t - 1.0) * (t - 1.0)};
        }
      } else {
        base = {f.b.x(), f.b.y(), f.zb + kLeg};
      }
      const Eigen::Vector3d origin = base + Eigen::Vector3d(0.0, 0.0, kMast);
      std::vector<Eigen::Vector3d> pts;
      pts.reserve(dirs.size());
      for (const auto & u : dirs) {
        double th;
        if (w.cast(origin, u, 40.0, th)) {
          pts.push_back(origin + (th + noise(rng)) * u);
        }
      }
      mapper.integrate_scan(origin, pts);
    }
    // -- the map, 2 Hz --
    if (t >= next_map) {
      next_map += 0.5;
      sched.set_map(to_map(mapper), t);
    }
    // -- the planner, 10 Hz --
    if (t >= next_tick) {
      next_tick += 0.1;
      ballistic::SchedulerOut out;
      if (job_result && t >= job_done_t) {
        sched.job_done(std::move(job_result), t, out);
        job_done_t = INFINITY;
      }
      sched.tick(t, out);
      // A cancelled search gives up within a few expansions: its result comes at the next tick.
      if (job_result && t < job_done_t && job_result->job.cancel && job_result->job.cancel->load()) {
        job_result->kind = ballistic::JobResult::Kind::kCancelled;
        job_result->note = "cancelled";
        job_result->plan = ballistic::Plan{};
        job_result->ms = (t - job_start_t) * 1000.0;
        st.cancelled_s += job_done_t - t;
        job_done_t = t;
      }
      for (const auto & l : out.logs) {
        log(t, l.text);
      }
      for (const auto & r : out.rows) {
        std::string k = r.outcome.substr(0, r.outcome.find(' '));
        if (k.rfind("discarded", 0) == 0) {k = "discarded";}
        ++st.outcomes[k];
      }
      if (out.del) {
        ++st.deletes;
        tracker.plan = ballistic::Plan{};
        tracker.land = -1;
        tracker.holding = false;
      }
      if (out.publish) {
        auto plan = std::move(*out.publish);
        plan.stamp = std::max(t, last_stamp + 1e-3);
        last_stamp = plan.stamp;
        sched.published(plan.stamp);
        ++st.published;
        st.splices += plan.splice_index >= 0;
        const bool taken = tracker.receive(sched.active());
        if (!taken) {
          ++st.refused;
          log(t, "the robot refused a splice at waypoint " + std::to_string(plan.splice_index));
        } else if (o.verbose) {
          std::string ws;
          for (size_t i = 0; i < plan.path.size(); ++i) {
            char buf[48];
            std::snprintf(buf, sizeof(buf), " %s(%.2f,%.2f)",
              static_cast<int>(i) == plan.splice_index ? "A" : "", plan.path[i].first,
              plan.path[i].second);
            ws += buf;
          }
          char tgt[64];
          std::snprintf(tgt, sizeof(tgt), " -> %s (%.2f,%.2f)",
            plan.end == ballistic::PlanEnd::kGoal ? "goal" : "frontier", plan.tx, plan.ty);
          log(t, "published:" + ws + tgt + " [" + out.publish_why + "]");
        }
      }
      if (out.job) {
        const auto t0 = std::chrono::steady_clock::now();
        job_result = std::make_unique<ballistic::JobResult>(
          ballistic::run_job(*out.job, p, fp, frontier, 2));
        double ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t0).count();
        if (!o.wall_time) {
          // Deterministic: the search's expansions at the measured rate, plus the job's fixed
          // work (map fields), so runs repeat exactly.
          ms = 5.0 + o.ms_per_expansion * static_cast<double>(job_result->expansions);
        }
        ms *= o.cpu;
        job_result->ms = ms;  // the scheduler's search-time estimate
        st.search_ms.push_back(ms);
        job_start_t = t;
        job_done_t = t + ms / 1000.0;
      }
      if (out.goal_reached && !st.reached) {
        st.reached = true;
        st.t_arrival = t;
        t_stop = t + 1.0;
      }
    }
    if (goal_sent && !st.reached && t > st.t_goal + o.timeout) {
      st.notes.push_back("timed out");
      break;
    }
  }
  return st;
}
}  // namespace

int main(int argc, char ** argv)
{
  Options o;
  std::vector<std::string> scs;
  for (int a = 1; a < argc; ++a) {
    if (!std::strcmp(argv[a], "--stop")) {
      o.stop = true;
    } else if (!std::strcmp(argv[a], "--cpu-factor") && a + 1 < argc) {
      o.cpu = std::atof(argv[++a]);
    } else if (!std::strcmp(argv[a], "--lead") && a + 1 < argc) {
      o.lead = std::atoi(argv[++a]);
    } else if (!std::strcmp(argv[a], "--wall-time")) {
      o.wall_time = true;
    } else if (!std::strcmp(argv[a], "--ms-per-expansion") && a + 1 < argc) {
      o.ms_per_expansion = std::atof(argv[++a]);
    } else if (!std::strcmp(argv[a], "--timeout") && a + 1 < argc) {
      o.timeout = std::atof(argv[++a]);
    } else if (!std::strcmp(argv[a], "--verbose")) {
      o.verbose = true;
    } else if (elevation_map_publisher::scenarios().count(argv[a])) {
      scs.emplace_back(argv[a]);
    } else {
      std::printf("unknown argument %s\n", argv[a]);
      return 2;
    }
  }
  if (scs.empty()) {
    scs = {"flat", "low_wall", "stairs", "slope_30deg", "cliff_gap", "maze", "lilypads",
      "slanted_pads", "winding_corridor"};
  }
  std::printf("replan_loop_check: %s, cpu factor %.2f, lead %d\n",
    o.stop ? "stop-and-plan baseline (--stop)" : "replanning on the move", o.cpu, o.lead);
  int failures = 0;
  std::vector<std::string> summary;
  for (const auto & sc : scs) {
    std::printf("\n== %s\n", sc.c_str());
    std::fflush(stdout);
    const Stats st = run(sc, o);
    const double travel = st.reached ? st.t_arrival - st.t_goal : NAN;
    std::string outcomes;
    for (const auto & [k, v] : st.outcomes) {
      outcomes += (outcomes.empty() ? "" : ", ") + k + " " + std::to_string(v);
    }
    std::printf("  %s; %d hops: %d in place waiting for the first plan, then %d in place on the "
      "way (%d of them at a plan's end) and %d under 0.3 m\n",
      st.reached ? ("goal reached in " + std::to_string(travel).substr(0, 5) + " s").c_str() :
      "GOAL NOT REACHED", st.hops, st.waiting_first, st.in_place, st.braked, st.short_hops);
    std::printf("  plans published %d (%d splices), refused by the robot %d, deletes %d; jobs: %s\n",
      st.published, st.splices, st.refused, st.deletes, outcomes.c_str());
    std::printf("  search: %zu runs, median %.0f ms, max %.0f ms; %.1f s saved by cancelling\n",
      st.search_ms.size(), percentile(st.search_ms, 0.5), percentile(st.search_ms, 1.0),
      st.cancelled_s);
    for (const auto & n : st.notes) {
      std::printf("  %s\n", n.c_str());
    }
    const bool pass = st.reached && st.bad_landings == 0 && st.collisions == 0;
    failures += !pass;
    char line[200];
    std::snprintf(line, sizeof(line), "%-13s %s: %5.1f s, %2d hops; in place: %d before moving, "
      "%2d on the way; %2d under 0.3 m%s%s", sc.c_str(), pass ? "pass" : "FAIL", travel, st.hops,
      st.waiting_first, st.in_place, st.short_hops,
      st.bad_landings ? ", BAD LANDINGS" : "", st.collisions ? ", ARC COLLISIONS" : "");
    summary.push_back(line);
  }
  std::printf("\n== Summary (%s)\n", o.stop ? "stop-and-plan baseline" : "replanning on the move");
  for (const auto & l : summary) {
    std::printf("  %s\n", l.c_str());
  }
  std::printf("%d scenario(s) failed\n", failures);
  return failures ? 1 : 0;
}
