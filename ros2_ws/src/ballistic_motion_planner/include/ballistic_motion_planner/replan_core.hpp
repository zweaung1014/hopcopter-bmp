// Replanning on the move, FASTER-style (docs/faster_replanning_plan_v2.md). Pure C++, no
// ROS, so ballistic_planner_node and the offline harness (hopcopter_perception's
// replan_loop_check) run the same code.
//
// FASTER (Tordesillas et al., T-RO 2021) plans while the robot executes: each new plan
// starts at a hand-over point A ahead of the robot, which it reaches only after the plan is
// ready, with the state it will have there. The robot keeps the old plan up to A; if the
// new plan is late, it keeps the old plan whole. For the hopper:
//  - A is a waypoint whose outgoing hop is decided after the plan is ready (hopcopter
//    decides the hop out of waypoint j at the apex of the flight into j);
//  - the plan from A is today's search, unchanged, to today's target: the goal if it is
//    standable, else the frontier cell nearest it (plan_targets(), frontier.hpp). It
//    only starts with A's planned arrival (set_start_arrival) and ends in a stop, as
//    always. That stop is FASTER's safe stop F: on seen ground, flown only if no newer
//    plan comes in time;
//  - the new plan keeps the old one's waypoints up to A (a splice), so hopcopter takes it
//    without stopping (JumpLib/waypoint_tracker.py, splice()).
// If no plan comes in time, the robot flies to the end of its plan, stops there, and the
// next plan starts there: today's stop-and-plan.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ballistic_motion_planner/ballistic_physics.hpp"
#include "ballistic_motion_planner/frontier.hpp"
#include "ballistic_motion_planner/hopping_astar.hpp"
#include "ballistic_motion_planner/map2d5.hpp"

namespace ballistic
{

// How a plan ends: stopped on the goal, or stopped short of it (a frontier, a cut, the
// end of a Safe branch), where the robot hops in place until the next plan.
enum class PlanEnd {kGoal, kStop};

// A published (or about to be published) plan: what hopcopter flies.
struct Plan
{
  bool valid = false;
  bool frontier = false;    // a frontier plan (the stop-and-plan mode)
  bool cut = false;         // cut before a bad hop
  PlanEnd end = PlanEnd::kGoal;
  double stamp = 0.0;       // the marker's stamp [s]: hopcopter's path_id
  double base_stamp = 0.0;  // a splice: the plan it continues; 0 for none
  int splice_index = -1;    // a splice: path[0..splice_index] are base's
  double sx = 0.0, sy = 0.0, tx = 0.0, ty = 0.0;  // where it was planned from, and to
  std::vector<std::pair<double, double>> path;
  std::vector<Hop> hops;
  // [0] the start into hops[0], [i] the landing on path[i] into hops[i], last: the stop
  std::vector<Stance> stances;
  std::vector<double> ground;  // the map's height at each waypoint when planned
};

// A failed re-check: the first bad waypoint and why. bad = -1: the plan holds.
struct Recheck
{
  int bad = -1;
  std::string reason;
};

// The hops of plan from waypoint `first` on, against map: each landing still standable,
// its ground moved at most height_tol, and each arc (into waypoints >= arc_from; default
// first) still clears the terrain with its planned takeoff. The first bad waypoint is the
// landing that fails, the takeoff whose ground moved, or the landing of an arc that no
// longer clears. arc_from = first + 1 skips the arc of a hop already decided: hopcopter
// re-checks that one itself and raises its apex.
Recheck recheck_plan(
  const Map2D5 & map, const Plan & plan, int first, const PlannerParams & p, double height_tol,
  int arc_from = -1);

// The stance that stops a landing from hop h: a vertical takeoff.
Stance stop_stance(const Hop & h, double k2);

// Where to cut a plan whose waypoint `bad` failed: the latest waypoint before it that the
// robot can stop on and is not committed past (its takeoff toward waypoint `committed` was
// fixed at the apex that chose it). -1: none.
int cut_index(const Plan & plan, int bad, int committed, const PlannerParams & p);

// plan up to waypoint k, ending in a stop there. Keeps its splice fields; cut = true.
Plan cut_plan(const Plan & plan, int k, double k2);

struct FasterParams
{
  bool continuous = true;      // false: plan only from a standstill at the plan's end (baseline)
  double alpha = 1.25;         // the expected search time: alpha x the last one (FASTER's alpha)
  double min_search_time = 0.1;  // [s] floor on the last search time
  double margin = 0.1;         // [s] the plan must be ready this long before the deciding apex
  double publish_margin = 0.05;  // [s] the same, checked when the plan goes out
  int lead = 0;                // extra hops between land_index and A (1: also beats the look-ahead)
  double hop_period = 0.88;    // [s] until measured from the apexes
  // [m] After a hop in place on the plan's end, a robot this far from the waypoint it takes
  // off from plans afresh from where it is, as stop mode always does (a hard stop can
  // overshoot beside a wall, where the planned hop from the waypoint is blocked). 0: off.
  double off_plan = 0.35;
};

// The robot's latest waypoint decision (hopcopter_msgs/ApexDecision).
struct Decision
{
  double path_id = 0.0;
  std::string mode;            // track, retry, goal, hold or idle
  int land_index = -1;         // the waypoint the next hop aims at
  int retries = 0;
  double aim_x = 0.0, aim_y = 0.0;
  bool has_foot = false;       // foot_x/foot_y: where this flight's foot lands (hopcopter's P)
  double foot_x = 0.0, foot_y = 0.0;
  uint32_t hop_number = 0;
};

// Where the next plan takes over the active one.
struct HandOver
{
  int A = -1;
  bool moving = false;   // the robot arrives at A with the planned hop into it
  bool release = false;  // it will hop in place on A first: publish once it does
};

// The first waypoint A >= land_index (+ lead, + 1 during a retry) whose outgoing hop is
// decided at least `expected` + margin from now: that hop is decided at the apex into A,
// about (A - land_index + 1) hop periods T after the decision's apex (since_apex ago).
// None left on the plan: its last waypoint, from a standstill.
HandOver choose_hand_over(
  const Plan & plan, const Decision & d, double since_apex, double T, double expected,
  const FasterParams & fp);

// One replanning step's input.
struct Job
{
  uint64_t gen = 0;
  std::shared_ptr<const Map2D5> map;
  uint64_t map_seq = 0;
  Plan base;             // Committed_{k-1}; invalid: a start hopping in place at (sx, sy)
  int A = -1;            // the hand-over waypoint in base
  bool moving = false;   // the start arrives as base.hops[A - 1]; else hopping in place
  bool release_at_A = false;
  bool off_plan = false; // a start where the robot stopped, off its plan (FasterParams::off_plan)
  double sx = 0.0, sy = 0.0;
  double gx = 0.0, gy = 0.0;
  double t = 0.0;        // when it started (the scheduler's clock)
  // Set by the scheduler once the result can no longer be used (stale, or certain to be
  // late): the search gives up, so the worker is free for the next job.
  std::shared_ptr<std::atomic<bool>> cancel;
};

struct JobResult
{
  enum class Kind {kPlan, kRefused, kNoWhole, kNoProgress, kCancelled};
  Job job;
  Kind kind = Kind::kRefused;
  std::string note;
  Plan plan;               // the new plan (kPlan); stamp and base_stamp unset
  bool to_goal = false;    // it stops on the goal; else on a frontier cell
  double ms = 0.0;         // wall time
  long expansions = 0;
};

// One replanning step: today's search from A (with A's planned arrival when moving) to
// today's target (plan_targets()), and the new plan = base[0..A] + that search's plan.
// From a standstill (no base), exactly today's plan. Pure; runs on a worker thread.
JobResult run_job(
  const Job & job, const PlannerParams & p, const FasterParams & fp,
  const FrontierParams & frontier, int frontier_attempts);

struct SchedulerParams
{
  double height_tol = 0.05;   // replan.height_tolerance
  double hold_wait = 1.0;     // [s] after a DELETE, before planning from the in-place hop
  double hold_timeout = 4.0;  // [s]
  double min_interval = 5.0;  // [s] back-off base after a failed plan from a standstill
  bool cut = true;            // cut a plan before a bad hop instead of deleting it
};

// What the node (or the harness) does after a scheduler call.
struct SchedulerOut
{
  struct Log
  {
    int level;  // 0 info, 1 warning
    std::string text;
  };
  struct Row
  {
    std::string why, outcome;
    double sx, sy, tx, ty;
    size_t n;
  };
  std::optional<Plan> publish;   // publish it (HopPlan + marker pair), then call published()
  std::shared_ptr<const Map2D5> publish_map;  // the map it was made on
  std::string publish_why;
  bool del = false;              // publish a DELETE alone: hopcopter drops the path
  std::optional<Job> job;        // start it; hand its result to job_done()
  bool goal_reached = false;
  std::vector<Log> logs;
  std::vector<Row> rows;
};

// The FASTER replanning loop: when to plan, from where, and what to publish. Event-driven
// and clock-agnostic (t in seconds on any monotonic clock).
class FasterScheduler
{
public:
  FasterScheduler(const PlannerParams & p, const FasterParams & fp, const SchedulerParams & sp);

  void set_goal(double gx, double gy, double t);
  void set_pose(double x, double y);
  void set_map(std::shared_ptr<const Map2D5> map, double t);
  void set_decision(const Decision & d, double t);
  void job_done(std::unique_ptr<JobResult> r, double t, SchedulerOut & out);
  void tick(double t, SchedulerOut & out);
  // out.publish went out with this stamp: it is the active plan now.
  void published(double stamp);

  bool job_running() const {return job_running_;}
  bool goal_reached() const {return goal_reached_;}
  const Plan & active() const {return active_;}
  double hop_period() const;
  double search_estimate() const;

private:
  enum class On {kNone, kActive, kRejected};
  // Which published plan the latest decision is on: the active one, or an older one whose
  // waypoints agree with it up to the decision's land_index (kActive); an older one the
  // robot flew past a newer plan's splice on (kRejected, j its index in history_); none.
  On classify(int & j) const;
  void stage(Plan plan, std::shared_ptr<const Map2D5> map, const std::string & why);
  void emit(SchedulerOut & out);
  void do_delete(double t, const std::string & why, SchedulerOut & out);
  void release(double t, SchedulerOut & out);
  // A result's plan, re-checked on the newest map from waypoint `first` on: cut there if
  // a later hop failed. false: discard it.
  bool recheck_result(Plan & plan, uint64_t map_seq, int first, const std::string & why,
    SchedulerOut & out);
  std::optional<Job> next_job(double t, bool on_active);
  // Cancel the running job if its result can no longer be used and the worker is wanted:
  // the plan changed since it started (stale), or the robot hops in place, so the next plan
  // starts there.
  void cancel_if_moot(double t, SchedulerOut & out);
  void row(SchedulerOut & out, const std::string & why, const std::string & outcome,
    const Plan & plan) const;

  PlannerParams p_;
  FasterParams fp_;
  SchedulerParams sp_;
  bool have_goal_ = false, goal_reached_ = false;
  double gx_ = 0.0, gy_ = 0.0;
  double pose_x_ = 0.0, pose_y_ = 0.0;
  std::shared_ptr<const Map2D5> map_;
  uint64_t map_seq_ = 0, recheck_seq_ = 0;
  Decision d_;
  bool have_decision_ = false;
  double d_t_ = -1e9;               // when the latest decision (an apex) arrived
  std::vector<double> periods_;     // recent apex-to-apex intervals [s]
  Plan active_;
  std::vector<Plan> history_;       // published plans the robot may still be on; back() = active_
  struct Staged
  {
    Plan plan;
    std::shared_ptr<const Map2D5> map;
    std::string why;
  };
  std::optional<Staged> staged_;
  bool job_running_ = false;
  struct Running
  {
    uint64_t gen = 0;
    int A = -1;
    bool moving = false;
    std::shared_ptr<std::atomic<bool>> cancel;
  } running_;
  uint64_t gen_ = 1, job_seq_ = 0;
  bool retry_now_ = true;
  double dt_est_ = 0.5;             // the last search's wall time [s]
  std::unique_ptr<JobResult> held_;  // out once the robot hops in place on its A
  bool waiting_hold_ = false;
  double delete_t_ = 0.0;
  bool standing_needed_ = false;
  double standing_x_ = 0.0, standing_y_ = 0.0, next_standing_t_ = 0.0;
  int failed_ = 0;
  std::string prev_mode_;            // the decision before d_
  uint32_t off_plan_hop_ = 0;        // the decision that last started an off-plan replan
  bool off_plan_needed_ = false;
  double off_plan_x_ = 0.0, off_plan_y_ = 0.0;
};

}  // namespace ballistic
