#include "ballistic_motion_planner/replan_core.hpp"

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <limits>

namespace ballistic
{

namespace
{
constexpr double kDeg = M_PI / 180.0;

std::string fmt(const char * f, double a, double b)
{
  char buf[96];
  std::snprintf(buf, sizeof(buf), f, a, b);
  return buf;
}

// The plan's waypoint heights on map.
std::vector<double> ground_of(const Map2D5 & map, const std::vector<std::pair<double, double>> & path)
{
  std::vector<double> out;
  out.reserve(path.size());
  for (const auto & [x, y] : path) {
    const auto [r, c] = map.world_to_grid(x, y);
    out.push_back(map.at(r, c));
  }
  return out;
}
}  // namespace

Recheck recheck_plan(
  const Map2D5 & map, const Plan & plan, int first, const PlannerParams & p, double height_tol,
  int arc_from)
{
  if (arc_from < 0) {
    arc_from = first;
  }
  const auto standable = map.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
  const auto inflated = map.inflated_field(p.robot_radius + p.side_clearance, p.steep_grade);
  const auto & path = plan.path;
  char buf[200];
  for (size_t j = static_cast<size_t>(std::max(1, first)); j < path.size(); ++j) {
    const auto [xs, ys] = path[j - 1];
    const auto [xg, yg] = path[j];
    if (!map.is_within_bounds(xg, yg) || !map.is_within_bounds(xs, ys)) {
      std::snprintf(buf, sizeof(buf), "waypoint %zu is off the map", j);
      return {static_cast<int>(j), buf};
    }
    const auto [rg, cg] = map.world_to_grid(xg, yg);
    const auto [rs, cs] = map.world_to_grid(xs, ys);
    const int jj = static_cast<int>(j);
    if (!standable[static_cast<size_t>(rg) * map.cols() + cg]) {
      std::snprintf(buf, sizeof(buf), "waypoint %zu (%.2f, %.2f) is no longer standable", j, xg, yg);
      return {jj, buf};
    }
    const double tg = map.at(rg, cg), ts = map.at(rs, cs);
    if (std::abs(tg - plan.ground[j]) > height_tol) {
      std::snprintf(buf, sizeof(buf), "waypoint %zu's ground moved %+.3f m", j, tg - plan.ground[j]);
      return {jj, buf};
    }
    if (j >= 2 && std::abs(ts - plan.ground[j - 1]) > height_tol) {
      std::snprintf(buf, sizeof(buf), "waypoint %zu's ground moved %+.3f m", j - 1,
        ts - plan.ground[j - 1]);
      return {jj - 1, buf};
    }
    if (jj < arc_from) {
      continue;  // a hop already decided: hopcopter's own re-check raises its apex
    }
    // The planned arc against the new terrain: a hop planned at its clearance
    // floor fails by a hair on any change, so only a real deficit counts
    // (hopcopter's own re-check raises the apex for the small ones).
    const double exempt = inflated[static_cast<size_t>(rs) * map.cols() + cs] > ts + 1e-9 ?
      p.clearance_start_exempt : 0.0;
    const auto sampled = arc_samples(
      xs, ys, ts, xg, yg, tg, map, inflated, p.arc_max_step, p.clearance_active_tol, exempt);
    if (!sampled) {
      std::snprintf(buf, sizeof(buf), "the arc into waypoint %zu leaves the map", j);
      return {jj, buf};
    }
    const double tan_a = std::tan(plan.hops[j - 1].alpha_s);
    const double X = sampled->X;
    const double k = (X * tan_a - (tg - ts)) / (X * X);
    double worst = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < sampled->u.size(); ++i) {
      if (sampled->active[i]) {
        const double u = sampled->u[i];
        worst = std::min(worst, ts + u * tan_a - k * u * u - sampled->field[i]);
      }
    }
    if (worst < p.bottom_clearance - height_tol) {
      std::snprintf(buf, sizeof(buf),
        "the arc into waypoint %zu clears the terrain by %.2f m now (needs %.2f)",
        j, worst, p.bottom_clearance);
      return {jj, buf};
    }
  }
  return {};
}

Stance stop_stance(const Hop & h, double k2)
{
  const double v_z = std::sqrt(std::max(0.0, h.v_g * h.v_g - h.v_h * h.v_h));
  return stance({h.v_h * std::cos(h.heading), h.v_h * std::sin(h.heading), -v_z}, {0.0, 0.0, 1.0}, k2);
}

int cut_index(const Plan & plan, int bad, int committed, const PlannerParams & p)
{
  for (int k = bad - 1; k >= std::max(1, committed); --k) {
    if (stop_stance(plan.hops[static_cast<size_t>(k) - 1], p.k2).tilt <= p.tau_max + 1e-9) {
      return k;
    }
  }
  return -1;
}

Plan cut_plan(const Plan & plan, int k, double k2)
{
  const auto n = static_cast<size_t>(k);
  Plan cut = plan;
  cut.valid = true;
  cut.cut = true;
  cut.end = PlanEnd::kStop;
  cut.tx = plan.path[n].first;
  cut.ty = plan.path[n].second;
  cut.path.assign(plan.path.begin(), plan.path.begin() + n + 1);
  cut.hops.assign(plan.hops.begin(), plan.hops.begin() + n);
  cut.stances.assign(plan.stances.begin(), plan.stances.begin() + n);
  cut.stances.push_back(stop_stance(plan.hops[n - 1], k2));
  cut.ground.assign(plan.ground.begin(), plan.ground.begin() + n + 1);
  return cut;
}

HandOver choose_hand_over(
  const Plan & plan, const Decision & d, double since_apex, double T, double expected,
  const FasterParams & fp)
{
  const int n = static_cast<int>(plan.path.size()) - 1;
  HandOver h;
  if (d.mode == "goal") {
    // Hopping in place on the last waypoint: from there, at the next apex or any later one.
    h.A = std::min(std::max(d.land_index, 0), n);
    h.release = true;
    return h;
  }
  const int L = std::max(1, d.land_index);
  const int first = L + fp.lead + (d.mode == "retry" ? 1 : 0);
  for (int A = first; A <= n; ++A) {
    const double slack = (A - L + 1) * T - since_apex - fp.margin;
    if (slack >= expected) {
      h.A = A;
      h.moving = true;
      return h;
    }
  }
  h.A = n;
  h.release = true;
  return h;
}

JobResult run_job(
  const Job & job, const PlannerParams & p, const FasterParams &,
  const FrontierParams & frontier, int frontier_attempts)
{
  const auto t0 = std::chrono::steady_clock::now();
  JobResult r;
  r.job = job;
  auto finish = [&](JobResult::Kind kind, const std::string & note) {
      r.kind = kind;
      r.note = note;
      r.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };
  const Map2D5 & map = *job.map;
  const Plan & base = job.base;
  double sx = job.sx, sy = job.sy;
  std::optional<StartArrival> arrival;
  if (base.valid) {
    if (job.A < 0 || job.A >= static_cast<int>(base.path.size()) || (job.moving && job.A < 1)) {
      finish(JobResult::Kind::kRefused, "the hand-over waypoint is not on the plan");
      return r;
    }
    sx = base.path[static_cast<size_t>(job.A)].first;
    sy = base.path[static_cast<size_t>(job.A)].second;
    if (job.moving) {
      const Hop & h = base.hops[static_cast<size_t>(job.A) - 1];
      arrival = StartArrival{h.v_g, h.v_h, h.heading};
    }
  }
  if (!map.is_within_bounds(sx, sy) || !map.is_within_bounds(job.gx, job.gy)) {
    finish(JobResult::Kind::kRefused, "the start or the goal is off the map");
    return r;
  }
  if (!start_measured(map, sx, sy)) {
    finish(JobResult::Kind::kRefused, fmt("the start cell (%.2f, %.2f) has no measured height", sx, sy));
    return r;
  }
  if (map.world_to_grid(sx, sy) == map.world_to_grid(job.gx, job.gy)) {
    finish(JobResult::Kind::kNoProgress, "the start is the goal");
    return r;
  }

  // Today's targets and today's search; only the start may be on the move.
  const auto standable = map.standable_mask(p.robot_radius, p.side_clearance, p.steep_grade);
  const auto targets = plan_targets(map, standable, {sx, sy}, {job.gx, job.gy}, frontier,
      frontier_attempts);
  if (targets.empty()) {
    finish(JobResult::Kind::kNoWhole,
      "the goal is not on measured, standable ground, and no measured cell the robot can reach "
      "is nearer it");
    return r;
  }
  std::optional<std::vector<std::pair<double, double>>> path;
  std::vector<Hop> hops;
  std::vector<Stance> stances;
  bool recheck_failed = false;
  double tx = 0.0, ty = 0.0;
  for (const auto & [x, y] : targets) {
    HoppingAStarPlanner planner(map, {sx, sy}, {x, y}, p);
    if (arrival) {
      planner.set_start_arrival(*arrival);
    }
    planner.set_cancel(job.cancel.get());
    path = planner.plan();
    r.expansions += planner.n_expansions();
    if (planner.cancelled()) {
      finish(JobResult::Kind::kCancelled, "cancelled");
      return r;
    }
    recheck_failed = recheck_failed || planner.recheck_failed();
    if (path && path->size() >= 2) {
      hops = planner.path_hops();
      stances = planner.path_stances();
      tx = x;
      ty = y;
      break;
    }
  }
  if (hops.empty()) {
    finish(JobResult::Kind::kNoWhole, recheck_failed ?
      "the search's path exceeds the landing tilt cap with its exact arrival directions" :
      "no hop sequence to the goal or a frontier cell");
    return r;
  }
  r.to_goal = tx == job.gx && ty == job.gy;

  // The new plan = base[0..A] + the search's plan from A
  const auto & W = *path;
  Plan plan;
  plan.valid = true;
  size_t offset = 0;
  if (base.valid) {
    const auto A = static_cast<size_t>(job.A);
    plan.path.assign(base.path.begin(), base.path.begin() + A + 1);
    plan.hops.assign(base.hops.begin(), base.hops.begin() + A);
    plan.stances.assign(base.stances.begin(), base.stances.begin() + A);
    plan.ground.assign(base.ground.begin(), base.ground.begin() + A + 1);
    plan.sx = base.sx;
    plan.sy = base.sy;
    plan.splice_index = job.A;
    offset = A;
  } else {
    plan.path.push_back(W[0]);
    plan.ground = ground_of(map, plan.path);
    plan.sx = W[0].first;
    plan.sy = W[0].second;
  }
  plan.path.insert(plan.path.end(), W.begin() + 1, W.end());
  plan.hops.insert(plan.hops.end(), hops.begin(), hops.end());
  plan.stances.insert(plan.stances.end(), stances.begin(), stances.end());
  const auto tail = ground_of(map, {plan.path.begin() + static_cast<long>(offset) + 1, plan.path.end()});
  plan.ground.insert(plan.ground.end(), tail.begin(), tail.end());
  plan.end = r.to_goal ? PlanEnd::kGoal : PlanEnd::kStop;
  plan.frontier = !r.to_goal;
  plan.tx = tx;
  plan.ty = ty;
  r.plan = std::move(plan);
  char note[160];
  std::snprintf(note, sizeof(note), "%s (%.2f, %.2f), %zu new hops%s",
    r.to_goal ? "to the goal" : "to the frontier cell", tx, ty, hops.size(),
    arrival ? ", from the arrival into A" : "");
  finish(JobResult::Kind::kPlan, note);
  return r;
}

// ---------------------------------------------------------------------------
// FasterScheduler
// ---------------------------------------------------------------------------

FasterScheduler::FasterScheduler(
  const PlannerParams & p, const FasterParams & fp, const SchedulerParams & sp)
: p_(p), fp_(fp), sp_(sp) {}

void FasterScheduler::set_goal(double gx, double gy, double t)
{
  gx_ = gx;
  gy_ = gy;
  have_goal_ = true;
  goal_reached_ = false;
  failed_ = 0;
  ++gen_;
  retry_now_ = true;
  held_.reset();
  staged_.reset();
  if (!active_.valid && !waiting_hold_) {
    standing_needed_ = true;
    standing_x_ = pose_x_;
    standing_y_ = pose_y_;
    next_standing_t_ = t;
  }
}

void FasterScheduler::set_pose(double x, double y)
{
  pose_x_ = x;
  pose_y_ = y;
}

void FasterScheduler::set_map(std::shared_ptr<const Map2D5> map, double)
{
  map_ = std::move(map);
  ++map_seq_;
}

void FasterScheduler::set_decision(const Decision & d, double t)
{
  if (have_decision_ && d.hop_number == d_.hop_number + 1) {
    periods_.push_back(t - d_t_);
    if (periods_.size() > 6) {
      periods_.erase(periods_.begin());
    }
  }
  prev_mode_ = have_decision_ ? d_.mode : std::string();
  d_ = d;
  d_t_ = t;
  have_decision_ = true;
}

double FasterScheduler::hop_period() const
{
  if (periods_.size() < 2) {
    return fp_.hop_period;
  }
  auto v = periods_;
  std::sort(v.begin(), v.end());
  return std::clamp(v[v.size() / 2], 0.5, 1.6);
}

double FasterScheduler::search_estimate() const
{
  return fp_.alpha * std::max(fp_.min_search_time, dt_est_);
}

FasterScheduler::On FasterScheduler::classify(int & j) const
{
  j = -1;
  if (!have_decision_ || !active_.valid || d_.path_id == 0.0) {
    return On::kNone;
  }
  for (int i = static_cast<int>(history_.size()) - 1; i >= 0; --i) {
    if (std::abs(history_[static_cast<size_t>(i)].stamp - d_.path_id) < 1e-6) {
      j = i;
      break;
    }
  }
  if (j < 0) {
    return On::kNone;
  }
  int min_splice = INT_MAX;
  for (size_t i = static_cast<size_t>(j) + 1; i < history_.size(); ++i) {
    min_splice = std::min(min_splice, history_[i].splice_index);
  }
  return d_.land_index <= min_splice ? On::kActive : On::kRejected;
}

void FasterScheduler::row(
  SchedulerOut & out, const std::string & why, const std::string & outcome, const Plan & plan) const
{
  out.rows.push_back({why, outcome, plan.path.empty() ? 0.0 : plan.path.front().first,
      plan.path.empty() ? 0.0 : plan.path.front().second, plan.tx, plan.ty, plan.path.size()});
}

void FasterScheduler::stage(
  Plan plan, std::shared_ptr<const Map2D5> map, const std::string & why)
{
  if (plan.splice_index >= 0) {
    plan.base_stamp = active_.stamp;
  }
  staged_ = Staged{std::move(plan), std::move(map), why};
}

void FasterScheduler::emit(SchedulerOut & out)
{
  out.publish = staged_->plan;
  out.publish_map = staged_->map;
  out.publish_why = staged_->why;
}

void FasterScheduler::published(double stamp)
{
  if (!staged_) {
    return;
  }
  Plan plan = std::move(staged_->plan);
  staged_.reset();
  plan.stamp = stamp;
  // A job still running, or a result held for release, continues the plan this replaces.
  ++gen_;
  held_.reset();
  if (plan.splice_index >= 0 && active_.valid && plan.base_stamp == active_.stamp) {
    history_.push_back(plan);
    if (history_.size() > 8) {
      history_.erase(history_.begin());
    }
  } else {
    plan.base_stamp = 0.0;
    plan.splice_index = -1;
    history_.assign(1, plan);
  }
  active_ = std::move(plan);
}

void FasterScheduler::do_delete(double t, const std::string & why, SchedulerOut & out)
{
  out.del = true;
  out.logs.push_back({1, "Replanning (" + why + "): path deleted, waiting for the robot to hop in place"});
  row(out, why, "delete", active_);
  active_ = Plan{};
  history_.clear();
  waiting_hold_ = true;
  delete_t_ = t;
  ++gen_;
  held_.reset();
  staged_.reset();
}

bool FasterScheduler::recheck_result(
  Plan & plan, uint64_t map_seq, int first, const std::string & why, SchedulerOut & out)
{
  if (map_seq == map_seq_ || !map_) {
    return true;
  }
  const auto rc = recheck_plan(*map_, plan, first, p_, sp_.height_tol);
  if (rc.bad < 0) {
    return true;
  }
  const int k = cut_index(plan, rc.bad, first, p_);
  if (k >= first) {
    plan = cut_plan(plan, k, p_.k2);
    out.logs.push_back({1, "(" + why + ") The new plan failed its re-check on a newer map (" +
        rc.reason + "): cut at waypoint " + std::to_string(k)});
    return true;
  }
  out.logs.push_back({1, "(" + why + ") The new plan failed its re-check on a newer map (" +
      rc.reason + "): discarded"});
  row(out, why, "discarded: " + rc.reason, plan);
  retry_now_ = true;
  return false;
}

void FasterScheduler::release(double, SchedulerOut & out)
{
  auto r = std::move(held_);
  if (r->job.gen != gen_) {
    return;
  }
  Plan plan = r->plan;
  const std::string why = "replan from a stop at waypoint " + std::to_string(r->job.A);
  if (!recheck_result(plan, r->job.map_seq, r->job.A + 1, why, out)) {
    return;
  }
  if (plan.path == active_.path && plan.end == active_.end) {
    row(out, why, "unchanged", plan);  // already out: the robot flies it at its next apex
    return;
  }
  row(out, why, "plan", plan);
  stage(std::move(plan), r->job.map, why + ": " + r->note);
  emit(out);
}

void FasterScheduler::job_done(std::unique_ptr<JobResult> r, double t, SchedulerOut & out)
{
  job_running_ = false;
  if (!r) {
    return;
  }
  // A cancelled search would have taken at least as long as it ran.
  dt_est_ = r->kind != JobResult::Kind::kCancelled ? r->ms / 1000.0 :
    std::max(dt_est_, r->ms / 1000.0);
  const Job & job = r->job;
  char head[160];
  std::snprintf(head, sizeof(head), "%s, %.0f ms, %ld expansions",
    job.off_plan ? "plan from where the robot stopped" :
    !job.base.valid ? "plan from a standstill" :
    (job.moving ? ("replan from waypoint " + std::to_string(job.A) + " on the move").c_str() :
    ("replan from a stop at waypoint " + std::to_string(job.A)).c_str()), r->ms, r->expansions);
  const std::string why = head;
  if (job.gen != gen_) {
    out.logs.push_back({0, "(" + why + ") stale: the plan changed meanwhile"});
    row(out, why, "discarded (stale)", r->plan);
    retry_now_ = true;
    return;
  }
  if (r->kind == JobResult::Kind::kCancelled) {
    out.logs.push_back({0, "(" + why + ") cancelled: its plan could not be used"});
    row(out, why, "cancelled", r->plan);
    retry_now_ = true;
    return;
  }
  job_seq_ = job.map_seq;
  if (r->kind == JobResult::Kind::kNoProgress && (!job.base.valid || job.off_plan)) {
    // A start where the robot stands, in the goal's cell: it is there. (A plan deleted on its
    // last hops left the robot hopping in place on the goal, and every plan from there failed.)
    goal_reached_ = true;
    out.goal_reached = true;
    out.logs.push_back({0, fmt("Goal (%.2f, %.2f) reached", gx_, gy_)});
    row(out, why, "goal reached", job.base);
    return;
  }
  if (r->kind != JobResult::Kind::kPlan) {
    out.logs.push_back({1, "(" + why + ") " + r->note});
    row(out, why, r->kind == JobResult::Kind::kNoProgress ? "no progress" :
      r->kind == JobResult::Kind::kNoWhole ? "no path" : "refused", job.base);
    if (job.off_plan) {
      return;  // the robot keeps its plan: hopcopter retries, or holds and the planner replans
    }
    if (!job.base.valid) {
      ++failed_;
      const double wait = sp_.min_interval * std::min(6, 1 << std::min(failed_, 3));
      next_standing_t_ = t + wait;
      standing_needed_ = true;
      out.logs.push_back({1, "No plan from a standstill: trying again in " +
          std::to_string(static_cast<int>(wait)) + " s"});
    }
    return;
  }
  if (job.release_at_A) {
    held_ = std::move(r);
    return;
  }
  if (job.base.valid) {
    int j;
    const On on = classify(j);
    bool late = on != On::kActive || d_.land_index > job.A || d_.mode == "goal" ||
      d_.mode == "hold" || d_.mode == "idle";
    if (!late) {
      const double t_dec = d_t_ + (job.A - d_.land_index + 1) * hop_period();
      late = t + fp_.publish_margin > t_dec;
    }
    if (late) {
      out.logs.push_back({0, "(" + why + ") late: the robot decided past waypoint " +
          std::to_string(job.A) + " first"});
      row(out, why, "late", r->plan);
      retry_now_ = true;
      return;
    }
  }
  Plan plan = r->plan;
  if (!recheck_result(plan, job.map_seq, job.base.valid ? job.A + 1 : 1, why, out)) {
    if (!job.base.valid) {
      // A plan from a standstill: nothing else starts the next one (retry_now_ only
      // restarts jobs on an active plan), so plan again from there on the newest map.
      standing_needed_ = true;
      next_standing_t_ = t;
    }
    return;
  }
  if (job.base.valid && plan.path == active_.path && plan.end == active_.end) {
    row(out, why, "unchanged", plan);  // the same hops from A on: nothing to publish
    return;
  }
  failed_ = 0;
  row(out, why, job.base.valid ? "splice at " + std::to_string(job.A) :
    std::string(job.off_plan ? "off the plan: " : "") + (plan.frontier ? "frontier plan" : "plan"),
    plan);
  stage(std::move(plan), r->job.map, why + ": " + r->note);
}

std::optional<Job> FasterScheduler::next_job(double t, bool on_active)
{
  Job job;
  job.gen = gen_;
  job.map = map_;
  job.map_seq = map_seq_;
  job.gx = gx_;
  job.gy = gy_;
  job.t = t;
  if (!active_.valid) {
    if (!standing_needed_ || waiting_hold_ || t < next_standing_t_) {
      return std::nullopt;
    }
    standing_needed_ = false;
    job.sx = standing_x_;
    job.sy = standing_y_;
    job.cancel = std::make_shared<std::atomic<bool>>(false);
    running_ = {job.gen, -1, false, job.cancel};
    return job;
  }
  if (off_plan_needed_) {
    off_plan_needed_ = false;
    job.off_plan = true;
    job.sx = off_plan_x_;
    job.sy = off_plan_y_;
    job.cancel = std::make_shared<std::atomic<bool>>(false);
    running_ = {job.gen, -1, false, job.cancel};
    return job;
  }
  if (!on_active || (map_seq_ == job_seq_ && !retry_now_)) {
    return std::nullopt;
  }
  if (d_.mode != "track" && d_.mode != "retry" && d_.mode != "goal") {
    return std::nullopt;
  }
  if (!fp_.continuous && d_.mode != "goal") {
    return std::nullopt;  // the baseline: only from a standstill on the plan's end
  }
  const HandOver h = choose_hand_over(active_, d_, t - d_t_, hop_period(), search_estimate(), fp_);
  const int n = static_cast<int>(active_.path.size()) - 1;
  if (h.A < 0 || (h.A >= n && active_.end == PlanEnd::kGoal)) {
    return std::nullopt;  // nothing left to plan past the goal
  }
  job.base = active_;
  job.A = h.A;
  job.moving = h.moving;
  job.release_at_A = h.release;
  job.cancel = std::make_shared<std::atomic<bool>>(false);
  running_ = {job.gen, job.A, job.moving, job.cancel};
  retry_now_ = false;
  return job;
}

void FasterScheduler::tick(double t, SchedulerOut & out)
{
  if (!have_goal_ || goal_reached_ || !map_) {
    return;
  }
  cancel_if_moot(t, out);  // also while waiting below (staged plan, hold after a DELETE)
  if (staged_) {
    emit(out);
    return;
  }
  int j;
  On on = classify(j);
  if (on == On::kRejected) {
    out.logs.push_back({1, "The robot flew past a splice of a newer plan: back to the plan it flies"});
    row(out, "splice not taken", "reverted", history_[static_cast<size_t>(j)]);
    active_ = history_[static_cast<size_t>(j)];
    history_.resize(static_cast<size_t>(j) + 1);
    ++gen_;
    held_.reset();
    retry_now_ = true;
    on = On::kActive;
  }

  // After a DELETE: wait for the robot to hop in place, then plan from there.
  if (waiting_hold_) {
    const bool holding = have_decision_ && d_t_ > delete_t_ && (d_.mode == "idle" || d_.mode == "hold");
    if ((holding && t - delete_t_ >= sp_.hold_wait) || t - delete_t_ >= sp_.hold_timeout) {
      waiting_hold_ = false;
      standing_needed_ = true;
      next_standing_t_ = t;
      standing_x_ = holding ? d_.aim_x : pose_x_;
      standing_y_ = holding ? d_.aim_y : pose_y_;
      if (!holding) {
        out.logs.push_back({1, "No in-place hop reported after the DELETE: planning from the pose"});
      }
    } else {
      return;
    }
  }

  if (active_.valid && on == On::kActive) {
    const int n = static_cast<int>(active_.path.size()) - 1;
    if (d_.mode == "goal" && active_.end == PlanEnd::kGoal && d_.land_index == n &&
      std::hypot(active_.tx - gx_, active_.ty - gy_) < 0.15)
    {
      goal_reached_ = true;
      out.goal_reached = true;
      out.logs.push_back({0, fmt("Goal (%.2f, %.2f) reached", gx_, gy_)});
      return;
    }
    if (d_.mode == "hold") {
      do_delete(t, "the robot gave up on the path (hold)", out);
      return;
    }
    // After a hop in place on the plan's end the robot takes off from where that hop landed,
    // not from the waypoint. A hard stop can overshoot: on winding_corridor one landed 0.6 m
    // off, beside a wall, and the planned hop from the waypoint was blocked there (two retries,
    // a hold, ~5 s). Plan afresh from where it is, as stop mode always does.
    if (fp_.off_plan > 0.0 && d_.has_foot && prev_mode_ == "goal" &&
      d_.hop_number != off_plan_hop_ &&
      (d_.mode == "track" || d_.mode == "retry" || d_.mode == "goal"))
    {
      const int k = d_.mode == "goal" ? d_.land_index : d_.land_index - 1;
      if (k >= 0 && k <= n) {
        const auto & w = active_.path[static_cast<size_t>(k)];
        const double off = std::hypot(d_.foot_x - w.first, d_.foot_y - w.second);
        if (off > fp_.off_plan) {
          off_plan_hop_ = d_.hop_number;
          off_plan_needed_ = true;
          off_plan_x_ = d_.foot_x;
          off_plan_y_ = d_.foot_y;
          ++gen_;  // a running job continues a plan the robot is not on
          held_.reset();
          retry_now_ = true;
          char buf[160];
          std::snprintf(buf, sizeof(buf),
            "The robot stopped %.2f m off waypoint %d: planning afresh from (%.2f, %.2f)",
            off, k, d_.foot_x, d_.foot_y);
          out.logs.push_back({1, buf});
        }
      }
    }
    if (map_seq_ != recheck_seq_ && (d_.mode == "track" || d_.mode == "retry")) {
      recheck_seq_ = map_seq_;
      // From the landing the robot is committed to (its hop is decided): that landing must
      // still hold, but its arc is hopcopter's to clear, and a DELETE would not undo it.
      const auto rc = recheck_plan(*map_, active_, d_.land_index, p_, sp_.height_tol,
          d_.land_index + 1);
      if (rc.bad >= 0) {
        const int k = sp_.cut ? cut_index(active_, rc.bad, d_.land_index, p_) : -1;
        if (k >= 1) {
          Plan cut = cut_plan(active_, k, p_.k2);
          cut.splice_index = k;
          ++gen_;
          held_.reset();
          retry_now_ = true;
          out.logs.push_back({1, "Replanning (" + rc.reason + "): path cut at waypoint " +
              std::to_string(k)});
          row(out, rc.reason, "cut at " + std::to_string(k), cut);
          stage(std::move(cut), map_, "cut: " + rc.reason);
          emit(out);
          return;
        }
        do_delete(t, rc.reason, out);
        return;
      }
    }
    if (held_ && d_.mode == "goal" && d_.land_index == held_->job.A) {
      release(t, out);
      if (out.publish) {
        return;
      }
    }
  }

  cancel_if_moot(t, out);
  if (!job_running_) {
    auto job = next_job(t, on == On::kActive);
    if (job) {
      job_running_ = true;
      out.job = std::move(*job);
    }
  }
}

void FasterScheduler::cancel_if_moot(double t, SchedulerOut & out)
{
  if (!job_running_ || !running_.cancel || running_.cancel->load()) {
    return;
  }
  // Only a search that cannot help any more, and only when the worker is wanted. A search
  // that is merely late runs on: its time is what the next hand-over is chosen by (cancelled
  // searches only give a lower bound), and an estimate kept too short would pick an A too
  // close each time, and cancel each search a hop later.
  (void)t;
  std::string why;
  if (running_.gen != gen_) {
    why = "the plan changed meanwhile";
  } else if (running_.moving && (d_.mode == "goal" || d_.mode == "hold" || d_.mode == "idle")) {
    why = "the robot hops in place: the next plan starts there";
  }
  if (!why.empty()) {
    running_.cancel->store(true);
    out.logs.push_back({0, "Cancelling the running search: " + why});
  }
}

}  // namespace ballistic
