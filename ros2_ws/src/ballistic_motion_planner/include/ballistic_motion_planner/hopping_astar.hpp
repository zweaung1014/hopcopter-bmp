// Port of HoppingAStarPlanner (hopcopter-ballistic-planning/hopping_astar_planner.py): A* over
// (cell, speed_bin) states. Loop order, rounding and tie-breaking replicate the Python, so paths,
// hop tables and expansion counts match (ballistic_parity_test); numpy's hypot differs from
// libm's by 1 ulp on some inputs, which can move n_expansions by a few on large maps. The A/B
// knobs are not ported. momentum_aware switches to a search for the robot this repo flies
// (stage 3, docs/follow_planner_plan.md); off, the port runs unchanged.
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ballistic_motion_planner/ballistic_physics.hpp"
#include "ballistic_motion_planner/map2d5.hpp"

namespace ballistic
{

struct PlannerParams
{
  // Edge-cost exchange rate, m per J.
  double w_energy = 0.84;
  double g = 9.81;
  double V_max = 7.345;         // global backstop; derive from the others
  double mu = 1.2;
  double robot_radius = 0.03;
  double leg_length = 0.4;
  // Bottom clearance: the gap the foot's arc keeps above the inflated terrain.
  double bottom_clearance = 0.5;
  // Terrain edges are inflated sideways by robot_radius + side_clearance (and OBSTACLE cells
  // dilated by it for standability). The reference uses one gate for both.
  double side_clearance = 0.5;
  double steep_grade = 1.7320508075688772;  // tan(60 deg)
  double arc_max_step = 0.05;
  // Terrain constrains an arc only where it is more than this above both endpoints (reference: 0;
  // a LiDAR map's few-mm roughness would otherwise force vertical launches).
  double clearance_active_tol = 0.0;
  // From a takeoff inside the inflation, the arc's first clearance_start_exempt m read the bare
  // terrain (arc_samples), so a robot beside a pole can hop away (reference: 0).
  double clearance_start_exempt = 0.0;
  double mass = 0.8;
  double eta = 0.7;
  double e_inject_max = 7.848;
  double min_apex = 0.7;
  double h_initial = 0.8;
  double V_g_max = 7.004;       // derived, sqrt(2 g max landing apex); callers set it
  double speed_bin = 0.25;
  double hop_scan_step = 0.1;
  double hop_scan_step_ref_radius = 1.0;
  double min_hop_radius = 0.0;

  // The robot this repo flies (false: the reference search, pinned by ballistic_parity_test):
  //  - a vertical push, leg angle >= alpha_leg_min, at most one push's injection per hop;
  //  - the start arrives at sqrt(2 g h_initial), from a warm-up apex;
  //  - every landing redirects into its next hop within tau_max of tilt (stance model); the start
  //    is a vertical arrival and the goal a stop. Each state keeps its cheapest path's arrival
  //    direction; the key stays (cell, speed bin);
  //  - each hop also tries bank_bins steeper angles, each landing one speed bin faster.
  bool momentum_aware = false;
  double alpha_leg_min = 42.0 * M_PI / 180.0;  // the controller's 40 deg guard, plus margin
  PushModel push;
  double k2 = 2.469;                     // stance model (fcn1's k2); hopcopter flies stage 4's refit
  double tau_max = 20.0 * M_PI / 180.0;  // landing tilt cap (D4)
  int bank_bins = 4;
};

// The robot's parameters (the node's defaults). PlannerParams' defaults give the reference
// search's switches; the parity test sets the reference's physical values itself.
PlannerParams robot_params();

// Arrival speed the search seeds the start with.
double seed_landing_speed(const PlannerParams & p);

// Port of config.py's import-time asserts. Each guards a silent
// plan-returns-nothing failure; throws std::runtime_error with the reason.
void validate_params(const PlannerParams & p);

struct Hop
{
  double alpha_s;    // takeoff angle, rad from horizontal
  double v_s;        // CoM takeoff speed
  double v_g;        // CoM landing speed (exact, unbinned)
  double v_g_in;     // binned arrival speed at the takeoff cell
  double e_inject;   // propeller energy this hop, J
  double apex_drop;  // apex-to-landing fall, m
  double X;          // horizontal distance
  double Z;          // elevation change
  double hop_radius; // disk radius available at departure
  // The takeoff the robot flies. The reference search's leg launches along the
  // arc, so there alpha_leg = alpha_s and v_leg = v_s (filled after the search).
  double heading = 0.0;    // takeoff heading, rad (world, atan2(dy, dx))
  double alpha_leg = 0.0;  // leg launch angle, rad from horizontal
  double v_leg = 0.0;      // leg launch speed
  double v_h = 0.0;        // horizontal speed of the arc
  double beta = 0.0;       // descent angle at the landing, rad below horizontal
};

class HoppingAStarPlanner
{
public:
  HoppingAStarPlanner(
    const Map2D5 & map, std::pair<double, double> start,
    std::pair<double, double> goal, const PlannerParams & params);

  // Runs A*: world (x, y) waypoints (cell centres, start to goal), or nullopt; path_hops() has one
  // entry per edge. Read the takeoff angle from path_hops(), never re-derive it from the
  // endpoints: it depends on the whole path leading up to the hop.
  std::optional<std::vector<std::pair<double, double>>> plan();

  const std::vector<Hop> & path_hops() const {return path_hops_;}
  // The stances along the path, from its exact headings and descent angles:
  // [0] the start (a vertical arrival) into hop 0, [i] hop i-1's landing into
  // hop i, and [n] the stop at the goal. Computed in both modes.
  const std::vector<Stance> & path_stances() const {return path_stances_;}
  long n_expansions() const {return n_expansions_;}
  long n_edge_checks() const {return n_edge_checks_;}
  long n_edges_accepted() const {return n_edges_accepted_;}
  // momentum_aware: hops dropped for their landing tilt, and for their push
  long n_tilt_rejects() const {return n_tilt_rejects_;}
  long n_push_rejects() const {return n_push_rejects_;}
  // momentum_aware: the path's re-check with exact arrival directions failed (plan() -> nullopt)
  bool recheck_failed() const {return recheck_failed_;}
  double v_g_initial() const {return v_g_initial_;}
  // The map's standable mask and inflated field, as the search uses them
  const std::vector<uint8_t> & standable() const {return standable_;}
  const std::vector<double> & inflated() const {return inflated_;}

  // Hops the search would take from the start (validate_params' probe).
  size_t first_hop_count();

private:
  struct Neighbor
  {
    uint64_t state;
    double edge_cost;
    Hop hop;
  };

  int speed_bin_index(double v_g) const;
  uint64_t make_state(int row, int col, int bin) const;
  // A state's (row, col); a cell's key in states; a cell's index in the per-cell vectors
  std::pair<int, int> cell_of(uint64_t state) const;
  uint64_t cell_key(int row, int col) const;
  size_t idx(int row, int col) const;

  double heuristic(int row, int col) const;
  // clearance_start_exempt if the takeoff cell lies inside the inflation, else 0
  double start_exempt(int row, int col, double z) const;
  // Every landing cell the hop lattice reaches from (row, col), in the
  // reference order: the scanline disk, then the goal snap.
  template<typename Visit>
  void for_each_target(int row, int col, double hop_radius, Visit && visit) const;
  void generate_hop_neighbors(uint64_t state, std::vector<Neighbor> & out);
  std::optional<Hop> validate_hop(
    int cur_row, int cur_col, double current_z, int nb_row, int nb_col,
    double v_g_in, double hop_radius);
  // bin: the successor's speed bin
  double edge_cost(const Hop & hop, int bin) const;

  // momentum_aware search
  std::optional<std::vector<std::pair<double, double>>> plan_momentum();
  // arrival: the hop that reached state, or nullptr for the start
  void momentum_neighbors(uint64_t state, const Hop * arrival, std::vector<Neighbor> & out);
  // An expansion's takeoff cell, and what every hop from it shares
  struct Takeoff
  {
    int row, col;
    double x, y, z;  // cell centre and ground
    double exempt;   // start_exempt(row, col, z)
    double v_leg;    // sqrt(eta) v_g_in
  };
  // A landing the momentum search accepts: its alpha interval, and the hop's geometry
  struct Landing
  {
    Interval alpha;
    double x, y, X, Z, heading;
  };
  std::optional<Landing> momentum_interval(const Takeoff & t, int nb_row, int nb_col);
  Vec3 arrival_velocity(const Hop * arrival, double v_g_in) const;
  std::vector<std::pair<double, double>> reconstruct(
    uint64_t state,
    const std::unordered_map<uint64_t, std::pair<uint64_t, Hop>> & came_from);
  // Fill the reference search's takeoff fields and path_stances_.
  void annotate_path(const std::vector<std::pair<double, double>> & path);

  const Map2D5 & map_;
  PlannerParams p_;
  double v_g_initial_;
  std::pair<int, int> start_cell_, goal_cell_;
  double goal_x_, goal_y_;  // the goal cell's centre

  // Precomputed once per planner, like the Python constructor.
  std::vector<uint8_t> standable_;
  std::vector<Normal> normals_;
  std::vector<double> inflated_;
  // for_each_target's visited cells: those stamped with the current epoch
  mutable std::vector<uint32_t> visit_;
  mutable uint32_t epoch_ = 0;

  std::vector<Hop> path_hops_;
  std::vector<Stance> path_stances_;
  long n_expansions_ = 0;
  long n_edge_checks_ = 0;
  long n_edges_accepted_ = 0;
  long n_tilt_rejects_ = 0;
  long n_push_rejects_ = 0;
  bool recheck_failed_ = false;
};

}  // namespace ballistic
