#include "ballistic_motion_planner/ballistic_physics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ballistic
{

namespace
{
// 3D Coulomb friction cone reduced to an in-plane wedge (gamma, delta), in the hop plane at heading
// theta (cos_t, sin_t); cos_cone = cos(atan(mu)). nullopt when the plane meets the cone only at its
// apex (no jump possible).
std::optional<Interval> inplane_friction_cone(
  const Normal & n, double cos_t, double sin_t, double cos_cone)
{
  const double n_xt = n.x * cos_t + n.y * sin_t;
  const double n_z = n.z;

  const double A = std::hypot(n_xt, n_z);
  if (A < 1e-12) {
    return std::nullopt;  // normal perpendicular to the hop plane
  }
  const double c = cos_cone / A;
  if (c > 1.0) {
    return std::nullopt;  // degenerate: plane meets the cone only at the apex
  }
  return Interval{std::atan2(n_z, n_xt),
    std::acos(std::min(1.0, std::max(-1.0, c)))};
}
}  // namespace

std::optional<Interval> speed_tan_interval(double X, double Z, double W, double g)
{
  if (W <= 0.0) {
    return std::nullopt;
  }
  const double D = W * W - g * g * X * X - 2.0 * g * Z * W;
  if (D < 0.0) {
    return std::nullopt;
  }
  const double s = std::sqrt(D);
  return Interval{(W - s) / (g * X), (W + s) / (g * X)};
}

namespace
{
// Landing friction cone mapped back through the arc to an alpha_s interval.
// NOTE the +2Z/X sign (a docs transcription has it negative — erratum).
std::optional<Interval> landing_cone_alpha_s(
  double X, double Z, double gamma_g, double delta_g)
{
  const double gamma_r = gamma_g - M_PI;  // reversed cone axis; in (-pi, 0)

  const double lo_g = std::max(gamma_r - delta_g, -0.5 * M_PI + kAlphaEps);
  const double hi_g = std::min(gamma_r + delta_g, std::atan2(Z, X));
  if (lo_g >= hi_g) {
    return std::nullopt;
  }
  const double k = 2.0 * Z / X;  // POSITIVE sign — see header note
  return Interval{std::atan(k - std::tan(hi_g)), std::atan(k - std::tan(lo_g))};
}

// Lower bound on tan(alpha_s) so the CoM drops >= h_min from apex to landing.
// nullopt when degenerate (X ~ 0) or vacuous (h_min + Z < 0).
std::optional<double> min_apex_tan(double X, double Z, double h_min)
{
  if (X < 1e-9) {
    return std::nullopt;
  }
  const double w = h_min + Z;
  if (w < 0.0) {
    return std::nullopt;  // the terrain drop alone already exceeds h_min
  }
  return 2.0 * (Z + h_min + std::sqrt(h_min * w)) / X;
}
}  // namespace

double min_energy_tan(double X, double Z)
{
  return (Z + std::hypot(Z, X)) / X;
}

double xdot_tan(double X, double Z, double tan_alpha, double g)
{
  const double denom = 2.0 * (X * tan_alpha - Z);
  return std::sqrt(g * X * X / denom);
}

double xdot(double X, double Z, double alpha_s, double g)
{
  return xdot_tan(X, Z, std::tan(alpha_s), g);
}

double takeoff_speed(double X, double Z, double alpha_s, double g)
{
  return xdot(X, Z, alpha_s, g) / std::cos(alpha_s);
}

double landing_speed(double v_s, double Z, double g)
{
  return std::sqrt(std::max(0.0, v_s * v_s - 2.0 * g * Z));
}

double injection_energy(double v_s, double v_s_min, double mass)
{
  return 0.5 * mass * std::max(0.0, v_s * v_s - v_s_min * v_s_min);
}

double max_hop_radius(
  double v_g_in, double eta, double e_inject_max, double mass, double g, double V_max)
{
  const double v_s_min = std::sqrt(eta) * v_g_in;
  const double v_s_max = std::sqrt(std::min(
      v_s_min * v_s_min + 2.0 * e_inject_max / mass, V_max * V_max));
  return v_s_max * v_s_max / g;
}

namespace
{
// The gates both intervals share, in Python's order: (E1) energy floor and (E2) injection ceiling
// (W_lo = v_s_min^2), (E3) min apex and (4) landing speed. (lo, hi), or nullopt.
std::optional<Interval> energy_alpha_bounds(
  double X, double Z, double V_max, double g, double W_lo, double e_inject_max, double mass,
  double min_apex, double V_g_max)
{
  // (E1) energy floor and (E2) injection ceiling.
  const double W_hi = std::min(W_lo + 2.0 * e_inject_max / mass, V_max * V_max);

  const auto iv_hi = speed_tan_interval(X, Z, W_hi, g);
  if (!iv_hi) {
    return std::nullopt;  // unreachable even at full thrust
  }
  const auto iv_lo = speed_tan_interval(X, Z, W_lo, g);
  // Upper branch of the floor when v_s_min can reach the target; else the
  // binding lower bound is the ceiling interval's own lower root.
  double alpha_lo = std::atan(iv_lo ? iv_lo->second : iv_hi->first);
  double alpha_hi = std::atan(iv_hi->second);

  // (E3) minimum apex-to-landing drop — max against the energy floor.
  const auto T_apex = min_apex_tan(X, Z, min_apex);
  if (T_apex) {
    alpha_lo = std::max(alpha_lo, std::atan(*T_apex));
  }

  // (4) landing speed v_g <= V_g_max.
  const auto tan_iv = speed_tan_interval(X, Z, V_g_max * V_g_max + 2.0 * g * Z, g);
  if (!tan_iv) {
    return std::nullopt;
  }
  alpha_lo = std::max(alpha_lo, std::atan(tan_iv->first));
  alpha_hi = std::min(alpha_hi, std::atan(tan_iv->second));
  return Interval{alpha_lo, alpha_hi};
}

// (2) landing non-sliding, the landing cone mapped back through the parabola; then the interval
// (lo, hi) shrunk by kAlphaEps, or nullopt.
std::optional<Interval> landing_cone_and_shrink(
  double X, double Z, const Normal & n_g, double cos_t, double sin_t, double cos_cone,
  double alpha_lo, double alpha_hi)
{
  const auto cone_g = inplane_friction_cone(n_g, cos_t, sin_t, cos_cone);
  if (!cone_g) {
    return std::nullopt;
  }
  const auto land_iv = landing_cone_alpha_s(X, Z, cone_g->first, cone_g->second);
  if (!land_iv) {
    return std::nullopt;
  }
  alpha_lo = std::max(alpha_lo, land_iv->first);
  alpha_hi = std::min(alpha_hi, land_iv->second);

  const double alpha_min = alpha_lo + kAlphaEps;
  const double alpha_max = alpha_hi - kAlphaEps;
  if (alpha_min >= alpha_max) {
    return std::nullopt;
  }
  return Interval{alpha_min, alpha_max};
}
}  // namespace

std::optional<Interval> feasible_alpha_interval(
  double X, double Z, double V_max, double g,
  double mu,
  const Normal & n_s, const Normal & n_g,
  double theta,
  double v_s_min, double e_inject_max, double mass,
  double min_apex, double V_g_max)
{
  if (X < 1e-9) {
    return std::nullopt;  // degenerate horizontal displacement
  }
  const auto e = energy_alpha_bounds(
    X, Z, V_max, g, v_s_min * v_s_min, e_inject_max, mass, min_apex, V_g_max);
  if (!e) {
    return std::nullopt;
  }
  double alpha_lo = e->first;
  double alpha_hi = e->second;

  // (1) takeoff non-sliding.
  const double cos_t = std::cos(theta), sin_t = std::sin(theta);
  const double cos_cone = std::cos(std::atan(mu));
  const auto cone_s = inplane_friction_cone(n_s, cos_t, sin_t, cos_cone);
  if (!cone_s) {
    return std::nullopt;
  }
  alpha_lo = std::max(alpha_lo, cone_s->first - cone_s->second);
  alpha_hi = std::min(alpha_hi, cone_s->first + cone_s->second);
  return landing_cone_and_shrink(X, Z, n_g, cos_t, sin_t, cos_cone, alpha_lo, alpha_hi);
}

std::optional<Interval> feasible_alpha_interval_vertical_push(
  double X, double Z, double V_max, double g,
  double mu,
  const Normal & n_s, const Normal & n_g,
  double theta,
  double v_s_min, double e_inject_max, double mass,
  double min_apex, double V_g_max, double alpha_leg_min)
{
  if (X < 1e-9 || v_s_min <= 0.0) {
    return std::nullopt;  // degenerate, or no leg speed to hop with
  }
  const double W_lo = v_s_min * v_s_min;
  const auto e = energy_alpha_bounds(X, Z, V_max, g, W_lo, e_inject_max, mass, min_apex, V_g_max);
  if (!e) {
    return std::nullopt;
  }
  double alpha_lo = e->first;
  double alpha_hi = e->second;

  // (1) takeoff non-sliding, on the leg angle: a floor (and a ceiling) on tan(alpha).
  const double cos_t = std::cos(theta), sin_t = std::sin(theta);
  const double cos_cone = std::cos(std::atan(mu));
  const auto cone_s = inplane_friction_cone(n_s, cos_t, sin_t, cos_cone);
  if (!cone_s) {
    return std::nullopt;
  }
  const double lo_leg = std::max({cone_s->first - cone_s->second, alpha_leg_min, 0.0});
  const double hi_leg = std::min(cone_s->first + cone_s->second, 0.5 * M_PI);
  if (lo_leg >= hi_leg) {
    return std::nullopt;
  }
  const double c_lo = std::cos(lo_leg);
  alpha_lo = std::max(alpha_lo, std::atan(Z / X + g * X / (2.0 * W_lo * c_lo * c_lo)));
  const double c_hi = std::cos(hi_leg);
  if (c_hi > 1e-9) {
    alpha_hi = std::min(alpha_hi, std::atan(Z / X + g * X / (2.0 * W_lo * c_hi * c_hi)));
  }
  // (2) landing non-sliding: the same arc, so unchanged.
  return landing_cone_and_shrink(X, Z, n_g, cos_t, sin_t, cos_cone, alpha_lo, alpha_hi);
}

double push_capacity(double v_z0, const PushModel & push, double g)
{
  if (v_z0 <= 0.0) {
    return 0.0;
  }
  const double decel = g - push.accel;  // net, while pushing
  double t = push.t_max + push.t_offset;
  if (decel > 0.0) {
    t = std::min(t, v_z0 / decel);  // it cannot push past the apex
  }
  // the push's extra acceleration over the idle coast, times the height it is applied over
  return (push.accel - (g - push.g_coast)) * (v_z0 * t - 0.5 * decel * t * t);
}

Vec3 reversed_unit(const Vec3 & v)
{
  const double n = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  return {-v.x / n, -v.y / n, -v.z / n};
}

Stance stance_unit(const Vec3 & a, const Vec3 & d_out, double k2)
{
  const Vec3 c{
    a.y * d_out.z - a.z * d_out.y,
    a.z * d_out.x - a.x * d_out.z,
    a.x * d_out.y - a.y * d_out.x};
  const double s = std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z);  // sin(theta_v)
  const double theta_v = std::atan2(s, a.x * d_out.x + a.y * d_out.y + a.z * d_out.z);
  Stance out;
  if (s < 1e-9) {
    out.axis = a;  // takeoff straight back up the arrival: nothing to turn
  } else {
    // a rotated toward d_out by theta_v / k2, in the plane of the two
    const double theta_l = theta_v / k2;
    const double wa = std::sin(theta_v - theta_l) / s;
    const double wb = std::sin(theta_l) / s;
    out.axis = {wa * a.x + wb * d_out.x, wa * a.y + wb * d_out.y, wa * a.z + wb * d_out.z};
  }
  out.tilt = std::acos(std::min(1.0, std::max(-1.0, out.axis.z)));
  return out;
}

Stance stance(const Vec3 & v_in, const Vec3 & d_out, double k2)
{
  return stance_unit(reversed_unit(v_in), d_out, k2);
}

namespace
{
// A cell's own terrain for the clearance test: OBSTACLE is infinitely tall.
double terrain(const Map2D5 & map, int r, int c)
{
  const double z = map.at(r, c);
  return z == Map2D5::OBSTACLE ? std::numeric_limits<double>::infinity() : z;
}

// The hop centreline: its direction (dx, dy), length X and sample count n
struct Centreline
{
  double dx, dy, X;
  int n;
};

std::optional<Centreline> centreline(
  double x_s, double y_s, double x_g, double y_g, const Map2D5 & map, double max_step)
{
  const double dx = x_g - x_s;
  const double dy = y_g - y_s;
  const double X = std::hypot(dx, dy);
  if (X < 1e-9) {
    return std::nullopt;
  }
  const double step = std::min(max_step, map.resolution() / 3.0);
  const int n = std::max(3, static_cast<int>(std::ceil(X / step)) + 1);
  return Centreline{dx, dy, X, n};
}

// Walk the centreline from (x_s, y_s): visit(i, u, field, active) for each sample, the field read
// at the nearest cell (the bare terrain within start_exempt of the start); active where it is more
// than active_tol above t_max, both endpoints excluded. False when the centreline leaves the map.
// arc_samples and clearance_floor_alpha share it, so the node's re-check matches the search.
template<typename Visit>
bool walk_centreline(
  const Centreline & cl, double x_s, double y_s, double t_max, const Map2D5 & map,
  const std::vector<double> & inflated, double active_tol, double start_exempt, Visit && visit)
{
  const double res = map.resolution();
  const double X = cl.X;
  const int n = cl.n;
  for (int i = 0; i < n; ++i) {
    const double u = X * i / (n - 1);  // linspace(0, X, n)
    const double cx = x_s + u * (cl.dx / X);
    const double cy = y_s + u * (cl.dy / X);
    if (!map.is_within_bounds(cx, cy)) {
      return false;  // centreline leaves the map
    }
    // Nearest cell: truncate then clamp (Python's int64 cast)
    int ci = static_cast<int>(std::trunc((cx - map.origin_x()) / res));
    int ri = static_cast<int>(std::trunc((cy - map.origin_y()) / res));
    ci = std::max(0, std::min(ci, map.cols() - 1));
    ri = std::max(0, std::min(ri, map.rows() - 1));
    const double field = u <= start_exempt ? terrain(map, ri, ci) :
      inflated[static_cast<size_t>(ri) * map.cols() + ci];
    // Only terrain above BOTH endpoints can reject the hop.
    visit(i, u, field, i != 0 && i != n - 1 && field > t_max + active_tol);
  }
  return true;
}
}  // namespace

std::optional<ArcSamples> arc_samples(
  double x_s, double y_s, double t_s,
  double x_g, double y_g, double t_g,
  const Map2D5 & map, const std::vector<double> & inflated, double max_step,
  double active_tol, double start_exempt)
{
  const auto cl = centreline(x_s, y_s, x_g, y_g, map, max_step);
  if (!cl) {
    return std::nullopt;
  }
  ArcSamples out;
  out.X = cl->X;
  out.u.resize(cl->n);
  out.field.resize(cl->n);
  out.active.assign(cl->n, 0);
  const bool on_map = walk_centreline(*cl, x_s, y_s, std::max(t_s, t_g), map, inflated, active_tol,
    start_exempt, [&](int i, double u, double field, bool active) {
      out.u[i] = u;
      out.field[i] = field;
      if (active) {out.active[i] = 1;}
    });
  if (!on_map) {
    return std::nullopt;
  }
  return out;
}

std::optional<double> clearance_floor_alpha(
  double x_s, double y_s, double t_s,
  double x_g, double y_g, double t_g,
  const Map2D5 & map, const std::vector<double> & inflated,
  double gate, double max_step, double active_tol, double start_exempt)
{
  // arc_samples' walk without storing the samples: this runs for every candidate edge
  const auto cl = centreline(x_s, y_s, x_g, y_g, map, max_step);
  if (!cl) {
    return std::nullopt;
  }
  const double X = cl->X;
  const double Z = t_g - t_s;
  bool any_active = false;
  double max_T = -std::numeric_limits<double>::infinity();
  const bool on_map = walk_centreline(*cl, x_s, y_s, std::max(t_s, t_g), map, inflated, active_tol,
    start_exempt, [&](int, double u, double field, bool active) {
      if (active) {
        any_active = true;
        const double numer = field + gate - t_s - Z * (u * u) / (X * X);
        const double denom = u * (X - u) / X;
        max_T = std::max(max_T, numer / denom);
      }
    });
  if (!on_map) {
    return std::nullopt;
  }
  if (!any_active) {
    return -std::numeric_limits<double>::infinity();
  }
  return std::atan(max_T);
}

}  // namespace ballistic
