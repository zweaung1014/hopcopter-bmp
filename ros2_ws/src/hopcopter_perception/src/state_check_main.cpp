// state_check: offline check of hopcopter_state's pieces (no ROS graph; docs/hardware_plan.md).
//
//   ros2 run hopcopter_perception state_check
//
// 1. The LIO + IMU fusion (include/hopcopter_perception/lio_imu_fusion.hpp) on a simulated hopping
//    flight: hops of 0.73 s with 80 ms stances at ~10 g, a tilting and turning body, the
//    Mid-360's IMU at 200 Hz (each sample the mean of 5 ms, noise and a constant bias), and
//    FAST-LIO's poses at 10 Hz with noise, arriving 40 ms late. It runs with and without FAST-LIO's
//    velocity, and with the IMU clipped at 8 g (the touchdowns then read low), and checks the
//    velocity at every apex (what hopcopter decides from) and over the whole flight.
// 2. The Vicon UDP parser (include/hopcopter_perception/vicon_udp.hpp): objects by name and by
//    ItemID, the reference's rotation, a lost object, a malformed packet.
// Exits 1 on a failure.
#include <cmath>
#include <cstdio>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "hopcopter_perception/lio_imu_fusion.hpp"
#include "hopcopter_perception/vicon_udp.hpp"

using hopcopter_perception::FusionParams;
using hopcopter_perception::ImuMeas;
using hopcopter_perception::LioImuFusion;

namespace
{
constexpr double kG = 9.80665;

struct Truth
{
  double t;
  Eigen::Vector3d p, v, f_body, w_body;
  Eigen::Quaterniond q;
  bool apex;  // the fall starts here
  bool lift;  // a stance ends here (liftoff)
};

Eigen::Quaterniond attitude(double t)
{
  const double roll = 0.17 * std::sin(2.0 * M_PI * 0.7 * t);
  const double pitch = 0.12 * std::sin(2.0 * M_PI * 0.45 * t + 1.0);
  const double yaw = 0.3 * t;
  return Eigen::Quaterniond(
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

// 1 kHz truth: 1 s held still, then a drop and hops.
std::vector<Truth> fly(double duration)
{
  const double dt = 0.001, g_fall = 9.55, v_td = 3.5, t_stance = 0.08;
  const double vx_targets[] = {0.8, 1.2, 0.5, 1.0, 0.0, 0.9};
  std::vector<Truth> out;
  Eigen::Vector3d p(0.0, 0.0, 1.0), v = Eigen::Vector3d::Zero();
  double stance_end = -1.0;
  Eigen::Vector3d a_stance = Eigen::Vector3d::Zero();
  int hop = 0;
  bool rising = false;
  for (double t = 0.0; t < duration; t += dt) {
    Eigen::Vector3d a = Eigen::Vector3d::Zero();
    bool apex = false, lift = false;
    if (t >= 1.0) {
      if (t < stance_end) {
        a = a_stance;
        lift = t + dt >= stance_end;
      } else {
        if (v.z() <= -v_td) {  // touchdown: a stance that sends it back up at the next speed
          const double vx = vx_targets[hop++ % 6];
          a_stance = Eigen::Vector3d((vx - v.x()) / t_stance, -v.y() / t_stance,
              2.0 * v_td / t_stance);
          stance_end = t + t_stance;
          a = a_stance;
          rising = true;
        } else {
          a = Eigen::Vector3d(0.0, 0.0, -g_fall);
          if (rising && v.z() <= 0.0) {
            apex = true;
            rising = false;
          }
        }
      }
    }
    const Eigen::Quaterniond q = attitude(t);
    const Eigen::Quaterniond q2 = attitude(t + dt);
    Truth s;
    s.t = t;
    s.p = p;
    s.v = v;
    s.q = q;
    s.f_body = q.conjugate() * (a + Eigen::Vector3d(0.0, 0.0, kG));
    s.w_body = hopcopter_perception::log_q(q.conjugate() * q2) / dt;
    s.apex = apex;
    s.lift = lift;
    out.push_back(s);
    p += v * dt + 0.5 * a * dt * dt;
    v += a * dt;
  }
  return out;
}

struct Result
{
  double v_rms = 0.0, v_max = 0.0, p_rms = 0.0, apex_v_max = 0.0, climb_v_max = 0.0;
  int apexes = 0, climbs = 0, dropped = 0;
};

// The push is cut off about this long after liftoff: the velocity there sets the apex
constexpr double kClimbCheck = 0.15;

Result run(const std::vector<Truth> & truth, bool use_velocity, double clip_g, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  const auto noise3 = [&](double s) {return Eigen::Vector3d(n01(rng), n01(rng), n01(rng)) * s;};
  const Eigen::Vector3d b_a(0.05, -0.03, 0.08), b_g(0.002, -0.001, 0.0015);
  FusionParams fp;
  fp.clip_acc = clip_g * kG;
  LioImuFusion f(fp);
  Result r;
  double sv = 0.0, sp = 0.0;
  int n = 0;
  struct Pose {double t, arrive; Eigen::Vector3d p, v; Eigen::Quaterniond q;};
  std::vector<Pose> poses;
  for (const auto & s : truth) {
    const double k = std::round(s.t / 0.1);
    if (std::abs(s.t - 0.1 * k) < 1e-6 && s.t > 0.05) {
      const Eigen::Quaterniond dq = hopcopter_perception::exp_q(noise3(0.2 * M_PI / 180.0));
      poses.push_back({s.t, s.t + 0.04, s.p + noise3(0.005), s.v + noise3(0.03), (dq * s.q).normalized()});
    }
  }
  size_t next_pose = 0;
  bool apex_pending = false;
  std::vector<double> climb_checks;  // liftoff + kClimbCheck
  // 200 Hz samples, each the mean of the five 1 kHz truths before it
  for (size_t i = 5; i < truth.size(); i += 5) {
    const double t = truth[i].t;
    while (next_pose < poses.size() && poses[next_pose].arrive <= t) {
      const auto & m = poses[next_pose++];
      std::optional<Eigen::Vector3d> v;
      if (use_velocity) {
        v = m.v;
      }
      r.dropped += !f.add_pose(m.t, m.p, m.q, v);
    }
    ImuMeas s;
    s.t = t;
    for (size_t j = i - 4; j <= i; ++j) {
      s.acc += truth[j].f_body / 5.0;
      s.gyro += truth[j].w_body / 5.0;
      apex_pending = apex_pending || truth[j].apex;
      if (truth[j].lift) {
        climb_checks.push_back(truth[j].t + kClimbCheck);
      }
    }
    s.acc += b_a + noise3(0.03);
    s.gyro += b_g + noise3(0.002);
    if (clip_g > 0.0) {
      s.acc = s.acc.cwiseMax(-clip_g * kG).cwiseMin(clip_g * kG);
    }
    f.add_imu(s);
    if (!f.initialized() || t < 2.0) {
      apex_pending = false;
      continue;
    }
    const auto & x = f.state();
    const double ev = (x.v - truth[i].v).norm(), ep = (x.p - truth[i].p).norm();
    sv += ev * ev;
    sp += ep * ep;
    ++n;
    r.v_max = std::max(r.v_max, ev);
    if (apex_pending) {
      r.apex_v_max = std::max(r.apex_v_max, ev);
      ++r.apexes;
      apex_pending = false;
    }
    if (!climb_checks.empty() && t >= climb_checks.front()) {
      r.climb_v_max = std::max(r.climb_v_max, ev);
      ++r.climbs;
      climb_checks.erase(climb_checks.begin());
    }
  }
  r.v_rms = std::sqrt(sv / n);
  r.p_rms = std::sqrt(sp / n);
  return r;
}

int failures = 0;
void check(bool ok, const std::string & what)
{
  std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what.c_str());
  failures += !ok;
}

void check_fusion()
{
  std::printf("LIO + IMU fusion on a simulated hopping flight (30 s, ~38 hops):\n");
  const auto truth = fly(31.0);
  // Limits: the velocity at the apexes (the touchdown prediction and the steering) and 0.15 s
  // after liftoff (the push cutoff); with a clipping IMU the stance's velocity is wrong until the
  // first pose after it, so only the apexes and the climbs are checked there
  struct Case {const char * name; bool vel; double clip; double v_rms, apex_v, climb_v;};
  const Case cases[] = {
    {"poses only, IMU unclipped       ", false, 0.0, 0.08, 0.05, 0.10},
    {"poses + velocity, IMU unclipped ", true, 0.0, 0.08, 0.05, 0.10},
    {"poses only, IMU clipped at 8 g  ", false, 8.0, 1e9, 0.10, 0.25},
    {"poses + velocity, clipped at 8 g", true, 8.0, 1e9, 0.10, 0.25},
  };
  for (const auto & c : cases) {
    const Result r = run(truth, c.vel, c.clip, 1);
    char line[320];
    std::snprintf(line, sizeof(line),
      "%s velocity RMS %.3f m/s (max %.3f); at %d apexes max %.3f; 0.15 s after %d liftoffs "
      "max %.3f; position RMS %.4f m", c.name, r.v_rms, r.v_max, r.apexes, r.apex_v_max,
      r.climbs, r.climb_v_max, r.p_rms);
    check(r.v_rms <= c.v_rms && r.apex_v_max <= c.apex_v && r.climb_v_max <= c.climb_v &&
      r.p_rms <= 0.05 && r.apexes >= 30 && r.climbs >= 30 && r.dropped == 0, line);
  }
  // A pose older than the history is dropped, not applied
  LioImuFusion f;
  f.add_pose(0.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
  for (int i = 1; i <= 400; ++i) {
    f.add_imu({i * 0.005, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, kG)});
  }
  check(!f.add_pose(0.5, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()),
    "a pose older than the IMU history is dropped");
  check(f.add_pose(1.99, Eigen::Vector3d(0.01, 0.0, 0.0), Eigen::Quaterniond::Identity()) &&
    std::abs(f.state().v.norm()) < 1.0 && f.state().p.x() > 0.0, "a late pose is applied and replayed");
}

void check_vicon()
{
  using hopcopter_perception::encode_vicon;
  using hopcopter_perception::find_vicon;
  using hopcopter_perception::parse_vicon;
  std::printf("Vicon UDP object stream:\n");
  const auto pkt = encode_vicon(1234, {
    {"Other", 0, Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Vector3d(0.1, 0.0, 0.0)},
    {"Hopcopter", 1, Eigen::Vector3d(0.5, -0.25, 0.75), Eigen::Vector3d(0.2, -0.3, 1.1)},
    {"Lost", 2, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}});
  const auto objs = parse_vicon(pkt.data(), pkt.size());
  check(objs.size() == 3 && objs[1].frame == 1234, "three objects, frame 1234");
  const auto h = find_vicon(objs, "Hopcopter", 0);
  check(h && h->id == 1 && (h->p - Eigen::Vector3d(0.5, -0.25, 0.75)).norm() < 1e-9 && h->tracked,
    "by name: position in metres");
  check(find_vicon(objs, "", 1) && find_vicon(objs, "", 1)->name == "Hopcopter", "by ItemID");
  // The reference's conversion (DataProcessorViCON.process_data)
  const double rx = 0.2, ry = -0.3, rz = 1.1;
  const double cx = std::cos(rx / 2), sx = std::sin(rx / 2), cy = std::cos(ry / 2);
  const double sy = std::sin(ry / 2), cz = std::cos(rz / 2), sz = std::sin(rz / 2);
  const Eigen::Quaterniond ref(cx * cy * cz - sx * sy * sz, sx * cy * cz + cx * sy * sz,
    cx * sy * cz - sx * cy * sz, cx * cy * sz + sx * sy * cz);
  check(h && h->q.angularDistance(ref) < 1e-9, "rotation as the reference converted it");
  const auto lost = find_vicon(objs, "Lost", 0);
  check(lost && !lost->tracked, "an all-zero object is lost");
  check(parse_vicon(pkt.data(), pkt.size() - 10).empty(), "a truncated packet is rejected");
  check(!find_vicon(objs, "Nobody", 0), "a missing name is not found");
}
}  // namespace

int main()
{
  check_fusion();
  check_vicon();
  std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
