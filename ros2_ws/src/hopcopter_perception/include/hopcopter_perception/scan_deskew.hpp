// Placing a LiDAR scan in the world with an external pose stream (Vicon), point by point
// (vicon_scan_deskew; docs/hardware_instructions.md, "Mapping on Vicon"). Eigen only, no ROS,
// so state_check can test it offline.
//
// A Mid-360 scan spans 100 ms, and a hopping robot moves and turns a lot in that time. Each
// point is therefore placed with the pose at its own time: the base's pose, interpolated
// between the two pose samples around that time (position linearly, attitude by slerp), times
// the mount (base <- LiDAR). This is what FAST-LIO's undistortion does with its own pose; here
// the pose is Vicon's.
//
// The LiDAR's and Vicon's stamps are both the host's receive time (no PTP), each late by its own
// latency: a point at LiDAR time t is looked up at t + time_offset. A scan is placed only when
// the poses cover it with no interval between samples longer than max_gap: across a gap the
// interpolation would guess the motion.
#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

namespace hopcopter_perception
{

struct StampedPose
{
  double t;               // [s]
  Eigen::Vector3d p;      // world <- base
  Eigen::Quaterniond q;
};

// The recent poses, oldest first.
class PoseBuffer
{
public:
  explicit PoseBuffer(double keep = 3.0)
  : keep_(keep) {}

  // false: not newer than the last sample (ignored)
  bool add(double t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q)
  {
    if (!s_.empty() && t <= s_.back().t) {
      return false;
    }
    s_.push_back({t, p, q.normalized()});
    while (s_.size() > 2 && s_.front().t < t - keep_) {
      s_.pop_front();
    }
    return true;
  }

  bool empty() const {return s_.empty();}
  size_t size() const {return s_.size();}
  double oldest() const {return s_.front().t;}
  double newest() const {return s_.back().t;}

  // Index of the last sample at or before t (t within [oldest, newest]).
  size_t segment(double t) const
  {
    if (s_.size() < 2) {
      return 0;
    }
    auto it = std::upper_bound(s_.begin(), s_.end(), t,
        [](double v, const StampedPose & s) {return v < s.t;});
    const size_t k = static_cast<size_t>(it - s_.begin());
    return k == 0 ? 0 : std::min(k - 1, s_.size() - 2);
  }

  // The longest interval between consecutive samples from the one at or before t0 to the one at
  // or after t1 (t0 <= t1, both within [oldest, newest]).
  double longest_gap(double t0, double t1) const
  {
    double g = 0.0;
    for (size_t k = segment(t0); k + 1 < s_.size() && s_[k].t < t1; ++k) {
      g = std::max(g, s_[k + 1].t - s_[k].t);
    }
    return g;
  }

  // The pose at t, interpolated (t within [oldest, newest], at least two samples).
  Eigen::Isometry3d at(double t) const
  {
    const size_t k = segment(t);
    const StampedPose & a = s_[k];
    const StampedPose & b = s_[k + 1];
    const double u = std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = a.q.slerp(u, b.q).toRotationMatrix();
    T.translation() = a.p + u * (b.p - a.p);
    return T;
  }

private:
  std::deque<StampedPose> s_;
  double keep_;
};

enum class DeskewStatus
{
  kOk,
  kEmpty,    // no points
  kWait,     // the poses do not reach the scan's end yet
  kTooOld,   // the scan starts before the oldest pose kept
  kGap,      // an interval between poses over the scan is longer than max_gap
};

inline const char * to_string(DeskewStatus s)
{
  switch (s) {
    case DeskewStatus::kOk: return "ok";
    case DeskewStatus::kEmpty: return "no points";
    case DeskewStatus::kWait: return "waiting for poses";
    case DeskewStatus::kTooOld: return "older than the poses kept";
    case DeskewStatus::kGap: return "a gap in the poses";
  }
  return "?";
}

struct DeskewParams
{
  double time_offset = 0.0;  // [s] added to the LiDAR's times to get the pose stream's
  double max_gap = 0.05;     // [s] the longest interval between poses a scan may span
};

struct DeskewResult
{
  DeskewStatus status = DeskewStatus::kEmpty;
  double t0 = 0.0, t1 = 0.0;      // the scan's first and last point, on the pose stream's clock
  double gap = 0.0;               // the longest interval between poses over it
};

// points[k], in the LiDAR's frame, was measured at times[k] (the LiDAR's clock). On kOk, out
// holds them in the world: T(world <- base, at times[k] + time_offset) * T_base_lidar * point.
inline DeskewResult deskew(
  const std::vector<double> & times, const std::vector<Eigen::Vector3d> & points,
  const PoseBuffer & poses, const Eigen::Isometry3d & T_base_lidar, const DeskewParams & p,
  std::vector<Eigen::Vector3d> & out)
{
  DeskewResult r;
  out.clear();
  if (points.empty() || times.size() != points.size()) {
    return r;
  }
  const auto [lo, hi] = std::minmax_element(times.begin(), times.end());
  r.t0 = *lo + p.time_offset;
  r.t1 = *hi + p.time_offset;
  if (poses.size() < 2 || r.t1 > poses.newest()) {
    r.status = DeskewStatus::kWait;
    return r;
  }
  if (r.t0 < poses.oldest()) {
    r.status = DeskewStatus::kTooOld;
    return r;
  }
  r.gap = poses.longest_gap(r.t0, r.t1);
  if (r.gap > p.max_gap) {
    r.status = DeskewStatus::kGap;
    return r;
  }
  out.resize(points.size());
  // Points come in time order: reuse the pose while the time does not change.
  double t_last = std::nan("");
  Eigen::Isometry3d T;
  for (size_t k = 0; k < points.size(); ++k) {
    const double t = times[k] + p.time_offset;
    if (!(t == t_last)) {
      T = poses.at(t) * T_base_lidar;
      t_last = t;
    }
    out[k] = T * points[k];
  }
  r.status = DeskewStatus::kOk;
  return r;
}

}  // namespace hopcopter_perception
