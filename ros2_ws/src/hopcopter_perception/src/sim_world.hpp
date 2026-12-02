// The world mapper_check and replan_loop_check scan with a simulated Mid-360: each
// scenario's known terrain (elevation_map_publisher's scenarios.hpp) inside its map,
// ground elsewhere, and a 1.2 m arena wall 2 m outside the map. No ROS.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "elevation_map_publisher/scenarios.hpp"

namespace sim
{
constexpr double kDeg = M_PI / 180.0;
constexpr double kG = 9.55;          // the idle fall's g'
constexpr double kLeg = 0.366;       // CoM height at touchdown
constexpr double kMast = 0.4;        // sensor above the base
constexpr double kTallCap = 3.0;     // an "infinitely tall" column in the Gazebo worlds

// The world the synthetic LiDAR sees: the scenario's terrain inside its map,
// ground elsewhere, and a 1.2 m arena wall 2 m outside the map. Rastered at
// 1 cm for speed.
class World
{
public:
  explicit World(const std::string & sc)
  {
    const auto & s = elevation_map_publisher::scenarios().at(sc);
    x0_ = s.origin_x - 2.0;
    y0_ = s.origin_y - 2.0;
    nx_ = static_cast<int>(std::lround((s.size_x + 4.0) / res_));
    ny_ = static_cast<int>(std::lround((s.size_y + 4.0) / res_));
    z_.resize(static_cast<size_t>(nx_) * ny_);
    for (int j = 0; j < ny_; ++j) {
      for (int i = 0; i < nx_; ++i) {
        const double x = x0_ + (i + 0.5) * res_, y = y0_ + (j + 0.5) * res_;
        double z = 0.0;
        if (x >= s.origin_x && x < s.origin_x + s.size_x && y >= s.origin_y &&
          y < s.origin_y + s.size_y)
        {
          z = std::min(elevation_map_publisher::world_z(sc, x, y), kTallCap);
        }
        if (i == 0 || j == 0 || i == nx_ - 1 || j == ny_ - 1) {
          z = 1.2;
        }
        z_[static_cast<size_t>(j) * nx_ + i] = static_cast<float>(z);
      }
    }
  }

  double z(double x, double y) const
  {
    const int i = std::clamp(static_cast<int>((x - x0_) / res_), 0, nx_ - 1);
    const int j = std::clamp(static_cast<int>((y - y0_) / res_), 0, ny_ - 1);
    return z_[static_cast<size_t>(j) * nx_ + i];
  }

  // First hit of the ray o + t u (unit u) within max_range, or false. The raster
  // is 1 cm, so a ray can still graze past a corner by under a centimetre.
  bool cast(const Eigen::Vector3d & o, const Eigen::Vector3d & u, double max_range, double & t_hit) const
  {
    const double step = 0.01;  // small enough not to tunnel through a pole's corner
    double t_prev = 0.0;
    for (double t = step; t <= max_range; t += step) {
      const Eigen::Vector3d p = o + t * u;
      if (p.z() <= z(p.x(), p.y())) {
        double lo = t_prev, hi = t;  // bisect the crossing
        for (int k = 0; k < 6; ++k) {
          const double mid = 0.5 * (lo + hi);
          const Eigen::Vector3d q = o + mid * u;
          (q.z() <= z(q.x(), q.y()) ? hi : lo) = mid;
        }
        t_hit = hi;
        return true;
      }
      t_prev = t;
      if (p.z() > kTallCap + 0.5 && u.z() >= 0.0) {
        return false;  // above everything and climbing
      }
    }
    return false;
  }

private:
  double x0_, y0_, res_ = 0.01;
  int nx_, ny_;
  std::vector<float> z_;
};

// The sensor: upside down, so ring elevations -52..+7 deg in the body frame, 512 azimuths.
inline std::vector<Eigen::Vector3d> mid360_directions()
{
  std::vector<Eigen::Vector3d> dirs;
  for (int k = 0; k < 40; ++k) {
    const double el = (-52.0 + 59.0 * k / 39.0) * kDeg;
    for (int j = 0; j < 512; ++j) {
      const double az = -M_PI + 2.0 * M_PI * j / 512.0;
      dirs.emplace_back(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    }
  }
  return dirs;
}
}  // namespace sim
