// The robot's state at the IMU's rate from FAST-LIO's poses (docs/hardware_plan.md, "The robot's
// state"). FAST-LIO publishes one pose per scan (10 Hz), 20-50 ms late, and no velocity; the hop
// controller needs position and velocity every 10 ms (the push cutoff, the touchdown prediction).
//
// An error-state Kalman filter on the IMU (no ROS, Eigen only; state_check drives it offline):
//  - the nominal state is the IMU's position p and velocity v in the world and its attitude q
//    (world <- IMU), propagated by every IMU sample (specific force and rate, IMU frame);
//  - the error state is [dp, dv, dtheta], dtheta a world-frame rotation (R = Exp(dtheta) R_hat);
//  - each FAST-LIO pose (and its velocity, from a patched FAST-LIO) corrects the state at its own
//    stamp: the filter keeps the state after every IMU sample of the last `history` seconds,
//    applies the correction there, and integrates the samples since again (buffer and replay).
// IMU biases are not estimated: the poses at 10 Hz bound what a bias does between them, and the
// process noise is sized for the touchdowns' impacts (which can clip the IMU), not the sensor.
#pragma once

#include <cmath>
#include <deque>
#include <optional>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace hopcopter_perception
{

struct ImuMeas
{
  double t = 0.0;                                    // [s]
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();    // [rad/s], IMU frame
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();     // specific force [m/s^2], IMU frame
};

struct NavState
{
  using Cov = Eigen::Matrix<double, 9, 9>;
  double t = 0.0;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();       // IMU position, world
  Eigen::Vector3d v = Eigen::Vector3d::Zero();       // IMU velocity, world
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // world <- IMU
  Cov P = Cov::Identity();                           // [dp, dv, dtheta]
};

struct FusionParams
{
  double gravity = 9.80665;   // [m/s^2], world -z
  double acc_noise = 0.5;     // [m/s^2/sqrt(Hz)] velocity process noise
  double gyro_noise = 0.02;   // [rad/s/sqrt(Hz)] attitude process noise
  double sigma_pos = 0.01;    // [m] a FAST-LIO position
  double sigma_att = 0.5 * M_PI / 180.0;  // [rad] a FAST-LIO attitude
  double sigma_vel = 0.05;    // [m/s] a FAST-LIO velocity (patched FAST-LIO only)
  double init_sigma_vel = 1.0;  // [m/s] the velocity before the first velocity is known
  double history = 0.5;       // [s] of IMU samples kept for late poses
  // An IMU that clips (|a| on any axis at its range) loses the rest of a touchdown's impact: the
  // velocity it integrates is wrong until the next pose. With clip_acc set (the IMU's range
  // [m/s^2], 0 = it does not clip), a clipped sample's velocity noise is clip_noise, so the next
  // pose corrects the velocity in full.
  double clip_acc = 0.0;
  double clip_noise = 30.0;   // [m/s^2/sqrt(Hz)]
};

inline Eigen::Matrix3d skew(const Eigen::Vector3d & w)
{
  Eigen::Matrix3d S;
  S << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
  return S;
}

inline Eigen::Quaterniond exp_q(const Eigen::Vector3d & r)
{
  const double a = r.norm();
  if (a < 1e-12) {
    return Eigen::Quaterniond(1.0, 0.5 * r.x(), 0.5 * r.y(), 0.5 * r.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(a, r / a));
}

inline Eigen::Vector3d log_q(const Eigen::Quaterniond & q_in)
{
  Eigen::Quaterniond q = q_in.normalized();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();
  }
  const double s = q.vec().norm();
  if (s < 1e-12) {
    return 2.0 * q.vec();
  }
  return 2.0 * std::atan2(s, q.w()) * q.vec() / s;
}

class LioImuFusion
{
public:
  explicit LioImuFusion(const FusionParams & p = FusionParams())
  : p_(p) {}

  bool initialized() const {return init_;}
  // The state after the newest IMU sample (valid once initialized()).
  const NavState & state() const {return hist_.empty() ? x0_ : hist_.back().x;}
  // The newest IMU sample (its rate is the body's angular velocity).
  const ImuMeas & last_imu() const {return last_imu_;}
  int replays() const {return n_replays_;}

  // Feed every IMU sample, in time order. Returns true if the state advanced.
  bool add_imu(const ImuMeas & s)
  {
    if (have_imu_ && s.t <= last_imu_.t) {
      return false;  // duplicate or out of order
    }
    last_imu_ = s;
    have_imu_ = true;
    if (!init_) {
      raw_.push_back(s);
      while (!raw_.empty() && raw_.front().t < s.t - p_.history) {
        raw_.pop_front();
      }
      return false;
    }
    NavState x = state();
    propagate(x, s, s.t - x.t);
    hist_.push_back({s, x});
    while (hist_.size() > 2 && hist_[1].x.t < s.t - p_.history) {
      x0_ = hist_.front().x;  // x0_ stays the state just before hist_[0]
      hist_.pop_front();
    }
    // A pose that came before the samples it needs
    while (!pending_.empty() && pending_.front().t <= s.t) {
      const Pose m = pending_.front();
      pending_.pop_front();
      apply(m);
    }
    return true;
  }

  // A FAST-LIO pose of the IMU (world <- IMU) at time t, and its world velocity if known.
  // Returns false if it is older than the history (dropped).
  bool add_pose(
    double t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q,
    const std::optional<Eigen::Vector3d> & v = std::nullopt)
  {
    const Pose m{t, p, q.normalized(), v};
    if (!init_) {
      initialize(m);
      return true;
    }
    if (t > state().t) {
      pending_.push_back(m);  // the IMU has not reached it yet
      return true;
    }
    return apply(m);
  }

  void reset()
  {
    init_ = false;
    hist_.clear();
    raw_.clear();
    pending_.clear();
  }

  void propagate(NavState & x, const ImuMeas & s, double dt) const
  {
    if (dt <= 0.0) {
      return;
    }
    const Eigen::Matrix3d R = x.q.toRotationMatrix();
    const Eigen::Vector3d f = R * s.acc;
    const Eigen::Vector3d a = f - Eigen::Vector3d(0.0, 0.0, p_.gravity);
    x.p += x.v * dt + 0.5 * a * dt * dt;
    x.v += a * dt;
    x.q = (x.q * exp_q(s.gyro * dt)).normalized();
    Eigen::Matrix<double, 9, 9> F = Eigen::Matrix<double, 9, 9>::Identity();
    F.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt;
    F.block<3, 3>(3, 6) = -skew(f) * dt;
    x.P = F * x.P * F.transpose();
    const bool clipped = p_.clip_acc > 0.0 && s.acc.cwiseAbs().maxCoeff() >= 0.98 * p_.clip_acc;
    const double qa = clipped ? p_.clip_noise : p_.acc_noise;
    x.P.block<3, 3>(3, 3) += Eigen::Matrix3d::Identity() * qa * qa * dt;
    x.P.block<3, 3>(6, 6) += Eigen::Matrix3d::Identity() * p_.gyro_noise * p_.gyro_noise * dt;
    x.t += dt;
  }

private:
  struct Pose
  {
    double t;
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
    std::optional<Eigen::Vector3d> v;
  };
  struct Entry
  {
    ImuMeas s;   // the sample that ended this step
    NavState x;  // the state after it
  };

  void initialize(const Pose & m)
  {
    NavState x;
    x.t = m.t;
    x.p = m.p;
    x.q = m.q;
    x.v = m.v.value_or(Eigen::Vector3d::Zero());
    x.P.setZero();
    x.P.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * p_.sigma_pos * p_.sigma_pos;
    const double sv = m.v ? p_.sigma_vel : p_.init_sigma_vel;
    x.P.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * sv * sv;
    x.P.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity() * p_.sigma_att * p_.sigma_att;
    x0_ = x;
    hist_.clear();
    init_ = true;
    // The samples that came after the pose
    for (const auto & s : raw_) {
      if (s.t > m.t) {
        NavState y = state();
        propagate(y, s, s.t - y.t);
        hist_.push_back({s, y});
      }
    }
    raw_.clear();
  }

  bool apply(const Pose & m)
  {
    // The last state at or before the pose
    if (hist_.empty()) {
      if (m.t < x0_.t) {
        return false;
      }
      update(x0_, m);
      return true;
    }
    int i = static_cast<int>(hist_.size()) - 1;
    while (i >= 0 && hist_[i].x.t > m.t) {
      --i;
    }
    if (i < 0 && m.t < x0_.t) {
      return false;  // older than the history
    }
    NavState x = i < 0 ? x0_ : hist_[static_cast<size_t>(i)].x;
    // Up to the pose's stamp with the sample that ends that step, correct, and on
    const size_t next = static_cast<size_t>(i + 1);
    if (next < hist_.size()) {
      propagate(x, hist_[next].s, m.t - x.t);
    }
    update(x, m);
    if (next < hist_.size()) {
      propagate(x, hist_[next].s, hist_[next].s.t - x.t);
      hist_[next].x = x;
      for (size_t j = next + 1; j < hist_.size(); ++j) {
        propagate(x, hist_[j].s, hist_[j].s.t - x.t);
        hist_[j].x = x;
      }
      ++n_replays_;
    } else {
      hist_.back().x = x;  // the pose is at the newest sample
    }
    return true;
  }

  void update(NavState & x, const Pose & m) const
  {
    const int n = m.v ? 9 : 6;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, 9);
    Eigen::VectorXd r(n);
    Eigen::MatrixXd Rm = Eigen::MatrixXd::Zero(n, n);
    H.block<3, 3>(0, 0).setIdentity();
    H.block<3, 3>(3, 6).setIdentity();
    r.segment<3>(0) = m.p - x.p;
    r.segment<3>(3) = log_q(m.q * x.q.conjugate());
    Rm.block<3, 3>(0, 0).diagonal().setConstant(p_.sigma_pos * p_.sigma_pos);
    Rm.block<3, 3>(3, 3).diagonal().setConstant(p_.sigma_att * p_.sigma_att);
    if (m.v) {
      H.block<3, 3>(6, 3).setIdentity();
      r.segment<3>(6) = *m.v - x.v;
      Rm.block<3, 3>(6, 6).diagonal().setConstant(p_.sigma_vel * p_.sigma_vel);
    }
    const Eigen::MatrixXd S = H * x.P * H.transpose() + Rm;
    const Eigen::MatrixXd K = x.P * H.transpose() * S.ldlt().solve(Eigen::MatrixXd::Identity(n, n));
    const Eigen::Matrix<double, 9, 1> dx = K * r;
    x.p += dx.segment<3>(0);
    x.v += dx.segment<3>(3);
    x.q = (exp_q(dx.segment<3>(6)) * x.q).normalized();
    const Eigen::Matrix<double, 9, 9> IKH = Eigen::Matrix<double, 9, 9>::Identity() - K * H;
    x.P = IKH * x.P * IKH.transpose() + K * Rm * K.transpose();
  }

  FusionParams p_;
  bool init_ = false, have_imu_ = false;
  NavState x0_;              // the state just before hist_[0] (at first, the first pose)
  std::deque<Entry> hist_;
  std::deque<ImuMeas> raw_;  // samples before the first pose
  std::deque<Pose> pending_;
  ImuMeas last_imu_;
  int n_replays_ = 0;
};

}  // namespace hopcopter_perception
