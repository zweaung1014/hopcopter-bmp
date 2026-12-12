// lio_anchor: start FAST-LIO on a held robot, anchor its frame to the world,
// release the robot, and score FAST-LIO against the truth (stage 2 of
// docs/lidar_mapping_plan.md; the real robot's modes: docs/hardware_plan.md).
//
// FAST-LIO estimates gravity from its first IMU samples, so it cannot start on
// a falling robot. In the sim the robot spawns held by a DetachableJoint
// (sitl_singleagent.sh -H); on the real robot the operator holds it. Once
// FAST-LIO has published odometry for settle_time and min_scans scans, this node
//  1. publishes the static TF world -> camera_init, taken from one pose during
//     the hold:  T(world <- imu, truth) * T(camera_init <- imu, FAST-LIO)^-1;
//     after that, mapping uses only FAST-LIO. The truth is a TF frame at the
//     LiDAR's IMU (truth_imu_frame): Gazebo's in the sim, Vicon's on the robot
//     (hopcopter_state puts the Vicon pose of the base in TF, and the mount
//     carries it to the IMU);
//  2. publishes the release (std_msgs/Empty on release_topic, bridged to the
//     joint's detach topic), and the robot drops as it did at Play; and, if
//     ready_topic is set, a latched std_msgs/Bool true: the world frame is
//     defined (hopcopter waits for it before it lets the operator start).
// The modes:
//   lio      the above (the sim, and the real robot on Vicon);
//   gazebo   releases after settle_time without waiting for FAST-LIO (the
//            mapper on Gazebo's pose, stage 3a);
//   gravity  the real robot without mocap: world z is "up" from the mean of the
//            LiDAR's IMU during the hold, x the base's heading, and z = 0 the
//            floor: a plane fitted to FAST-LIO's scans below the robot
//            (gravity.floor:=fit), or the floor the robot stands on, its base
//            gravity.base_height above it (gravity.floor:=base_height: stand
//            the robot on its foot during the hold, then lift it and drop it);
//   none     no anchor (a hand-made map in the world frame, Vicon state):
//            ready at once.
// If FAST-LIO has not started by release_timeout, the robot is released anyway,
// with an error (no ready: there is no world frame for the map).
//
// It never releases while a sensor topic (single_publisher_topics) has more
// than one publisher: a stale lidar_sim_adapter from an earlier launch sends
// FAST-LIO every scan and IMU sample twice, out of order, and FAST-LIO clears
// its buffers and diverges (docs/lidar_map_quality_plan.md, Fix 1).
//
// While the robot flies (lio mode) it logs FAST-LIO's pose against the truth for
// every odometry message, to data/data_lio/lio_<stamp>.csv (scripts/lio_report.py).
#include <algorithm>
#include <cmath>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "hopcopter_perception/data_root.hpp"

namespace
{
std::string wall_stamp()
{
  const auto t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream s;
  s << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
  return s.str();
}

Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Pose & p)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
    p.orientation.z).normalized().toRotationMatrix();
  return T;
}

// roll, pitch, yaw [deg] of R (world frame, ZYX)
Eigen::Vector3d rpy_deg(const Eigen::Matrix3d & R)
{
  const Eigen::Vector3d ypr = R.eulerAngles(2, 1, 0);
  return Eigen::Vector3d(ypr[2], ypr[1], ypr[0]) * 180.0 / M_PI;
}

struct ImuSample
{
  double t;
  Eigen::Vector3d acc, gyro;
};
}  // namespace

class LioAnchor : public rclcpp::Node
{
public:
  LioAnchor()
  : Node("lio_anchor")
  {
    mode_ = declare_parameter("mode", std::string("lio"));  // lio | gazebo | gravity | none
    world_ = declare_parameter("world_frame", std::string("world"));
    lio_frame_ = declare_parameter("lio_frame", std::string("camera_init"));
    truth_frame_ = declare_parameter("truth_imu_frame", std::string("cf_0/lidar"));
    truth_name_ = declare_parameter("truth_name", std::string("Gazebo"));  // for the logs
    const auto odom_topic = declare_parameter("odom_topic", std::string("/Odometry"));
    // "" = no release (the real robot is held by hand)
    const auto release_topic = declare_parameter("release_topic", std::string("/cf_0/release"));
    // "" = none; a latched std_msgs/Bool true once the world frame is defined
    const auto ready_topic = declare_parameter("ready_topic", std::string(""));
    settle_time_ = declare_parameter("settle_time", 1.0);      // [s, sim] after the first odometry
    min_scans_ = declare_parameter("min_scans", 5);
    release_timeout_ = declare_parameter("release_timeout", 30.0);  // [s, sim] after the first truth pose
    data_dir_ = declare_parameter("data_dir", hopcopter_perception::data_root() + "/data_lio");
    single_pub_topics_ = declare_parameter("single_publisher_topics",
      std::vector<std::string>{"/lio/points", "/lio/imu", "/lidar/points"});
    // gravity mode
    imu_frame_ = declare_parameter("imu_frame", std::string("hopcopter/livox_imu"));  // FAST-LIO's body
    base_frame_ = declare_parameter("base_frame", std::string("hopcopter/base_link"));
    const auto imu_topic = declare_parameter("imu_topic", std::string("/livox/imu"));
    imu_acc_scale_ = declare_parameter("imu_acc_scale", 9.80665);  // the Livox driver's g -> m/s^2
    const auto cloud_topic = declare_parameter("cloud_topic", std::string("/cloud_registered"));
    gravity_ = declare_parameter("gravity.g", 9.80665);
    window_ = declare_parameter("gravity.window", 1.0);            // [s] of IMU averaged for "up"
    max_gyro_ = declare_parameter("gravity.max_gyro", 0.05);       // [rad/s] mean: held still
    floor_mode_ = declare_parameter("gravity.floor", std::string("fit"));  // fit | base_height
    base_height_ = declare_parameter("gravity.base_height", 0.366);  // [m] base above the floor
    floor_radius_ = declare_parameter("gravity.floor_radius", 3.0);  // [m] from the robot
    floor_depth_ = declare_parameter("gravity.floor_min_depth", 0.15);  // [m] below the base
    floor_min_points_ = declare_parameter("gravity.floor_min_points", 200);
    floor_max_tilt_ = declare_parameter("gravity.floor_max_tilt_deg", 3.0) * M_PI / 180.0;
    floor_scans_ = declare_parameter("gravity.floor_scans", 10);

    if (mode_ != "lio" && mode_ != "gazebo" && mode_ != "gravity" && mode_ != "none") {
      throw std::runtime_error("mode must be lio, gazebo, gravity or none, not '" + mode_ + "'");
    }
    if (floor_mode_ != "fit" && floor_mode_ != "base_height") {
      throw std::runtime_error("gravity.floor must be fit or base_height, not '" + floor_mode_ + "'");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    if (!release_topic.empty()) {
      release_pub_ = create_publisher<std_msgs::msg::Empty>(release_topic, rclcpp::QoS(5));
    }
    if (!ready_topic.empty()) {
      ready_pub_ = create_publisher<std_msgs::msg::Bool>(ready_topic, rclcpp::QoS(1).transient_local());
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(50), [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        if (n_odom_++ == 0) {
          t_first_odom_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
          RCLCPP_INFO(get_logger(), "First FAST-LIO odometry at %.3f s", t_first_odom_.seconds());
        }
        pending_.push_back(*msg);
        while (pending_.size() > 200) {
          pending_.pop_front();
        }
      });
    if (mode_ == "gravity") {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(400), [this](sensor_msgs::msg::Imu::SharedPtr m) {
          if (anchored_) {
            return;
          }
          const auto & a = m->linear_acceleration;
          const auto & w = m->angular_velocity;
          imu_.push_back({rclcpp::Time(m->header.stamp, RCL_ROS_TIME).seconds(),
            imu_acc_scale_ * Eigen::Vector3d(a.x, a.y, a.z), Eigen::Vector3d(w.x, w.y, w.z)});
          while (!imu_.empty() && imu_.front().t < imu_.back().t - window_) {
            imu_.pop_front();
          }
        });
      if (floor_mode_ == "fit") {
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          cloud_topic, rclcpp::SensorDataQoS().keep_last(5),
          [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {onCloud(*msg);});
      }
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {step();});
    const char * what =
      mode_ == "gazebo" ? "the sim has run settle_time" :
      mode_ == "gravity" ? "FAST-LIO has settled and the robot is held still (gravity anchor)" :
      "FAST-LIO has settled";
    if (mode_ == "none") {
      RCLCPP_INFO(get_logger(), "Mode none: nothing to anchor; ready at once on %s",
        ready_topic.empty() ? "(none)" : ready_topic.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Holding until %s; release on %s, ready on %s", what,
        release_topic.empty() ? "(none)" : release_topic.c_str(),
        ready_topic.empty() ? "(none)" : ready_topic.c_str());
    }
  }

private:
  bool lookup(const std::string & target, const std::string & source, const rclcpp::Time & t,
    Eigen::Isometry3d & T)
  {
    try {
      T = tf2::transformToEigen(tf_buffer_->lookupTransform(target, source, t));
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  bool truth_at(const rclcpp::Time & t, Eigen::Isometry3d & T)
  {
    return lookup(world_, truth_frame_, t, T);
  }

  // "" if every topic in single_pub_topics_ has at most one publisher, else
  // which ones do not. Re-counted at most once per wall second.
  const std::string & duplicate_publishers()
  {
    const auto wall = std::chrono::steady_clock::now();
    if (wall - dup_checked_ < std::chrono::seconds(1)) {
      return dup_;
    }
    dup_checked_ = wall;
    dup_.clear();
    for (const auto & topic : single_pub_topics_) {
      const size_t n = count_publishers(topic);
      if (n > 1) {
        dup_ += (dup_.empty() ? "" : ", ") + topic + " (" + std::to_string(n) + ")";
      }
    }
    return dup_;
  }

  void release(const char * why)
  {
    if (release_pub_) {
      for (int i = 0; i < 3; ++i) {
        release_pub_->publish(std_msgs::msg::Empty());
      }
    }
    released_ = true;
    release_wall_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "Released the robot (%s) at %.3f s", why, now().seconds());
  }

  void mark_ready(const std::string & why)
  {
    if (ready_pub_ && !ready_sent_) {
      std_msgs::msg::Bool b;
      b.data = true;
      ready_pub_->publish(b);
      ready_sent_ = true;
      RCLCPP_INFO(get_logger(), "Ready (%s)", why.c_str());
    }
  }

  void step()
  {
    const rclcpp::Time t_now = now();
    if (t_now.nanoseconds() == 0) {
      return;  // no /clock yet
    }
    if (mode_ == "none") {
      mark_ready("mode none: the map is hand-made in the world frame");
      return;
    }
    if (mode_ == "gravity") {
      step_gravity();
      return;
    }
    if (t_start_.nanoseconds() == 0) {
      Eigen::Isometry3d T;
      if (!truth_at(rclcpp::Time(0, 0, RCL_ROS_TIME), T)) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "Waiting for the truth pose (%s -> %s in TF; in the sim, press Play)", world_.c_str(),
          truth_frame_.c_str());
        return;  // no truth pose yet (in the sim, Play not pressed)
      }
      t_start_ = t_now;
    }
    if (!duplicate_publishers().empty()) {
      if (!released_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
          "Not releasing: more than one publisher on %s. A node from an earlier launch is "
          "still running (pgrep -af hopcopter_perception); stop it and relaunch.", dup_.c_str());
        return;
      }
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "More than one publisher on %s: FAST-LIO and the map are getting every message twice",
        dup_.c_str());
    }
    // Re-send the release for a second: the bridge may not have matched yet.
    if (released_ && release_pub_ &&
      std::chrono::steady_clock::now() - release_wall_ < std::chrono::seconds(1))
    {
      release_pub_->publish(std_msgs::msg::Empty());
    }
    if (mode_ == "gazebo") {
      if (!released_ && (t_now - t_start_).seconds() >= settle_time_) {
        release("gazebo mode");
        mark_ready("gazebo mode");
      }
      return;
    }
    if (!anchored_) {
      if (n_odom_ > 0 && !pending_.empty()) {
        const auto & last = pending_.back();
        const rclcpp::Time t_last(last.header.stamp, RCL_ROS_TIME);
        Eigen::Isometry3d T_w_imu;
        if ((t_last - t_first_odom_).seconds() >= settle_time_ && n_odom_ >= min_scans_ &&
          truth_at(t_last, T_w_imu))
        {
          anchor(T_w_imu, to_eigen(last.pose.pose), t_last);
          release("FAST-LIO is up");
        }
      }
      if (!anchored_ && !released_ && (t_now - t_start_).seconds() > release_timeout_) {
        RCLCPP_ERROR(get_logger(), "FAST-LIO has not started after %.0f s: releasing anyway; "
          "there will be no LiDAR map until it does", release_timeout_);
        release("timeout");
      }
      // Late start (released on the timeout): anchor on the fly, from the truth.
      if (!anchored_ && released_ && !pending_.empty()) {
        const auto & last = pending_.back();
        const rclcpp::Time t_last(last.header.stamp, RCL_ROS_TIME);
        Eigen::Isometry3d T_w_imu;
        if (n_odom_ >= min_scans_ && truth_at(t_last, T_w_imu)) {
          anchor(T_w_imu, to_eigen(last.pose.pose), t_last);
        }
      }
      if (!anchored_) {
        return;
      }
    }
    // Score every odometry message whose truth pose is in the buffer.
    while (!pending_.empty()) {
      const auto & o = pending_.front();
      const rclcpp::Time t(o.header.stamp, RCL_ROS_TIME);
      Eigen::Isometry3d T_truth;
      if (!truth_at(t, T_truth)) {
        if ((t_now - t).seconds() > 0.5) {
          pending_.pop_front();
          continue;
        }
        break;
      }
      log(t, T_w_ci_ * to_eigen(o.pose.pose), T_truth);
      pending_.pop_front();
    }
  }

  void publish_anchor(const rclcpp::Time & t)
  {
    geometry_msgs::msg::TransformStamped s = tf2::eigenToTransform(T_w_ci_);
    s.header.stamp = t;
    s.header.frame_id = world_;
    s.child_frame_id = lio_frame_;
    static_tf_->sendTransform(s);
    anchored_ = true;
  }

  void anchor(const Eigen::Isometry3d & T_w_imu, const Eigen::Isometry3d & T_ci_imu, const rclcpp::Time & t)
  {
    T_w_ci_ = T_w_imu * T_ci_imu.inverse();
    publish_anchor(t);
    const Eigen::Vector3d p = T_w_ci_.translation(), a = rpy_deg(T_w_ci_.linear());
    RCLCPP_INFO(get_logger(),
      "Anchored %s -> %s at %.3f s: (%.3f, %.3f, %.3f) m, rpy (%.2f, %.2f, %.2f) deg; scoring "
      "FAST-LIO against %s", world_.c_str(), lio_frame_.c_str(), t.seconds(), p.x(), p.y(),
      p.z(), a.x(), a.y(), a.z(), truth_name_.c_str());
    mark_ready("anchored on " + truth_name_);
    // Everything before the anchor is the hold: drop it from the log.
    pending_.clear();
  }

  // ---- gravity mode ----

  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    if (anchored_) {
      return;
    }
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(msg.width * msg.height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      if (std::isfinite(*ix) && std::isfinite(*iy) && std::isfinite(*iz)) {
        pts.emplace_back(*ix, *iy, *iz);
      }
    }
    clouds_.push_back(std::move(pts));
    while (static_cast<int64_t>(clouds_.size()) > floor_scans_) {
      clouds_.pop_front();
    }
  }

  // The base's height above the floor, along up, from a plane fitted to the scans' points
  // below the robot (camera_init frame). False (and why) if there is no floor to fit.
  bool fit_floor(const Eigen::Vector3d & p_base, const Eigen::Vector3d & up, double & h_base,
    std::string & why)
  {
    std::vector<Eigen::Vector3d> pts;
    for (const auto & cloud : clouds_) {
      for (const auto & q : cloud) {
        const Eigen::Vector3d d = q - p_base;
        const double h = d.dot(up);
        if (h < -floor_depth_ && (d - h * up).norm() < floor_radius_) {
          pts.push_back(q);
        }
      }
    }
    if (static_cast<int64_t>(pts.size()) < floor_min_points_) {
      why = std::to_string(pts.size()) + " points below the robot within " +
        std::to_string(floor_radius_).substr(0, 4) + " m";
      return false;
    }
    std::mt19937 rng(7);
    std::uniform_int_distribution<size_t> pick(0, pts.size() - 1);
    const double tol = 0.02;
    size_t best = 0;
    Eigen::Vector3d best_n = up, best_c = pts[0];
    for (int it = 0; it < 300; ++it) {
      const Eigen::Vector3d & a = pts[pick(rng)], & b = pts[pick(rng)], & c = pts[pick(rng)];
      Eigen::Vector3d n = (b - a).cross(c - a);
      if (n.norm() < 1e-6) {
        continue;
      }
      n.normalize();
      if (n.dot(up) < 0.0) {
        n = -n;
      }
      if (std::acos(std::min(1.0, n.dot(up))) > 2.0 * floor_max_tilt_) {
        continue;  // a wall or a ramp, not the floor
      }
      size_t inl = 0;
      for (const auto & q : pts) {
        inl += std::abs(n.dot(q - a)) < tol;
      }
      if (inl > best) {
        best = inl;
        best_n = n;
        best_c = a;
      }
    }
    if (static_cast<int64_t>(best) < floor_min_points_) {
      why = "no level plane with " + std::to_string(floor_min_points_) + " points (best " +
        std::to_string(best) + ")";
      return false;
    }
    // Least squares on the inliers
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> inl;
    for (const auto & q : pts) {
      if (std::abs(best_n.dot(q - best_c)) < tol) {
        inl.push_back(q);
        c += q;
      }
    }
    c /= static_cast<double>(inl.size());
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (const auto & q : inl) {
      C += (q - c) * (q - c).transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    Eigen::Vector3d n = es.eigenvectors().col(0);
    if (n.dot(up) < 0.0) {
      n = -n;
    }
    const double tilt = std::acos(std::min(1.0, n.dot(up)));
    if (tilt > floor_max_tilt_) {
      why = "the floor is tilted " + std::to_string(tilt * 180.0 / M_PI).substr(0, 4) +
        " deg against the IMU's gravity (more than gravity.floor_max_tilt_deg)";
      return false;
    }
    h_base = n.dot(p_base - c) / n.dot(up);
    std::ostringstream s;
    s << std::fixed << std::setprecision(3) << "floor fitted to " << inl.size() << " of " <<
      pts.size() << " points, RMS " << std::sqrt(es.eigenvalues()(0) / inl.size()) <<
      " m, tilted " << std::setprecision(2) << tilt * 180.0 / M_PI << " deg against gravity";
    why = s.str();
    return true;
  }

  void step_gravity()
  {
    if (anchored_) {
      return;
    }
    if (!duplicate_publishers().empty()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Not anchoring: more than one publisher on %s. A node from an earlier launch is still "
        "running; stop it and relaunch.", dup_.c_str());
      return;
    }
    if (n_odom_ == 0 || pending_.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for FAST-LIO");
      return;
    }
    const auto & last = pending_.back();
    const rclcpp::Time t_last(last.header.stamp, RCL_ROS_TIME);
    if ((t_last - t_first_odom_).seconds() < settle_time_ || n_odom_ < min_scans_) {
      return;
    }
    Eigen::Isometry3d T_imu_base;
    if (!lookup(imu_frame_, base_frame_, rclcpp::Time(0, 0, RCL_ROS_TIME), T_imu_base)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No TF %s <- %s (the mount): is the hardware launch's static TF up?", imu_frame_.c_str(),
        base_frame_.c_str());
      return;
    }
    if (imu_.size() < 20 || imu_.back().t - imu_.front().t < 0.8 * window_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for %.1f s of IMU", window_);
      return;
    }
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();
    double gyro = 0.0;
    for (const auto & s : imu_) {
      acc += s.acc;
      gyro += s.gyro.norm();
    }
    acc /= static_cast<double>(imu_.size());
    gyro /= static_cast<double>(imu_.size());
    if (gyro > max_gyro_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "Hold the robot still: turning at %.3f rad/s (gravity.max_gyro %.3f)", gyro, max_gyro_);
      return;
    }
    if (std::abs(acc.norm() / gravity_ - 1.0) > 0.15) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "The IMU reads %.2f m/s^2 at rest: check imu_acc_scale (%.5f; the Livox driver's "
        "/livox/imu is in g)", acc.norm(), imu_acc_scale_);
      return;
    }
    const Eigen::Isometry3d T_ci_imu = to_eigen(last.pose.pose);
    const Eigen::Vector3d up = T_ci_imu.linear() * acc.normalized();  // in camera_init
    const Eigen::Isometry3d T_ci_base = T_ci_imu * T_imu_base;
    const Eigen::Vector3d p_base = T_ci_base.translation();
    double h_base = base_height_;
    std::string floor_info = "gravity.base_height: the robot stands on its foot";
    if (floor_mode_ == "fit") {
      std::string why;
      if (!fit_floor(p_base, up, h_base, why)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "No floor yet: %s. If the LiDAR cannot see the floor near the robot (an upright "
          "Mid-360), stand the robot on its foot and use gravity.floor:=base_height", why.c_str());
        return;
      }
      floor_info = why;
    }
    Eigen::Vector3d x = T_ci_base.linear().col(0);
    x -= x.dot(up) * up;
    if (x.norm() < 0.3) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "The base's x axis is near vertical: hold the robot upright");
      return;
    }
    x.normalize();
    Eigen::Isometry3d T_ci_w = Eigen::Isometry3d::Identity();
    T_ci_w.linear().col(0) = x;
    T_ci_w.linear().col(1) = up.cross(x);
    T_ci_w.linear().col(2) = up;
    T_ci_w.translation() = p_base - h_base * up;  // the world origin: the floor below the base
    T_w_ci_ = T_ci_w.inverse();
    publish_anchor(t_last);
    const Eigen::Vector3d a = rpy_deg(T_w_ci_.linear());
    RCLCPP_INFO(get_logger(),
      "Anchored %s -> %s by gravity at %.3f s: camera_init rpy (%.2f, %.2f, %.2f) deg, the base "
      "%.3f m above the floor (%s). World x is the base's heading, the origin below it",
      world_.c_str(), lio_frame_.c_str(), t_last.seconds(), a.x(), a.y(), a.z(), h_base,
      floor_info.c_str());
    mark_ready("anchored by gravity");
    imu_.clear();
    clouds_.clear();
    pending_.clear();
  }

  void log(const rclcpp::Time & t, const Eigen::Isometry3d & lio, const Eigen::Isometry3d & truth)
  {
    if (!csv_.is_open()) {
      std::error_code ec;
      std::filesystem::create_directories(data_dir_, ec);
      const std::string file = data_dir_ + "/lio_" + wall_stamp() + ".csv";
      csv_.open(file);
      csv_ << "stamp,released,lio_x,lio_y,lio_z,truth_x,truth_y,truth_z,err_x,err_y,err_z,err,"
        "att_err_deg,lio_roll,lio_pitch,lio_yaw,truth_roll,truth_pitch,truth_yaw\n";
      RCLCPP_INFO(get_logger(), "LIO log: %s", file.c_str());
    }
    const Eigen::Vector3d e = lio.translation() - truth.translation();
    const double att = Eigen::AngleAxisd(truth.linear().transpose() * lio.linear()).angle();
    const Eigen::Vector3d a = rpy_deg(lio.linear()), b = rpy_deg(truth.linear());
    csv_ << std::fixed << std::setprecision(5) << t.seconds() << "," << int(released_) << ","
         << lio.translation().x() << "," << lio.translation().y() << "," << lio.translation().z() << ","
         << truth.translation().x() << "," << truth.translation().y() << "," << truth.translation().z()
         << "," << e.x() << "," << e.y() << "," << e.z() << "," << e.norm() << ","
         << att * 180.0 / M_PI << "," << a.x() << "," << a.y() << "," << a.z() << ","
         << b.x() << "," << b.y() << "," << b.z() << "\n";
    if (++n_logged_ % 50 == 0) {
      csv_.flush();
      RCLCPP_INFO(get_logger(), "LIO vs %s at %.1f s: position error %.3f m, attitude %.2f deg",
        truth_name_.c_str(), t.seconds(), e.norm(), att * 180.0 / M_PI);
    }
  }

  std::string mode_, world_, lio_frame_, truth_frame_, truth_name_, data_dir_;
  std::string imu_frame_, base_frame_, floor_mode_;
  std::vector<std::string> single_pub_topics_;
  std::string dup_;
  std::chrono::steady_clock::time_point dup_checked_{};
  double settle_time_, release_timeout_;
  double imu_acc_scale_, gravity_, window_, max_gyro_, base_height_, floor_radius_, floor_depth_;
  double floor_max_tilt_;
  int64_t min_scans_, floor_min_points_, floor_scans_;
  long n_odom_ = 0, n_logged_ = 0;
  bool anchored_ = false, released_ = false, ready_sent_ = false;
  rclcpp::Time t_first_odom_{0, 0, RCL_ROS_TIME}, t_start_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point release_wall_;
  Eigen::Isometry3d T_w_ci_ = Eigen::Isometry3d::Identity();
  std::deque<nav_msgs::msg::Odometry> pending_;
  std::deque<ImuSample> imu_;
  std::deque<std::vector<Eigen::Vector3d>> clouds_;
  std::ofstream csv_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr release_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LioAnchor>());
  rclcpp::shutdown();
  return 0;
}
