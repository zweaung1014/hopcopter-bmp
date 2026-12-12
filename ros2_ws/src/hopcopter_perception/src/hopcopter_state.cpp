// hopcopter_state: the real robot's state, for hopcopter and the planner (docs/hardware_plan.md,
// "The robot's state"). It stands in for what Gazebo gives the sim:
//   /hopcopter/odom (nav_msgs/Odometry): the base's pose in the world and its twist in base_link
//       axes, the conventions of the sim's /cf_0/odom;
//   /hopcopter/pose (geometry_msgs/PoseStamped): the same pose, for the planner (topics.pose);
//   /hopcopter/imu (sensor_msgs/Imu): the Mid-360's IMU in m/s^2, rotated into base_link axes,
//       the conventions of the sim's /cf_0/imu (its stance detection reads the z axis). The
//       IMU sits on the mount, not at the base: the lever arm's terms are left out;
//   TF world -> base_frame (publish_tf).
// mode:=vicon  the base from a Vicon rigid body over UDP (Tracker's UDP object stream, the
//              reference's port 51001; include/hopcopter_perception/vicon_udp.hpp). vicon.offset_*
//              place base_link in the rigid body's frame. The velocity is the pose's difference
//              over vicon.vel_window, timed by Vicon's frame numbers; stamps are the receive time.
// mode:=lio    the base from FAST-LIO's /Odometry (body = the Mid-360's IMU) in the world frame
//              (lio_anchor's world -> camera_init), fused with the IMU at its rate
//              (include/hopcopter_perception/lio_imu_fusion.hpp). With lio.use_velocity
//              (FAST-LIO patched to publish its velocity, patches/) the velocity corrects it too.
//              Nothing is published once FAST-LIO has been silent for lio.timeout, so hopcopter's
//              watchdog stops the robot.
// The mount (base_frame -> imu_frame) comes from TF (the hardware launch's static transforms).
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "hopcopter_perception/lio_imu_fusion.hpp"
#include "hopcopter_perception/vicon_udp.hpp"

using hopcopter_perception::FusionParams;
using hopcopter_perception::LioImuFusion;

namespace
{
Eigen::Isometry3d to_eigen(const geometry_msgs::msg::Pose & p)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  T.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
    p.orientation.z).normalized().toRotationMatrix();
  return T;
}

Eigen::Matrix3d rpy_deg_to_R(const std::vector<double> & rpy)
{
  const double k = M_PI / 180.0;
  return (Eigen::AngleAxisd(rpy.at(2) * k, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.at(1) * k, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.at(0) * k, Eigen::Vector3d::UnitX())).toRotationMatrix();
}
}  // namespace

class HopcopterState : public rclcpp::Node
{
public:
  HopcopterState()
  : Node("hopcopter_state")
  {
    mode_ = declare_parameter("mode", std::string("vicon"));  // vicon | lio
    world_ = declare_parameter("world_frame", std::string("world"));
    base_ = declare_parameter("base_frame", std::string("hopcopter/base_link"));
    imu_frame_ = declare_parameter("imu_frame", std::string("hopcopter/livox_imu"));
    const auto imu_topic = declare_parameter("imu.topic", std::string("/livox/imu"));
    acc_scale_ = declare_parameter("imu.acc_scale", 9.80665);  // /livox/imu is in g
    const auto odom_topic = declare_parameter("topics.odom", std::string("/hopcopter/odom"));
    const auto pose_topic = declare_parameter("topics.pose", std::string("/hopcopter/pose"));
    const auto imu_out = declare_parameter("topics.imu", std::string("/hopcopter/imu"));
    publish_tf_ = declare_parameter("publish_tf", true);

    vicon_port_ = static_cast<int>(declare_parameter("vicon.port", int64_t{51001}));
    vicon_object_ = declare_parameter("vicon.object", std::string(""));  // "" = vicon.item_id
    vicon_id_ = static_cast<int>(declare_parameter("vicon.item_id", int64_t{0}));
    const auto off_xyz = declare_parameter("vicon.offset_xyz", std::vector<double>{0.0, 0.0, 0.0});
    const auto off_rpy = declare_parameter("vicon.offset_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    vel_window_ = declare_parameter("vicon.vel_window", 0.02);  // [s]

    const auto lio_topic = declare_parameter("lio.odom_topic", std::string("/Odometry"));
    lio_frame_ = declare_parameter("lio.frame", std::string("camera_init"));
    use_velocity_ = declare_parameter("lio.use_velocity", false);
    lio_timeout_ = declare_parameter("lio.timeout", 0.3);  // [s]
    FusionParams fp;
    fp.gravity = declare_parameter("gravity", fp.gravity);
    fp.acc_noise = declare_parameter("lio.acc_noise", fp.acc_noise);
    fp.gyro_noise = declare_parameter("lio.gyro_noise", fp.gyro_noise);
    fp.sigma_pos = declare_parameter("lio.sigma_pos", fp.sigma_pos);
    fp.sigma_att = declare_parameter("lio.sigma_att_deg", fp.sigma_att * 180.0 / M_PI) * M_PI / 180.0;
    fp.sigma_vel = declare_parameter("lio.sigma_vel", fp.sigma_vel);
    // The IMU's range if it clips at touchdowns [g] (0: it does not): a clipped sample's velocity
    // is trusted less (lio_imu_fusion.hpp)
    fp.clip_acc = declare_parameter("imu.clip_g", 0.0) * 9.80665;
    fusion_ = LioImuFusion(fp);

    if (mode_ != "vicon" && mode_ != "lio") {
      throw std::runtime_error("mode must be vicon or lio, not '" + mode_ + "'");
    }
    if (off_xyz.size() != 3 || off_rpy.size() != 3) {
      throw std::runtime_error("vicon.offset_xyz and vicon.offset_rpy_deg take 3 values");
    }
    T_rb_base_.translation() = Eigen::Vector3d(off_xyz[0], off_xyz[1], off_xyz[2]);
    T_rb_base_.linear() = rpy_deg_to_R(off_rpy);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, 50);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic, 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_out, 200);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS().keep_last(400),
      [this](sensor_msgs::msg::Imu::SharedPtr m) {onImu(*m);});
    mount_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {lookupMount();});

    if (mode_ == "lio") {
      lio_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        lio_topic, rclcpp::QoS(50), [this](nav_msgs::msg::Odometry::SharedPtr m) {onLio(*m);});
      RCLCPP_INFO(get_logger(), "State from %s (in %s, anchored to %s) and %s at the IMU's rate%s",
        lio_topic.c_str(), lio_frame_.c_str(), world_.c_str(), imu_topic.c_str(),
        use_velocity_ ? ", with FAST-LIO's velocity" : "");
    } else {
      running_ = true;
      vicon_thread_ = std::thread([this]() {viconLoop();});
      RCLCPP_INFO(get_logger(), "State from Vicon on UDP port %d (object %s)", vicon_port_,
        vicon_object_.empty() ? ("ItemID " + std::to_string(vicon_id_)).c_str() : vicon_object_.c_str());
    }
  }

  ~HopcopterState() override
  {
    running_ = false;
    if (vicon_thread_.joinable()) {
      vicon_thread_.join();
    }
  }

private:
  void lookupMount()
  {
    if (have_mount_) {
      mount_timer_->cancel();
      return;
    }
    try {
      const auto T = tf2::transformToEigen(
        tf_buffer_->lookupTransform(base_, imu_frame_, rclcpp::Time(0, 0, RCL_ROS_TIME)));
      std::lock_guard<std::mutex> lk(mount_mutex_);
      T_base_imu_ = T;
      have_mount_ = true;
      const Eigen::Vector3d t = T.translation();
      RCLCPP_INFO(get_logger(), "Mount: the IMU at (%.3f, %.3f, %.3f) m in %s", t.x(), t.y(), t.z(),
        base_.c_str());
    } catch (const tf2::TransformException &) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No TF %s <- %s (the mount) yet: no %s", base_.c_str(), imu_frame_.c_str(),
        mode_ == "lio" ? "IMU and no state" : "IMU");
    }
  }

  void onImu(const sensor_msgs::msg::Imu & m)
  {
    if (!have_mount_) {
      return;
    }
    const Eigen::Vector3d acc = acc_scale_ * Eigen::Vector3d(
      m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
    const Eigen::Vector3d gyro(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    const Eigen::Matrix3d R_bi = T_base_imu_.linear();
    sensor_msgs::msg::Imu out;
    out.header.stamp = m.header.stamp;
    out.header.frame_id = base_;
    const Eigen::Vector3d a = R_bi * acc, w = R_bi * gyro;
    out.linear_acceleration.x = a.x();
    out.linear_acceleration.y = a.y();
    out.linear_acceleration.z = a.z();
    out.angular_velocity.x = w.x();
    out.angular_velocity.y = w.y();
    out.angular_velocity.z = w.z();
    out.orientation_covariance[0] = -1.0;  // no orientation
    imu_pub_->publish(out);

    if (mode_ != "lio") {
      return;
    }
    const double t = rclcpp::Time(m.header.stamp, RCL_ROS_TIME).seconds();
    if (!fusion_.add_imu({t, gyro, acc}) || !fusion_.initialized()) {
      return;
    }
    const double silent = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_lio_).count();
    if (silent > lio_timeout_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "No FAST-LIO pose for %.2f s: not publishing the state", silent);
      return;
    }
    publishFromFusion(m.header.stamp);
  }

  void onLio(const nav_msgs::msg::Odometry & m)
  {
    if (!have_mount_) {
      return;
    }
    if (!have_anchor_) {
      try {
        T_w_ci_ = tf2::transformToEigen(
          tf_buffer_->lookupTransform(world_, lio_frame_, rclcpp::Time(0, 0, RCL_ROS_TIME)));
        have_anchor_ = true;
        RCLCPP_INFO(get_logger(), "Anchor %s -> %s found: fusing FAST-LIO", world_.c_str(),
          lio_frame_.c_str());
      } catch (const tf2::TransformException &) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
          "Waiting for lio_anchor (%s -> %s): hold the robot still", world_.c_str(),
          lio_frame_.c_str());
        return;
      }
    }
    const Eigen::Isometry3d T_w_imu = T_w_ci_ * to_eigen(m.pose.pose);
    std::optional<Eigen::Vector3d> v;
    if (use_velocity_) {
      const auto & l = m.twist.twist.linear;
      const Eigen::Vector3d vb(l.x, l.y, l.z);
      if (vb.squaredNorm() == 0.0 && ++n_zero_twist_ == 20) {
        RCLCPP_WARN(get_logger(), "lio.use_velocity, but FAST-LIO's twist is always zero: is it "
          "the patched FAST-LIO (patches/)?");
      }
      v = T_w_imu.linear() * vb;  // the twist is in body (the IMU) axes
    }
    const double t = rclcpp::Time(m.header.stamp, RCL_ROS_TIME).seconds();
    if (!fusion_.add_pose(t, T_w_imu.translation(), Eigen::Quaterniond(T_w_imu.linear()), v)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "FAST-LIO pose at %.3f s is older than the IMU history: dropped", t);
      return;
    }
    last_lio_ = std::chrono::steady_clock::now();
  }

  void publishFromFusion(const builtin_interfaces::msg::Time & stamp)
  {
    const auto & x = fusion_.state();
    const Eigen::Isometry3d T_imu_base = T_base_imu_.inverse();
    const Eigen::Matrix3d R_wi = x.q.toRotationMatrix();
    const Eigen::Vector3d w_imu = fusion_.last_imu().gyro;
    const Eigen::Vector3d r = T_imu_base.translation();  // the base from the IMU, IMU axes
    Eigen::Isometry3d T_w_base = Eigen::Isometry3d::Identity();
    T_w_base.linear() = R_wi * T_imu_base.linear();
    T_w_base.translation() = x.p + R_wi * r;
    const Eigen::Vector3d v_base = x.v + R_wi * w_imu.cross(r);
    const Eigen::Vector3d w_base = T_base_imu_.linear() * w_imu;
    publish(stamp, T_w_base, v_base, w_base, &x.P);
  }

  // ---- Vicon ----

  void viconLoop()
  {
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    const int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(vicon_port_));
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (fd < 0 || bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0) {
      RCLCPP_FATAL(get_logger(), "Cannot bind UDP port %d for Vicon", vicon_port_);
      if (fd >= 0) {
        close(fd);
      }
      return;
    }
    timeval tv{0, 200000};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    uint8_t buf[4096];
    while (running_ && rclcpp::ok()) {
      const ssize_t n = recv(fd, buf, sizeof(buf), 0);
      if (n <= 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "No Vicon packets on UDP port %d (is Tracker streaming to this computer?)", vicon_port_);
        continue;
      }
      const rclcpp::Time t = now();
      const auto objects = hopcopter_perception::parse_vicon(buf, static_cast<size_t>(n));
      const auto o = hopcopter_perception::find_vicon(objects, vicon_object_, vicon_id_);
      if (!o) {
        std::string names;
        for (const auto & ob : objects) {
          names += (names.empty() ? "" : ", ") + ob.name + " (ItemID " + std::to_string(ob.id) + ")";
        }
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "The Vicon packet has no %s; it has: %s",
          vicon_object_.empty() ? ("ItemID " + std::to_string(vicon_id_)).c_str() :
          ("object '" + vicon_object_ + "'").c_str(), names.empty() ? "nothing" : names.c_str());
        continue;
      }
      if (!o->tracked) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Vicon has lost '%s': no state", o->name.c_str());
        continue;
      }
      onVicon(*o, t);
    }
    close(fd);
  }

  void onVicon(const hopcopter_perception::ViconObject & o, const rclcpp::Time & t)
  {
    // Vicon's own clock: its frame numbers at the rate they arrive at over seconds
    if (!vicon_t0_ || o.frame < last_frame_) {
      vicon_t0_ = t.seconds();
      frame0_ = o.frame;
      rate_ = 0.0;
      hist_.clear();
    }
    last_frame_ = o.frame;
    const double since = t.seconds() - *vicon_t0_;
    if (rate_ == 0.0 && since >= 2.0 && o.frame > frame0_) {
      rate_ = (o.frame - frame0_) / since;
      RCLCPP_INFO(get_logger(), "Vicon: '%s' (ItemID %d) at %.1f Hz", o.name.c_str(), o.id, rate_);
    }
    const double tau = rate_ > 0.0 ? (o.frame - frame0_) / rate_ : since;
    Eigen::Isometry3d T_w_rb = Eigen::Isometry3d::Identity();
    T_w_rb.translation() = o.p;
    T_w_rb.linear() = o.q.toRotationMatrix();
    const Eigen::Isometry3d T_w_base = T_w_rb * T_rb_base_;
    const Eigen::Quaterniond q(T_w_base.linear());
    Eigen::Vector3d v = Eigen::Vector3d::Zero(), w = Eigen::Vector3d::Zero();
    for (auto it = hist_.rbegin(); it != hist_.rend(); ++it) {
      const double dt = tau - it->tau;
      if (dt >= vel_window_ - 1e-6) {
        v = (T_w_base.translation() - it->p) / dt;
        w = hopcopter_perception::log_q(it->q.conjugate() * q) / dt;  // base axes
        break;
      }
    }
    hist_.push_back({tau, T_w_base.translation(), q});
    while (!hist_.empty() && hist_.front().tau < tau - vel_window_ - 0.1) {
      hist_.pop_front();
    }
    publish(t, T_w_base, v, w, nullptr);
  }

  // ---- out ----

  void publish(
    const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & T_w_base,
    const Eigen::Vector3d & v_world, const Eigen::Vector3d & w_base,
    const hopcopter_perception::NavState::Cov * P)
  {
    nav_msgs::msg::Odometry o;
    o.header.stamp = stamp;
    o.header.frame_id = world_;
    o.child_frame_id = base_;
    o.pose.pose = tf2::toMsg(T_w_base);
    const Eigen::Vector3d vb = T_w_base.linear().transpose() * v_world;
    o.twist.twist.linear.x = vb.x();
    o.twist.twist.linear.y = vb.y();
    o.twist.twist.linear.z = vb.z();
    o.twist.twist.angular.x = w_base.x();
    o.twist.twist.angular.y = w_base.y();
    o.twist.twist.angular.z = w_base.z();
    if (P) {
      for (int i = 0; i < 3; ++i) {
        o.pose.covariance[i * 7] = (*P)(i, i);
        o.pose.covariance[(i + 3) * 7] = (*P)(i + 6, i + 6);
        o.twist.covariance[i * 7] = (*P)(i + 3, i + 3);
      }
    }
    odom_pub_->publish(o);
    geometry_msgs::msg::PoseStamped p;
    p.header = o.header;
    p.pose = o.pose.pose;
    pose_pub_->publish(p);
    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped s = tf2::eigenToTransform(T_w_base);
      s.header = o.header;
      s.child_frame_id = base_;
      tf_br_->sendTransform(s);
    }
  }

  struct ViconSample
  {
    double tau;
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
  };

  std::string mode_, world_, base_, imu_frame_, vicon_object_, lio_frame_;
  double acc_scale_, vel_window_, lio_timeout_;
  bool publish_tf_, use_velocity_;
  int vicon_port_, vicon_id_;
  Eigen::Isometry3d T_rb_base_ = Eigen::Isometry3d::Identity();
  std::atomic<bool> have_mount_{false};
  std::mutex mount_mutex_;
  Eigen::Isometry3d T_base_imu_ = Eigen::Isometry3d::Identity();
  bool have_anchor_ = false;
  Eigen::Isometry3d T_w_ci_ = Eigen::Isometry3d::Identity();
  LioImuFusion fusion_;
  std::chrono::steady_clock::time_point last_lio_{};
  long n_zero_twist_ = 0;
  std::atomic<bool> running_{false};
  std::thread vicon_thread_;
  std::optional<double> vicon_t0_;
  uint32_t frame0_ = 0, last_frame_ = 0;
  double rate_ = 0.0;
  std::deque<ViconSample> hist_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_br_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_;
  rclcpp::TimerBase::SharedPtr mount_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HopcopterState>());
  rclcpp::shutdown();
  return 0;
}
