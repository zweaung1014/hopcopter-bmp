// vicon_scan_deskew: the Mid-360's scans placed in the world on the Vicon pose, for the LiDAR map
// when the robot runs on Vicon (hardware.launch.py state:=vicon map:=lidar). It takes FAST-LIO's
// place in that mode, so nothing in it depends on FAST-LIO: each point is placed with the base's
// Vicon pose at the point's own time and the mount (include/hopcopter_perception/scan_deskew.hpp).
//
// Subscribes:  scan_topic (livox_ros_driver2/CustomMsg, the LiDAR's frame): the raw scan, each
//                point timed (timebase + offset_time, ns);
//              pose_topic (geometry_msgs/PoseStamped): world <- base, from hopcopter_state.
// Looks up:    TF base_frame <- the scan's frame (the mount's static transform).
// Publishes:   out_topic (sensor_msgs/PointCloud2, x y z float32, in world_frame), stamped at the
//                scan's middle on the pose stream's clock, so the mapper's TF lookup of the
//                LiDAR's frame at that stamp gives the rays' origin.
// It keeps the points FAST-LIO keeps (line < max_line; tag's bits 4-5 0 or 1, i.e. not flagged
// as noise; at least min_range from the sensor), and drops a scan that the poses do not cover
// within max_wait, or that spans an interval between poses longer than max_gap.
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "hopcopter_perception/scan_deskew.hpp"

using hopcopter_perception::DeskewStatus;
using livox_ros_driver2::msg::CustomMsg;

class ViconScanDeskew : public rclcpp::Node
{
public:
  ViconScanDeskew()
  : Node("vicon_scan_deskew"), poses_(3.0)
  {
    const auto scan_topic = declare_parameter("scan_topic", std::string("/livox/lidar"));
    const auto pose_topic = declare_parameter("pose_topic", std::string("/hopcopter/pose"));
    const auto out_topic = declare_parameter("out_topic", std::string("/hopcopter/cloud_world"));
    world_ = declare_parameter("world_frame", std::string("world"));
    base_ = declare_parameter("base_frame", std::string("hopcopter/base_link"));
    lidar_ = declare_parameter("lidar_frame", std::string(""));  // "" = the scan's frame_id
    dp_.time_offset = declare_parameter("time_offset", 0.0);
    dp_.max_gap = declare_parameter("max_gap", 0.05);
    max_wait_ = declare_parameter("max_wait", 0.5);
    min_range_ = declare_parameter("min_range", 0.3);
    max_line_ = static_cast<int>(declare_parameter("max_line", static_cast<int64_t>(4)));
    filter_num_ = std::max<int64_t>(1, declare_parameter("point_filter_num", static_cast<int64_t>(1)));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out_topic, rclcpp::SensorDataQoS());
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_topic, rclcpp::QoS(200), [this](geometry_msgs::msg::PoseStamped::SharedPtr m) {
        const auto & q = m->pose.orientation;
        const auto & p = m->pose.position;
        if (std::isnan(first_pose_t_)) {
          first_pose_t_ = rclcpp::Time(m->header.stamp, RCL_ROS_TIME).seconds();
        }
        poses_.add(rclcpp::Time(m->header.stamp, RCL_ROS_TIME).seconds(),
          Eigen::Vector3d(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z));
      });
    scan_sub_ = create_subscription<CustomMsg>(
      scan_topic, rclcpp::SensorDataQoS().keep_last(10), [this](CustomMsg::SharedPtr m) {
        scans_.push_back(m);
        while (scans_.size() > 30) {
          scans_.pop_front();
          ++n_overflow_;
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {process();});
    log_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {report();});
    RCLCPP_INFO(get_logger(), "Scans %s placed on the Vicon pose %s -> %s (%s), time offset %.1f ms, "
      "max gap between poses %.0f ms", scan_topic.c_str(), pose_topic.c_str(), out_topic.c_str(),
      world_.c_str(), 1e3 * dp_.time_offset, 1e3 * dp_.max_gap);
  }

private:
  bool mount(const std::string & frame)
  {
    if (have_mount_) {
      return true;
    }
    try {
      T_base_lidar_ = tf2::transformToEigen(
        tf_buffer_->lookupTransform(base_, frame, tf2::TimePointZero));
      have_mount_ = true;
      RCLCPP_INFO(get_logger(), "Mount %s <- %s: (%.3f, %.3f, %.3f) m", base_.c_str(), frame.c_str(),
        T_base_lidar_.translation().x(), T_base_lidar_.translation().y(),
        T_base_lidar_.translation().z());
    } catch (const tf2::TransformException &) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for the mount %s <- %s in TF",
        base_.c_str(), frame.c_str());
    }
    return have_mount_;
  }

  void process()
  {
    while (!scans_.empty()) {
      const auto & m = scans_.front();
      const std::string frame = lidar_.empty() ? m->header.frame_id : lidar_;
      if (!mount(frame)) {
        return;
      }
      times_.clear();
      pts_.clear();
      long valid = 0;
      for (const auto & c : m->points) {
        const int noise = c.tag & 0x30;
        if (c.line >= max_line_ || (noise != 0x00 && noise != 0x10) ||
          !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z))
        {
          continue;
        }
        const Eigen::Vector3d p(c.x, c.y, c.z);
        if (p.norm() < min_range_ || ++valid % filter_num_ != 0) {
          continue;
        }
        times_.push_back(1e-9 * static_cast<double>(m->timebase + c.offset_time));
        pts_.push_back(p);
      }
      const auto t0 = std::chrono::steady_clock::now();
      const auto r = hopcopter_perception::deskew(times_, pts_, poses_, T_base_lidar_, dp_, world_pts_);
      if (r.status == DeskewStatus::kWait) {
        // Wait for the poses after the scan, as long as max_wait (on the host's clock, the clock
        // both stamps use).
        if (now().seconds() - r.t1 < max_wait_) {
          return;
        }
        drop(r.status, poses_.empty() ? std::nan("") : r.t1 - poses_.newest());
      } else if (r.status == DeskewStatus::kTooOld && r.t0 < first_pose_t_ + 1.0) {
        ++n_startup_;  // it began before the first Vicon pose arrived: not a fault
      } else if (r.status != DeskewStatus::kOk) {
        drop(r.status, r.status == DeskewStatus::kGap ? r.gap : std::nan(""));
      } else {
        publish(r);
        ms_sum_ += std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t0).count();
        pts_sum_ += static_cast<long>(world_pts_.size());
        ++n_ok_;
      }
      scans_.pop_front();
    }
  }

  void drop(DeskewStatus s, double detail)
  {
    ++n_drop_[static_cast<int>(s)];
    if (s == DeskewStatus::kGap) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Scan dropped: %.0f ms without a Vicon pose during it (max_gap %.0f ms)", 1e3 * detail,
        1e3 * dp_.max_gap);
    } else if (s == DeskewStatus::kWait) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Scan dropped: no Vicon pose after it within %.1f s (%s). Is hopcopter_state receiving "
        "Vicon? Is time_offset right?", max_wait_,
        std::isnan(detail) ? "no pose at all" : (std::to_string(1e3 * detail) + " ms ahead").c_str());
    } else if (s == DeskewStatus::kTooOld) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Scan dropped: older than the Vicon poses kept (3 s). Is time_offset right?");
    }
  }

  void publish(const hopcopter_perception::DeskewResult & r)
  {
    sensor_msgs::msg::PointCloud2 c;
    c.header.frame_id = world_;
    c.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(0.5e9 * (r.t0 + r.t1))),
        RCL_ROS_TIME);
    sensor_msgs::PointCloud2Modifier mod(c);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(world_pts_.size());
    sensor_msgs::PointCloud2Iterator<float> ix(c, "x"), iy(c, "y"), iz(c, "z");
    for (const auto & p : world_pts_) {
      *ix = static_cast<float>(p.x());
      *iy = static_cast<float>(p.y());
      *iz = static_cast<float>(p.z());
      ++ix;
      ++iy;
      ++iz;
    }
    pub_->publish(c);
  }

  void report()
  {
    const long dropped = n_drop_[1] + n_drop_[2] + n_drop_[3] + n_drop_[4] + n_startup_;
    if (n_ok_ == 0 && dropped == 0) {
      RCLCPP_INFO(get_logger(), "No scans yet (%zu Vicon poses buffered)", poses_.size());
      return;
    }
    RCLCPP_INFO(get_logger(), "%ld scans placed (%.0f points, %.1f ms mean); dropped: %ld for gaps in "
      "Vicon, %ld without a Vicon pose after them, %ld too old, %ld empty, %ld queue overflow, %ld "
      "from before the first Vicon pose",
      n_ok_, static_cast<double>(pts_sum_) / std::max(1L, n_ok_), ms_sum_ / std::max(1L, n_ok_),
      n_drop_[static_cast<int>(DeskewStatus::kGap)], n_drop_[static_cast<int>(DeskewStatus::kWait)],
      n_drop_[static_cast<int>(DeskewStatus::kTooOld)],
      n_drop_[static_cast<int>(DeskewStatus::kEmpty)], n_overflow_, n_startup_);
  }

  std::string world_, base_, lidar_;
  hopcopter_perception::DeskewParams dp_;
  double max_wait_, min_range_;
  int max_line_;
  int64_t filter_num_;
  hopcopter_perception::PoseBuffer poses_;
  Eigen::Isometry3d T_base_lidar_ = Eigen::Isometry3d::Identity();
  bool have_mount_ = false;
  std::deque<CustomMsg::SharedPtr> scans_;
  std::vector<double> times_;
  std::vector<Eigen::Vector3d> pts_, world_pts_;
  long n_ok_ = 0, pts_sum_ = 0, n_overflow_ = 0, n_startup_ = 0;
  double first_pose_t_ = std::nan("");
  long n_drop_[5] = {0, 0, 0, 0, 0};
  double ms_sum_ = 0.0;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<CustomMsg>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_, log_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ViconScanDeskew>());
  rclcpp::shutdown();
  return 0;
}
