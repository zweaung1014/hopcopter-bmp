// Publishes a scenario's known 2.5D map (scenarios.hpp) as grid_map_msgs/GridMap on `topic`
// (/elevation_map, or /elevation_map_known as the LiDAR map's reference), transient_local and
// republished at publish_rate. Cells at or above map.obstacle_height_threshold go out as NaN in
// "elevation", which the planner reads as Map2D5::OBSTACLE.

#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include "elevation_map_publisher/scenarios.hpp"

using elevation_map_publisher::reference_z;
using elevation_map_publisher::Scenario;

class ElevationMapPublisher : public rclcpp::Node
{
public:
  ElevationMapPublisher()
  : Node("elevation_map_publisher")
  {
    scenario_ = this->declare_parameter("scenario", std::string("low_wall"));
    const auto & table = elevation_map_publisher::scenarios();
    const auto it = table.find(scenario_);
    if (it == table.end()) {
      RCLCPP_FATAL(this->get_logger(), "Unknown scenario '%s'", scenario_.c_str());
      throw std::runtime_error("unknown scenario");
    }
    const Scenario & s = it->second;
    size_x_ = this->declare_parameter("map.size_x", s.size_x);
    size_y_ = this->declare_parameter("map.size_y", s.size_y);
    resolution_ = this->declare_parameter("map.resolution", 0.1);
    origin_x_ = this->declare_parameter("map.origin_x", s.origin_x);
    origin_y_ = this->declare_parameter("map.origin_y", s.origin_y);
    frame_id_ = this->declare_parameter("map.frame_id", std::string("world"));
    default_z_ = this->declare_parameter("map.default_z", 0.0);
    obstacle_height_threshold_ =
      this->declare_parameter("map.obstacle_height_threshold", 5.0);
    // Wall geometry in WORLD coordinates (y unbounded: full map width).
    wall_height_ = this->declare_parameter("wall.height", 0.4);
    wall_x_min_ = this->declare_parameter("wall.x_min", 2.5);
    wall_x_max_ = this->declare_parameter("wall.x_max", 2.7);
    publish_rate_ = this->declare_parameter("publish_rate", 1.0);
    // /elevation_map_known when the LiDAR mapper publishes /elevation_map
    topic_ = this->declare_parameter("topic", std::string("/elevation_map"));

    buildMap();

    // transient_local for late joiners; the republish covers volatile subscribers (RViz)
    pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
      topic_, rclcpp::QoS(1).transient_local());
    publishMap();

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { publishMap(); });

    RCLCPP_INFO(this->get_logger(),
      "Publishing '%s' elevation map on %s: %.1fx%.1f m @ %.2f m, origin (%.2f, %.2f); "
      "reference goal (%.2f, %.2f)",
      scenario_.c_str(), topic_.c_str(), size_x_, size_y_, resolution_, origin_x_, origin_y_,
      s.goal_x, s.goal_y);
  }

private:
  void buildMap()
  {
    map_ = grid_map::GridMap({"elevation"});
    map_.setFrameId(frame_id_);
    // Centre-based geometry on the planner's Map2D5 cell-centre lattice
    map_.setGeometry(
      grid_map::Length(size_x_, size_y_), resolution_,
      grid_map::Position(origin_x_ + size_x_ / 2.0, origin_y_ + size_y_ / 2.0));

    const double eps = 1e-9;  // paint_region's center-inclusion rule
    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
      grid_map::Position pos;
      map_.getPosition(*it, pos);
      double z = default_z_;
      if (scenario_ == "low_wall") {
        if (pos.x() >= wall_x_min_ - eps && pos.x() < wall_x_max_ - eps) {
          z = wall_height_;
        }
      } else if (scenario_ != "flat" && scenario_ != "lab_flat") {
        z = default_z_ + reference_z(scenario_, pos.x() - origin_x_, pos.y() - origin_y_);
      }
      if (z >= obstacle_height_threshold_) {
        z = std::numeric_limits<double>::quiet_NaN();  // OBSTACLE: infinite column
      }
      map_.at("elevation", *it) = static_cast<float>(z);
    }
  }

  void publishMap()
  {
    map_.setTimestamp(this->now().nanoseconds());
    auto msg = grid_map::GridMapRosConverter::toMessage(map_);
    pub_->publish(std::move(msg));
  }

  double size_x_, size_y_, resolution_, origin_x_, origin_y_;
  double default_z_, obstacle_height_threshold_;
  double wall_height_, wall_x_min_, wall_x_max_;
  double publish_rate_;
  std::string frame_id_, scenario_, topic_;

  grid_map::GridMap map_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ElevationMapPublisher>());
  rclcpp::shutdown();
  return 0;
}
