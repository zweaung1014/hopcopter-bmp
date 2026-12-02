cmake_minimum_required(VERSION 3.8)
project(ballistic_motion_planner)

# Default to an optimized build: unoptimized, the A* runs about 3x slower
# (10.6 s vs 3.1 s for one low_wall goal). An explicit
# -DCMAKE_BUILD_TYPE=... still wins.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hopcopter_msgs REQUIRED)
# plan_check's partial-map cases use the scenarios' known maps (header-only)
find_package(elevation_map_publisher REQUIRED)

# Pure C++ planner core — no ROS dependencies, testable standalone.
# NOTE: never add -ffast-math; speed binning relies on the default FP
# environment (round-half-to-even) to match the Python reference.
add_library(ballistic_core STATIC
  src/map2d5.cpp
  src/ballistic_physics.cpp
  src/hopping_astar.cpp
  src/frontier.cpp
  src/replan_core.cpp)
target_compile_features(ballistic_core PUBLIC cxx_std_17)
target_include_directories(ballistic_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# The planner core for other packages: hopcopter_perception's replan_loop_check runs the
# replanning loop offline against its simulated LiDAR (docs/faster_replanning_plan_v2.md).
set_target_properties(ballistic_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ballistic_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME})
ament_export_include_directories(include)

add_executable(ballistic_planner_node src/ballistic_planner_node.cpp)
target_link_libraries(ballistic_planner_node ballistic_core)
ament_target_dependencies(ballistic_planner_node
  rclcpp grid_map_core grid_map_ros grid_map_msgs visualization_msgs geometry_msgs
  ament_index_cpp hopcopter_msgs)

add_executable(ballistic_parity_test src/parity_main.cpp)
target_link_libraries(ballistic_parity_test ballistic_core)

# Offline check of the momentum_aware planner (stage 3 of docs/follow_planner_plan.md).
add_executable(ballistic_plan_check src/plan_check_main.cpp)
target_link_libraries(ballistic_plan_check ballistic_core elevation_map_publisher::scenarios)

install(TARGETS ballistic_planner_node ballistic_parity_test ballistic_plan_check
  DESTINATION lib/${PROJECT_NAME})

# Renders the node's per-plan JSON snapshot to a PNG (launched by the node).
install(PROGRAMS scripts/visualize_planned_path.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
