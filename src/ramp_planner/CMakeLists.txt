cmake_minimum_required(VERSION 3.16)
project(ramp_planner)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ramp_core REQUIRED)
find_package(ramp_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(base_placement_node src/base_placement_node.cpp)
target_link_libraries(base_placement_node
  ramp_core::ramp_core
  rclcpp::rclcpp
  ${ramp_interfaces_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  ${visualization_msgs_TARGETS}
  ament_index_cpp::ament_index_cpp)

install(TARGETS base_placement_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
