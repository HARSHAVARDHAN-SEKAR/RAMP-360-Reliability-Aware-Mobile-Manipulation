cmake_minimum_required(VERSION 3.16)
project(ramp_perception)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ramp_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

# The geometry (segmentation, top face, minimum-area rectangle) is ROS-free and unit-tested.
add_library(box_fit STATIC src/box_fit.cpp)
target_include_directories(box_fit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(box_fit PUBLIC Eigen3::Eigen)

add_executable(box_detector_node src/box_detector_node.cpp)
target_link_libraries(box_detector_node
  box_fit
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${ramp_interfaces_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_eigen::tf2_eigen)

install(TARGETS box_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_box_fit test/test_box_fit.cpp)
  target_link_libraries(test_box_fit box_fit)
endif()

ament_package()
