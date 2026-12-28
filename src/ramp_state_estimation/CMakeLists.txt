cmake_minimum_required(VERSION 3.16)
project(ramp_state_estimation)

set(CMAKE_CXX_STANDARD 17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ramp_interfaces REQUIRED)

add_executable(localization_health_node src/localization_health_node.cpp)
target_link_libraries(localization_health_node
  rclcpp::rclcpp ${geometry_msgs_TARGETS} ${ramp_interfaces_TARGETS})

install(TARGETS localization_health_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
