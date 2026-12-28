# Developer tool, not built by colcon (COLCON_IGNORE).  Build it manually:
#   cmake -S . -B build && cmake --build build
cmake_minimum_required(VERSION 3.16)
project(srdf_collision_matrix CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(moveit_core REQUIRED)
find_package(urdfdom REQUIRED)
find_package(srdfdom REQUIRED)
add_executable(collision_matrix collision_matrix.cpp)
target_link_libraries(collision_matrix moveit_core::moveit_planning_scene
  moveit_core::moveit_robot_model moveit_core::moveit_robot_state
  moveit_core::moveit_collision_detection_fcl srdfdom::srdfdom urdfdom::urdfdom_model)
