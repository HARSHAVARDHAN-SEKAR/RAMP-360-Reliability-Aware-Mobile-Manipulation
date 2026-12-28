cmake_minimum_required(VERSION 3.16)
project(ramp_core VERSION 1.0.0 LANGUAGES CXX)

# ramp_core builds in two modes:
#   * inside a colcon/ament workspace (ROS 2 Jazzy), exporting ramp_core::ramp_core
#   * standalone with plain CMake (CI, quick experiments): cmake -S . -B build
# It has no ROS dependency, so the planner and the benchmark can be tested anywhere.

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP)
find_package(ament_cmake QUIET)

if(TARGET yaml-cpp::yaml-cpp)
  set(RAMP_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(RAMP_YAML_TARGET yaml-cpp)
endif()

add_library(ramp_core
  src/types.cpp
  src/ur_kinematics.cpp
  src/robot_model.cpp
  src/scene.cpp
  src/grasp_check.cpp
  src/execution_model.cpp
  src/planners.cpp
  src/scenario.cpp
  src/config.cpp
)
target_include_directories(ramp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(ramp_core PUBLIC Eigen3::Eigen ${RAMP_YAML_TARGET})

add_executable(ramp_benchmark apps/ramp_benchmark.cpp)
target_link_libraries(ramp_benchmark PRIVATE ramp_core)
if(OpenMP_CXX_FOUND)
  target_link_libraries(ramp_benchmark PRIVATE OpenMP::OpenMP_CXX)
endif()

add_executable(ramp_plan_once apps/ramp_plan_once.cpp)
target_link_libraries(ramp_plan_once PRIVATE ramp_core)

# ------------------------------------------------------------------ tests
set(RAMP_TESTS
  test/test_kinematics.cpp
  test/test_scene.cpp
  test/test_planners.cpp
  test/test_view_score.cpp
)

if(ament_cmake_FOUND)
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(ramp_core_tests ${RAMP_TESTS})
    target_link_libraries(ramp_core_tests ramp_core)
  endif()

  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ramp_core EXPORT export_ramp_core
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(TARGETS ramp_benchmark ramp_plan_once DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
  ament_export_targets(export_ramp_core HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 yaml-cpp)
  ament_package()
else()
  include(CTest)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    add_executable(ramp_core_tests ${RAMP_TESTS})
    target_link_libraries(ramp_core_tests PRIVATE ramp_core GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(ramp_core_tests)
  endif()
endif()
