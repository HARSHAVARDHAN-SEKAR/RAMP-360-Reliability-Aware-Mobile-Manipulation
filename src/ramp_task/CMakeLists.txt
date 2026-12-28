cmake_minimum_required(VERSION 3.16)
project(ramp_task)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS ramp_task/goal_error_study.py DESTINATION lib/${PROJECT_NAME})
ament_package()
