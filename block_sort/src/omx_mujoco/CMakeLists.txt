cmake_minimum_required(VERSION 3.8)
project(omx_mujoco)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/demo_motion.sh DESTINATION lib/${PROJECT_NAME})

ament_package()
