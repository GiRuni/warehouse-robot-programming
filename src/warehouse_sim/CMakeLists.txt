cmake_minimum_required(VERSION 3.16)
project(warehouse_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds models urdf config rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
