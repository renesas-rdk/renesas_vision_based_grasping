cmake_minimum_required(VERSION 3.8)
project(renesas_vision_based_grasping)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
  launch
  config
  trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
