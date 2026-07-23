cmake_minimum_required(VERSION 3.8)
project(renesas_vision_based_grasping)

find_package(ament_cmake REQUIRED)

# Product selection
if(NOT DEFINED PRODUCT AND DEFINED ENV{PRODUCT})
  set(PRODUCT "$ENV{PRODUCT}")
endif()

string(TOUPPER "${PRODUCT}" _product)
if(_product STREQUAL "V4H")
  set(GRASPING_PLATFORM "rcar")
elseif(_product STREQUAL "V2H")
  set(GRASPING_PLATFORM "rzv")
elseif(_product STREQUAL "")
  message(FATAL_ERROR
    "PRODUCT is not set. Set it to V2H or V4H (environment variable, or "
    "-DPRODUCT=... on the CMake command line).")
else()
  message(FATAL_ERROR "Unknown PRODUCT '${PRODUCT}'. Expected V2H or V4H.")
endif()
message(STATUS "${PROJECT_NAME}: PRODUCT=${_product} -> platform '${GRASPING_PLATFORM}'")

# Common files; platform-specific perception launch files are
# installed conditionally below based on PRODUCT.
install(
  DIRECTORY
  launch
  config
  trees
  DESTINATION share/${PROJECT_NAME}
  PATTERN "perception_realsense_camera.launch.py" EXCLUDE
  PATTERN "perception_realsense_camera_rcar.launch.py" EXCLUDE
)

if(GRASPING_PLATFORM STREQUAL "rcar")
  install(FILES launch/perception_realsense_camera_rcar.launch.py
    DESTINATION share/${PROJECT_NAME}/launch
  )
else()
  install(FILES launch/perception_realsense_camera.launch.py
    DESTINATION share/${PROJECT_NAME}/launch
  )
endif()

ament_package()
