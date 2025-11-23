cmake_minimum_required(VERSION 3.10)
project(rts_orbslam3)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Optionally add ORB_SLAM3 from third_party if present
set(ORB_SLAM3_THIRDPARTY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3)
if(EXISTS ${ORB_SLAM3_THIRDPARTY_DIR}/CMakeLists.txt)
  message(STATUS "Found third_party ORB_SLAM3 at ${ORB_SLAM3_THIRDPARTY_DIR}")
  add_subdirectory(${ORB_SLAM3_THIRDPARTY_DIR} ORB_SLAM3_build EXCLUDE_FROM_ALL)
  set(ORB_SLAM3_LIB ORB_SLAM3)
  set(ORB_SLAM3_INCLUDE_DIRS ${ORB_SLAM3_THIRDPARTY_DIR}/include)
  set(ORB_SLAM3_ROOT_DIR ${ORB_SLAM3_THIRDPARTY_DIR})
else()
  message(WARNING "third_party/ORB_SLAM3 not found. Expecting system installation and environment variables.")
  find_path(ORB_SLAM3_INCLUDE_DIRS NAMES System.h PATHS $ENV{ORB_SLAM3_DIR}/include PATH_SUFFIXES ORB_SLAM3)
  find_library(ORB_SLAM3_LIB NAMES ORB_SLAM3 PATHS $ENV{ORB_SLAM3_DIR}/lib)
  set(ORB_SLAM3_ROOT_DIR $ENV{ORB_SLAM3_DIR})
  if(NOT ORB_SLAM3_LIB OR NOT ORB_SLAM3_INCLUDE_DIRS)
    message(FATAL_ERROR "ORB_SLAM3 not found. Clone into rts_ws/src/third_party/ORB_SLAM3 or set ORB_SLAM3_DIR.")
  endif()
endif()

include_directories(
  /home/kobybutler/rts_dev/Racing-the-Sun-Autonomously/rts_ws/src/third_party/ORB_SLAM3/Thirdparty/Sophus
  include
  ${ORB_SLAM3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${ORB_SLAM3_ROOT_DIR}
)

add_executable(three_cam_node
  src/three_cam_node.cpp
  src/mono_tracker.cpp
)
ament_target_dependencies(three_cam_node rclcpp sensor_msgs cv_bridge image_transport geometry_msgs nav_msgs tf2_ros)

target_link_libraries(three_cam_node
  ${ORB_SLAM3_LIB}
  ${OpenCV_LIBS}
)

install(TARGETS three_cam_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch params DESTINATION share/${PROJECT_NAME})

ament_package()

add_executable(mono_cam_node
  src/mono_cam_node.cpp
  src/mono_tracker.cpp
)
ament_target_dependencies(mono_cam_node rclcpp sensor_msgs cv_bridge image_transport geometry_msgs nav_msgs tf2_ros)
target_link_libraries(mono_cam_node ${ORB_SLAM3_LIB} ${OpenCV_LIBS})
install(TARGETS mono_cam_node DESTINATION lib/${PROJECT_NAME})

# --- RTS fix: ensure ORB_SLAM3 headers are on the include path ---
target_include_directories(mono_cam_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/include/CameraModels
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/Thirdparty/Sophus/include
)

target_include_directories(three_cam_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/include/CameraModels
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3/Thirdparty/Sophus/include
)
# --- end RTS fix ---
