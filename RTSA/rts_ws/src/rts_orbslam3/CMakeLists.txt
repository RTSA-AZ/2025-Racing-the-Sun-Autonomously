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

# --- ORB_SLAM3 third-party ---
set(ORB_SLAM3_THIRDPARTY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ORB_SLAM3)

if(EXISTS ${ORB_SLAM3_THIRDPARTY_DIR}/CMakeLists.txt)
  message(STATUS "Using bundled ORB_SLAM3")
  add_subdirectory(${ORB_SLAM3_THIRDPARTY_DIR} ORB_SLAM3_build EXCLUDE_FROM_ALL)
  set(ORB_SLAM3_LIB ORB_SLAM3)
  set(ORB_SLAM3_INCLUDE_DIRS ${ORB_SLAM3_THIRDPARTY_DIR}/include)
  set(ORB_SLAM3_ROOT_DIR ${ORB_SLAM3_THIRDPARTY_DIR})
else()
  message(FATAL_ERROR "ORB_SLAM3 not found: clone into rts_ws/src/third_party/ORB_SLAM3")
endif()

# --- Executable: mono_cam_node ---
add_executable(mono_cam_node
  src/mono_cam_node.cpp
  src/mono_tracker.cpp
)

ament_target_dependencies(mono_cam_node
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  geometry_msgs
  nav_msgs
  tf2_ros
)

target_include_directories(mono_cam_node PUBLIC
  include
  ${ORB_SLAM3_INCLUDE_DIRS}
  ${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus/include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(mono_cam_node
  ${ORB_SLAM3_LIB}
  ${OpenCV_LIBS}
)

install(TARGETS mono_cam_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
