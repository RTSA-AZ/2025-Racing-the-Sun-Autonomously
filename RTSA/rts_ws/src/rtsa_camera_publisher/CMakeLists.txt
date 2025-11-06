cmake_minimum_required(VERSION 3.5)
project(rtsa_camera_publisher)

find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    rtsa_camera_publisher/record_and_publish_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

