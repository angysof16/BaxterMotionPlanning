cmake_minimum_required(VERSION 3.8)
project(baxter_real)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(PROGRAMS
  scripts/baxter_bridge.py
  scripts/camera_relay.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
