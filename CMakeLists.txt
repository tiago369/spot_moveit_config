cmake_minimum_required(VERSION 3.8)
project(spot_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(control_msgs REQUIRED)
find_package(bosdyn_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/arm_cartesian_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arm_cartesian_bridge
)

ament_package()
