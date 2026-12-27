cmake_minimum_required(VERSION 3.8)
project(rrr_arm)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(xacro REQUIRED)
find_package(gazebo_ros REQUIRED)

install(DIRECTORY
  urdf
  launch
  config
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
