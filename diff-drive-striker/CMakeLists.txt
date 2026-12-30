cmake_minimum_required(VERSION 3.8)
project(turtlebot_striker)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)

include_directories(include)

add_executable(field_node src/field_node.cpp)
ament_target_dependencies(field_node
  rclcpp
  geometry_msgs
  ros_gz_interfaces
  ament_index_cpp
)

add_executable(sample_velocities src/sample_velocities.cpp)
ament_target_dependencies(sample_velocities
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

add_executable(striker_controller
  src/striker_controller.cpp
  src/striker_controller_main.cpp
)
ament_target_dependencies(striker_controller
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

install(TARGETS
  striker_controller
  field_node
  sample_velocities
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  meshes
  models
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
