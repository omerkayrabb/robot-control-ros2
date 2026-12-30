# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance; EE451 Project 1.
# Build the retained C++ environment and install the Python robot controllers.
cmake_minimum_required(VERSION 3.8)
project(rpbot)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)

# The course coding guideline requires implementation outside main and headers.
add_library(environment_support STATIC src/environment.cpp src/model_spawner.cpp)
target_compile_features(environment_support PUBLIC cxx_std_17)
target_include_directories(environment_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(environment_support rclcpp ros_gz_interfaces ament_index_cpp)

foreach(node_name ball_node hard_ball_node)
  add_executable(${node_name} src/${node_name}.cpp)
  target_link_libraries(${node_name} environment_support)
  ament_target_dependencies(${node_name} rclcpp)
endforeach()

# The obsolete random controller is replaced by the submitted Python controllers.
install(TARGETS ball_node hard_ball_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models urdf worlds docs tests
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/striker_controller.py scripts/bonus_controller.py
  scripts/bonus_geometry.py scripts/round_manager.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
