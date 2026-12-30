/*
Date: 22.11.2026
Developed by: Ömer Kayra Bekar
Project: EE451 Project 3 - Differential-drive ball striker
Summary: Start the ROS 2 ball-striking velocity controller node.
*/
#include "turtlebot_striker/striker_controller_main.hpp"

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StrikerController>());
  rclcpp::shutdown();
  return 0;
}
