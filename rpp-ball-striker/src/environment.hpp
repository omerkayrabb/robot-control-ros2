/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: Declarations for the shared C++ ball environment implementation.
Original environment logic: supplied EE451 rpbot package.
*/

#pragma once
#include <rclcpp/rclcpp.hpp>

// Initialize ROS, run the requested original environment, then shut down.
int run_environment(int argc, char **argv, bool with_obstacle);
// Perform original remove/create/wait cycles until shutdown or a failure.
void run_environment_rounds(const rclcpp::Node::SharedPtr &node, bool with_obstacle);
// Map a pseudo-random sample into the inclusive input bounds.
double sample_coordinate(double lower, double upper);
