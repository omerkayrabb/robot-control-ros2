/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: Minimal entry point for the hard_ball_node executable.
Original environment logic: supplied EE451 rpbot package.
*/

#include "hard_ball_node.hpp"

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Delegate the environment implementation to its separate source file.
Input: argc and argv: ROS command-line arguments.
Output: Process exit status.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/
int main(int argc, char **argv)
{
    return run_environment(argc, argv, hard_ball_node_parameters::kWithObstacle);
}
