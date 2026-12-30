/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: Original scene placement, shared by normal and hard C++ nodes.
Original environment logic: supplied EE451 rpbot package.
*/

#include "environment.hpp"
#include "environment_parameters.hpp"
#include "model_spawner.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cstdlib>
#include <ctime>
#include <string>

namespace params = environment_parameters;

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Sample the original uniform coordinate expression.
Input: lower, upper: coordinate limits in metres.
Output: Sampled coordinate in metres.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

double sample_coordinate(double lower, double upper)
{
    const double fraction = static_cast<double>(std::rand()) / RAND_MAX;
    return lower + fraction * (upper - lower);
}

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Remove old models, place the next scene, and wait in simulation time.
Input: node: ROS node; with_obstacle: select the original hard environment.
Output: No value; scene service calls and information logs.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

void run_environment_rounds(const rclcpp::Node::SharedPtr &node, bool with_obstacle)
{
    ModelSpawner spawner(node);
    const auto clock = node->get_clock();
    const std::string share =
        ament_index_cpp::get_package_share_directory(params::kPackageName);
    const std::string ball_file = share + params::kBallModelPath;
    const std::string obstacle_file = share + params::kObstacleModelPath;
    bool ball_spawned = false;
    bool running = true;

    // A single loop condition handles shutdown and service failures.
    while (rclcpp::ok() && running)
    {
        const double ball_x = sample_coordinate(params::kBallXMin, params::kBallXMax);
        const double ball_y = sample_coordinate(params::kBallYMin, params::kBallYMax);

        // Complete removal before spawning; the first round has nothing to remove.
        if (ball_spawned && with_obstacle)
        {
            running = spawner.remove(params::kObstacleModelName);
        }
        if (running && ball_spawned)
        {
            running = spawner.remove(params::kBallModelName);
        }
        if (running)
        {
            running = spawner.spawn(params::kBallModelName, ball_file,
                                    ball_x, ball_y, params::kBallRadius);
        }
        if (running && with_obstacle)
        {
            running = spawner.spawn(params::kObstacleModelName, obstacle_file,
                                    ball_x + params::kObstacleOffset,
                                    ball_y, params::kObstacleZ);
        }

        // Log only completed scene updates, then follow the simulation clock.
        if (running)
        {
            if (with_obstacle)
            {
                RCLCPP_INFO(node->get_logger(), params::kHardLog, ball_x, ball_y,
                            ball_x + params::kObstacleOffset, ball_y);
            }
            else
            {
                RCLCPP_INFO(node->get_logger(), params::kBallLog, ball_x, ball_y);
            }
            ball_spawned = true;
            running = clock->wait_until_started();
        }
        if (running)
        {
            running = clock->sleep_for(
                rclcpp::Duration::from_seconds(params::kRoundPeriodSeconds));
        }
    }
}

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Initialize ROS and random seed, run the selected scene, and clean up.
Input: argc, argv: ROS arguments; with_obstacle: mode selection.
Output: Successful process exit code after normal termination.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

int run_environment(int argc, char **argv, bool with_obstacle)
{
    rclcpp::init(argc, argv);
    const auto node = rclcpp::Node::make_shared(
        with_obstacle ? params::kHardNodeName : params::kBallNodeName);
    std::srand(static_cast<unsigned int>(std::time(nullptr)));
    run_environment_rounds(node, with_obstacle);
    rclcpp::shutdown();
    return params::kSuccessExitCode;
}
