/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: Named parameters for the retained C++ environment nodes.
Original environment logic: supplied EE451 rpbot package.
*/

#pragma once
#include <chrono>

namespace environment_parameters {
inline constexpr char kPackageName[] = "rpbot";
inline constexpr char kBallModelName[] = "ball";
inline constexpr char kObstacleModelName[] = "obstacle";
inline constexpr char kBallModelPath[] = "/models/ball.sdf";
inline constexpr char kObstacleModelPath[] = "/models/obstacle.sdf";
inline constexpr char kCreateService[] = "/world/default/create";
inline constexpr char kRemoveService[] = "/world/default/remove";
inline constexpr char kBallNodeName[] = "ball_mover";
inline constexpr char kHardNodeName[] = "hard_ball_mover";
inline constexpr char kSpawnPrefix[] = "spawn ";
inline constexpr char kRemovePrefix[] = "remove ";
inline constexpr char kWaitingLog[] = "Waiting for Gazebo service to %s...";
inline constexpr char kPendingLog[] = "Still waiting for Gazebo to %s...";
inline constexpr char kRetryLog[] = "Gazebo could not %s; retrying in 1 second.";
inline constexpr char kBallLog[] = "New ball position: %f, %f";
inline constexpr char kHardLog[] = "New ball position: %f, %f; obstacle: %f, %f";
inline constexpr double kBallRadius = 0.10;
inline constexpr double kBallXMin = 1.0;
inline constexpr double kBallXMax = 1.2;
inline constexpr double kBallYMin = -0.5;
inline constexpr double kBallYMax = 0.5;
inline constexpr double kObstacleOffset = 0.70;
inline constexpr double kObstacleZ = 0.0;
inline constexpr double kQuaternionIdentityW = 1.0;
inline constexpr double kRoundPeriodSeconds = 60.0;
inline constexpr int kSuccessExitCode = 0;
inline constexpr std::chrono::seconds kServiceWait{1};
inline constexpr std::chrono::seconds kResponseWait{5};
inline constexpr std::chrono::seconds kRetryWait{1};
}  // namespace environment_parameters
