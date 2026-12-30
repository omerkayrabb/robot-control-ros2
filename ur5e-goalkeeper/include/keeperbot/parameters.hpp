/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Named constants, model dimensions, numerical and ROS parameters.
*/
#pragma once
#include <array>
#include <cstddef>

namespace keeperbot {
inline constexpr std::size_t kDof = 6;
inline constexpr std::size_t kSpace = 3;
inline constexpr double kZero = 0.0;
inline constexpr double kOne = 1.0;
inline constexpr double kTwo = 2.0;
inline constexpr double kHalf = 0.5;
inline constexpr double kHalfSqrtTwo = 0.70710678118654752440;
inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kEpsilon = 1.0e-10;
inline constexpr double kSmallAngle = 1.0e-6;
inline constexpr double kOrientationWeight = 0.25;
inline constexpr double kDamping = 0.025;
inline constexpr double kMaxIkStep = 0.18;
inline constexpr double kPositionTolerance = 0.002;
inline constexpr double kRotationTolerance = 0.015;
inline constexpr int kIkIterations = 160;
inline constexpr int kLineSearchSteps = 8;
inline constexpr std::size_t kPathSamples = 24;
inline constexpr std::size_t kSeedCount = 5;
inline constexpr std::size_t kSeedOffset = 2;
inline constexpr double kPlanePreference = 0.5;
inline constexpr std::array<double, kDof> kA{{0.0, -0.425, -0.3922, 0.0, 0.0, 0.0}};
inline constexpr std::array<double, kDof> kD{{0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996}};
inline constexpr std::array<double, kDof> kAlpha{{kPi / 2.0, 0.0, 0.0, kPi / 2.0, -kPi / 2.0, 0.0}};
inline constexpr std::array<double, kDof> kLower{{-2.0 * kPi, -2.0 * kPi, -kPi, -2.0 * kPi, -2.0 * kPi, -2.0 * kPi}};
inline constexpr std::array<double, kDof> kUpper{{2.0 * kPi, 2.0 * kPi, kPi, 2.0 * kPi, 2.0 * kPi, 2.0 * kPi}};
inline constexpr std::array<double, kDof> kReady{{0.495, -1.523, -2.441, 3.964, -1.075, 1.571}};
inline constexpr double kBaseX = 4.0;
inline constexpr double kGloveOffset = 0.01;
inline constexpr double kGloveTip = 0.110;
inline constexpr double kPalmHalfWidth = 0.0425;
inline constexpr double kPalmHalfLength = 0.045;
inline constexpr double kPalmHalfThickness = 0.01;
inline constexpr double kGroundClearance = 0.015;
inline constexpr double kLinkClearance = 0.065;
inline constexpr double kBallRadius = 0.1;
inline constexpr double kMinHandHeight = 0.145;
inline constexpr double kMaxHandHeight = 0.65;
inline constexpr double kGoalHalfWidth = 0.90;
inline constexpr double kGoalHeight = 1.40;
inline constexpr std::array<double, 3> kInterceptPlanes{{3.65, 3.75, 3.55}};
inline constexpr std::array<double, 3> kSeedPanOffsets{{0.0, -0.8, 0.8}};
inline constexpr double kMinForwardSpeed = 0.08;
inline constexpr double kMaxBallSpeed = 20.0;
inline constexpr double kResetJump = 0.8;
inline constexpr double kMaxSampleGap = 0.30;
inline constexpr double kBallTimeout = 0.30;
inline constexpr double kJointTimeout = 0.25;
inline constexpr double kPredictionHorizon = 12.0;
inline constexpr double kMinFitSpan = 0.075;
inline constexpr std::size_t kMinSamples = 3;
inline constexpr std::size_t kFitSamples = 5;
inline constexpr double kMaxFitResidual = 0.025;
inline constexpr double kReplanSeconds = 0.10;
inline constexpr double kTargetDeadband = 0.012;
inline constexpr double kPassedMargin = 0.15;
inline constexpr double kMinimumTimeToContact = 0.08;
inline constexpr double kMotionSettlingTime = 0.12;
inline constexpr double kMotionGain = 8.0;
inline constexpr double kJointSpeed = 2.6;
inline constexpr double kJointAcceleration = 10.0;
// Gazebo gain 0.01 x 1000 Hz = 10 s^-1. Must match keeper URDF and YAML.
inline constexpr double kActuatorGain = 10.0;
inline constexpr double kControlPeriod = 0.01;
inline constexpr double kMaxControlGap = 0.10;
inline constexpr double kPreaimDistance = 0.40;
inline constexpr double kPreaimTolerance = 0.08;
inline constexpr double kFootReadyTolerance = 0.05;
inline constexpr double kShooterMinReach = 0.50;
inline constexpr int kQueueDepth = 10;
inline constexpr int kCommandQueue = 1;
inline constexpr int kSuccessExit = 0;
inline constexpr int kFailureExit = 1;
inline constexpr int kLogThrottleMs = 2000;
inline constexpr char kNodeName[] = "keeper_node";
inline constexpr char kBallTopic[] = "/model/ball/pose";
inline constexpr char kSpawnTopic[] = "/ball/spawn_position";
inline constexpr char kJointTopic[] = "/ur5e/joint_states";
inline constexpr char kShooterJointTopic[] = "/rpbot/joint_states";
inline constexpr char kCommandTopic[] = "/ur5e/arm_controller/commands";
inline constexpr char kTargetTopic[] = "/keeper/target";
inline constexpr char kStateTopic[] = "/keeper/state";
inline constexpr char kPreaimParameter[] = "preaim_from_shooter";
inline constexpr bool kPreaimDefault = true;
inline constexpr char kWorldFrame[] = "world";
inline constexpr char kInvalidJoints[] = "Invalid or incomplete joint feedback; command withheld.";
inline constexpr char kStartupLog[] = "Keeper ready: live ball tracking, DH + damped IK; waiting for feedback.";
inline constexpr char kErrorFormat[] = "%s";
inline constexpr char kWaiting[] = "WAITING_FOR_FEEDBACK";
inline constexpr char kObserving[] = "OBSERVING";
inline constexpr char kPreaim[] = "PREAIM";
inline constexpr char kIntercept[] = "INTERCEPT";
inline constexpr char kUnreachable[] = "UNREACHABLE_OR_UNSAFE";
inline constexpr char kTooLate[] = "TOO_LATE";
inline constexpr char kStale[] = "STALE_BALL_HOLD";
inline constexpr char kPassed[] = "BALL_PASSED_HOLD";
inline constexpr char kPoseLog[] = "%s target=(%.3f, %.3f, %.3f), IK error=%.4f m";
inline constexpr std::array<const char *, kDof> kJointNames{{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"}};
inline constexpr std::array<const char *, 4> kShooterJointNames{{"joint1_base_rotation", "joint2_extension", "joint3_yaw", "joint4_kick"}};
}  // namespace keeperbot
