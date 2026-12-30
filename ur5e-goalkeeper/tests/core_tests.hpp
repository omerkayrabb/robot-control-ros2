/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2
Summary: Offline verification declarations and deterministic test constants.
*/
#pragma once
#include "keeperbot/tracker.hpp"
namespace keeperbot {
inline constexpr double kTestTolerance = 1e-7;
inline constexpr double kDifferenceStep = 1e-6;
inline constexpr double kJacobianTolerance = 2e-6;
inline constexpr double kSamplePeriod = 0.05;
inline constexpr int kRoundTripCases = 80;
inline constexpr int kTrackingCases = 6;
inline constexpr double kTestSeedAmplitude = 0.08;
inline constexpr double kTestPoseAmplitude = 0.20;
inline constexpr double kTestMotionSpeed = 1.5;
inline constexpr double kTestLateralSpeed = 0.10;
inline constexpr Vector3 kTestBallStart{{1.1, 0.1, 0.1}};
inline constexpr Vector3 kTestVelocity{{1.5, 0.1, 0.0}};
inline constexpr Vector3 kImpossiblePosition{{10.0, 10.0, 10.0}};
inline constexpr double kTestFastSpeed = 18.0;
inline constexpr double kTestGap = 2.0;
inline constexpr char kFailedPrefix[] = "FAILED: ";
inline constexpr char kPassedPrefix[] = "PASS: ";
inline constexpr char kNewline[] = "\n";
inline constexpr char kReadyLabel[] = "URDF ready palm position and facing direction";
inline constexpr char kJacobianLabel[] = "Geometric Jacobian versus finite differences";
inline constexpr char kRoundTripLabel[] = "80 full-pose FK/IK round trips";
inline constexpr char kImpossibleLabel[] = "Unreachable target rejected";
inline constexpr char kRotationPiLabel[] = "Rotation logarithm at 180 degrees";
inline constexpr char kTrackLabel[] = "Least-squares velocity with actual timestamps";
inline constexpr char kResetLabel[] = "Respawn, time reversal, gap and nonfinite input";
inline constexpr char kPlannerLabel[] = "Intercept planner, back-travel, stale and too-late rejection";
inline constexpr char kGridLabel[] = "Central goal grid (-0.7 to +0.7 m) reachable";
inline constexpr char kClearanceLabel[] = "Ground clearance and joint limits";
inline constexpr char kSingularLabel[] = "Singular Jacobian remains finite";
inline constexpr char kMotionLabel[] = "1000-Hz actuator model tracks bounded commands";
inline constexpr Vector3 kReadyPalm{{3.61010412, 0.0002583822, 0.199915949}};
inline constexpr double kGridStart = -0.7;
inline constexpr double kGridEnd = 0.7;
inline constexpr double kGridStep = 0.1;
inline constexpr double kIntegrationStep = 0.001;
inline constexpr double kModelDuration = 3.0;
inline constexpr double kModelPositionTolerance = 0.005;
int run_core_tests();
void expect(bool condition, const char * label, int & failures);
}
