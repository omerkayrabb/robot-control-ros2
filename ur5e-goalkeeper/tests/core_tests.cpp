/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of core_tests; see its matching header and report.
*/
#include "core_tests.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
namespace keeperbot {
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Record a named deterministic test result.
Input: Boolean result, named label and failure accumulator.
Output: Printed verdict and updated failure count.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void expect(bool condition, const char * label, int & failures) {
    std::cout << (condition ? kPassedPrefix : kFailedPrefix) << label << kNewline;
    if (!condition) {
        ++failures;
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Exercise core mathematics and failure handling.
Input: Deterministic test parameters declared in core_tests.hpp.
Output: Exit status reflecting every assertion.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
int run_core_tests() {
    int failures = 0;
    const Chain ready = forward(kReady);
    expect(norm(subtract(ready.hand.position, kReadyPalm)) < kTestTolerance && ready.hand.rotation[0][2] < -kOne + kSmallAngle, kReadyLabel, failures);
    const Matrix6 analytic = jacobian(ready);
    bool correct_jacobian = true;
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        Joints changed = kReady;
        changed[joint] += kDifferenceStep;
        const Pose shifted = forward(changed).hand;
        const Vector3 dp = scale(subtract(shifted.position, ready.hand.position), kOne / kDifferenceStep);
        const Vector3 dr = scale(rotation_error(shifted.rotation, ready.hand.rotation), kOne / kDifferenceStep);
        for (std::size_t axis = 0; axis < kSpace; ++axis) {
            correct_jacobian = correct_jacobian && std::abs(dp[axis] - analytic[axis][joint]) < kJacobianTolerance && std::abs(dr[axis] - analytic[axis + kSpace][joint]) < kJacobianTolerance;
        }
    }
    expect(correct_jacobian, kJacobianLabel, failures);
    bool round_trips = true;
    for (int trial = 0; trial < kRoundTripCases; ++trial) {
        Joints desired = kReady;
        Joints seed = kReady;
        for (std::size_t joint = 0; joint < kDof; ++joint) {
            const double phase = static_cast<double>((trial + 1) * (joint + 1));
            desired[joint] += kTestPoseAmplitude * std::sin(phase);
            seed[joint] += kTestSeedAmplitude * std::cos(phase);
        }
        const IkResult solved = inverse(forward(desired).hand, seed);
        round_trips = round_trips && solved.converged;
    }
    expect(round_trips, kRoundTripLabel, failures);
    expect(!inverse(blocking_pose(kImpossiblePosition), kReady).converged, kImpossibleLabel, failures);
    Pose half_turn = identity();
    half_turn.rotation[0][0] = -kOne;
    half_turn.rotation[1][1] = -kOne;
    expect(std::abs(norm(rotation_error(half_turn.rotation, identity().rotation)) - kPi) < kTestTolerance, kRotationPiLabel, failures);
    BallTracker tracker;
    for (int sample = 0; sample < kTrackingCases; ++sample) {
        const double time = sample * kSamplePeriod;
        tracker.add_sample(time, add(kTestBallStart, scale(kTestVelocity, time)));
    }
    const BallMotion motion = tracker.estimate();
    expect(motion.valid && norm(subtract(motion.velocity, kTestVelocity)) < kTestTolerance, kTrackLabel, failures);
    tracker.add_sample(kZero, kTestBallStart);
    bool resets = !tracker.estimate().valid;
    tracker.add_sample(kTestGap, kTestBallStart);
    resets = resets && !tracker.estimate().valid;
    const double invalid = std::numeric_limits<double>::quiet_NaN();
    const Vector3 invalid_position{{invalid, kZero, kZero}};
    resets = resets && !tracker.add_sample(kTestGap, invalid_position);
    tracker.reset();
    resets = resets && !tracker.estimate().valid;
    expect(resets, kResetLabel, failures);
    const SavePlan plan = plan_save(motion, motion.time, kReady, kReady, true);
    BallMotion backward = motion;
    backward.velocity[0] = -kTestMotionSpeed;
    BallMotion fast = motion;
    fast.position = {kInterceptPlanes.front() - kBallRadius, kGridEnd, kBallRadius};
    fast.velocity[0] = kTestFastSpeed;
    const SavePlan late = plan_save(fast, fast.time, kReady, kReady, true);
    expect(plan.valid && !plan_save(backward, motion.time, kReady, kReady, true).valid && !plan_save(motion, motion.time + kTestGap, kReady, kReady, true).valid && !late.valid && late.too_late, kPlannerLabel, failures);
    bool grid_valid = true;
    for (double lateral = kGridStart; lateral <= kGridEnd + kEpsilon; lateral += kGridStep) {
        BallMotion shot{kTestBallStart, kTestVelocity, kZero, kZero, true};
        shot.velocity[1] = (lateral - shot.position[1]) * shot.velocity[0] / (kBaseX - shot.position[0]);
        const SavePlan candidate = plan_save(shot, kZero, kReady, kReady, false);
        grid_valid = grid_valid && candidate.valid;
    }
    expect(grid_valid, kGridLabel, failures);
    Joints invalid_joints = kReady;
    invalid_joints[2] = kTwo * kPi;
    expect(clearance_screen(kReady) && !finite_joints(invalid_joints), kClearanceLabel, failures);
    const Joints singular{};
    const IkResult at_singularity = inverse(forward(kReady).hand, singular);
    expect(finite_joints(at_singularity.joints) && std::isfinite(at_singularity.position_error), kSingularLabel, failures);
    // Independent sampled actuator model: 100 Hz commands, 1000 Hz plant.
    Joints actual = kReady;
    Joints velocities{};
    Joints commands = kReady;
    bool bounded = true;
    double next_update = kZero;
    for (double time = kZero; time < kModelDuration; time += kIntegrationStep) {
        if (time + kEpsilon >= next_update) {
            next_update += kControlPeriod;
            for (std::size_t joint = 0; joint < kDof; ++joint) {
                const double desired = std::clamp(kMotionGain * (plan.ik.joints[joint] - actual[joint]), -kJointSpeed, kJointSpeed);
                const double step = kJointAcceleration * kControlPeriod;
                velocities[joint] += std::clamp(desired - velocities[joint], -step, step);
                commands[joint] = actual[joint] + velocities[joint] / kActuatorGain;
                bounded = bounded && std::abs(velocities[joint]) <= kJointSpeed + kEpsilon;
            }
        }
        for (std::size_t joint = 0; joint < kDof; ++joint) {
            actual[joint] += kIntegrationStep * kActuatorGain * (commands[joint] - actual[joint]);
        }
    }
    expect(bounded && norm(subtract(forward(actual).hand.position, plan.position)) < kModelPositionTolerance, kMotionLabel, failures);
    return failures == 0 ? kSuccessExit : kFailureExit;
}
}
