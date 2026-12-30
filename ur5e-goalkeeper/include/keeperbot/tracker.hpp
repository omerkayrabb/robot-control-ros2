/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2
Summary: Timestamped ball regression and intercept selection interfaces.
*/
#pragma once
#include <deque>
#include "keeperbot/kinematics.hpp"
namespace keeperbot {
struct BallSample {
    double time{};
    Vector3 position{};
};
struct BallMotion {
    Vector3 position{};
    Vector3 velocity{};
    double time{};
    double residual{};
    bool valid = false;
};
// A rolling least-squares fit rejects resets, irregular gaps and invalid poses.
class BallTracker {
public:
    void reset();
    bool add_sample(double time, const Vector3 & position);
    BallMotion estimate() const;
private:
    std::deque<BallSample> samples_;
};
struct SavePlan {
    IkResult ik{};
    Vector3 position{};
    double contact_time{};
    bool valid = false;
    bool too_late = false;
};
SavePlan plan_save(const BallMotion & motion, double time, const Joints & current, const Joints & previous, bool timing_required);
}  // namespace keeperbot
