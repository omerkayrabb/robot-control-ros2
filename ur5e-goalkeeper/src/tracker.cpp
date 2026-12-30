/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of tracker; see its matching header and report.
*/
#include "keeperbot/tracker.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace keeperbot {
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Discard all retained observations.
Input: None.
Output: Empty estimator sample window.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void BallTracker::reset() {
    samples_.clear();
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Validate and append one timestamped ball observation.
Input: Simulation time and ball world position.
Output: Acceptance flag; updates or resets the sample window.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
bool BallTracker::add_sample(double time, const Vector3 & position) {
    bool valid = std::isfinite(time);
    for (double coordinate : position) {
        valid = valid && std::isfinite(coordinate);
    }
    if (valid && !samples_.empty()) {
        const double elapsed = time - samples_.back().time;
        const double distance = norm(subtract(position, samples_.back().position));
        if (elapsed < kZero || elapsed > kMaxSampleGap || distance > kResetJump) {
            reset();
        } else if (elapsed <= kEpsilon || distance / elapsed > kMaxBallSpeed) {
            valid = false;
        }
    }
    if (valid) {
        samples_.push_back({time, position});
        while (samples_.size() > kFitSamples) {
            samples_.pop_front();
        }
    }
    return valid;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Fit a constant-velocity line to retained samples.
Input: Stored sample window.
Output: Fitted latest position, velocity, residual and validity.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
BallMotion BallTracker::estimate() const {
    BallMotion result{};
    if (samples_.empty()) {
        return result;
    }
    result.position = samples_.back().position;
    result.time = samples_.back().time;
    const double span = result.time - samples_.front().time;
    if (samples_.size() < kMinSamples || span < kMinFitSpan) {
        return result;
    }
    double mean_time = kZero;
    Vector3 mean_position{};
    const double count = static_cast<double>(samples_.size());
    for (const BallSample & sample : samples_) {
        mean_time += sample.time - result.time;
        mean_position = add(mean_position, sample.position);
    }
    mean_time /= count;
    mean_position = scale(mean_position, kOne / count);
    double variance = kZero;
    Vector3 covariance{};
    for (const BallSample & sample : samples_) {
        const double centred_time = sample.time - result.time - mean_time;
        variance += centred_time * centred_time;
        covariance = add(covariance, scale(subtract(sample.position, mean_position), centred_time));
    }
    if (variance <= kEpsilon) {
        return result;
    }
    result.velocity = scale(covariance, kOne / variance);
    result.position = subtract(mean_position, scale(result.velocity, mean_time));
    double squared_residual = kZero;
    for (const BallSample & sample : samples_) {
        const Vector3 predicted = add(result.position, scale(result.velocity, sample.time - result.time));
        const double distance = norm(subtract(sample.position, predicted));
        squared_residual += distance * distance;
    }
    result.residual = std::sqrt(squared_residual / count);
    result.valid = result.residual <= kMaxFitResidual && norm(result.velocity) <= kMaxBallSpeed;
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Select a reachable and timely full-pose interception.
Input: Ball motion, time, measured/previous joints and timing mode.
Output: Best accepted plan or explicit invalid/too-late flags.
Additional info: Simulation-only; no mesh collision guarantee.
*/
SavePlan plan_save(const BallMotion & motion, double time, const Joints & current, const Joints & previous, bool timing_required) {
    SavePlan best{};
    double best_cost = std::numeric_limits<double>::infinity();
    if (!motion.valid || motion.velocity[0] <= kMinForwardSpeed || time < motion.time || time - motion.time > kBallTimeout) {
        return best;
    }
    const Vector3 now_position = add(motion.position, scale(motion.velocity, time - motion.time));
    const double goal_time = (kBaseX - now_position[0]) / motion.velocity[0];
    const double goal_y = now_position[1] + goal_time * motion.velocity[1];
    const double goal_z = now_position[2] + goal_time * motion.velocity[2];
    if (goal_time <= kZero || std::abs(goal_y) > kGoalHalfWidth + kBallRadius || goal_z > kGoalHeight + kBallRadius) {
        return best;
    }
    for (double plane : kInterceptPlanes) {
        // Ball contacts the palm before its centre reaches the palm plane.
        const double contact_time = (plane - kPalmHalfThickness - kBallRadius - now_position[0]) / motion.velocity[0];
        const double plane_time = (plane - now_position[0]) / motion.velocity[0];
        Vector3 target = add(now_position, scale(motion.velocity, plane_time));
        target[0] = plane;
        target[2] = std::max(kMinHandHeight, target[2]);
        const bool candidate_valid = contact_time > kMinimumTimeToContact && contact_time <= kPredictionHorizon && target[2] <= kMaxHandHeight;
        if (candidate_valid) {
            std::array<Joints, kSeedCount> seeds{};
            seeds[0] = current;
            seeds[1] = previous;
            for (std::size_t index = 0; index < kSeedPanOffsets.size(); ++index) {
                seeds[index + kSeedOffset] = kReady;
                seeds[index + kSeedOffset][0] += kSeedPanOffsets[index];
            }
            for (const Joints & seed : seeds) {
                const IkResult solved = inverse(blocking_pose(target), seed);
                const bool safe = solved.converged && path_screen(current, solved.joints);
                if (safe) {
                    const double duration = travel_time(current, solved.joints);
                    const bool timely = !timing_required || duration <= contact_time;
                    best.too_late = best.too_late || !timely;
                    const double cost = duration + kPlanePreference * std::abs(plane - kInterceptPlanes.front());
                    if (timely && cost < best_cost) {
                        best_cost = cost;
                        best.ik = solved;
                        best.position = target;
                        best.contact_time = contact_time;
                        best.valid = true;
                    }
                }
            }
        } else if (contact_time <= kMinimumTimeToContact) {
            best.too_late = true;
        }
    }
    return best;
}
}  // namespace keeperbot
