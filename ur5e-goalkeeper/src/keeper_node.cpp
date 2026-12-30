/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of keeper_node; see its matching header and report.
*/
#include "keeperbot/keeper_node.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <rclcpp/create_timer.hpp>
namespace keeperbot {
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Connect ROS observations, diagnostics and commands.
Input: Default ROS node construction options.
Output: Initialized node with simulation-clock timer.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
KeeperNode::KeeperNode() : Node(kNodeName) {
    preaim_enabled_ = declare_parameter<bool>(kPreaimParameter, kPreaimDefault);
    commands_ = create_publisher<std_msgs::msg::Float64MultiArray>(kCommandTopic, kCommandQueue);
    target_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(kTargetTopic, kQueueDepth);
    state_publisher_ = create_publisher<std_msgs::msg::String>(kStateTopic, rclcpp::QoS(kCommandQueue).reliable().transient_local());
    ball_subscription_ = create_subscription<geometry_msgs::msg::Pose>(kBallTopic, rclcpp::SensorDataQoS(), std::bind(&KeeperNode::on_ball, this, std::placeholders::_1));
    spawn_subscription_ = create_subscription<geometry_msgs::msg::Pose>(kSpawnTopic, rclcpp::QoS(kCommandQueue).reliable().transient_local(), std::bind(&KeeperNode::on_spawn, this, std::placeholders::_1));
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(kJointTopic, rclcpp::SensorDataQoS(), std::bind(&KeeperNode::on_joints, this, std::placeholders::_1));
    shooter_subscription_ = create_subscription<sensor_msgs::msg::JointState>(kShooterJointTopic, rclcpp::SensorDataQoS(), std::bind(&KeeperNode::on_shooter, this, std::placeholders::_1));
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(kControlPeriod), std::bind(&KeeperNode::tick, this));
    set_state(kWaiting);
    RCLCPP_INFO(get_logger(), kStartupLog);
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Clear observations and stop the previous round target.
Input: Current measured joint state.
Output: Reset estimator and stationary initial command state.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::reset_round() {
    tracker_.reset();
    have_ball_ = false;
    shot_started_ = false;
    last_plan_ = -kPredictionHorizon;
    // Keep a known-clear current configuration until fresh observations arrive.
    target_ = actual_;
    commanded_velocity_ = {};
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Start a fresh observation window when the ball respawns.
Input: Ball spawn notification; pose is not used as a shot target.
Output: Reset round state.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::on_spawn(geometry_msgs::msg::Pose::ConstSharedPtr message) {
    (void)message;
    reset_round();
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Accept finite live ball observations in world coordinates.
Input: Unstamped Pose from the supplied Gazebo bridge.
Output: Updated ball window and freshness timestamp.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::on_ball(geometry_msgs::msg::Pose::ConstSharedPtr message) {
    const double time = now().seconds();
    const Vector3 position{{message->position.x, message->position.y, message->position.z}};
    bool finite = true;
    for (double coordinate : position) {
        finite = finite && std::isfinite(coordinate);
    }
    if (!finite) {
        return;
    }
    if (have_ball_ && (time < ball_time_ || position[0] < ball_position_[0] - kResetJump)) {
        reset_round();
    }
    if (tracker_.add_sample(time, position)) {
        ball_position_ = position;
        ball_time_ = time;
        have_ball_ = true;
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Read keeper feedback by joint names, not message ordering.
Input: JointState message.
Output: Validated measured configuration and freshness state.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::on_joints(sensor_msgs::msg::JointState::ConstSharedPtr message) {
    Joints measured{};
    bool valid = true;
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        const auto found = std::find(message->name.begin(), message->name.end(), kJointNames[joint]);
        const std::size_t index = static_cast<std::size_t>(found - message->name.begin());
        if (found == message->name.end() || index >= message->position.size()) {
            valid = false;
        } else {
            measured[joint] = message->position[index];
        }
    }
    valid = valid && finite_joints(measured);
    if (valid) {
        actual_ = measured;
        joint_time_ = now().seconds();
        if (!have_joints_) {
            target_ = actual_;
        }
        have_joints_ = true;
    } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, kInvalidJoints);
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Read observable shooter geometry for optional anticipation.
Input: Shooter JointState message.
Output: Measured foot joints and timestamp.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::on_shooter(sensor_msgs::msg::JointState::ConstSharedPtr message) {
    std::array<double, 4> measured{};
    bool valid = true;
    for (std::size_t joint = 0; joint < measured.size(); ++joint) {
        const auto found = std::find(message->name.begin(), message->name.end(), kShooterJointNames[joint]);
        const std::size_t index = static_cast<std::size_t>(found - message->name.begin());
        if (found == message->name.end() || index >= message->position.size()) {
            valid = false;
        } else {
            measured[joint] = message->position[index];
            valid = valid && std::isfinite(measured[joint]);
        }
    }
    if (valid) {
        shooter_ = measured;
        shooter_time_ = now().seconds();
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Publish a diagnostic state only when it changes.
Input: Named state string from parameters.hpp.
Output: Latched diagnostic message.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::set_state(const char * state) {
    if (state_ != state) {
        state_ = state;
        std_msgs::msg::String message;
        message.data = state_;
        state_publisher_->publish(message);
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Use ball trajectory or a permitted observed pre-kick cue.
Input: Current simulation time.
Output: Accepted joint target and target/state diagnostics.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::replan(double time) {
    BallMotion motion = tracker_.estimate();
    bool preaim = false;
    if (motion.valid && motion.velocity[0] > kMinForwardSpeed) {
        shot_started_ = true;
    }
    // Optional anticipatory cue: read the observed foot direction, never its hidden target.
    // The live trajectory always takes priority after the ball starts moving.
    if (!shot_started_ && preaim_enabled_ && have_ball_ && time - shooter_time_ < kJointTimeout && motion.valid && norm(motion.velocity) < kMinForwardSpeed) {
        const double heading = shooter_[0] + shooter_[2];
        const double radius = kShooterMinReach + shooter_[1];
        const double foot_x = radius * std::cos(shooter_[0]);
        const double foot_y = radius * std::sin(shooter_[0]);
        const Vector3 expected_ball{{foot_x + kPreaimDistance * std::cos(heading), foot_y + kPreaimDistance * std::sin(heading), ball_position_[2]}};
        if (norm(subtract(expected_ball, ball_position_)) < kPreaimTolerance && std::abs(shooter_[3]) < kFootReadyTolerance && std::cos(heading) > kMinForwardSpeed) {
            motion.position = ball_position_;
            motion.velocity = {std::cos(heading), std::sin(heading), kZero};
            motion.time = time;
            motion.valid = true;
            preaim = true;
        }
    }
    if (!motion.valid || motion.velocity[0] <= kMinForwardSpeed) {
        set_state(kObserving);
        return;
    }
    const SavePlan plan = plan_save(motion, time, actual_, target_, !preaim);
    if (plan.valid) {
        const bool changed = norm(subtract(plan.position, target_position_)) > kTargetDeadband;
        // Always refresh joints: the deadband suppresses logs only, not corrections.
        target_ = plan.ik.joints;
        target_position_ = plan.position;
        set_state(preaim ? kPreaim : kIntercept);
        geometry_msgs::msg::PoseStamped target_message;
        target_message.header.stamp = now();
        target_message.header.frame_id = kWorldFrame;
        target_message.pose.position.x = plan.position[0];
        target_message.pose.position.y = plan.position[1];
        target_message.pose.position.z = plan.position[2];
        // Quaternion of the blocking rotation: (x,z)=(1,-1)/sqrt(2), w=y=0.
        target_message.pose.orientation.x = kHalfSqrtTwo;
        target_message.pose.orientation.z = -kHalfSqrtTwo;
        target_publisher_->publish(target_message);
        if (changed) {
            RCLCPP_INFO(get_logger(), kPoseLog, state_.c_str(), plan.position[0], plan.position[1], plan.position[2], plan.ik.position_error);
        }
    } else {
        // Continue the previous valid save instead of jumping back to centre.
        set_state(plan.too_late ? kTooLate : kUnreachable);
    }
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Generate bounded velocity-equivalent position commands.
Input: Elapsed simulation seconds since the previous tick.
Output: Six position setpoints in controller joint order.
Additional info: Simulation-only; no mesh collision guarantee.
*/
void KeeperNode::publish_motion(double elapsed) {
    std_msgs::msg::Float64MultiArray command;
    command.data.resize(kDof);
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        const double desired = std::clamp(kMotionGain * (target_[joint] - actual_[joint]), -kJointSpeed, kJointSpeed);
        const double acceleration_step = kJointAcceleration * elapsed;
        commanded_velocity_[joint] += std::clamp(desired - commanded_velocity_[joint], -acceleration_step, acceleration_step);
        // Position command implements a bounded velocity through Gazebo's P actuator.
        command.data[joint] = std::clamp(actual_[joint] + commanded_velocity_[joint] / kActuatorGain, kLower[joint], kUpper[joint]);
    }
    commands_->publish(command);
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Apply freshness checks, replan periodically and command motion.
Input: Simulation clock and stored feedback.
Output: Updated controller state and command if feedback is fresh.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
void KeeperNode::tick() {
    const double time = now().seconds();
    const double elapsed = time - last_tick_;
    if (last_tick_ < kZero || elapsed < kZero || elapsed > kMaxControlGap) {
        if (elapsed < kZero) {
            reset_round();
            have_joints_ = false;
            shooter_time_ = -kPredictionHorizon;
        }
        commanded_velocity_ = {};
        last_tick_ = time;
        return;
    }
    last_tick_ = time;
    if (!have_joints_ || time < joint_time_ || time - joint_time_ > kJointTimeout) {
        commanded_velocity_ = {};
        set_state(kWaiting);
        return;
    }
    if (!have_ball_ || time - ball_time_ > kBallTimeout) {
        target_ = actual_;
        commanded_velocity_ = {};
        set_state(kStale);
    } else if (ball_position_[0] > kBaseX + kPassedMargin) {
        target_ = actual_;
        commanded_velocity_ = {};
        set_state(kPassed);
    } else if (time - last_plan_ >= kReplanSeconds) {
        last_plan_ = time;
        replan(time);
    }
    publish_motion(elapsed);
}
}  // namespace keeperbot
