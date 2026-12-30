/*
Date: 22.11.2026
Developed by: Ömer Kayra Bekar
Project: EE451 Project 3 - Differential-drive ball striker
Summary: Use differential-drive inverse velocity kinematics to approach a ball
         from behind and push it toward a measured goal position.
*/
#include "turtlebot_striker/striker_controller.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include "turtlebot_striker/to_euler.h"

using namespace striker_parameters;

StrikerController::StrikerController() : Node(kNodeName) {
  wheel_command_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      kCommandTopic, kPublisherQueueSize);

  robot_pose_subscriber_ = create_subscription<geometry_msgs::msg::Pose>(
      kRobotPoseTopic, kSubscriberQueueSize,
      std::bind(&StrikerController::OnRobotPose, this, std::placeholders::_1));
  ball_pose_subscriber_ = create_subscription<geometry_msgs::msg::Pose>(
      kBallPoseTopic, kSubscriberQueueSize,
      std::bind(&StrikerController::OnBallPose, this, std::placeholders::_1));
  goal_pose_subscriber_ = create_subscription<geometry_msgs::msg::Pose>(
      kGoalPoseTopic, kSubscriberQueueSize,
      std::bind(&StrikerController::OnGoalPose, this, std::placeholders::_1));
  joint_states_subscriber_ = create_subscription<sensor_msgs::msg::JointState>(
      kJointStatesTopic, kSubscriberQueueSize,
      std::bind(&StrikerController::OnJointStates, this, std::placeholders::_1));

  last_status_time_ = std::chrono::steady_clock::now();
  const auto control_period = std::chrono::duration<double>(1.0 / kControlFrequencyHz);
  control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(control_period),
      std::bind(&StrikerController::ControlStep, this));
  RCLCPP_INFO(get_logger(), "Striker controller started; awaiting robot, ball and goal poses");
}

void StrikerController::OnRobotPose(
    const geometry_msgs::msg::Pose::ConstSharedPtr message) {
  robot_position_ = {message->position.x, message->position.y};
  robot_yaw_ = ToEulerAngle(message->orientation).z;
  received_robot_pose_ = true;
  robot_pose_time_ = std::chrono::steady_clock::now();
}

void StrikerController::OnBallPose(
    const geometry_msgs::msg::Pose::ConstSharedPtr message) {
  const Position new_position = {message->position.x, message->position.y};
  // A large discontinuity indicates a newly placed ball rather than ordinary rolling.
  if (received_ball_pose_ &&
      Distance(new_position, ball_position_) > kBallDisplacementReset) {
    state_ = State::kApproach;
    RCLCPP_INFO(get_logger(), "Ball position reset; returning to approach");
  }
  ball_position_ = new_position;
  received_ball_pose_ = true;
  ball_pose_time_ = std::chrono::steady_clock::now();
}

void StrikerController::OnGoalPose(
    const geometry_msgs::msg::Pose::ConstSharedPtr message) {
  goal_position_ = {message->position.x, message->position.y};
  received_goal_pose_ = true;
  goal_pose_time_ = std::chrono::steady_clock::now();
}

void StrikerController::OnJointStates(
    const sensor_msgs::msg::JointState::ConstSharedPtr message) {
  const size_t count = std::min(message->name.size(), message->velocity.size());
  for (size_t index = 0; index < count; ++index) {
    if (message->name[index] == kLeftWheelName) {
      measured_left_speed_ = message->velocity[index];
    } else if (message->name[index] == kRightWheelName) {
      measured_right_speed_ = message->velocity[index];
    }
  }
}

StrikerController::Position StrikerController::ComputeBehindBallTarget() const {
  const double difference_x = goal_position_.x - ball_position_.x;
  const double difference_y = goal_position_.y - ball_position_.y;
  const double goal_distance = std::hypot(difference_x, difference_y);
  if (goal_distance < kMinimumTranslation) {
    return ball_position_;
  }
  const double direction_x = difference_x / goal_distance;
  const double direction_y = difference_y / goal_distance;
  return {ball_position_.x - kApproachOffset * direction_x,
          ball_position_.y - kApproachOffset * direction_y};
}

void StrikerController::DriveToward(const Position & target, double speed_limit,
                                   double & linear_speed, double & angular_speed) const {
  const double difference_x = target.x - robot_position_.x;
  const double difference_y = target.y - robot_position_.y;
  const double distance = std::hypot(difference_x, difference_y);
  const double target_heading = std::atan2(difference_y, difference_x);
  const double heading_error = WrapAngle(target_heading - robot_yaw_);

  angular_speed = RotateToward(target_heading);
  linear_speed = Clamp(kDistanceGain * distance, kZero, speed_limit);
  if (std::fabs(heading_error) > kTurnOnlyAngle) {
    linear_speed = kZero;
  } else {
    // Slow down while turning to reduce lateral error near the ball.
    linear_speed *= std::max(kZero, std::cos(heading_error));
  }
}

double StrikerController::RotateToward(double desired_heading) const {
  return Clamp(kHeadingGain * WrapAngle(desired_heading - robot_yaw_),
               -kMaximumAngularSpeed, kMaximumAngularSpeed);
}

void StrikerController::PublishWheelSpeeds(double linear_speed, double angular_speed) {
  // Pure rolling gives v = r*(phi_R + phi_L)/2 and
  // omega = r*(phi_R - phi_L)/L. Solve for wheel angular velocities.
  double right_speed = (linear_speed + angular_speed * kWheelSeparation / 2.0) / kWheelRadius;
  double left_speed = (linear_speed - angular_speed * kWheelSeparation / 2.0) / kWheelRadius;
  const double absolute_maximum = std::max(std::fabs(left_speed), std::fabs(right_speed));
  if (absolute_maximum > kMaximumWheelSpeed) {
    const double scaling_factor = kMaximumWheelSpeed / absolute_maximum;
    left_speed *= scaling_factor;
    right_speed *= scaling_factor;
  }
  std_msgs::msg::Float64MultiArray message;
  message.data = {left_speed, right_speed};
  wheel_command_publisher_->publish(message);
}

double StrikerController::WrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double StrikerController::Distance(const Position & first, const Position & second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

double StrikerController::Clamp(double value, double minimum, double maximum) {
  return std::max(minimum, std::min(value, maximum));
}

bool StrikerController::PosesAreFresh() const {
  if (!received_robot_pose_ || !received_ball_pose_ || !received_goal_pose_) {
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  const double robot_age = std::chrono::duration<double>(now - robot_pose_time_).count();
  const double ball_age = std::chrono::duration<double>(now - ball_pose_time_).count();
  const double goal_age = std::chrono::duration<double>(now - goal_pose_time_).count();
  return robot_age <= kPoseTimeoutSeconds && ball_age <= kPoseTimeoutSeconds &&
         goal_age <= kPoseTimeoutSeconds;
}

void StrikerController::ControlStep() {
  if (!PosesAreFresh()) {
    state_ = State::kWaitForBall;
    PublishWheelSpeeds(kZero, kZero);
    return;
  }
  if (state_ == State::kWaitForBall) {
    state_ = State::kApproach;
  }

  const Position behind_target = ComputeBehindBallTarget();
  const double goal_direction = std::atan2(goal_position_.y - ball_position_.y,
                                           goal_position_.x - ball_position_.x);
  const double heading_error = WrapAngle(goal_direction - robot_yaw_);
  const double approach_distance = Distance(robot_position_, behind_target);
  const double ball_distance = Distance(robot_position_, ball_position_);
  const double goal_distance = Distance(ball_position_, goal_position_);
  const double ball_direction_x = std::cos(goal_direction);
  const double ball_direction_y = std::sin(goal_direction);
  const double ball_from_robot_x = ball_position_.x - robot_position_.x;
  const double ball_from_robot_y = ball_position_.y - robot_position_.y;
  // Positive projection means the robot is behind the ball toward the goal.
  const double longitudinal_position = ball_from_robot_x * ball_direction_x +
                                       ball_from_robot_y * ball_direction_y;
  const double lateral_position = std::fabs(-ball_from_robot_x * ball_direction_y +
                                            ball_from_robot_y * ball_direction_x);
  const bool behind_ball = longitudinal_position > kBallContactOffset;
  const bool ball_ahead = longitudinal_position > kMinimumTranslation;
  const bool approximately_aligned = lateral_position < kBallContactSlack;
  const bool near_ball = ball_distance < kPushStartDistance;
  const bool ball_near_goal = goal_distance < kNearGoalDistance;
  const bool ball_in_goal_channel =
      std::fabs(ball_position_.y - goal_position_.y) < kGoalHalfWidth - kGoalCenterMargin;

  double requested_linear_speed = kZero;
  double requested_angular_speed = kZero;

  // Stage A: move to the ball's rear instead of hitting it from the wrong side.
  if (state_ == State::kApproach) {
    if (approach_distance < kApproachTolerance && behind_ball) {
      state_ = State::kAlign;
    } else {
      DriveToward(behind_target, kApproachSpeed,
                  requested_linear_speed, requested_angular_speed);
    }
  }

  // Stage B: orient the robot along the line from ball to goal.
  if (state_ == State::kAlign) {
    if (!behind_ball || (approach_distance > kApproachOffset &&
                         std::fabs(heading_error) > kRepositionHeadingTolerance)) {
      state_ = State::kApproach;
    } else if (std::fabs(heading_error) <= kHeadingTolerance) {
      state_ = State::kPush;
    } else {
      requested_angular_speed = RotateToward(goal_direction);
    }
  }

  // Stage C: push with a heading correction based only on pose and velocity kinematics.
  if (state_ == State::kPush) {
    if (!ball_ahead || std::fabs(heading_error) > kPushHeadingLimit ||
        (!approximately_aligned && !near_ball)) {
      state_ = State::kApproach;
      requested_linear_speed = kZero;
      requested_angular_speed = kZero;
    } else {
      requested_angular_speed = RotateToward(goal_direction);
      requested_linear_speed = kPushSpeed *
                               std::max(kZero, std::cos(heading_error));
      // Near the goal, reduce forward velocity if the ball is inside the posts.
      if (ball_near_goal && ball_in_goal_channel) {
        requested_linear_speed = std::min(requested_linear_speed, kSlowSpeed);
      }
    }
  }

  PublishWheelSpeeds(requested_linear_speed, requested_angular_speed);

  const auto now = std::chrono::steady_clock::now();
  const double status_age = std::chrono::duration<double>(now - last_status_time_).count();
  if (status_age >= kStatusPeriodSeconds) {
    const char * state_description = "APPROACH";
    if (state_ == State::kAlign) {
      state_description = "ALIGN";
    } else if (state_ == State::kPush) {
      state_description = "PUSH";
    }
    RCLCPP_INFO(get_logger(),
                "State=%s robot=(%.2f, %.2f, %.2f) ball=(%.2f, %.2f) "
                "target=(%.2f, %.2f) command=(v=%.2f, w=%.2f) wheels=(%.2f, %.2f)",
                state_description, robot_position_.x, robot_position_.y, robot_yaw_,
                ball_position_.x, ball_position_.y, behind_target.x, behind_target.y,
                requested_linear_speed, requested_angular_speed,
                measured_left_speed_, measured_right_speed_);
    last_status_time_ = now;
  }
}
