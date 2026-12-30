#ifndef TURTLEBOT_STRIKER_STRIKER_CONTROLLER_HPP_
#define TURTLEBOT_STRIKER_STRIKER_CONTROLLER_HPP_

#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace striker_parameters {
constexpr double kWheelRadius = 0.036;
constexpr double kWheelSeparation = 0.26;
constexpr double kMaximumWheelSpeed = 20.0;
constexpr double kBallContactOffset = 0.225;
constexpr double kBallRadius = 0.06;
constexpr double kApproachOffset = 0.42;
constexpr double kApproachTolerance = 0.11;
constexpr double kHeadingTolerance = 0.14;
constexpr double kRepositionHeadingTolerance = 0.45;
constexpr double kTurnOnlyAngle = 0.60;
constexpr double kPushHeadingLimit = 0.70;
constexpr double kPushStartDistance = 0.40;
constexpr double kPushSpeed = 0.22;
constexpr double kApproachSpeed = 0.20;
constexpr double kSlowSpeed = 0.07;
constexpr double kDistanceGain = 0.65;
constexpr double kHeadingGain = 2.0;
constexpr double kMaximumAngularSpeed = 1.8;
constexpr double kMinimumTranslation = 0.025;
constexpr double kBallDisplacementReset = 0.80;
constexpr double kBallContactSlack = 0.12;
constexpr double kPoseTimeoutSeconds = 1.0;
constexpr double kControlFrequencyHz = 30.0;
constexpr double kStatusPeriodSeconds = 2.0;
constexpr double kNearGoalDistance = 0.35;
constexpr double kGoalHalfWidth = 0.60;
constexpr double kGoalCenterMargin = 0.18;
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kZero = 0.0;
constexpr int kSubscriberQueueSize = 10;
constexpr int kPublisherQueueSize = 10;
constexpr char kCommandTopic[] = "/turtlebot_striker/wheel_velocity_controller/commands";
constexpr char kRobotPoseTopic[] = "/model/robot/pose";
constexpr char kBallPoseTopic[] = "/model/ball/pose";
constexpr char kGoalPoseTopic[] = "/model/goal/pose";
constexpr char kJointStatesTopic[] = "/turtlebot_striker/joint_states";
constexpr char kLeftWheelName[] = "left_wheel_joint";
constexpr char kRightWheelName[] = "right_wheel_joint";
constexpr char kNodeName[] = "striker_controller";
}  // namespace striker_parameters

class StrikerController : public rclcpp::Node {
 public:
  StrikerController();

 private:
  struct Position {
    double x = 0.0;
    double y = 0.0;
  };

  enum class State {
    kApproach,
    kAlign,
    kPush,
    kWaitForBall
  };

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Read robot pose and heading from the provided Gazebo topic.
  Input: Robot pose message.
  Output: Updated robot position, yaw and reception time.
  Additional info: Robot forward direction is its local positive x axis.
  */
  void OnRobotPose(const geometry_msgs::msg::Pose::ConstSharedPtr message);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Store ball position and detect large position resets.
  Input: Ball pose message.
  Output: Updated ball position and reset state when appropriate.
  Additional info: The field node controls spawning and respawning.
  */
  void OnBallPose(const geometry_msgs::msg::Pose::ConstSharedPtr message);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Read the center of the goal from its pose topic.
  Input: Goal pose message.
  Output: Updated goal position.
  Additional info: The goal location is never hardcoded.
  */
  void OnGoalPose(const geometry_msgs::msg::Pose::ConstSharedPtr message);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Read both measured wheel angular velocities.
  Input: Joint-state message.
  Output: Latest measured left and right angular velocities.
  Additional info: Wheel names determine the association with measurements.
  */
  void OnJointStates(const sensor_msgs::msg::JointState::ConstSharedPtr message);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Execute the position-based heading and velocity state machine.
  Input: Latest pose measurements and current state.
  Output: Pair of wheel angular velocity commands.
  Additional info: Runs at a fixed timer period; never modifies the field.
  */
  void ControlStep();

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Calculate a point behind the ball along the ball-to-goal line.
  Input: Ball position and goal position.
  Output: Target position behind the ball.
  Additional info: The back-off distance provides room to align before pushing.
  */
  Position ComputeBehindBallTarget() const;

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Compute forward and angular velocities to reach a 2D target.
  Input: Target position and permitted forward speed.
  Output: Requested forward and angular velocities through references.
  Additional info: Large angular errors cause in-place rotation.
  */
  void DriveToward(const Position & target, double speed_limit,
                   double & linear_speed, double & angular_speed) const;

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Turn toward a specified global heading with no translation.
  Input: Desired global heading.
  Output: Requested angular speed.
  Additional info: Heading error is wrapped into [-pi, pi].
  */
  double RotateToward(double desired_heading) const;

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Convert desired body velocities into wheel angular velocities.
  Input: Forward speed and yaw rate.
  Output: Published left and right angular velocities in rad/s.
  Additional info: A common scale factor preserves curvature at speed limits.
  */
  void PublishWheelSpeeds(double linear_speed, double angular_speed);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Normalize an angle to [-pi, pi].
  Input: Angle in radians.
  Output: Equivalent wrapped angle.
  Additional info: Used for heading comparison.
  */
  static double WrapAngle(double angle);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Compute Euclidean distance between two planar positions.
  Input: Two planar positions.
  Output: Distance in meters.
  Additional info: Used for target proximity and reset detection.
  */
  static double Distance(const Position & first, const Position & second);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Saturate a scalar within inclusive limits.
  Input: Scalar and minimum/maximum limits.
  Output: Saturated scalar.
  Additional info: Avoids wheel, forward and angular speed overshoot.
  */
  static double Clamp(double value, double minimum, double maximum);

  /*
  Date: 22.11.2026
  Developed by: Ömer Kayra Bekar
  Summary: Determine if latest poses have arrived recently.
  Input: Time of last message for each required pose.
  Output: True only for valid, sufficiently fresh measurements.
  Additional info: Stale ball poses must never trigger a blind push.
  */
  bool PosesAreFresh() const;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_command_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr robot_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr ball_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr goal_pose_subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_subscriber_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  Position robot_position_;
  Position ball_position_;
  Position goal_position_;
  double robot_yaw_ = 0.0;
  double measured_left_speed_ = 0.0;
  double measured_right_speed_ = 0.0;
  bool received_robot_pose_ = false;
  bool received_ball_pose_ = false;
  bool received_goal_pose_ = false;
  State state_ = State::kApproach;
  std::chrono::steady_clock::time_point robot_pose_time_;
  std::chrono::steady_clock::time_point ball_pose_time_;
  std::chrono::steady_clock::time_point goal_pose_time_;
  std::chrono::steady_clock::time_point last_status_time_;
};

#endif  // TURTLEBOT_STRIKER_STRIKER_CONTROLLER_HPP_
