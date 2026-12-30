/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2
Summary: ROS adapter, ball/shooter observations and feedback motion control.
*/
#pragma once
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include "keeperbot/tracker.hpp"
namespace keeperbot {
// Single-threaded callbacks own all estimator and controller state.
class KeeperNode : public rclcpp::Node {
public:
    KeeperNode();
private:
    void on_ball(geometry_msgs::msg::Pose::ConstSharedPtr message);
    void on_spawn(geometry_msgs::msg::Pose::ConstSharedPtr message);
    void on_joints(sensor_msgs::msg::JointState::ConstSharedPtr message);
    void on_shooter(sensor_msgs::msg::JointState::ConstSharedPtr message);
    void tick();
    void replan(double time);
    void publish_motion(double elapsed);
    void set_state(const char * state);
    void reset_round();
    BallTracker tracker_;
    Joints actual_ = kReady;
    Joints target_ = kReady;
    Joints commanded_velocity_{};
    std::array<double, 4> shooter_{};
    Vector3 ball_position_{};
    Vector3 target_position_{};
    double joint_time_ = -kPredictionHorizon;
    double shooter_time_ = -kPredictionHorizon;
    double ball_time_ = -kPredictionHorizon;
    double last_tick_ = -kOne;
    double last_plan_ = -kPredictionHorizon;
    bool have_joints_ = false;
    bool have_ball_ = false;
    bool shot_started_ = false;
    bool preaim_enabled_ = kPreaimDefault;
    std::string state_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr commands_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr ball_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr spawn_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr shooter_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace keeperbot
