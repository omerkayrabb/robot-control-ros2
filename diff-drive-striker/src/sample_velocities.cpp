// Sample node that shows how to read the state of the robot and of the ball, and how to send
// velocity commands to the two wheels. It commands a new pair of random wheel velocities every
// couple of seconds, so the robot wanders around without a purpose. It does not try to score and
// it does not even look at where the ball is, that is your task.

#include <random>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "turtlebot_striker/to_euler.h"


// ---------------- robot dimensions, needed to derive the velocity kinematics ----------------
#define WHEEL_RADIUS 0.036
#define WHEEL_SEPARATION 0.26
#define MAX_WHEEL_VELOCITY 20.0

// The robot has nothing attached to it, it hits the ball with its bare front. The front of the
// base lies on the x axis of the robot at
#define CONTACT_POINT_OFFSET 0.165

// a ball that touches the front of the robot has its centre on the x axis of the robot at
#define BALL_CONTACT_OFFSET 0.225

#define BALL_RADIUS 0.06

// ---------------- interfaces of the simulated robot ----------------
#define WHEEL_COMMAND_TOPIC "/turtlebot_striker/wheel_velocity_controller/commands"
#define JOINT_STATES_TOPIC "/turtlebot_striker/joint_states"
#define ROBOT_POSE_TOPIC "/model/robot/pose"
#define BALL_POSE_TOPIC "/model/ball/pose"
#define GOAL_POSE_TOPIC "/model/goal/pose"

#define LEFT_WHEEL_JOINT_NAME "left_wheel_joint"
#define RIGHT_WHEEL_JOINT_NAME "right_wheel_joint"

// ---------------- parameters of this sample motion ----------------
#define CONTROL_RATE 50
#define PRINT_PERIOD 1.0

// A new pair of random wheel velocities is commanded every DEMO_COMMAND_PERIOD seconds, each of
// them between -DEMO_WHEEL_VELOCITY_LIMIT and +DEMO_WHEEL_VELOCITY_LIMIT. The motion is aimless
// on purpose, this node only shows how the state of the robot is read and how the wheels are
// commanded, driving the robot where it has to go is your task.
#define DEMO_WHEEL_VELOCITY_LIMIT 5.0
#define DEMO_COMMAND_PERIOD 2.0


// ground truth pose of the robot, published by the pose publisher plugin of the robot
geometry_msgs::msg::Point robot_position;
geometry_msgs::msg::Point robot_orientation;

void RobotPoseCb(const geometry_msgs::msg::Pose::ConstSharedPtr &msg) {
    robot_position = msg->position;
    robot_orientation = ToEulerAngle(msg->orientation);
}


// position of the ball, published by the pose publisher plugin of the ball
geometry_msgs::msg::Point ball_position;

void BallPoseCb(const geometry_msgs::msg::Pose::ConstSharedPtr &msg) {
    ball_position = msg->position;
}


// position of the centre of the goal line, published by the pose publisher plugin of the goal.
// The goal is placed by the task file, so this is where the ball has to be taken, it must not be
// written into the code as a number.
geometry_msgs::msg::Point goal_position;

void GoalPoseCb(const geometry_msgs::msg::Pose::ConstSharedPtr &msg) {
    goal_position = msg->position;
}


// random generator of the sample motion, seeded from the system so that every run differs
std::mt19937 random_generator(std::random_device{}());

// a random wheel velocity in rad/s, inside the limits of this sample motion
double RandomWheelVelocity() {
    std::uniform_real_distribution<double> velocity_range(-DEMO_WHEEL_VELOCITY_LIMIT,
                                                          DEMO_WHEEL_VELOCITY_LIMIT);
    return velocity_range(random_generator);
}


// measured wheel velocities, published by the joint state broadcaster
double left_wheel_velocity = 0.0, right_wheel_velocity = 0.0;

void JointStatesCb(const sensor_msgs::msg::JointState::ConstSharedPtr &msg) {
    for (size_t i = 0; i < msg->name.size(); i++) {
        if (msg->name[i] == LEFT_WHEEL_JOINT_NAME)
            left_wheel_velocity = msg->velocity[i];
        else if (msg->name[i] == RIGHT_WHEEL_JOINT_NAME)
            right_wheel_velocity = msg->velocity[i];
    }
}


int main(int argc, char **argv) {

    rclcpp::init(argc, argv);
    auto nh = rclcpp::Node::make_shared("sample_velocities");

    auto wheel_command_publisher = nh->create_publisher<std_msgs::msg::Float64MultiArray>(
            WHEEL_COMMAND_TOPIC, 10);

    auto robot_pose_subscriber = nh->create_subscription<geometry_msgs::msg::Pose>(
            ROBOT_POSE_TOPIC, 1, RobotPoseCb);
    auto ball_pose_subscriber = nh->create_subscription<geometry_msgs::msg::Pose>(
            BALL_POSE_TOPIC, 1, BallPoseCb);
    auto goal_pose_subscriber = nh->create_subscription<geometry_msgs::msg::Pose>(
            GOAL_POSE_TOPIC, 1, GoalPoseCb);
    auto joint_states_subscriber = nh->create_subscription<sensor_msgs::msg::JointState>(
            JOINT_STATES_TOPIC, 1, JointStatesCb);

    // the commands are [left_wheel_joint, right_wheel_joint] in rad/s
    std_msgs::msg::Float64MultiArray wheel_command;
    wheel_command.data = {0.0, 0.0};

    rclcpp::Rate control_rate(CONTROL_RATE);
    double time_since_command = DEMO_COMMAND_PERIOD;
    double time_since_print = PRINT_PERIOD;

    while (rclcpp::ok()) {

        // the two wheels get a new random velocity every DEMO_COMMAND_PERIOD seconds, until then
        // the same command is repeated
        if (time_since_command >= DEMO_COMMAND_PERIOD) {
            wheel_command.data[0] = RandomWheelVelocity();
            wheel_command.data[1] = RandomWheelVelocity();
            time_since_command = 0.0;
        }

        wheel_command_publisher->publish(wheel_command);

        if (time_since_print >= PRINT_PERIOD) {
            RCLCPP_INFO(nh->get_logger(), "Robot position: %.3f, %.3f   yaw: %.3f",
                        robot_position.x, robot_position.y, robot_orientation.z);
            RCLCPP_INFO(nh->get_logger(), "Ball position: %.3f, %.3f",
                        ball_position.x, ball_position.y);
            RCLCPP_INFO(nh->get_logger(), "Goal position: %.3f, %.3f",
                        goal_position.x, goal_position.y);
            RCLCPP_INFO(nh->get_logger(), "Measured wheel velocities: %.3f, %.3f",
                        left_wheel_velocity, right_wheel_velocity);
            RCLCPP_INFO(nh->get_logger(), "Commanded wheel velocities: %.3f, %.3f\n",
                        wheel_command.data[0], wheel_command.data[1]);
            time_since_print = 0.0;
        }

        rclcpp::spin_some(nh);
        control_rate.sleep();

        time_since_command += 1.0 / CONTROL_RATE;
        time_since_print += 1.0 / CONTROL_RATE;
    }

    rclcpp::shutdown();

    return 0;
}
