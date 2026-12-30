// Spawns the goal and the ball described by the task file, then acts as the referee of the match:
// it reports the time spent until the ball crosses the goal line and puts the ball back on its
// initial position after a goal or after the ball leaves the field.

#include <cmath>
#include <fstream>
#include <random>
#include <sstream>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/msg/entity.hpp>
#include <ros_gz_interfaces/srv/delete_entity.hpp>
#include <ros_gz_interfaces/srv/spawn_entity.hpp>


// the file that describes the scenario, found in the share directory of the package
#define TASK_FILE_RELATIVE_PATH "/config/soccer_task.txt"


// Contents of the task file, three lines of numbers:
//   robot_x robot_y robot_theta      initial pose of the robot
//   ball_x  ball_y                   centre of the area the ball is placed in
//   goal_x  goal_y                   centre of the goal line, the goal always opens towards -x
struct SoccerTask {
    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_theta = 0.0;
    double ball_x = 0.0;
    double ball_y = 0.0;
    double goal_x = 0.0;
    double goal_y = 0.0;
};


// models spawned by this node
#define BALL_MODEL_NAME "ball"
#define GOAL_MODEL_NAME "goal"
#define BALL_MODEL_FILE "/models/ball.sdf"
#define GOAL_MODEL_FILE "/models/goal.sdf"

// ball and goal dimensions, they have to match models/ball.sdf and models/goal.sdf
#define BALL_RADIUS 0.06
#define GOAL_WIDTH 1.2
#define GOAL_HEIGHT 0.6

// the ball is put back on its initial position when it leaves these bounds,
// given with respect to the centre of the goal line
#define FIELD_BEHIND_GOAL 0.3
#define FIELD_LENGTH 10.0
#define FIELD_HALF_WIDTH 5.0

// gazebo service names of the world used by the launch file
#define SPAWN_SERVICE_NAME "/world/soccer_field/create"
#define DELETE_SERVICE_NAME "/world/soccer_field/remove"
#define SERVICE_TIMEOUT 5

// Seconds the ball is left in the goal before it is removed. Together with the time gazebo needs
// to remove the old ball and to report the pose of the new one, the ball is back on the field
// 4.0 seconds after the goal.
#define GOAL_CELEBRATION_TIME 3.25

// Gazebo removes a model only at the end of its update cycle, a model spawned before that is
// removed together with the old one. The ball is therefore spawned again only after the old one
// has stopped publishing its pose, and the new ball is awaited for the same reason. The waiting
// time for a new ball is long because the bridge of the pose topic needs a few seconds to find
// the publisher of the first ball of a run, during the match the pose arrives immediately.
#define BALL_REMOVE_SETTLE_TIME 0.3
#define BALL_SPAWN_WAIT_TIME 10.0
#define BALL_RESET_TRIES 5

// The ball is placed on a random point of the circle of this radius around the position given by
// the task file, so that the ball never starts twice on the same spot and a solution has to read
// its position instead of assuming it. A radius of 0 places the ball exactly on the position of
// the task file, which is the setting to use when runs have to be compared with each other.
#define BALL_RESET_RANDOM_RADIUS 1.0

// a drawn position that is outside the field or closer than this to the goal line is drawn again
#define BALL_RESET_MIN_GOAL_DISTANCE 0.5

#define CONTROL_RATE 20


// path of the task file installed with the package
std::string SoccerTaskPath() {
    return ament_index_cpp::get_package_share_directory("turtlebot_striker") + TASK_FILE_RELATIVE_PATH;
}


// Fills task with the contents of the given file, returns false when the file cannot be read or
// when it does not hold the three expected lines of numbers.
bool ReadSoccerTask(const std::string &file_path, SoccerTask &task) {

    std::ifstream task_file(file_path);

    if (!task_file.is_open())
        return false;

    std::string line;
    double values[3];
    int line_index = 0;

    while (getline(task_file, line) && line_index < 3) {

        std::istringstream line_stream(line);
        int value_index = 0;

        while (value_index < 3 && line_stream >> values[value_index])
            value_index++;

        if (line_index == 0 && value_index == 3) {
            task.robot_x = values[0];
            task.robot_y = values[1];
            task.robot_theta = values[2];
        } else if (line_index == 1 && value_index == 2) {
            task.ball_x = values[0];
            task.ball_y = values[1];
        } else if (line_index == 2 && value_index == 2) {
            task.goal_x = values[0];
            task.goal_y = values[1];
        } else {
            task_file.close();
            return false;
        }

        line_index++;
    }

    task_file.close();

    return line_index == 3;
}


geometry_msgs::msg::Point ball_position;
bool ball_pose_received = false;

// random generator used to place the ball, seeded from the system so that every match differs
std::mt19937 random_generator(std::random_device{}());

void BallPoseCb(const geometry_msgs::msg::Pose::ConstSharedPtr &msg) {
    ball_position = msg->position;
    ball_pose_received = true;
}


// true when the ball has completely crossed the goal line between the two posts
bool IsGoalScored(const SoccerTask &task) {
    return ball_position.x - BALL_RADIUS > task.goal_x &&
           std::fabs(ball_position.y - task.goal_y) < GOAL_WIDTH / 2.0 - BALL_RADIUS &&
           ball_position.z < GOAL_HEIGHT;
}


// true when the given point is inside the playable area
bool IsInsideField(const SoccerTask &task, double x, double y) {
    return x < task.goal_x + FIELD_BEHIND_GOAL &&
           x > task.goal_x - FIELD_LENGTH &&
           std::fabs(y - task.goal_y) < FIELD_HALF_WIDTH;
}


// true when the ball is no longer inside the playable area
bool IsBallOutOfField(const SoccerTask &task) {
    return !IsInsideField(task, ball_position.x, ball_position.y);
}


// Draws the position on which the next ball is placed: a random point of the circle of radius
// BALL_RESET_RANDOM_RADIUS around the position given by the task file. The ball therefore does
// not start twice on the same spot and a solution cannot be written for one fixed ball position,
// it has to read the position of the ball from its pose topic. A drawn point that falls outside
// the field or too close to the goal line is drawn again, the position of the task file is used
// when no point can be found.
void DrawBallPosition(const SoccerTask &task, double &x, double &y) {

    std::uniform_real_distribution<double> angle_range(-M_PI, M_PI);
    std::uniform_real_distribution<double> unit_range(0.0, 1.0);

    for (int attempt = 0; attempt < BALL_RESET_TRIES; attempt++) {

        // the square root spreads the points evenly over the circle instead of crowding them
        // around its centre
        double angle = angle_range(random_generator);
        double radius = BALL_RESET_RANDOM_RADIUS * std::sqrt(unit_range(random_generator));

        x = task.ball_x + radius * std::cos(angle);
        y = task.ball_y + radius * std::sin(angle);

        if (IsInsideField(task, x, y) && task.goal_x - x > BALL_RESET_MIN_GOAL_DISTANCE)
            return;
    }

    x = task.ball_x;
    y = task.ball_y;
}


// keeps the callbacks of the node running for the given number of seconds of real time
void SpinFor(const rclcpp::Node::SharedPtr &nh, double seconds) {
    rclcpp::Rate control_rate(CONTROL_RATE);
    auto end_time = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(static_cast<int>(seconds * 1000.0));

    while (rclcpp::ok() && std::chrono::steady_clock::now() < end_time) {
        rclcpp::spin_some(nh);
        control_rate.sleep();
    }
}


// Waits until the ball reports its pose, at most for the given number of seconds, and returns
// true when a pose arrived. A ball that is in the world answers immediately, the given time is
// spent only when there is no ball.
bool WaitForBallPose(const rclcpp::Node::SharedPtr &nh, double seconds) {
    rclcpp::Rate control_rate(CONTROL_RATE);
    auto end_time = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(static_cast<int>(seconds * 1000.0));

    ball_pose_received = false;

    while (rclcpp::ok() && !ball_pose_received && std::chrono::steady_clock::now() < end_time) {
        rclcpp::spin_some(nh);
        control_rate.sleep();
    }

    return ball_pose_received;
}


// Removes the ball from the world, if there is one, and spawns a new one on the position given by
// the task file. The ball is replaced instead of being moved, because a new ball also stands
// still. Gazebo applies a removal only at the end of its update cycle and it removes the model by
// its name, so a ball spawned immediately after the removal request is taken away together with
// the old one and the field stays empty. The new ball is therefore spawned only once the old one
// has stopped publishing its pose, and the whole sequence is repeated until the new ball reports
// its position. The ball on the field is recognised by its pose messages.
bool PlaceBall(const rclcpp::Node::SharedPtr &nh, const SoccerTask &task,
               const rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedPtr &delete_client,
               const rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedPtr &spawn_client,
               const std::shared_ptr<ros_gz_interfaces::srv::DeleteEntity::Request> &delete_request,
               const std::shared_ptr<ros_gz_interfaces::srv::SpawnEntity::Request> &spawn_request) {

    for (int attempt = 0; attempt < BALL_RESET_TRIES && rclcpp::ok(); attempt++) {

        // a ball that is already in the world is removed first, it reports its pose while it is
        // there
        if (WaitForBallPose(nh, BALL_REMOVE_SETTLE_TIME)) {

            auto delete_result = delete_client->async_send_request(delete_request);
            rclcpp::spin_until_future_complete(nh, delete_result,
                                               std::chrono::seconds(SERVICE_TIMEOUT));

            // the first wait lets gazebo apply the removal and the poses still on the way arrive,
            // during the second one a ball that is really gone cannot report its pose any more
            SpinFor(nh, BALL_REMOVE_SETTLE_TIME);
            ball_pose_received = false;
            SpinFor(nh, BALL_REMOVE_SETTLE_TIME);

            if (ball_pose_received) {
                RCLCPP_WARN(nh->get_logger(), "The old ball is still in the world, removing it again");
                continue;
            }
        }

        DrawBallPosition(task, spawn_request->entity_factory.pose.position.x,
                         spawn_request->entity_factory.pose.position.y);

        auto spawn_result = spawn_client->async_send_request(spawn_request);

        if (rclcpp::spin_until_future_complete(nh, spawn_result,
                                               std::chrono::seconds(SERVICE_TIMEOUT)) !=
            rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_WARN(nh->get_logger(), "Gazebo did not answer the spawn request, trying again");
            continue;
        }

        if (!spawn_result.get()->success) {
            RCLCPP_WARN(nh->get_logger(), "Gazebo refused to spawn the ball, trying again");
            continue;
        }

        // the new ball reports its pose once it is in the world
        if (WaitForBallPose(nh, BALL_SPAWN_WAIT_TIME))
            return true;

        RCLCPP_WARN(nh->get_logger(), "The ball did not appear on the field, trying again");
    }

    RCLCPP_ERROR(nh->get_logger(), "The ball could not be placed on the field");

    return false;
}


int main(int argc, char **argv) {

    rclcpp::init(argc, argv);
    auto nh = rclcpp::Node::make_shared("field_node");

    std::string package_share = ament_index_cpp::get_package_share_directory("turtlebot_striker");

    SoccerTask task;
    if (!ReadSoccerTask(SoccerTaskPath(), task)) {
        RCLCPP_FATAL(nh->get_logger(), "Task file %s could not be read", SoccerTaskPath().c_str());
        return 1;
    }

    RCLCPP_INFO(nh->get_logger(), "Task:  robot at %.2f, %.2f, %.2f   ball at %.2f, %.2f   goal at %.2f, %.2f",
                task.robot_x, task.robot_y, task.robot_theta,
                task.ball_x, task.ball_y, task.goal_x, task.goal_y);

    auto ball_pose_subscriber = nh->create_subscription<geometry_msgs::msg::Pose>(
            "/model/ball/pose", 1, BallPoseCb);

    auto spawn_client = nh->create_client<ros_gz_interfaces::srv::SpawnEntity>(SPAWN_SERVICE_NAME);
    auto delete_client = nh->create_client<ros_gz_interfaces::srv::DeleteEntity>(DELETE_SERVICE_NAME);

    while (rclcpp::ok() && !spawn_client->wait_for_service(std::chrono::seconds(1)))
        RCLCPP_INFO(nh->get_logger(), "Waiting for the spawn service of gazebo...");

    // Gazebo takes models only once the world is running, a model sent before that is lost
    // without an error. The clock of the simulation starts to advance when the world runs, so the
    // referee waits for it before it spawns anything
    rclcpp::Rate startup_rate(CONTROL_RATE);
    while (rclcpp::ok() && nh->now().seconds() <= 0.0) {
        rclcpp::spin_some(nh);
        startup_rate.sleep();
    }

    // the goal is spawned once, it is a static model
    auto goal_request = std::make_shared<ros_gz_interfaces::srv::SpawnEntity::Request>();
    goal_request->entity_factory.name = GOAL_MODEL_NAME;
    goal_request->entity_factory.sdf_filename = package_share + GOAL_MODEL_FILE;
    goal_request->entity_factory.pose.position.x = task.goal_x;
    goal_request->entity_factory.pose.position.y = task.goal_y;
    goal_request->entity_factory.pose.orientation.w = 1.0;

    auto goal_result = spawn_client->async_send_request(goal_request);
    rclcpp::spin_until_future_complete(nh, goal_result, std::chrono::seconds(SERVICE_TIMEOUT));

    // the ball is spawned again every time it has to be placed back, its position is drawn
    // before every spawn
    auto ball_request = std::make_shared<ros_gz_interfaces::srv::SpawnEntity::Request>();
    ball_request->entity_factory.name = BALL_MODEL_NAME;
    ball_request->entity_factory.sdf_filename = package_share + BALL_MODEL_FILE;
    ball_request->entity_factory.pose.position.z = BALL_RADIUS;
    ball_request->entity_factory.pose.orientation.w = 1.0;

    auto ball_delete_request = std::make_shared<ros_gz_interfaces::srv::DeleteEntity::Request>();
    ball_delete_request->entity.name = BALL_MODEL_NAME;
    ball_delete_request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;

    if (!PlaceBall(nh, task, delete_client, spawn_client, ball_delete_request, ball_request))
        return 1;

    rclcpp::Time attempt_start_time = nh->now();
    RCLCPP_INFO(nh->get_logger(), "Ball is on %.2f, %.2f, the match started",
                ball_position.x, ball_position.y);

    rclcpp::Rate control_rate(CONTROL_RATE);

    while (rclcpp::ok()) {

        rclcpp::spin_some(nh);

        if (ball_pose_received && IsGoalScored(task)) {

            RCLCPP_INFO(nh->get_logger(), "GOAL! Completion time: %.2f seconds",
                        (nh->now() - attempt_start_time).seconds());
            SpinFor(nh, GOAL_CELEBRATION_TIME);

        } else if (ball_pose_received && IsBallOutOfField(task)) {

            RCLCPP_INFO(nh->get_logger(), "The ball left the field at %.2f, %.2f, it is placed back",
                        ball_position.x, ball_position.y);

        } else {

            control_rate.sleep();
            continue;
        }

        if (!PlaceBall(nh, task, delete_client, spawn_client, ball_delete_request, ball_request))
            break;

        attempt_start_time = nh->now();
        RCLCPP_INFO(nh->get_logger(), "Ball is back on %.2f, %.2f, a new attempt started",
                    ball_position.x, ball_position.y);

        control_rate.sleep();
    }

    rclcpp::shutdown();

    return 0;
}
