/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: Gazebo service helpers separated from headers and main functions.
Original environment logic: supplied EE451 rpbot package.
*/

#include "model_spawner.hpp"
#include "environment_parameters.hpp"
#include <ros_gz_interfaces/msg/entity.hpp>

namespace params = environment_parameters;

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Create the model insertion and removal clients.
Input: node: an initialized ROS node.
Output: Initialized ModelSpawner instance.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

ModelSpawner::ModelSpawner(rclcpp::Node::SharedPtr node) : node_(node)
{
    spawn_client_ = node_->create_client<ros_gz_interfaces::srv::SpawnEntity>(
        params::kCreateService);
    delete_client_ = node_->create_client<ros_gz_interfaces::srv::DeleteEntity>(
        params::kRemoveService);
}

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Wait for a service and process one request without duplicate sends.
Input: client, request: typed ROS service objects; operation: log description.
Output: True on accepted request, false on ROS shutdown/interruption.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

template<typename Service>
bool ModelSpawner::call(typename rclcpp::Client<Service>::SharedPtr client,
                        typename Service::Request::SharedPtr request,
                        const std::string &operation)
{
    bool completed = false;
    bool success = false;
    while (rclcpp::ok() && !completed)
    {
        if (!client->wait_for_service(params::kServiceWait))
        {
            RCLCPP_INFO(node_->get_logger(), params::kWaitingLog, operation.c_str());
        }
        else
        {
            auto result = client->async_send_request(request);
            auto status = rclcpp::FutureReturnCode::TIMEOUT;
            // Keep waiting on this future; resending may create a duplicate model.
            while (rclcpp::ok() && status == rclcpp::FutureReturnCode::TIMEOUT)
            {
                status = rclcpp::spin_until_future_complete(
                    node_, result, params::kResponseWait);
                if (status == rclcpp::FutureReturnCode::TIMEOUT)
                {
                    RCLCPP_WARN(node_->get_logger(), params::kPendingLog,
                                operation.c_str());
                }
            }
            if (status != rclcpp::FutureReturnCode::SUCCESS)
            {
                client->remove_pending_request(result);
                completed = true;
            }
            else
            {
                success = result.get()->success;
                completed = success;
                if (!success)
                {
                    RCLCPP_WARN(node_->get_logger(), params::kRetryLog,
                                operation.c_str());
                    rclcpp::sleep_for(params::kRetryWait);
                }
            }
        }
    }
    return success;
}

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Request an SDF model at a world pose with identity orientation.
Input: name, file: model identifier/path; x, y, z: world coordinates in metres.
Output: True when Gazebo accepts creation.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

bool ModelSpawner::spawn(const std::string &name, const std::string &file,
                          double x, double y, double z)
{
    auto request = std::make_shared<ros_gz_interfaces::srv::SpawnEntity::Request>();
    request->entity_factory.name = name;
    request->entity_factory.sdf_filename = file;
    request->entity_factory.pose.position.x = x;
    request->entity_factory.pose.position.y = y;
    request->entity_factory.pose.position.z = z;
    request->entity_factory.pose.orientation.w = params::kQuaternionIdentityW;
    return call<ros_gz_interfaces::srv::SpawnEntity>(
        spawn_client_, request, params::kSpawnPrefix + name);
}

/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Summary: Request removal of one Gazebo model by name.
Input: name: existing model identifier.
Output: True when Gazebo accepts removal.
Additional info: Uses the original scene bounds and ROS/Gazebo service APIs.
*/

bool ModelSpawner::remove(const std::string &name)
{
    auto request = std::make_shared<ros_gz_interfaces::srv::DeleteEntity::Request>();
    request->entity.name = name;
    request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
    return call<ros_gz_interfaces::srv::DeleteEntity>(
        delete_client_, request, params::kRemovePrefix + name);
}
