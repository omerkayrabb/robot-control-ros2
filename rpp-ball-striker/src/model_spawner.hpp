/*
Date: 2026-10-19
Developed by: Omer Kayra Bekar; AI-assisted adaptation of the EE451 skeleton
Project: EE451 Introduction to Robot Control, Project 1
Summary: ModelSpawner declarations; all definitions are in model_spawner.cpp.
Original environment logic: supplied EE451 rpbot package.
*/

#pragma once
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/srv/delete_entity.hpp>
#include <ros_gz_interfaces/srv/spawn_entity.hpp>
#include <string>

class ModelSpawner
{
public:
    // Connect to Gazebo create/remove services using the supplied ROS node.
    explicit ModelSpawner(rclcpp::Node::SharedPtr node);
    // Spawn a named SDF model at world coordinates (x, y, z).
    bool spawn(const std::string &name, const std::string &file,
               double x, double y, double z);
    // Remove a named model, reporting the service result.
    bool remove(const std::string &name);

private:
    // Wait for one outstanding request; retry only an explicit refusal.
    template<typename Service>
    bool call(typename rclcpp::Client<Service>::SharedPtr client,
              typename Service::Request::SharedPtr request,
              const std::string &operation);

    // Methods precede members, as requested by the course guideline.
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<ros_gz_interfaces::srv::SpawnEntity>::SharedPtr spawn_client_;
    rclcpp::Client<ros_gz_interfaces::srv::DeleteEntity>::SharedPtr delete_client_;
};
