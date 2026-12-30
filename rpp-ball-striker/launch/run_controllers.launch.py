# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Activate the joint-state broadcaster and three position controllers.
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # Run the controllers, their configurations are loaded from the YAML file by the
    # gazebo control plugin of the robot description
    """Activate the joint-state broadcaster and three position controllers.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    controller_spawner = Node(
        name="controller_spawner",
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "joint1_controller",
            "joint2_controller",
            "joint3_controller",
            "--controller-manager",
            "/rpbot/controller_manager",
        ],
    )

    return LaunchDescription([controller_spawner])
