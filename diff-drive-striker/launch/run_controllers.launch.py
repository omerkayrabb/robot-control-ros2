from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # Run the controllers, their configurations are loaded from the YAML file by the
    # gazebo control plugin of the robot description
    controller_spawner = Node(
        name='controller_spawner', package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'wheel_velocity_controller',
                   '--controller-manager', '/turtlebot_striker/controller_manager'])

    return LaunchDescription([controller_spawner])
