# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Launch the normal scene, original C++ scheduler and Python striker.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Launch the normal scene, original C++ scheduler and Python striker.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    rpbot_share = get_package_share_directory("rpbot")

    # The Xacro file used to generate the robot's URDF.
    urdf_path = os.path.join(rpbot_share, "urdf", "rpbot.urdf.xacro")

    # Start Gazebo with the world running
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={
            "gz_args": "-r --physics-engine gz-physics-bullet-featherstone-plugin "
            + os.path.join(rpbot_share, "worlds", "hello.world")
        }.items(),
    )

    # Gazebo's simulation clock and ball pose as ROS topics.
    # Bridge the create/remove services used by ball_node to respawn the ball.
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/ball/pose@geometry_msgs/msg/Pose[gz.msgs.Pose",
            "/world/default/remove@ros_gz_interfaces/srv/DeleteEntity",
            "/world/default/create@ros_gz_interfaces/srv/SpawnEntity",
        ],
    )

    # Publish link transforms from joint states and publish the robot's URDF.
    # The robot spawner reads that URDF from /rpbot/robot_description.
    robot_state_publisher = Node(
        name="robot_state_publisher",
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(
                    Command(["xacro ", urdf_path]), value_type=str
                ),
                "use_sim_time": True,
            }
        ],
        remappings=[
            ("joint_states", "/rpbot/joint_states"),
            ("robot_description", "/rpbot/robot_description"),
        ],
    )

    # Spawn the robot from the URDF topic at the world origin.
    spawn_gazebo_model = Node(
        name="spawn_gazebo_model",
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "/rpbot/robot_description",
            "-name",
            "robot",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.0",
        ],
    )

    # Start the joint-state publisher and all three joint position controllers.
    run_controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rpbot_share, "launch", "run_controllers.launch.py")
        )
    )

    # Manual commissioning: no random node is launched.

    # Spawn the goal from its SDF model, 4 metres along the world's x-axis.
    spawn_goal = Node(
        name="spawn_goal",
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-file",
            os.path.join(rpbot_share, "models", "goal.sdf"),
            "-name",
            "goal",
            "-x",
            "4.0",
            "-y",
            "0.0",
            "-z",
            "0.0",
        ],
    )

    # Spawn the ball, then respawn it at a random position after each 60-second simulation-time wait.
    ball_node = Node(
        name="ball_node",
        package="rpbot",
        executable="ball_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # Set auto_score:=false for manual joint tests.
    auto_score = DeclareLaunchArgument("auto_score", default_value="true")
    strike_speed = DeclareLaunchArgument("strike_speed", default_value="1.9")
    strike_accel = DeclareLaunchArgument("strike_accel", default_value="12.0")
    goal_controller = Node(
        package="rpbot",
        executable="striker_controller.py",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "strike_speed": ParameterValue(
                    LaunchConfiguration("strike_speed"), value_type=float
                ),
                "strike_accel": ParameterValue(
                    LaunchConfiguration("strike_accel"), value_type=float
                ),
            }
        ],
        condition=IfCondition(LaunchConfiguration("auto_score")),
    )

    return LaunchDescription(
        [
            auto_score,
            strike_speed,
            strike_accel,
            goal_controller,
            gazebo,
            gz_bridge,
            robot_state_publisher,
            spawn_gazebo_model,
            run_controllers,
            spawn_goal,
            ball_node,
        ]
    )
