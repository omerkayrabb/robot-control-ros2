import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def read_robot_pose(task_path):
    """Return the initial x, y and yaw of the robot given on the first line of the task file."""
    with open(task_path) as task_file:
        return [float(value) for value in task_file.readline().split()]


def generate_launch_description():

    striker_share = get_package_share_directory('turtlebot_striker')

    # specify path to the robot description file
    urdf_path = os.path.join(striker_share, 'urdf', 'turtlebot_striker.urdf.xacro')

    # the robot, the ball and the goal are placed according to the task file
    robot_x, robot_y, robot_yaw = read_robot_pose(os.path.join(striker_share, 'config', 'soccer_task.txt'))

    # the mesh of the base is referenced as model://turtlebot_striker/meshes/..., so gazebo is
    # told where the share directory of the package is
    resource_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(Path(striker_share).parent))

    # start simulation world, the default physics engine is used because it is the one that
    # applies the commanded wheel velocities as real joint motors, which the robot needs to drive
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + os.path.join(striker_share, 'worlds', 'soccer_field.world')}.items())

    # bridge the gazebo clock, the robot, ball and goal poses and the services used to spawn
    # the field
    gz_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/model/robot/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
                   '/model/ball/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
                   '/model/goal/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
                   '/world/soccer_field/create@ros_gz_interfaces/srv/SpawnEntity',
                   '/world/soccer_field/remove@ros_gz_interfaces/srv/DeleteEntity'])

    # publish joints robot state, this also sends the robot urdf to /turtlebot_striker/robot_description
    robot_state_publisher = Node(
        name='robot_state_publisher', package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str),
                     'use_sim_time': True}],
        remappings=[('joint_states', '/turtlebot_striker/joint_states'),
                    ('robot_description', '/turtlebot_striker/robot_description')])

    # spawn robot in gazebo on the initial pose given by the task file
    spawn_gazebo_model = Node(
        name='spawn_gazebo_model', package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', '/turtlebot_striker/robot_description', '-name', 'robot',
                   '-x', str(robot_x), '-y', str(robot_y), '-z', '0.0', '-Y', str(robot_yaw)])

    # include launch file for controllers so that there is no need to launch them manually
    run_controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(striker_share, 'launch', 'run_controllers.launch.py')))

    # spawn the goal and the ball, report the goals and place the ball back when needed
    field_node = Node(
        name='field_node', package='turtlebot_striker', executable='field_node', output='screen',
        parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        resource_path,
        gazebo,
        gz_bridge,
        robot_state_publisher,
        spawn_gazebo_model,
        run_controllers,
        field_node,
    ])
