"""Add a predictive UR5e goalkeeper to the existing Gazebo world."""
import asyncio
import os
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, OpaqueCoroutine, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import IncludeLaunchDescription, Shutdown
from launch.logging import get_logger
from launch.substitutions import AndSubstitution, Command, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


async def wait_for_shooter(context, actions, timeout=60.0):
    """Wait inside launch without blocking Gazebo startup or shutdown."""
    logger = get_logger('keeperbot.launch')
    logger.info('Waiting for the shooter controllers before adding the keeper.')
    ros_context = Context()
    rclpy.init(args=[], context=ros_context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('keeper_launch_readiness', context=ros_context,
                             enable_rosout=False, start_parameter_services=False)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(node)
    client = node.create_client(ListControllers, '/rpbot/controller_manager/list_controllers')
    required = {f'joint{i}_controller' for i in range(1, 5)}
    deadline = time.monotonic() + timeout  # Wall time works before Gazebo publishes /clock.
    pending = None
    requested = 0.0
    ready = False
    try:
        while not context.is_shutdown and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0)
            if pending is not None:
                if pending.done():
                    response = pending.result()
                    active = {c.name for c in response.controller if c.state == 'active'}
                    if required <= active:
                        ready = True
                        break
                    pending = None
                elif time.monotonic() - requested >= 1.0:
                    client.remove_pending_request(pending)
                    pending.cancel()
                    pending = None
            if pending is None and client.service_is_ready():
                pending = client.call_async(ListControllers.Request())
                requested = time.monotonic()
            await asyncio.sleep(min(0.1, max(0.0, deadline - time.monotonic())))
    finally:
        executor.shutdown()
        node.destroy_node()
        ros_context.try_shutdown()
    if context.is_shutdown:
        return
    if ready:
        logger.info('Shooter ready; adding keeper to the existing world.')
        await context.emit_event(IncludeLaunchDescription(LaunchDescription(actions)))
    else:
        logger.error('Shooter unavailable. Start shooterbot first with the same ROS_DOMAIN_ID. '
                     'For another running world, use wait_for_shooter:=false.')
        await context.emit_event(Shutdown(reason='Running shooter was not ready'))


def generate_launch_description():
    share = get_package_share_directory('keeperbot')
    automatic = NotSubstitution(LaunchConfiguration('sliders'))
    enabled = LaunchConfiguration('enable_keeper')
    spawner = Node(name='ur5e_controller_spawner', package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'arm_controller', '--controller-manager',
                        '/ur5e/controller_manager', '--controller-manager-timeout', '60'])
    controls = [
        Node(package='keeperbot', executable='joint_sliders.py', output='screen',
             condition=IfCondition(LaunchConfiguration('sliders'))),
        Node(package='keeperbot', executable='keeper_node', output='screen',
             condition=IfCondition(AndSubstitution(enabled, automatic)),
             parameters=[{'use_sim_time': True,
                          'preaim_from_shooter': ParameterValue(LaunchConfiguration('preaim_from_shooter'), value_type=bool)}]),
    ]
    actions = [
        Node(name='ur5e_state_publisher', package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', 'ur5e.urdf.xacro')]), value_type=str),
                          'frame_prefix': 'ur5e/', 'use_sim_time': True}],
             remappings=[('joint_states', '/ur5e/joint_states'), ('robot_description', '/ur5e/robot_description')]),
        Node(name='spawn_ur5e', package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', LaunchConfiguration('world'), '-topic', '/ur5e/robot_description',
                        '-name', 'ur5e', '-x', '4.0', '-y', '0.0', '-z', '0.0']),
        spawner,
    ]

    def after_controllers(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='UR5e controller activation failed'))]
        return [GroupAction(actions=controls)]

    return LaunchDescription([
        DeclareLaunchArgument('sliders', default_value='false', description='Show joint sliders instead of autonomous control.'),
        DeclareLaunchArgument('world', default_value='default'),
        DeclareLaunchArgument('enable_keeper', default_value='true', description='Start the predictive keeper controller.'),
        DeclareLaunchArgument('preaim_from_shooter', default_value='true', description='Observe foot heading before the kick; live ball tracking always takes priority.'),
        DeclareLaunchArgument('wait_for_shooter', default_value='true', description='Wait for shooter controllers; false for an independent running Gazebo world.'),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_controllers)),
        OpaqueCoroutine(coroutine=wait_for_shooter, args=[actions],
                        condition=IfCondition(LaunchConfiguration('wait_for_shooter'))),
        GroupAction(condition=UnlessCondition(LaunchConfiguration('wait_for_shooter')), actions=actions),
    ])
