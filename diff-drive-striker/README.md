# EE451 Project 3 - Differential-drive ball striker

Author: Ömer Kayra Bekar

## Task and implementation

I use the robot, ball and goal poses to position the robot behind the ball, align it toward the goal, and push it into the goal. My controller converts the requested forward speed and yaw rate into left and right wheel angular velocities using differential-drive inverse velocity kinematics.

The package contains the supplied simulation and the `striker_controller` executable. The supplied field node, robot description, models and launch files are unchanged.

## Requirements

Ubuntu 24.04, ROS 2 Jazzy and the ROS/Gazebo dependencies of the supplied package, including `gz_ros2_control`.

## Build

Extract the archive so that the package is located at:

    ~/ee451_project3_check_ws/src/turtlebot_striker/package.xml

Then run:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ee451_project3_check_ws
colcon build --symlink-install --packages-select turtlebot_striker
source install/setup.bash
```

## Run

Terminal 1 - start the simulation:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ee451_project3_check_ws/install/setup.bash
ros2 launch turtlebot_striker spawn_robot_and_field.launch.py
```

Terminal 2 - after the robot, ball and goal appear and the wheel controller is active:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ee451_project3_check_ws/install/setup.bash
ros2 run turtlebot_striker striker_controller --ros-args -p use_sim_time:=true
```

Do not run `sample_velocities` or any other wheel-command publisher at the same time as `striker_controller`. The launch file already starts the joint-state broadcaster and wheel velocity controller.

## Control states

- APPROACH: move toward a point 0.42 m behind the ball on the ball-to-goal line.
- ALIGN: rotate toward the goal direction before pushing.
- PUSH: move forward while correcting the heading; return to APPROACH if the pushing geometry is lost.
- WAIT_FOR_BALL: command zero wheel speeds when required pose data are missing or older than 1 s.

A large jump in ball position resets the state to APPROACH. Both wheel commands are scaled by the same factor if either exceeds 20 rad/s. Commands are published in left-wheel, right-wheel order.

## Inverse velocity kinematics

Wheel radius r = 0.036 m; wheel separation L = 0.26 m:

    phi_right_dot = (v + L*omega/2)/r
    phi_left_dot  = (v - L*omega/2)/r

The derivation and simulation observations are in `report/EE451_Project3_Derivation.pdf`. The LaTeX source is included beside it.

## Simulation observations

I built and ran this controller in Gazebo. In the runs I observed, the robot moved behind the ball, pushed it into the goal, and continued toward the new ball position after respawning. I observed repeated stop-turn-move corrections and small changes in the ball direction during contact; these did not prevent goal completion in the observed runs. I did not record a numerical success rate or completion-time benchmark.

## Checks and troubleshooting

Check that both controllers are active:

```bash
ros2 control list_controllers -c /turtlebot_striker/controller_manager
```

Check the three required pose topics:

```bash
ros2 topic echo /model/robot/pose --once
ros2 topic echo /model/ball/pose --once
ros2 topic echo /model/goal/pose --once
```

Check that there is only one wheel-command publisher:

```bash
ros2 topic info /turtlebot_striker/wheel_velocity_controller/commands
```

If the robot does not move, check that Gazebo is running, both controllers are active, and all pose topics are publishing. The controller intentionally commands zero speeds when pose data are stale.

## Files

- `src/striker_controller.cpp`: pose callbacks, approach/alignment/pushing logic and inverse velocity mapping.
- `include/turtlebot_striker/striker_controller.hpp`: controller declarations and constants.
- `src/striker_controller_main.cpp`: ROS node entry point.
- `report/EE451_Project3_Derivation.tex` and `.pdf`: derivation, observations, limitations and AI assistance disclosure.

The parameter values are in the header and take effect after rebuilding the package.
