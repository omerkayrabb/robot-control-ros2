# EE451 Project 1 - three-joint RPP robot

Student: Omer Kayra Bekar. Date: 19 October 2026.
AI-assisted design and implementation based on the instructor's `rpbot` skeleton.

## Requirements and build

Ubuntu 24.04, ROS 2 Jazzy and the Gazebo/ROS development packages used in class.
The ZIP expands to exactly one `rpbot/` ROS source package. Use a fresh terminal
and a separate workspace to avoid replacing the previously working installation:

```bash
mkdir -p ~/ee451_submission_ws/src
unzip ~/Downloads/EE451_Project1_Submission.zip -d ~/ee451_submission_ws/src
source /opt/ros/jazzy/setup.bash
cd ~/ee451_submission_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install --packages-select rpbot --cmake-clean-cache
source ~/ee451_submission_ws/install/setup.bash
ros2 pkg prefix rpbot
```

Adjust the ZIP path if the browser saves elsewhere. The package prefix must end
in `ee451_submission_ws/install/rpbot`. Do not source an older workspace afterward.
Do not unzip over an existing old source tree: that may leave obsolete files.

## Run the required task (no obstacle)

```bash
source /opt/ros/jazzy/setup.bash
source ~/ee451_submission_ws/install/setup.bash
ros2 launch rpbot spawn_robot_and_goal.launch.py
```

This launches Gazebo, the RPP robot, bridge, three joint position controllers,
the supplied C++ ball-reset algorithm and the Python short-strike controller.
The C++ algorithm was structurally refactored for the coding guideline.

## Run the bonus task

Stop the previous launch with Ctrl+C before starting this one:

```bash
ros2 launch rpbot spawn_robot_and_hard_goal.launch.py
```

Defaults: `strike_speed:=1.9`, `strike_accel:=12.0`, `push_speed:=0.16`,
`test_mode:=random`, `seed:=-1`, `auto_score:=true`.
Speeds/acceleration are trajectory targets in m/s and m/s^2, not guaranteed ball speeds.
Do not run additional standalone control scripts concurrently. Gazebo must be playing.

The bonus environment manager publishes round ID 0 during reset and a positive ID
after fresh model poses are verified. It starts the next reset after 60 active
simulation seconds, plus creation/deletion transition time. The control node never
sets the ball pose, calls spawn/delete services or directly applies ball forces.

## Repeatable bonus checks

Use `test_mode:=corners` to cycle through `(1,-.5), (1.2,-.5), (1.2,.5),
`(1,.5), (1.1,0)` m, or `test_mode:=random` for random rounds:

```bash
ros2 launch rpbot spawn_robot_and_hard_goal.launch.py test_mode:=corners
```

Observe `ROUND_READY` and `RESULT ... status=GOAL`. The geometric goal detector
is not a contact sensor. Stop with Ctrl+C before launching another scene.

## Reproduce forward-kinematics verification

Stop other launches. Start the normal scene with autonomous control disabled:

```bash
ros2 launch rpbot spawn_robot_and_goal.launch.py auto_score:=false
```

In another terminal, source ROS and this workspace. Command the known test pose:

```bash
ros2 topic pub --once /rpbot/joint1_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.3]}'
ros2 topic pub --once /rpbot/joint2_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.2]}'
ros2 topic pub --once /rpbot/joint3_controller/commands std_msgs/msg/Float64MultiArray '{data: [0.5]}'
```

After settling, obtain actual joint values and TF; stop `tf2_echo` with Ctrl+C:

```bash
ros2 topic echo /rpbot/joint_states --once
ros2 run tf2_ros tf2_echo world end_effector
```

For `[theta,dz,dr]=[0.3,0.2,0.5]`, the frame origin is
`[1.003103,0.310296,0.350000]` m and yaw is 0.3 rad. The physical lower tip
has z=0.28 m. Use actual measured joints for an exact comparison; do not equate
rounded TF output with precise physical tracking accuracy.

## Design and software map

Serial joint order: R(theta), P(dr), P(dz). Controller/topic order: theta, dz, dr.
FK: `x=(.55+dr)*cos(theta)`, `y=(.55+dr)*sin(theta)`, `z_frame=.15+dz`.
The physical pusher bottom is `z_tip=.08+dz`. Radial reach is 0.55..1.75 m.

| File | Responsibility |
|---|---|
| `urdf/rpbot.urdf.xacro` | Robot joints, links, inertia, collision and control interfaces |
| `config/controller_parameters.yaml` | Three position controllers and joint-state broadcaster |
| `scripts/bonus_geometry.py` | FK/IK, collision margins, relocation candidates, strike timing |
| `scripts/bonus_controller.py` | Feedback relocation, settling, short strike, park and observation |
| `scripts/round_manager.py` | Bonus scene lifecycle and explicit round IDs |
| `scripts/striker_controller.py` | Normal-scene autonomous short strike |
| `src/ball_node.cpp`, `src/hard_ball_node.cpp` | Minimal C++ entry points |
| `src/environment.cpp`, `src/environment.hpp` | Shared original C++ environment algorithm |
| `src/environment_parameters.hpp` | C++ scene/service/log parameters |
| `src/model_spawner.cpp`, `.hpp` | Gazebo creation/removal service helper |
| `docs/bonus_calculations.pdf`, `.tex` | LaTeX report with full FK derivation and AI disclosure |
| `docs/evidence/bonus_corners.log` | Original supplied two-round Gazebo evidence |

The obsolete random-command executable has been removed. The hard C++ environment
is compiled but is not used by the default bonus launch. The 0.70 m box offset
already existed in the instructor's skeleton; it is not a new simplification.
Ball/goal/world physics and short robot geometry were not changed in the final revision.
The obstacle model has an added pose publisher; this is simulator ground truth,
not camera or LiDAR perception. The known obstacle dimensions are 0.6 x 0.6 x 0.6 m.

## Algorithm and limits

Read fresh poses; choose a safe shot or lateral stage point; lift, retract, rotate
and extend; push slowly to the stage point; lift and wait for the ball to settle;
recalculate the shot using its actual pose; accelerate into a short strike; stop
horizontal tracking after nominal 0.355 m travel, lift/retract and observe free roll.

The planner targets the supplied front spawn rectangle x=1..1.2, y=-.5...5 and one
known static box. It does not guarantee arbitrary rear spawns, dynamic obstacles or
general clutter. Ball-path margin is 0.06 m beyond the 0.10 m ball radius; robot
planning/runtime margins are 0.04/0.015 m around conservative link bounds.
Collision checks are sampled engineering checks, not a formal tracking guarantee.

## Verification status

The student reported successful compilation and normal/bonus simulation runs on
19 October 2026. The retained Gazebo log documents two bonus goals and an intervening
reset. Additional successful trials are student-reported. Packaging checks do not
constitute a new ROS/Gazebo run.

Offline commands (no ROS needed):

```bash
python3 scripts/striker_controller.py --self-test
python3 tests/test_bonus_offline.py
python3 tests/test_round_manager_offline.py
```

These check 2079 normal strike plans, 231 bonus spawn-grid plans, five synthetic
goal cycles and reset-service failure/pause handling. Synthetic physics assumptions
are documented in the report and are not presented as measured Gazebo results.

## Coding guideline and authorship

C++: file/function metadata; short main; implementations outside main/header files;
paired headers; named parameter header; one exit condition per loop; methods before
data members. Python: file/class/function documentation, separate statements and
consistent spacing/indentation. The C/C++ header-file rules are not Python syntax.
The project brief does not explicitly mandate C++ for the custom control node.

The inherited `package.xml` maintainer email is still a placeholder because the
student's address was not supplied. Replace `your@email.com` with the student's
institutional email before the final build/archive. The original license was not
specified meaningfully; no new open-source license is assigned here.

## Included report

`docs/bonus_calculations.pdf` is the current three-page report, generated with
LaTeX from the accompanying `docs/bonus_calculations.tex`. The archive contains
one ROS source package, including its report and offline tests. Build products,
Python caches and intermediate review files are excluded.
