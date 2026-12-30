# EE451 Project 2 - Predictive UR5e Keeper

**Validation status:** The mathematical and C++ core has passed offline tests.
Both ROS 2 packages built successfully on Ubuntu with ROS 2 Jazzy, and the
Gazebo simulation was launched with keeper state messages observed. These checks
do not establish a measured save rate; quantitative performance requires
completed simulation trials and recorded evidence.

## 1. Contents and scope

- `src/main.cpp`: ROS initialization, spinning, exception handling, and shutdown.
- `src/kinematics.cpp`: standard DH, forward kinematics, Jacobian, and damped full-pose inverse kinematics.
- `src/tracker.cpp`: linear regression over the latest five ball samples and target selection.
- `src/keeper_node.cpp`: ROS inputs/outputs and velocity/acceleration-limited control.
- `include/keeperbot/`: constants, class declarations, and function declarations.
- `report/report.tex`, `report/report.pdf`: kinematic derivations and project report.
- `tests/`: standalone C++ tests and independent XML model verification.
- `scripts/analyze_bag.py`: exports observed goal-plane crossings to CSV.

No shooter files were modified. The robot dimensions, glove, collision geometry,
initial joint configuration, and spawn position were preserved. In the keeper
URDF, only `position_proportional_gain` was changed from 0.001 to 0.01. With the
1000 Hz controller, the effective gain is 10 /s; `kActuatorGain` in
`parameters.hpp` is based on this value. Keep these three values consistent.

The target environment is ROS 2 Jazzy / Gazebo Harmonic. The launch behavior of
the starter package is retained. For a different ROS distribution, first verify
that the original packages work in that environment.

## 2. Workspace setup

A separate workspace avoids conflicts with an existing `keeperbot` package:

```bash
mkdir -p ~/ee451_project2_ws/src
```

Copy the **unmodified** `shooterbot` directory from the instructor's `src.zip`
to `~/ee451_project2_ws/src/shooterbot`. Copy the `keeperbot` directory from this
submission to `~/ee451_project2_ws/src/keeperbot`.
Each directory must contain `package.xml` directly; avoid an extra `src/src`
directory. Replace `maintainer@example.invalid` in `package.xml` with the
maintainer's email address.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ee451_project2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select keeperbot --event-handlers console_direct+
colcon test-result --verbose
```

If `rosdep` is not installed, complete its installation and setup for the
Ubuntu/ROS environment first. No additional C++ mathematics library
(Eigen/KDL/MoveIt) is required.

## 3. Starting the simulation

**Terminal 1 - shooter and world:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/ee451_project2_ws/install/setup.bash
ros2 launch shooterbot shooterbot.launch.py seed:=451
```

**Terminal 2 - keeper:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/ee451_project2_ws/install/setup.bash
ros2 launch keeperbot keeperbot.launch.py
```

Use the same `ROS_DOMAIN_ID` in every terminal. The launch sequence waits for
the shooter controllers, spawns the UR5e at `(4,0,0)`, and starts the keeper node
once its controller is active. `use_sim_time` is enabled, so pausing the
simulation also pauses control time. A different world name is not supported
with this assignment's shooter; retain the default `world:=default`.

**To use only the moving ball observations:**

```bash
ros2 launch keeperbot keeperbot.launch.py preaim_from_shooter:=false
```

By default, preaim observes the foot heading from the shooter's published joint
positions while the ball is stationary. The foot must approach within 0.4 m
behind the ball and be horizontal. No hidden random target, seed, or shooter
logs are used. Once the ball moves, the observed ball trajectory determines the
interception target. Disabling preaim may reduce performance when little
reaction time is available; both modes should be tested.

**To inspect the joints manually:** Stop the normal keeper launch, restart the
world, and run the following alternative. Do not spawn two UR5e robots in the
same world.

```bash
ros2 launch keeperbot slide_joints.launch.py
```

## 4. Control logic

1. Subscribe to `/model/ball/pose` (20 Hz, world-frame `geometry_msgs/Pose`).
   The message has no timestamp, so samples are timed using the ROS simulation clock.
2. Fit a least-squares line to the latest five samples using their actual sample
   times. The initial estimate requires at least three samples spanning 0.075 s.
   Invalid, excessively fast, discontinuous, and respawn-related samples are handled.
3. Predict the ball's arrival coordinates in y/z at the glove planes
   `x=3.65, 3.75, 3.55 m`. Because the ball has a finite radius, physical contact
   may occur before its center reaches the plane. The timing check includes a
   0.11 m allowance for early contact.
4. Keep the palm center at least 0.145 m above the ground to prevent the downward
   fingers from entering the ground while allowing contact with the ball of
   radius 0.1 m resting on the ground.
5. Solve full-pose inverse kinematics for each candidate using multiple initial
   guesses. Candidates must pass joint-limit and coarse ground-clearance checks
   and leave sufficient time for the estimated motion.
6. Generate position commands through the Gazebo proportional gain, with command
   velocities limited to 2.6 rad/s and accelerations limited to 10 rad/s².
   Planning runs at 10 Hz and command updates at 100 Hz.
7. An invalid new plan preserves the last valid target. Stale ball observations
   trigger a hold at the current configuration. A stationary ball or a ball
   moving away from the goal does not generate a new interception target.

`path_screen` is not a mesh or self-collision checker. It samples joints and the
glove for ground clearance; arm-to-arm, base, and goal collisions must also be
checked in the physics simulation. Some edge shots may be unreachable. The
system does not assume motion beyond the UR5e's geometric workspace or joint
velocity limits.

## 5. Monitoring and troubleshooting

```bash
ros2 topic echo /keeper/state
ros2 topic echo /keeper/target
ros2 topic hz /model/ball/pose
ros2 topic hz /ur5e/joint_states
ros2 control list_controllers -c /ur5e/controller_manager
```

- `WAITING_FOR_FEEDBACK`: missing or stale joint states; check controllers and namespaces.
- `OBSERVING`: stationary/receding ball, or no reliable velocity estimate yet.
- `PREAIM`: preparation based on foot heading; `INTERCEPT`: targeting based on the live ball trajectory.
- `UNREACHABLE_OR_UNSAFE`: candidates failed IK, geometry, ground-clearance, or prediction filters.
- `TOO_LATE`: candidates failed the timing check; the previous target is retained.
- `STALE_BALL_HOLD`: ball observations are unavailable; `BALL_PASSED_HOLD`: the ball has passed the goal.

`/keeper/target` is the last accepted **palm-center** target in world coordinates.
An `INTERCEPT` message alone does not demonstrate a successful save.

## 6. Simulation validation

First observe at least 30 rounds using the default range and a fixed seed. Then
test different seeds, both preaim modes, restarts, and pauses. Each trial should
contain exactly one shooter and one keeper in the same world. Preserve the logs.

```bash
ros2 bag record -o keeper_trial_451 /clock /ball/spawn_position /model/ball/pose /ur5e/joint_states /keeper/target /keeper/state /ur5e/arm_controller/commands
```

After recording, run the following in the same ROS environment:

```bash
ros2 run keeperbot analyze_bag.py keeper_trial_451 --csv keeper_trial_451.csv
```

The CSV classifies observed crossings only. `no_crossing_observed` does not
establish a save: the ball may have stopped short, missed, or been absent from
an incomplete recording. Report a save rate only with video/contact evidence
and a count of completed rounds. Update pending checks in `VALIDATION.md` with
the actual results.

## 7. Offline tests and report compilation

```bash
cd keeperbot
cmake -S . -B /tmp/keeper-tests -DKEEPERBOT_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/keeper-tests -j2
ctest --test-dir /tmp/keeper-tests --output-on-failure
python3 tests/verify_model.py /tmp/keeper-tests/kinematics_probe
```

The last command requires `numpy`. If CMake is unavailable,
`tests/run_offline.sh` compiles the same tests directly with g++.

```bash
bash tests/run_offline.sh
cd report
pdflatex -interaction=nonstopmode -halt-on-error report.tex
pdflatex -interaction=nonstopmode -halt-on-error report.tex
```

A precompiled `report.pdf` is included. The report distinguishes offline tests,
the ROS 2 build result, and initial Gazebo observations. Quantitative save
performance requires completed simulation recordings.
