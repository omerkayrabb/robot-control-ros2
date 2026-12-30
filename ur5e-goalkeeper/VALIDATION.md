# Verification record - 2026-11-08

## Executed in the authoring environment

- The delivered C++ mathematical core was compiled directly with g++ / C++17,
  optimization and `-Wall -Wextra -Wpedantic -Werror`.
- All 12 named C++ test groups passed. The exact output is below.
- Independently parsed URDF transforms were compared to the compiled C++ FK
  at 200 deterministic random joint configurations: maximum matrix/position
  element difference **5.492e-10**. The small difference reflects rounded
  pi/2 values in the supplied URDF.
- Analytical IK formulas in the report were independently evaluated at 200
  reachable poses. All returned regular branches reproduced their targets;
  worst best-branch transform error **6.287e-15**.
- The report's explicitly expanded position formula was checked against the
  matrix product at 100 random poses; maximum difference **2.220e-16 m**.
- Python sources, launch files and package XML were syntax-checked.
- LaTeX was compiled twice and all nine PDF pages were rendered and inspected.
- Supplied shooter files remain byte-identical. Only keeperbot is delivered.

```
PASS: URDF ready palm position and facing direction
PASS: Geometric Jacobian versus finite differences
PASS: 80 full-pose FK/IK round trips
PASS: Unreachable target rejected
PASS: Rotation logarithm at 180 degrees
PASS: Least-squares velocity with actual timestamps
PASS: Respawn, time reversal, gap and nonfinite input
PASS: Intercept planner, back-travel, stale and too-late rejection
PASS: Central goal grid (-0.7 to +0.7 m) reachable
PASS: Ground clearance and joint limits
PASS: Singular Jacobian remains finite
PASS: 1000-Hz actuator model tracks bounded commands
```

Run `bash tests/run_offline.sh` to reproduce the C++ and independent XML tests.
NumPy is required only for the Python check. The tests do not need ROS.

## Not executed / required before final submission

ROS 2, Gazebo and CMake are absent in the authoring environment. Therefore:

- Full ROS compilation with `colcon` and ROS-linked node execution: **not run**.
- CMake/ament configuration and install path execution: **not run**.
- Launch event order, QoS communication and controller feedback in Gazebo: **not run**.
- Physical save rate, collision behaviour and shot-to-shot transitions: **not measured**.
- Bag analyzer on a real recording: **not run**.

On the target Ubuntu installation, run the README commands, then test at least
30 full rounds and several shooter seeds. Inspect actual joint speeds,
ground/self/post collisions, ball contacts, and both preaim settings. Record
failures and incomplete trials as well as saves. Do not infer a save from an
accepted IK target or a missing goal-plane crossing.

## Assumptions and limits

- The supplied UR5e remains at world position `(4,0,0)`, with the original glove.
- Keeper actuator gain is **0.01**, manager rate **1000 Hz**; the code assumes
  their product is **10 /s**. Original value was 0.001. Shooter is unchanged.
- Live `geometry_msgs/Pose` messages are unstamped; local simulation reception
  times approximate measurement times.
- Ball motion is locally linear; collisions/bounces invalidate that approximation.
- Ground clearance screening is coarse, not a mesh self-collision planner.
- Some corner shots are outside the fixed-orientation workspace or time budget.
- Preaim reads observable shooter joints only and is explicitly optional.
- Artificial-plant tests validate command mathematics, not Gazebo physics.
