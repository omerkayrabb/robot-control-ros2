# Robot control in ROS 2

Ömer Kayra Bekar, Boğaziçi University, EE 451 Introduction to Robot Control, 2026.
Three robots that play ball in Gazebo, built with ROS 2 Jazzy.

| Project | Summary | Language |
|---|---|---|
| [UR5e goalkeeper](ur5e-goalkeeper) | Predicts the ball's path and moves a 6-axis arm to intercept it, with its own inverse kinematics | C++ |
| [Mobile striker](diff-drive-striker) | Differential-drive robot that lines up behind the ball and pushes it into the goal | C++ |
| [RPP ball striker](rpp-ball-striker) | Custom three-joint robot that moves the ball around an obstacle and scores | Python, C++ |

**Team term project (code not published here):** soccer with real differential-drive robots, ROS 2 and OptiTrack
camera tracking. I was responsible for the defender role. The code is shared team work.

## Credits

The packages build on starter code, robot descriptions, meshes and worlds supplied by the course; each
README or report says which parts. AI tools were used for assistance, as disclosed in each project.
No licence is granted, because parts of the material belong to others.
