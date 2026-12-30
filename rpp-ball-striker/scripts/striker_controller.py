#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Read ball/joint feedback and score in the environment without an obstacle.
"""Short RPP striker: slow raised approach, accelerated strike, then free ball roll.

Controller order is theta, vertical dz, radial dr (not serial-chain order).
This uses only published ball pose, joint states and joint position commands.
The normal launch uses the supplied C++ reset algorithm, structurally refactored for the coding guideline. Requires the short striker model and its 0.10 position gain.
AI-assisted implementation; Gazebo contact behavior must be validated locally.
"""

import math
import sys

NAMES = ("base_to_link1", "link1_to_link2", "radial_slide")
LIMITS = ((-3.1415, 3.1415), (-0.06, 0.30), (0.0, 1.20))
HOVER = 0.20
CONTACT_Z = -0.03


def ik(x, y, z_joint):
    """Convert world XY and vertical displacement to [theta, dz, dr]; reject unreachable targets.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: x, y, z_joint.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    q = [math.atan2(y, x), z_joint, math.hypot(x, y) - 0.55]
    if not all(math.isfinite(v) and lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)):
        raise ValueError(f"Target outside joint limits: x={x:.3f}, y={y:.3f}")
    return q


def fk(q):
    """Compute the world end-effector frame position from [theta, dz, dr].

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return ((0.55 + q[2]) * math.cos(q[0]), (0.55 + q[2]) * math.sin(q[0]), 0.15 + q[1])


def direction(ball):
    # Aim at the middle of the goal; the robot will stop well before it.
    """Return the XY unit vector toward the selected goal point.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: ball.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    dx, dy = 4.0 - ball[0], -ball[1]
    norm = math.hypot(dx, dy)
    if norm < 0.03:
        return (1.0, 0.0)
    return (dx / norm, dy / norm)


def in_spawn(ball):
    """Recognize the supplied spawn rectangle with pose/height tolerances.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: ball.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return 0.95 <= ball[0] <= 1.25 and abs(ball[1]) <= 0.55 and 0.07 <= ball[2] <= 0.13


def goal_crossing(a, b):
    """Ball-center crossing through mouth; includes ball clearance at posts/bar.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if not (a[0] < 4.0 <= b[0]) or b[0] - a[0] > 0.4:
        return False
    t = (4.0 - a[0]) / (b[0] - a[0])
    y = a[1] + t * (b[1] - a[1])
    z = a[2] + t * (b[2] - a[2])
    return abs(y) < 0.80 and 0.05 <= z <= 1.30


def strike_plan(ball, requested_speed=1.9, accel=12.0):
    """Construct the normal-scene run-up profile while reserving joint-limit headroom.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: ball, requested_speed, accel.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if not 0.4 <= requested_speed <= 2.0:
        raise ValueError("strike_speed must be between 0.4 and 2.0 m/s.")
    if not 8.0 <= accel <= 20.0:
        raise ValueError("strike_accel must be between 8.0 and 20.0 m/s^2.")
    ux, uy = direction(ball)
    px, py = ball[0] - 0.38 * ux, ball[1] - 0.38 * uy
    ik(px, py, HOVER)  # Check run-up point before motion.
    dot = px * ux + py * uy
    # Stop at radius 1.68 m, leaving joint-limit room for feedforward.
    distance = -dot + math.sqrt(max(0.0, dot * dot + 1.68**2 - px * px - py * py))
    if distance < 0.4:
        raise ValueError("Insufficient run-up and follow-through distance.")
    speed = min(requested_speed, math.sqrt(accel * distance))
    ta = speed / accel
    cruise = max(0.0, (distance - speed * speed / accel) / speed)
    return (px, py, ux, uy, distance, accel, speed, ta, cruise)


def strike_release_time(plan):
    """Cut horizontal commands after 10 cm nominal follow-through, BEFORE braking.

    Run-up to first contact: .38 - (.10 ball radius + .025 pin radius).
    This is geometric timing, not contact-force detection. Actual separation
    depends on tracking/contact physics and is diagnosed by SHOT logs.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: plan.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
    """
    _, _, _, _, distance, accel, speed, ta, cruise = plan
    travel = 0.38 - 0.125 + 0.10
    accel_distance = 0.5 * accel * ta * ta
    if travel > distance - accel_distance:
        raise ValueError("Release would occur during braking.")
    if travel <= accel_distance:
        return math.sqrt(2 * travel / accel)
    return ta + (travel - accel_distance) / speed


def strike_sample(plan, t):
    """Evaluate position and nominal velocity along the planned straight strike.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: plan, t.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    px, py, ux, uy, distance, accel, speed, ta, cruise = plan
    total = 2 * ta + cruise
    t = max(0.0, min(t, total))
    if t < ta:
        travel = 0.5 * accel * t * t
        velocity = accel * t
    elif t < ta + cruise:
        travel = 0.5 * accel * ta * ta + speed * (t - ta)
        velocity = speed
    else:
        remaining = total - t
        travel = distance - 0.5 * accel * remaining * remaining
        velocity = accel * remaining
    x, y = px + travel * ux, py + travel * uy
    q = ik(x, y, CONTACT_Z)
    vx, vy = velocity * ux, velocity * uy
    radius = math.hypot(x, y)
    theta_dot = (x * vy - y * vx) / (radius * radius)
    radial_dot = (x * vx + y * vy) / radius
    # Gazebo position interface: velocity = gain * update_rate * error.
    # Matching feedforward helps the ACTUAL tip attain the strike velocity.
    k = 0.10 * 100.0
    command = [q[0] + theta_dot / k, CONTACT_Z, q[2] + radial_dot / k]
    return command, q, velocity, total


def self_test():
    """Check normal-scene release trajectories and joint limits offline, without Gazebo.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    count = 0
    for accel in (8.0, 12.0, 20.0):
        for speed in (0.4, 1.9, 2.0):
            for i in range(11):
                for j in range(21):
                    ball = (1.0 + 0.02 * i, -0.5 + 0.05 * j, 0.1)
                    plan = strike_plan(ball, speed, accel)
                    release = strike_release_time(plan)
                    assert release < plan[7] + plan[8]
                    for k in range(101):
                        command, q, v, _ = strike_sample(plan, release * k / 100)
                        assert all(
                            lo <= a <= hi for a, (lo, hi) in zip(command, LIMITS)
                        )
                        xy = fk(q)[:2]
                        cross = (xy[0] - plan[0]) * plan[3] - (xy[1] - plan[1]) * plan[
                            2
                        ]
                        assert abs(cross) < 1e-9
                    endpoint = fk(strike_sample(plan, release)[1])
                    assert abs(math.dist(endpoint[:2], plan[:2]) - 0.355) < 1e-9
                    count += 1
    assert goal_crossing((3.99, 0, 0.1), (4.01, 0, 0.1))
    assert not goal_crossing((3.99, 0.9, 0.1), (4.01, 0.9, 0.1))
    print(
        f"PASS: {count} release plans; {count*101} feedforward/IK samples inside limits."
    )
    print("Actual ball speed and scoring still require Gazebo validation.")


def main():
    """Initialize ROS, run callbacks until interruption, and clean up the node.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    class GoalController(Node):
        """Normal-scene short-strike controller with measured ball and joint feedback.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: See class fields and methods..
        Output: Instance with the documented responsibility.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """

        def __init__(self):
            """Initialize the instance fields and required ROS interfaces or test fixtures.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: Instance state / no explicit arguments..
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            super().__init__("rpp_striker_controller")
            self.strike_speed = float(self.declare_parameter("strike_speed", 1.9).value)
            if not 0.4 <= self.strike_speed <= 2.0:
                raise ValueError("strike_speed must be between 0.4 and 2.0 m/s.")
            self.strike_accel = float(
                self.declare_parameter("strike_accel", 12.0).value
            )
            if not 8.0 <= self.strike_accel <= 20.0:
                raise ValueError("strike_accel must be between 8.0 and 20.0 m/s^2.")
            self.q_velocity = None
            self.shot_started = None
            self.last_shot_log = -1.0
            self.plan = None
            self.peak_ball_speed = 0.0
            self.current_ball_speed = 0.0
            self.state = "WAIT_DATA"
            self.q = self.ball = self.command = self.target = None
            self.q_time = self.ball_time = None
            self.last_tick = self.phase_start = None
            self.round_start = 0.0
            self.reference = None
            self.stable = 0
            self.spawn_stable = 0
            self.reset_seen = False
            self.crossed = False
            self.successes = 0
            self.last_log = 0.0
            self.pubs = [
                self.create_publisher(
                    Float64MultiArray, f"/rpbot/joint{i}_controller/commands", 10
                )
                for i in (1, 2, 3)
            ]
            self.create_subscription(
                JointState, "/rpbot/joint_states", self.on_q, qos_profile_sensor_data
            )
            self.create_subscription(
                Pose, "/model/ball/pose", self.on_ball, qos_profile_sensor_data
            )
            self.create_timer(0.01, self.tick)
            self.get_logger().info(
                f"CONFIG: strike_speed={self.strike_speed:.2f} m/s, strike_accel={self.strike_accel:.2f} m/s^2; early release enabled."
            )
            self.get_logger().info(
                "WAIT_DATA: short striker model, 3 controllers and ball pose required. Gazebo must be playing."
            )

        def now(self):
            """Return the ROS node clock time in seconds; use_sim_time selects Gazebo time.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: Instance state / no explicit arguments..
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            return self.get_clock().now().nanoseconds * 1e-9

        def on_q(self, msg):
            """Map joint names to the fixed controller order and record measured joint feedback.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: msg.
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            values = dict(zip(msg.name, msg.position))
            if all(n in values and math.isfinite(values[n]) for n in NAMES):
                self.q = [values[n] for n in NAMES]
                self.q_time = self.now()
                velocities = dict(zip(msg.name, getattr(msg, "velocity", [])))
                self.q_velocity = (
                    [velocities[n] for n in NAMES]
                    if all(
                        n in velocities and math.isfinite(velocities[n]) for n in NAMES
                    )
                    else None
                )

        def on_ball(self, msg):
            """Accept ball-pose feedback and update state used by the next control tick.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: msg.
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            p = msg.position
            b = (p.x, p.y, p.z)
            if not all(math.isfinite(v) for v in b):
                return
            if self.ball is not None:
                jump = math.dist(b, self.ball)
                elapsed = self.now() - self.ball_time
                if 0.02 <= elapsed <= 0.20 and jump < 0.4:
                    self.current_ball_speed = math.dist(b[:2], self.ball[:2]) / elapsed
                    if self.state in ("STRIKE", "LIFT_SHOT", "OBSERVE"):
                        self.peak_ball_speed = max(
                            self.peak_ball_speed, self.current_ball_speed
                        )
                if in_spawn(b) and (self.ball[0] > 1.35 or jump > 0.6):
                    self.reset_seen = True
                if self.state in ("STRIKE", "LIFT_SHOT", "OBSERVE") and goal_crossing(
                    self.ball, b
                ):
                    self.crossed = True
            self.ball = b
            self.ball_time = self.now()

        def tip_speed_text(self):
            """Format measured tip-speed diagnostics from joint velocities and the Jacobian.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: Instance state / no explicit arguments..
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            if self.q_velocity is None:
                return "unknown"
            return f"{math.hypot(self.q_velocity[2],(0.55+self.q[2])*self.q_velocity[0]):.2f}"

        def publish(self):
            """Publish the current command or record its fake-test counterpart.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: Instance state / no explicit arguments..
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            for pub, value in zip(self.pubs, self.command):
                pub.publish(Float64MultiArray(data=[float(value)]))

        def enter(self, state, message):
            """Change the state, reset its timing/counters and record a diagnostic message.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: state, message.
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            self.state = state
            self.phase_start = self.now()
            self.stable = 0
            self.get_logger().info(f"{state}: {message}")

        def lift(self, wait_reset, message):
            """Raise the normal-scene tool while preserving horizontal position and reset intent.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: wait_reset, message.
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            self.command = self.q[:]
            self.target = [self.q[0], HOVER, self.q[2]]
            self.enter("LIFT_WAIT" if wait_reset else "RAISE", message)

        def halt(self, message):
            """Stop the current normal-scene motion and record why feedback was rejected.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: message.
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            if self.q is not None:
                self.command = self.q[:]
                self.publish()
            self.state = "HALT"
            self.get_logger().error(message + " Restart after checking the scene.")

        def tick(self):
            """Advance one state-machine step from current feedback without blocking the ROS executor.

            Date: 2026-10-19.
            Developed by: Omer Kayra Bekar, with AI assistance.
            Input: Instance state / no explicit arguments..
            Output: See the summary; callbacks update state, pure functions return a result.
            Additional info: Distances in metres, angles in radians, time in seconds.
            """
            if self.state == "HALT":
                return
            now = self.now()
            if self.last_tick is None:
                self.last_tick = self.phase_start = now
            if now < self.last_tick:
                self.halt("Simulation clock moved backwards.")
                return
            dt = min(0.10, max(0.0, now - self.last_tick))
            self.last_tick = now
            if (
                self.q is None
                or self.ball is None
                or not all(p.get_subscription_count() for p in self.pubs)
            ):
                if now - self.phase_start > 15:
                    self.halt("Missing joint states, ball pose or command subscribers.")
                return
            if now - self.q_time > 1.0 or now - self.ball_time > 1.0:
                self.halt("Feedback is stale.")
                return
            if (
                self.shot_started is not None
                and self.state in ("STRIKE", "LIFT_SHOT", "OBSERVE")
                and now - self.shot_started < 2.0
                and now - self.last_shot_log >= 0.10
            ):
                self.last_shot_log = now
                gap = math.dist(fk(self.q)[:2], self.ball[:2]) - 0.125
                self.get_logger().info(
                    f"SHOT: t={now-self.shot_started:.2f}s phase={self.state} "
                    f"tip_speed~{self.tip_speed_text()} ball_speed~{self.current_ball_speed:.2f} m/s "
                    f"gap_xy~{gap:.3f} m ball_x={self.ball[0]:.3f}"
                )
            if self.state == "WAIT_DATA":
                self.reset_seen = False
                self.lift(False, "Lift before approaching a new ball.")
            if self.reset_seen:
                self.reset_seen = False
                if self.state in (
                    "MOVE",
                    "LOWER",
                    "STRIKE",
                    "LIFT_SHOT",
                    "OBSERVE",
                    "WAIT_RESET",
                ):
                    self.lift(
                        False, "New ball/reset detected; lifting and reacquiring."
                    )
                    self.crossed = False
            if self.state in ("WAIT_BALL", "WAIT_RESET"):
                self.publish()
                if self.state == "WAIT_RESET":
                    # Fallback when a reset inside the spawn region has a small jump.
                    if now - self.round_start > 61 and in_spawn(self.ball):
                        self.lift(False, "Next reset interval reached.")
                    return
                self.spawn_stable = self.spawn_stable + 1 if in_spawn(self.ball) else 0
                if self.spawn_stable < 30:
                    return
                self.spawn_stable = 0
                self.reference = self.ball
                ux, uy = direction(self.ball)
                try:
                    self.target = ik(
                        self.ball[0] - 0.38 * ux, self.ball[1] - 0.38 * uy, HOVER
                    )
                except ValueError as error:
                    self.halt(str(error))
                    return
                self.round_start = now
                self.crossed = False
                self.enter(
                    "MOVE", f"Approach ball x={self.ball[0]:.3f}, y={self.ball[1]:.3f}."
                )

            if (
                self.state in ("MOVE", "LOWER")
                and math.dist(self.ball[:2], self.reference[:2]) > 0.03
            ):
                self.lift(False, "Ball shifted before contact; reacquiring.")
            if self.state == "OBSERVE":
                self.publish()
                if self.crossed and self.ball[0] >= 4.15 and abs(self.ball[1]) < 0.8:
                    self.successes += 1
                    self.enter(
                        "WAIT_RESET",
                        f"GOAL: free roll crossed mouth. Total={self.successes}; peak measured ball speed={self.peak_ball_speed:.2f} m/s.",
                    )
                elif now - self.phase_start > 8:
                    self.enter(
                        "WAIT_RESET",
                        f"NO_GOAL: ball x={self.ball[0]:.3f}, y={self.ball[1]:.3f}; peak speed={self.peak_ball_speed:.2f} m/s. Waiting for reset.",
                    )
                elif now - self.last_log > 1:
                    self.last_log = now
                    self.get_logger().info(
                        f"ROLL: ball x={self.ball[0]:.3f}, y={self.ball[1]:.3f}, speed~{self.current_ball_speed:.2f} m/s"
                    )
                return
            if self.state == "STRIKE":
                elapsed = now - self.phase_start
                release = strike_release_time(self.plan)
                command, _, _, _ = strike_sample(self.plan, elapsed)
                if elapsed < release:
                    self.command = [
                        max(lo, min(hi, a)) for a, (lo, hi) in zip(command, LIMITS)
                    ]
                    self.publish()
                    return
                # Stop the horizontal motion and lift; do not chase the ball.
                self.command = self.q[:]
                self.target = [self.q[0], HOVER, self.q[2]]
                self.get_logger().info(
                    f"RELEASE: t={elapsed:.2f}s (planned {release:.3f}s), ball_speed~{self.current_ball_speed:.2f} m/s, tip_speed~{self.tip_speed_text()} m/s. Cut horizontal motion before braking."
                )
                self.enter(
                    "LIFT_SHOT",
                    "Hold measured horizontal position and lift. Observe whether the ball separates.",
                )
            if (
                self.state not in ("WAIT_BALL", "WAIT_RESET")
                and now - self.phase_start > 25
            ):
                self.halt("Joint motion timeout.")
                return
            for i, speed in enumerate((0.45, 0.35, 0.40)):
                error = self.target[i] - self.command[i]
                self.command[i] += max(-speed * dt, min(speed * dt, error))
            self.publish()
            reached = all(
                abs(a - b) < tol
                for a, b, tol in zip(self.q, self.target, (0.006, 0.003, 0.004))
            )
            self.stable = self.stable + 1 if reached else 0
            if self.stable < 20:
                return
            if self.state == "RAISE":
                self.enter(
                    "WAIT_BALL", "Waiting for a settled ball in its spawn region."
                )
            elif self.state == "MOVE":
                self.target[1] = CONTACT_Z
                self.enter("LOWER", "Lower cylindrical pusher behind the ball.")
            elif self.state == "LOWER":
                try:
                    self.plan = strike_plan(
                        self.reference, self.strike_speed, self.strike_accel
                    )
                except ValueError as error:
                    self.halt(str(error))
                    return
                self.peak_ball_speed = 0.0
                self.crossed = False
                self.shot_started = now
                self.last_shot_log = now - 1.0
                self.enter(
                    "STRIKE",
                    f"Nominal tip speed={self.plan[6]:.2f} m/s; accel={self.strike_accel:.2f} m/s^2; release after {strike_release_time(self.plan):.3f}s / 0.355 m travel.",
                )
            elif self.state == "LIFT_SHOT":
                self.enter(
                    "OBSERVE", "Robot stopped and raised. Observe free ball roll."
                )
            elif self.state == "LIFT_WAIT":
                self.enter(
                    "WAIT_RESET",
                    "Waiting for the next ball. Do not run another controller.",
                )

    rclpy.init()
    node = GoalController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        self_test()
    else:
        main()
