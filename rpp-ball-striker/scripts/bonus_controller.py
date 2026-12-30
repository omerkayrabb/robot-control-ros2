#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Read ROS feedback and command the three-joint bonus relocation/strike sequence.
"""Feedback relocation + early-release striker for the EE451 single-box bonus.

Uses Gazebo pose feedback (not vision/LiDAR), joint position controllers only.
No service calls or ball force/pose commands are made by this robot controller.
The environment publishes round_id=0 during reset and a new ID when ready.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data,
)
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, UInt32
from bonus_geometry import (
    NAMES,
    HOVER,
    CONTACT,
    BALL_R,
    PIN_R,
    SERVO_K,
    Obstacle,
    clamp,
    ik,
    fk,
    unit,
    valid_q,
    configuration_safe,
    joint_path_safe,
    robot_clearance,
    raised_route,
    choose_plan,
    choose_shot,
    shot_safe,
    ball_path_safe,
)


def pose_yaw(q):
    """Extract planar yaw in radians from a ROS quaternion in xyzw fields.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class BonusController(Node):
    """Feedback state machine for relocation, short strike and next-round handling.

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
        super().__init__("rpp_bonus_controller")
        self.speed = float(self.declare_parameter("strike_speed", 1.9).value)
        self.accel = float(self.declare_parameter("strike_accel", 12.0).value)
        self.push_speed = float(self.declare_parameter("push_speed", 0.16).value)
        self.with_obstacle = bool(self.declare_parameter("with_obstacle", True).value)
        if not (
            0.4 <= self.speed <= 2.0
            and 8.0 <= self.accel <= 20.0
            and 0.04 <= self.push_speed <= 0.22
        ):
            raise ValueError(
                "Ranges: strike_speed .4..2, strike_accel 8..20, push_speed .04...22"
            )
        self.q = self.qv = self.command = self.target = None
        self.ball = self.obstacle = None
        self.ball_time = self.obstacle_time = self.q_time = -1.0
        self.ball_velocity = (0.0, 0.0)
        self.round_id = self.last_processed_round = 0
        self.round_start = self.ready_since = 0.0
        self.round_origin = None
        self.reference_obstacle = None
        self.state = "WAIT_SCENE"
        self.state_start = self.last_tick = self.now()
        self.last_log = -10.0
        self.stable = 0
        self.route = []
        self.purpose = None
        self.stage = self.shot = None
        self.crossed = False
        self.outcome = None
        self.successes = 0
        self.peak_speed = 0.0
        self.shot_start = None
        self.retry_plan = 0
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
        self.create_subscription(
            Pose, "/model/obstacle/pose", self.on_obstacle, qos_profile_sensor_data
        )
        durable = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(UInt32, "/rpbot/round_id", self.on_round, durable)
        self.create_timer(0.01, self.tick)
        self.get_logger().info(
            f"CONFIG: bonus={self.with_obstacle}, strike_speed={self.speed:.2f}, "
            f"strike_accel={self.accel:.2f}, push_speed={self.push_speed:.2f}. Waiting for scene feedback."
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

    def enter(self, state, text):
        """Change the state, reset its timing/counters and record a diagnostic message.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: state, text.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.state, self.state_start, self.stable = state, self.now(), 0
        self.get_logger().info(f"{state}: round={self.round_id} {text}")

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
            self.q, self.q_time = [values[n] for n in NAMES], self.now()
            velocities = dict(zip(msg.name, msg.velocity))
            self.qv = [velocities.get(n, 0.0) for n in NAMES]

    def on_ball(self, msg):
        """Accept ball-pose feedback and update state used by the next control tick.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        b = (msg.position.x, msg.position.y, msg.position.z)
        if not all(math.isfinite(v) for v in b):
            return
        if self.ball is not None:
            dt = self.now() - self.ball_time
            if 0.015 < dt < 0.25 and math.dist(b, self.ball) < 0.4:
                self.ball_velocity = (
                    (b[0] - self.ball[0]) / dt,
                    (b[1] - self.ball[1]) / dt,
                )
                if self.shot_start is not None:
                    self.peak_speed = max(
                        self.peak_speed, math.hypot(*self.ball_velocity)
                    )
                    if self.ball[0] < 4.0 <= b[0]:
                        t = (4.0 - self.ball[0]) / (b[0] - self.ball[0])
                        y = self.ball[1] + t * (b[1] - self.ball[1])
                        z = self.ball[2] + t * (b[2] - self.ball[2])
                        self.crossed |= abs(y) < 0.8 and 0.05 <= z <= 1.3
            else:
                self.ball_velocity = (0.0, 0.0)
        self.ball, self.ball_time = b, self.now()

    def on_obstacle(self, msg):
        """Accept obstacle-pose feedback; the simulator publishes ground truth, not vision data.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        vals = (msg.position.x, msg.position.y, pose_yaw(msg.orientation))
        if all(math.isfinite(v) for v in vals):
            self.obstacle, self.obstacle_time = Obstacle(*vals), self.now()

    def on_round(self, msg):
        """Invalidate the previous plan and lift when the environment announces a reset/new round.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if msg.data == self.round_id:
            return
        if (
            self.round_id > 0
            and self.outcome is None
            and self.last_processed_round == self.round_id
        ):
            self.result("RESET_INTERRUPTED")
        self.round_id = int(msg.data)
        self.ready_since = self.round_start = self.now()
        self.ball = None
        self.ball_velocity = (0.0, 0.0)
        self.shot_start = None
        self.crossed, self.outcome = False, None
        self.reference_obstacle = None
        self.retry_plan = 0
        if self.q is not None:
            self.command = self.q[:]
            self.target = [self.q[0], HOVER, self.q[2]]
            self.enter("RESET_LIFT", "Scene changed; lift before waiting/replanning.")
        else:
            self.enter("WAIT_SCENE", "Waiting for joint states.")

    def publish_hold(self):
        """Publish the stored position command to all three joint controllers.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if self.command is not None:
            for pub, value in zip(self.pubs, self.command):
                pub.publish(Float64MultiArray(data=[float(value)]))

    def set_command(self, command):
        """Check joint bounds and sampled clearance before publishing a new position command.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: command.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        obstacle = self.obstacle if self.with_obstacle else None
        if not valid_q(command) or not joint_path_safe(
            self.q, command, obstacle, margin=0.015
        ):
            self.command = self.q[:]
            self.publish_hold()
            self.result("STOP_COLLISION_CHECK")
            self.enter(
                "HALT",
                "Command violates reach/robot clearance. Inspect scene and restart.",
            )
            return False
        self.command = command
        self.publish_hold()
        return True

    def move(self, dt):
        """Slew position targets at approach speeds; confirm measured arrival for consecutive ticks.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: dt.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if self.command is None:
            self.command = self.q[:]
        cmd = self.command[:]
        for i, speed in enumerate((0.50, 0.35, 0.40)):
            cmd[i] += clamp(self.target[i] - cmd[i], -speed * dt, speed * dt)
        if not self.set_command(cmd):
            return False
        reached = all(
            abs(a - b) < tol
            for a, b, tol in zip(self.q, self.target, (0.006, 0.003, 0.004))
        )
        self.stable = self.stable + 1 if reached else 0
        return self.stable >= 15

    def start_route(self, target, purpose):
        """Plan checked lift/retract/rotate/extend waypoints toward the next contact location.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: target, purpose.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        obstacle = self.obstacle if self.with_obstacle else None
        try:
            self.route = raised_route(self.q, target, obstacle)
        except ValueError as error:
            self.fail(str(error))
            return
        self.command = self.q[:]
        self.target = self.route.pop(0)
        self.purpose = purpose
        self.enter("ROUTE", f"{purpose}: lift, retract, rotate, extend.")

    def lift_for(self, purpose):
        """Hold measured horizontal joints and raise the tool before the next task.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: purpose.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.command = self.q[:]
        self.target = [self.q[0], HOVER, self.q[2]]
        self.purpose = purpose
        self.enter("LIFT", f"Lift for {purpose}.")

    def result(self, status):
        """Record one outcome per round; count geometric goals without claiming contact sensing.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: status.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if self.outcome is not None:
            return
        self.outcome = status
        if status == "GOAL":
            self.successes += 1
        self.get_logger().info(
            f"RESULT: round={self.round_id} status={status} "
            f"spawn={self.round_origin} ball={self.ball} peak_speed={self.peak_speed:.2f} "
            f"total_goals={self.successes}"
        )

    def fail(self, reason):
        """Record a failed operation and move the state machine into its recovery/wait state.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: reason.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.get_logger().warning(f"ROUND_FAILED: {reason}")
        self.result("NO_GOAL")
        if self.q is not None:
            self.lift_for("PARK")
        else:
            self.enter("WAIT_RESET", reason)

    def plan_round(self):
        """Choose direct shooting or lateral relocation from fresh measured scene geometry.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        try:
            obstacle = self.obstacle if self.with_obstacle else None
            plan = choose_plan(self.ball, obstacle, self.speed, self.accel)
            self.stage, self.shot = plan.stage, plan.shot
            self.reference_ball = self.ball
            self.reference_obstacle = obstacle
            if plan.stage is None:
                self.get_logger().info(
                    f"PLAN: direct shot toward goal y={plan.shot.goal[1]:.3f}"
                )
                self.start_route(ik(*plan.shot.start), "SHOT")
            else:
                u = unit(self.ball, plan.stage)
                self.push_direction = u
                self.get_logger().info(
                    f"PLAN: obstacle=({obstacle.x:.3f},{obstacle.y:.3f}); "
                    f"relocate to ({plan.stage[0]:.3f},{plan.stage[1]:.3f}), "
                    f"then goal y={plan.shot.goal[1]:.3f}"
                )
                self.start_route(
                    ik(self.ball[0] - 0.24 * u[0], self.ball[1] - 0.24 * u[1]), "PUSH"
                )
        except ValueError as error:
            self.fail(str(error))

    def tick(self):
        """Advance one state-machine step from current feedback without blocking the ROS executor.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        now = self.now()
        if now < self.last_tick:
            self.enter("HALT", "Simulation time moved backwards; restart launch.")
        dt = min(0.04, max(0.0, now - self.last_tick))
        self.last_tick = now
        if self.q is None or not all(pub.get_subscription_count() for pub in self.pubs):
            return
        if self.command is None:
            self.command = self.q[:]
        if self.state == "HALT":
            self.publish_hold()
            return
        if now - self.q_time > 0.5:
            self.command = self.q[:]
            self.publish_hold()
            self.enter("HALT", "Joint feedback stale.")
            return
        # Reset motion is deliberately independent of temporarily absent ball poses.
        if self.state in ("WAIT_SCENE", "RESET_LIFT", "RESET_RETRACT"):
            if self.state == "RESET_LIFT":
                if self.move(dt):
                    self.target = [self.q[0], HOVER, 0.15]
                    self.enter("RESET_RETRACT", "Park at radius 0.70 m.")
            elif self.state == "RESET_RETRACT":
                if self.move(dt):
                    self.enter(
                        "WAIT_SCENE", "Waiting for fresh settled ball and obstacle."
                    )
            else:
                self.publish_hold()
                ready = (
                    self.round_id > 0
                    and self.round_id != self.last_processed_round
                    and self.ball is not None
                    and self.ball_time >= self.ready_since
                    and now - self.ball_time < 0.4
                    and now - self.ready_since > 0.35
                )
                if self.with_obstacle:
                    ready &= (
                        self.obstacle is not None
                        and self.obstacle_time >= self.ready_since
                        and now - self.obstacle_time < 0.5
                    )
                if ready and math.hypot(*self.ball_velocity) < 0.05:
                    self.last_processed_round = self.round_id
                    self.round_origin = self.ball
                    self.peak_speed = 0.0
                    self.plan_round()
            return
        if self.state == "WAIT_RESET":
            self.publish_hold()
            return
        if (
            self.ball is None
            or now - self.ball_time > 0.5
            or (self.with_obstacle and now - self.obstacle_time > 0.5)
        ):
            self.command = self.q[:]
            self.publish_hold()
            self.enter("HALT", "Pose feedback stale outside a declared reset.")
            return
        if self.with_obstacle and self.reference_obstacle is not None:
            o, r = self.obstacle, self.reference_obstacle
            if math.hypot(o.x - r.x, o.y - r.y) > 0.025 or abs(o.yaw - r.yaw) > 0.02:
                self.command = self.q[:]
                self.publish_hold()
                self.result("STOP_OBSTACLE_MOVED")
                self.enter(
                    "HALT", "Obstacle moved mid-round; stop and replan on restart."
                )
                return
        if (
            self.shot_start is not None
            and self.crossed
            and self.ball[0] >= 4.15
            and abs(self.ball[1]) < 0.8
        ):
            self.result("GOAL")
        if now - self.round_start > 52 and self.outcome is None:
            self.fail("Round time budget reached; leave time to park before reset.")
            return
        if now - self.state_start > 20 and self.state not in ("OBSERVE", "WAIT_RESET"):
            self.fail(f"{self.state} timeout")
            return
        if self.state == "ROUTE":
            if self.move(dt):
                if self.route:
                    self.target = self.route.pop(0)
                    self.stable = 0
                else:
                    if math.dist(self.ball[:2], self.reference_ball[:2]) > 0.035:
                        self.retry_plan += 1
                        if self.retry_plan > 2:
                            self.fail("Ball kept moving during raised approach")
                        else:
                            self.plan_round()
                        return
                    self.target = [self.q[0], CONTACT, self.q[2]]
                    self.enter("LOWER", f"Lower for {self.purpose}.")
            return
        if self.state == "LOWER":
            if self.move(dt):
                if self.purpose == "PUSH":
                    self.enter(
                        "PUSH", "Slow feedback relocation, then settle before the shot."
                    )
                else:
                    if math.dist(self.ball[:2], self.shot.ball) > 0.025:
                        self.lift_for("REPLAN")
                        return
                    self.shot_start = now
                    self.peak_speed, self.crossed = 0.0, False
                    self.enter(
                        "STRIKE",
                        f"speed={self.speed:.2f} accel={self.accel:.2f} "
                        f"release={self.shot.release_time:.3f}s goal_y={self.shot.goal[1]:.3f}",
                    )
            return
        if self.state == "PUSH":
            remaining = math.dist(self.ball[:2], self.stage)
            along = sum(
                (self.stage[i] - self.ball[i]) * self.push_direction[i] for i in (0, 1)
            )
            if remaining < 0.018 or along < 0.01:
                self.lift_for("SETTLE")
                return
            if abs(self.ball[0] - self.stage[0]) > 0.10:
                self.fail("Relocation lateral drift exceeds 10 cm")
                return
            if not ball_path_safe(self.ball, self.stage, self.obstacle):
                self.fail("Relocation line no longer clear")
                return
            u = unit(self.ball, self.stage)
            # Near the target, slow down so the free ball does not overshoot.
            speed = min(self.push_speed, 0.7 * remaining)
            desired = (
                self.ball[0] - (BALL_R + PIN_R - 0.002) * u[0] + speed / SERVO_K * u[0],
                self.ball[1] - (BALL_R + PIN_R - 0.002) * u[1] + speed / SERVO_K * u[1],
            )
            old = fk(self.command)
            distance = math.dist(old[:2], desired)
            fraction = min(1.0, 0.22 * dt / max(distance, 1e-9))
            try:
                q = ik(
                    old[0] + fraction * (desired[0] - old[0]),
                    old[1] + fraction * (desired[1] - old[1]),
                    CONTACT,
                )
                self.set_command(q)
            except ValueError as error:
                self.fail(str(error))
            if now - self.last_log >= 1.0:
                self.last_log = now
                self.get_logger().info(
                    f"RELOCATE: remaining={remaining:.3f}m ball={self.ball[:2]} "
                    f"speed={math.hypot(*self.ball_velocity):.3f}m/s"
                )
            return
        if self.state == "LIFT":
            if self.move(dt):
                if self.purpose == "SETTLE":
                    self.enter(
                        "SETTLE",
                        "Wait for low ball speed and recompute actual shot line.",
                    )
                elif self.purpose == "REPLAN":
                    self.plan_round()
                else:
                    self.target = [self.q[0], HOVER, 0.15]
                    self.enter("PARK", "Retract short arm while observing ball.")
            return
        if self.state == "SETTLE":
            self.publish_hold()
            self.stable = (
                self.stable + 1 if math.hypot(*self.ball_velocity) < 0.035 else 0
            )
            if self.stable >= 40:
                self.reference_ball = self.ball
                obstacle = self.obstacle if self.with_obstacle else None
                self.shot = choose_shot(self.ball, obstacle, self.speed, self.accel)
                if self.shot is None:
                    self.fail("No clear shot after measured relocation")
                    return
                self.get_logger().info(
                    f"AIM: actual ball={self.ball[:2]} goal={self.shot.goal}"
                )
                self.start_route(ik(*self.shot.start), "SHOT")
            elif now - self.state_start > 5.0:
                self.fail("Ball did not settle after relocation")
            return
        if self.state == "STRIKE":
            elapsed = now - self.shot_start
            if elapsed < self.shot.release_time:
                command, _, _ = self.shot.sample(elapsed)
                self.set_command(command)
            else:
                self.get_logger().info(
                    f"RELEASE: ball_speed={math.hypot(*self.ball_velocity):.2f}m/s, "
                    f"elapsed={elapsed:.3f}s; stop horizontal motion, lift and park."
                )
                self.lift_for("OBSERVE")
            return
        if self.state == "PARK":
            if self.move(dt):
                self.enter(
                    "OBSERVE" if self.shot_start is not None else "WAIT_RESET",
                    "Short arm parked, no ball chasing.",
                )
            return
        if self.state == "OBSERVE":
            self.publish_hold()
            if self.outcome is not None:
                self.enter("WAIT_RESET", "Wait for next environment round.")
            elif now - self.shot_start > 12.0:
                self.result("NO_GOAL")
                self.enter("WAIT_RESET", "No confirmed goal; inspect log.")
            elif now - self.last_log > 1.0:
                self.last_log = now
                self.get_logger().info(
                    f"ROLL: ball={self.ball[:2]} speed={math.hypot(*self.ball_velocity):.2f}"
                )


def main():
    """Initialize ROS, run callbacks until interruption, and clean up the node.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    rclpy.init()
    node = BonusController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
