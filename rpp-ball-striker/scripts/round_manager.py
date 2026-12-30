#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Reset the supplied ball/box environment and announce explicit round readiness.
"""Environment-only reset manager: same original ball/box geometry and bounds.

An asynchronous state machine keeps the ROS executor processing /clock and
service responses. No blocking sleep/spin loop. This is an independently tested
replacement for reset scheduling; the user's earlier error log was not provided,
so it is not presented as a proven diagnosis of that earlier failure.
"""

import math
import random
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data,
)
from ament_index_python.packages import get_package_share_directory
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SpawnEntity, DeleteEntity
from geometry_msgs.msg import Pose
from std_msgs.msg import UInt32


class RoundManager(Node):
    """Manage scene reset services independently of robot joint control.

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
        super().__init__("rpp_round_manager")
        self.with_obstacle = bool(self.declare_parameter("with_obstacle", True).value)
        self.period = float(self.declare_parameter("round_period", 60.0).value)
        self.test_mode = str(self.declare_parameter("test_mode", "random").value)
        seed = int(self.declare_parameter("seed", -1).value)
        if self.period < 15 or self.test_mode not in ("random", "corners"):
            raise ValueError("round_period >= 15; test_mode random or corners")
        self.rng = random.Random(None if seed < 0 else seed)
        self.share = Path(get_package_share_directory("rpbot"))
        self.spawn = self.create_client(SpawnEntity, "/world/default/create")
        self.remove = self.create_client(DeleteEntity, "/world/default/remove")
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.round_pub = self.create_publisher(UInt32, "/rpbot/round_id", qos)
        self.create_subscription(
            Pose, "/model/ball/pose", self.on_ball, qos_profile_sensor_data
        )
        self.create_subscription(
            Pose, "/model/obstacle/pose", self.on_obstacle, qos_profile_sensor_data
        )
        self.state, self.round, self.active_at = "WAIT_SERVICES", 0, 0.0
        self.ball = self.obstacle = None
        self.ball_time = self.obstacle_time = -1.0
        self.future, self.current_op = None, None
        self.ops = []
        self.wait_until = self.verify_since = 0.0
        self.wall_started = self.last_wall_log = time.monotonic()
        self.retries, self.retry_at = 0, 0.0
        self.round_pub.publish(UInt32(data=0))
        # Steady-clock timer can report missing services even when Gazebo is paused.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.get_logger().info(
            f"ENV: mode={self.test_mode}, period={self.period:.1f}s simulation time; "
            "ball x=[1,1.2], y=[-.5,.5]; box offset=(.7,0)."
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

    def on_ball(self, msg):
        """Accept ball-pose feedback and update state used by the next control tick.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.ball = (msg.position.x, msg.position.y, msg.position.z)
        self.ball_time = self.now()

    def on_obstacle(self, msg):
        """Accept obstacle-pose feedback; the simulator publishes ground truth, not vision data.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.obstacle = (msg.position.x, msg.position.y)
        self.obstacle_time = self.now()

    def fail(self, reason):
        """Record a failed operation and move the state machine into its recovery/wait state.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: reason.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.state = "ERROR"
        self.round_pub.publish(UInt32(data=0))
        self.get_logger().error(
            f"RESET_ERROR: {reason}. Keep this log; restart the full launch."
        )

    def begin_round(self):
        """Choose the next original-bounds spawn and queue ordered scene service operations.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.round_pub.publish(UInt32(data=0))
        self.round += 1
        if self.test_mode == "corners":
            cases = ((1.0, -0.5), (1.2, -0.5), (1.2, 0.5), (1.0, 0.5), (1.1, 0.0))
            self.position = cases[(self.round - 1) % len(cases)]
        else:
            self.position = (self.rng.uniform(1.0, 1.2), self.rng.uniform(-0.5, 0.5))
        self.ops = []
        if self.round > 1:
            if self.with_obstacle:
                self.ops.append(("remove", "obstacle"))
            self.ops.append(("remove", "ball"))
        if self.with_obstacle:
            self.ops.append(("spawn", "obstacle"))
        self.ops.append(("spawn", "ball"))
        self.future, self.current_op = None, None
        self.wait_until, self.retries = self.now() + 0.2, 0
        self.state = "OPERATIONS"
        self.get_logger().info(
            f"RESET_BEGIN: round={self.round}; target ball={self.position}"
        )

    def request(self, op):
        """Build and send one create/remove request; keep its future to prevent duplicate sends.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: op.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        kind, name = op
        if kind == "remove":
            request = DeleteEntity.Request()
            request.entity.name, request.entity.type = name, Entity.MODEL
            client = self.remove
        else:
            request = SpawnEntity.Request()
            factory = request.entity_factory
            factory.name = name
            factory.allow_renaming = False
            factory.sdf_filename = str(self.share / "models" / f"{name}.sdf")
            factory.pose.position.x = float(
                self.position[0] + (0.7 if name == "obstacle" else 0.0)
            )
            factory.pose.position.y = float(self.position[1])
            factory.pose.position.z = 0.0 if name == "obstacle" else 0.1
            factory.pose.orientation.w = 1.0
            client = self.spawn
        self.current_op = op
        self.future = client.call_async(request)
        self.request_wall = time.monotonic()
        self.get_logger().info(f"RESET_SERVICE: {kind} {name}")

    def tick(self):
        """Advance one state-machine step from current feedback without blocking the ROS executor.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        now, wall = self.now(), time.monotonic()
        if self.state == "ERROR":
            return
        if self.state == "WAIT_SERVICES":
            if (
                self.spawn.service_is_ready()
                and self.remove.service_is_ready()
                and now > 0.0
            ):
                self.begin_round()
            elif wall - self.last_wall_log > 5.0:
                self.last_wall_log = wall
                self.get_logger().warning(
                    "ENV_WAIT: Gazebo must be playing; waiting for /clock and create/remove services."
                )
            return
        if self.state == "ACTIVE":
            if now < self.active_at:
                self.fail("Simulation time moved backwards")
                return
            if now - self.active_at >= self.period:
                self.begin_round()
            return
        if self.state == "VERIFY":
            bx, by = self.position
            valid = (
                self.ball is not None
                and self.ball_time > self.verify_since
                and math.dist(self.ball, (bx, by, 0.1)) < 0.03
            )
            if self.with_obstacle:
                valid &= (
                    self.obstacle is not None
                    and self.obstacle_time > self.verify_since
                    and math.dist(self.obstacle, (bx + 0.7, by)) < 0.03
                )
            if valid and now - self.verify_since > 0.3:
                self.active_at, self.state = now, "ACTIVE"
                self.round_pub.publish(UInt32(data=self.round))
                self.get_logger().info(
                    f"ROUND_READY: round={self.round} ball=({bx:.3f},{by:.3f}) "
                    f"obstacle={self.obstacle if self.with_obstacle else None}; next reset in {self.period:.1f}s sim."
                )
            elif now - self.verify_since > 10.0:
                self.fail(
                    f"Spawn accepted but fresh matching pose not received; ball={self.ball}, obstacle={self.obstacle}"
                )
            return
        if self.future is not None:
            if not self.future.done():
                if wall - self.request_wall > 20.0:
                    self.fail(
                        f"Service timeout: {self.current_op}; no duplicate request was sent"
                    )
                return
            try:
                success = bool(self.future.result().success)
            except Exception as error:
                self.fail(f"Service exception {self.current_op}: {error}")
                return
            self.future = None
            if not success:
                self.retries += 1
                if self.retries >= 5:
                    self.fail(f"Service refused {self.current_op} five times")
                    return
                self.retry_at = wall + 1.0
                self.get_logger().warning(
                    f"RESET_RETRY: {self.current_op}, attempt {self.retries+1}"
                )
                return
            self.ops.pop(0)
            self.current_op, self.retries = None, 0
            # Gazebo service success can precede entity insertion/removal by a step.
            self.wait_until = now + 0.3
            return
        if now < self.wait_until or wall < self.retry_at:
            return
        if self.ops:
            self.request(self.ops[0])
        else:
            self.verify_since, self.state = now, "VERIFY"


def main():
    """Initialize ROS, run callbacks until interruption, and clean up the node.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    rclpy.init()
    node = RoundManager()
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
