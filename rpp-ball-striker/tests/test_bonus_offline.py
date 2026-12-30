#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Synthetic and geometric tests; these are not Gazebo experiments.
"""Offline geometric and assumed-dynamics checks. No ROS/Gazebo required.
This is NOT a Gazebo benchmark; see the explicit limitations in README.
"""

import sys
import math
import types
import json
from pathlib import Path
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import bonus_geometry as g


def geometry_tests():
    """Exercise collision primitives and all 231 spawn-grid planning cases.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    assert g.segment_box_intersects((-1.0, 0.0), (1.0, 0.0), 0.3)
    assert not g.segment_box_intersects((-1.0, 0.31), (1.0, 0.31), 0.3)
    o = g.Obstacle(0.0, 0.0)
    assert abs(g.segment_clearance((-0.5, 0.5), (0.5, 0.5), o) - 0.2) < 1e-10
    assert abs(g.segment_clearance((0.5, 0.5), (0.5, 0.5), o) - math.sqrt(0.08)) < 1e-10
    # Rotate the same segment and box together; Euclidean clearance is invariant.
    yaw = 0.73
    rot = lambda p: (
        math.cos(yaw) * p[0] - math.sin(yaw) * p[1],
        math.sin(yaw) * p[0] + math.cos(yaw) * p[1],
    )
    assert (
        abs(
            g.segment_clearance(
                rot((-0.5, 0.5)), rot((0.5, 0.5)), g.Obstacle(0.0, 0.0, yaw)
            )
            - 0.2
        )
        < 1e-10
    )
    count = 0
    lowest = 100.0
    stage_counts = {-1: 0, 1: 0}
    for i in range(11):
        for j in range(21):
            b = (1.0 + i * 0.02, -0.5 + j * 0.05, 0.1)
            o = g.Obstacle(b[0] + 0.7, b[1])
            assert (
                g.choose_shot(b, o) is None
            ), "Original close box must block all direct goal shots"
            p = g.choose_plan(b, o)
            assert p.stage is not None
            stage_counts[1 if p.stage[1] > b[1] else -1] += 1
            assert g.ball_path_safe(b, p.stage, o)
            assert g.shot_safe(p.shot, o)
            for k in range(41):
                cmd, _, _ = p.shot.sample(p.shot.release_time * k / 40)
                lowest = min(lowest, g.robot_clearance(cmd, o))
            count += 1
    # Unsafe near-base / enclosing obstacle must be rejected, not clipped.
    try:
        g.choose_plan((1.1, 0.0, 0.1), g.Obstacle(1.1, 0.0))
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid enclosing obstacle was accepted")
    print(
        f"PASS geometry: {count} spawn points, both side choices={stage_counts}, min shot command clearance={lowest:.3f}m"
    )
    return {
        "spawn_grid_cases": count,
        "min_command_obstacle_clearance_m": lowest,
        "side_choices": stage_counts,
    }


# Minimal fake transport/clock. Production algorithms are imported unchanged.
clock = {"t": 0.0}
targets = [0.0, 0.0, 0.0]
messages = []


class Logger:
    """Test logger that records messages for assertions without terminal/ROS dependencies.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def info(self, s):
        """Record an informational log message in the test message list.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: s.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        messages.append(s)

    def warning(self, s):
        """Record a warning log message in the test message list.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: s.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        messages.append(s)

    def error(self, s):
        """Record an error log message in the test message list.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: s.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        messages.append(s)


class Pub:
    """Test publisher that captures joint commands as synthetic actuator targets.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def __init__(self, topic):
        """Initialize the instance fields and required ROS interfaces or test fixtures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: topic.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.topic = topic

    def get_subscription_count(self):
        """Return the connected-controller count used by the offline test.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return 1

    def publish(self, msg):
        """Publish the current command or record its fake-test counterpart.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: msg.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if "/commands" in self.topic:
            targets[int(self.topic.split("joint")[1][0]) - 1] = msg.data[0]


class Node:
    """Minimal ROS node test double with fake parameters, clock and transport.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def __init__(self, name):
        """Initialize the instance fields and required ROS interfaces or test fixtures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: name.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        pass

    def declare_parameter(self, name, value):
        """Return the requested default parameter value in a ROS-like wrapper.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: name, value.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return NS(value=value)

    def get_clock(self):
        """Expose the manually advanced test clock in the ROS nanosecond shape.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return NS(now=lambda: NS(nanoseconds=round(clock["t"] * 1e9)))

    def get_logger(self):
        """Return a fake logger that appends messages to the shared test list.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return Logger()

    def create_publisher(self, typ, topic, qos):
        """Create a fake publisher for the requested test topic.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: typ, topic, qos.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return Pub(topic)

    def create_subscription(self, *a):
        """Accept subscription registration; tests deliver callbacks explicitly.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: *a.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        pass

    def create_timer(self, *a, **kw):
        """Accept timer registration; tests call each tick explicitly.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: *a, **kw.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        pass

    def destroy_node(self):
        """Provide the no-op cleanup required by the test node interface.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        pass


class Msg:
    """Lightweight test message with arbitrary named fields.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def __init__(self, **kw):
        """Initialize the instance fields and required ROS interfaces or test fixtures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: **kw.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.__dict__.update(kw)


def fake_ros():
    """Install minimal ROS test doubles so production algorithms run without ROS installed.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    rclpy = types.ModuleType("rclpy")
    rclpy.init = lambda: None
    rclpy.shutdown = lambda: None
    rclpy.ok = lambda: True
    node = types.ModuleType("rclpy.node")
    node.Node = Node
    qos = types.ModuleType("rclpy.qos")
    qos.QoSProfile = lambda **kw: NS(**kw)
    qos.ReliabilityPolicy = NS(RELIABLE=1)
    qos.DurabilityPolicy = NS(TRANSIENT_LOCAL=1)
    qos.qos_profile_sensor_data = object()
    sys.modules.update({"rclpy": rclpy, "rclpy.node": node, "rclpy.qos": qos})
    for package, names in [
        ("std_msgs", ["Float64MultiArray", "UInt32"]),
        ("geometry_msgs", ["Pose"]),
        ("sensor_msgs", ["JointState"]),
    ]:
        m = types.ModuleType(package + ".msg")
        for name in names:
            setattr(m, name, Msg)
        sys.modules[package] = types.ModuleType(package)
        sys.modules[package + ".msg"] = m


def synthetic_case(spawns, restitution=0.08, deceleration=0.10, gain=10.0):
    """Integrate controller code using an explicit approximate contact/friction model.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: spawns, restitution, deceleration, gain.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    from bonus_controller import BonusController

    messages.clear()
    targets[:] = [0.0, 0.0, 0.0]
    clock["t"] = 0.0
    node = BonusController()
    q = [0.0, 0.0, 0.0]
    qv = [0.0, 0.0, 0.0]
    b = list(spawns[0])
    v = [0.0, 0.0]
    o = g.Obstacle(b[0] + 0.7, b[1])
    node.on_round(Msg(data=1))
    maxradius = 0.0
    smallest_ball_clear = 10.0
    round_finished = []
    for n in range(int(len(spawns) * 60.5 / 0.01)):
        dt = 0.01
        t = n * dt
        clock["t"] = t
        ix = int(t // 60.0)
        if ix >= len(spawns):
            break
        # Brief declared reset interval, deliberately no ball callbacks.
        if n and n % 6000 == 0:
            node.on_round(Msg(data=0))
            b = list(spawns[ix])
            v = [0.0, 0.0]
            o = g.Obstacle(b[0] + 0.7, b[1])
        if n % 6000 == 50 and ix > 0:
            node.on_round(Msg(data=ix + 1))
        node.on_q(Msg(name=list(g.NAMES), position=q[:], velocity=qv[:]))
        resetting = ix > 0 and n % 6000 < 50
        if n % 5 == 0 and not resetting:
            node.on_ball(Msg(position=NS(x=b[0], y=b[1], z=b[2])))
            node.on_obstacle(
                Msg(
                    position=NS(x=o.x, y=o.y),
                    orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0),
                )
            )
        node.tick()
        if node.state == "HALT":
            raise AssertionError(messages[-6:])
        old = g.fk(q)
        for i in range(3):
            lim = 0.5 if i == 1 else 3.0
            qv[i] = g.clamp(gain * (targets[i] - q[i]), -lim, lim)
            q[i] += qv[i] * dt
        new = g.fk(q)
        maxradius = max(maxradius, math.hypot(*new[:2]))
        assert g.valid_q(q), q
        assert g.robot_clearance(q, o) > 0.0, (q, o, "robot contact")
        speed = math.hypot(*v)
        if speed:
            factor = max(0.0, speed - deceleration * dt) / speed
            v = [a * factor for a in v]
        oldb = b[:]
        b[0] += v[0] * dt
        b[1] += v[1] * dt
        bottom = 0.08 + q[1]
        if bottom < 0.2:
            contact_r = (
                math.sqrt(max(0.0, 0.1**2 - max(0.0, bottom - 0.1) ** 2)) + 0.025
            )
            dx, dy = b[0] - new[0], b[1] - new[1]
            distance = math.hypot(dx, dy)
            if 0.0 < distance < contact_r:
                nx, ny = dx / distance, dy / distance
                b[0] = new[0] + contact_r * nx
                b[1] = new[1] + contact_r * ny
                pv = ((new[0] - old[0]) / dt, (new[1] - old[1]) / dt)
                closing = (pv[0] - v[0]) * nx + (pv[1] - v[1]) * ny
                if closing > 0.0:
                    v[0] += (1 + restitution) * closing * nx
                    v[1] += (1 + restitution) * closing * ny
        clearance = g.segment_clearance(oldb, b, o) - 0.1
        smallest_ball_clear = min(smallest_ball_clear, clearance)
        assert clearance >= 0.0, ("Ball hit obstacle", b, o)
        if node.outcome is not None and (
            not round_finished or round_finished[-1]["round"] != ix + 1
        ):
            round_finished.append(
                {
                    "round": ix + 1,
                    "status": node.outcome,
                    "time_s": round(t - ix * 60.0, 2),
                }
            )
            if node.outcome != "GOAL":
                raise AssertionError(messages[-15:])
        if len(round_finished) == len(spawns) and node.state == "WAIT_RESET":
            break
    assert len(round_finished) == len(spawns), (round_finished, messages[-10:])
    assert all(r["status"] == "GOAL" for r in round_finished)
    print(
        f"PASS synthetic: {len(spawns)} rounds, max radius={maxradius:.3f}m, min ball-box gap={smallest_ball_clear:.3f}m"
    )
    return {
        "rounds": round_finished,
        "max_radius_m": maxradius,
        "min_ball_box_gap_m": smallest_ball_clear,
        "assumed_restitution": restitution,
        "assumed_deceleration": deceleration,
        "assumed_servo_gain": gain,
    }


def main():
    """Run the offline checks and print their explicit simulation limitations.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: Instance state / no explicit arguments..
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    report = {
        "scope": "Offline/synthetic only; no Gazebo execution or measured bonus success."
    }
    if "--synthetic-only" not in sys.argv:
        report["geometry"] = geometry_tests()
    fake_ros()
    spawns = [
        (1.0, -0.5, 0.1),
        (1.2, -0.5, 0.1),
        (1.2, 0.5, 0.1),
        (1.0, 0.5, 0.1),
        (1.1, 0.0, 0.1),
    ]
    report["synthetic"] = synthetic_case(spawns)
    if "--write-report" in sys.argv:
        (ROOT / "docs/offline_validation.json").write_text(
            json.dumps(report, indent=2) + "\n"
        )
    print("These assumed collisions/friction do NOT establish Gazebo success.")


if __name__ == "__main__":
    main()
