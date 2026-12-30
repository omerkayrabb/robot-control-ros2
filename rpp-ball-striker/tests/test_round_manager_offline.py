#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: Fake-service tests of asynchronous environment lifecycle handling.
"""Exercise the REAL reset state machine with deterministic fake ROS services.
Checks three rounds, paused simulation time, delayed replies, refusal and timeout.
"""

import sys
import types
from types import SimpleNamespace as NS
import test_bonus_offline as harness

harness.fake_ros()
wall = {"t": 0.0}
models = {}
calls = []
pending = []
refuse_once = {"value": True}
never_reply = {"value": False}


class Future:
    """Delayed service-result test double with refusal and timeout scenarios.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def __init__(self, op, req):
        """Initialize the instance fields and required ROS interfaces or test fixtures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: op, req.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.op, self.req, self.due, self.complete = op, req, wall["t"] + 0.12, False
        self.answer = None

    def done(self):
        """Advance/check simulated service completion, including configured delays/failures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        if not self.complete and wall["t"] >= self.due and not never_reply["value"]:
            if self.op == "spawn":
                f = self.req.entity_factory
                name = f.name
                ok = name not in models
                if name == "ball" and refuse_once["value"]:
                    ok = False
                    refuse_once["value"] = False
                if ok:
                    models[name] = (
                        f.pose.position.x,
                        f.pose.position.y,
                        f.pose.position.z,
                    )
            else:
                name = self.req.entity.name
                ok = name in models
                if ok:
                    del models[name]
            self.answer = NS(success=ok)
            self.complete = True
        return self.complete

    def result(self):
        """Return the completed fake service response for assertions.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return self.answer


class Client:
    """Fake create/remove client that records requests for reset-manager assertions.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    def __init__(self, op):
        """Initialize the instance fields and required ROS interfaces or test fixtures.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: op.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        self.op = op

    def service_is_ready(self):
        """Report service availability to the environment reset test.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return True

    def call_async(self, req):
        """Record a test service request and return a controllable fake future.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: req.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        assert not any(not f.complete for f in pending), "Concurrent reset requests"
        f = Future(self.op, req)
        pending.append(f)
        calls.append(self.op)
        return f


harness.Node.create_client = lambda self, typ, topic: Client(
    "spawn" if topic.endswith("/create") else "remove"
)
clockmod = types.ModuleType("rclpy.clock")
clockmod.Clock = lambda **kw: object()
clockmod.ClockType = NS(STEADY_TIME=1)
sys.modules["rclpy.clock"] = clockmod
ament = types.ModuleType("ament_index_python.packages")
ament.get_package_share_directory = lambda _: str(harness.ROOT)
sys.modules["ament_index_python"] = types.ModuleType("ament_index_python")
sys.modules["ament_index_python.packages"] = ament
msg = types.ModuleType("ros_gz_interfaces.msg")
msg.Entity = NS(MODEL=2)
srv = types.ModuleType("ros_gz_interfaces.srv")
srv.SpawnEntity = NS(
    Request=lambda: NS(
        entity_factory=NS(
            name="",
            allow_renaming=False,
            sdf_filename="",
            pose=NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(w=1.0)),
        )
    )
)
srv.DeleteEntity = NS(Request=lambda: NS(entity=NS(name="", type=0)))
sys.modules["ros_gz_interfaces"] = types.ModuleType("ros_gz_interfaces")
sys.modules["ros_gz_interfaces.msg"] = msg
sys.modules["ros_gz_interfaces.srv"] = srv
import round_manager as rm

rm.time = NS(monotonic=lambda: wall["t"])
node = rm.RoundManager()
paused_active = None
for i in range(4000):
    wall["t"] += 0.05
    # Pause for 5 wall seconds after first ready; no reset may occur.
    paused = (
        node.state == "ACTIVE"
        and node.round == 1
        and paused_active is not None
        and wall["t"] - paused_active < 5.0
    )
    if not paused:
        harness.clock["t"] += 0.05
    for name, xyz in list(models.items()):
        callback = node.on_ball if name == "ball" else node.on_obstacle
        callback(NS(position=NS(x=xyz[0], y=xyz[1], z=xyz[2])))
    node.tick()
    assert node.state != "ERROR", harness.messages[-5:]
    if node.state == "ACTIVE" and node.round == 1 and paused_active is None:
        paused_active = wall["t"]
    if paused:
        assert node.round == 1
    if node.state == "ACTIVE" and node.round == 3:
        break
else:
    raise AssertionError("Reset rounds did not complete")
assert len(models) == 2 and node.round == 3
assert calls.count("remove") == 4 and calls.count("spawn") == 7, calls
assert any("RESET_RETRY" in m for m in harness.messages)
# A transport timeout must stop, not send duplicate spawn requests indefinitely.
never_reply["value"] = True
node.active_at = harness.clock["t"] - 61.0
for i in range(500):
    wall["t"] += 0.05
    harness.clock["t"] += 0.05
    node.tick()
    if node.state == "ERROR":
        break
assert node.state == "ERROR"
assert len([f for f in pending if not f.complete]) == 1
assert "timeout" in harness.messages[-1]
print(
    "PASS reset manager: 3 rounds; paused sim clock; async replies; one refusal/retry; timeout without duplicate request."
)
