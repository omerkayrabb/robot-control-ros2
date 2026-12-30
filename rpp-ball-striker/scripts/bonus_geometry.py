#!/usr/bin/env python3
# Date: 2026-10-19
# Developed by: Omer Kayra Bekar, with AI assistance.
# Project: EE451 Introduction to Robot Control, Project 1.
# Summary: World/joint kinematics, geometric clearance checks and finite shot planning.
"""ROS-independent geometry for the supplied EE451 scene (metres, radians).

Pose topics provide world coordinates. The obstacle is a known 0.6 m square;
its position/yaw are measured, not inferred from the ball. Conservative capsule
bounds cover every robot collision link in XY, even while the tool is raised.
"""

from dataclasses import dataclass
import math

# Notation: q=[theta,dz,dr], r=0.55+dr; a,b,p are XY points.
# u is a unit direction; K is the nominal position-servo gain in 1/s.
NAMES = ("base_to_link1", "link1_to_link2", "radial_slide")
LIMITS = ((-3.1415, 3.1415), (-0.06, 0.30), (0.0, 1.20))
HOVER, CONTACT = 0.20, -0.03
BALL_R, PIN_R = 0.10, 0.025
BALL_MARGIN, ROBOT_MARGIN = 0.06, 0.04
SERVO_K = 10.0  # position_proportional_gain .10 * controller update rate 100 Hz


def clamp(x, lo, hi):
    """Limit scalar x to the closed interval [lo, hi].

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: x, lo, hi.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return max(lo, min(hi, x))


def unit(a, b):
    """Normalize the XY vector from point a to point b; reject coincident points.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = math.hypot(dx, dy)
    if d < 1e-9:
        raise ValueError("Coincident direction points")
    return dx / d, dy / d


def ik(x, y, dz=HOVER):
    """Convert world XY and vertical displacement to [theta, dz, dr]; reject unreachable targets.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: x, y, dz.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    q = [math.atan2(y, x), dz, math.hypot(x, y) - 0.55]
    if not valid_q(q):
        raise ValueError(f"Unreachable tool point ({x:.3f}, {y:.3f}, dz={dz:.3f})")
    return q


def valid_q(q):
    """Check that all three joint values are finite and inside the URDF limits.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return all(math.isfinite(a) and lo <= a <= hi for a, (lo, hi) in zip(q, LIMITS))


def fk(q):
    """Compute the world end-effector frame position from [theta, dz, dr].

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    r = 0.55 + q[2]
    return r * math.cos(q[0]), r * math.sin(q[0]), 0.15 + q[1]


def velocity_command(x, y, vx, vy, dz=CONTACT):
    """Add inverse-Jacobian velocity feedforward to position joint targets.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: x, y, vx, vy, dz.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    q = ik(x, y, dz)
    r2 = x * x + y * y
    q[0] += (x * vy - y * vx) / r2 / SERVO_K
    q[2] += (x * vx + y * vy) / math.sqrt(r2) / SERVO_K
    if not valid_q(q):
        raise ValueError("Feedforward exceeds joint position limits")
    return q


@dataclass(frozen=True)
class Obstacle:
    """Known-size static box measured in the world XY plane; lengths are metres.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    x: float
    y: float
    yaw: float = 0.0
    half: float = 0.30

    def local(self, p):
        """Rotate and translate a world point into the obstacle-centred frame.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: p.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = p[0] - self.x, p[1] - self.y
        return c * dx + s * dy, -s * dx + c * dy


def point_segment_distance(p, a, b):
    """Return the shortest XY distance to a segment, including degenerate segments.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: p, a, b.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    d2 = dx * dx + dy * dy
    t = clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / d2, 0.0, 1.0) if d2 else 0.0
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def segment_box_intersects(a, b, half):
    """Slab intersection; touching the boundary also counts as intersection.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b, half.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    low, high = 0.0, 1.0
    for i in (0, 1):
        d = b[i] - a[i]
        if abs(d) < 1e-12:
            if abs(a[i]) > half:
                return False
        else:
            u, v = (-half - a[i]) / d, (half - a[i]) / d
            low, high = max(low, min(u, v)), min(high, max(u, v))
            if low > high:
                return False
    return True


def segment_clearance(a, b, obstacle):
    """Euclidean distance of a segment to the oriented obstacle footprint.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b, obstacle.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if obstacle is None:
        return float("inf")
    a, b = obstacle.local(a), obstacle.local(b)
    h = obstacle.half
    if segment_box_intersects(a, b, h):
        return 0.0
    corners = ((-h, -h), (h, -h), (h, h), (-h, h))
    distance = min(point_segment_distance(p, a, b) for p in corners)
    for i in range(4):
        c, d = corners[i], corners[(i + 1) % 4]
        distance = min(
            distance, point_segment_distance(a, c, d), point_segment_distance(b, c, d)
        )
    return distance


def ball_path_safe(a, b, obstacle):
    # Include fixed base clearance: bounding radius sqrt(2)*.05 + ball + margin.
    """Reject ball paths too close to the fixed base or the measured box.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b, obstacle.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if point_segment_distance((0.0, 0.0), a, b) < 0.071 + BALL_R + BALL_MARGIN:
        return False
    return segment_clearance(a, b, obstacle) >= BALL_R + BALL_MARGIN


def robot_clearance(q, obstacle):
    """Return minimum signed box clearance of conservative robot-link capsules.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q, obstacle.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if obstacle is None:
        return float("inf")
    r = 0.55 + q[2]
    c, s = math.cos(q[0]), math.sin(q[0])
    p = lambda t: (t * c, t * s)
    # Capsule bounds enclose green beam, blue beam INCLUDING its rear overhang,
    # yellow vertical column and red pusher, plus the fixed base.
    return min(
        segment_clearance(p(0.0), p(0.50), obstacle) - 0.075,
        segment_clearance(p(r - 1.25), p(r), obstacle) - 0.05,
        segment_clearance(p(r), p(r), obstacle) - 0.075,
        segment_clearance((0.0, 0.0), (0.0, 0.0), obstacle) - 0.071,
    )


def configuration_safe(q, obstacle, margin=ROBOT_MARGIN):
    """Require valid joints and the requested robot-to-box clearance.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q, obstacle, margin.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    return valid_q(q) and robot_clearance(q, obstacle) >= margin


def joint_path_safe(a, b, obstacle, margin=ROBOT_MARGIN):
    # Dense sampling plus a spatial margin; NOT a formal continuous-time proof.
    """Sample joint interpolation with geometric margins; this is not a continuous proof.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: a, b, obstacle, margin.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    steps = max(1, math.ceil(max(abs(a[0] - b[0]) / 0.015, abs(a[2] - b[2]) / 0.01)))
    return all(
        configuration_safe(
            [a[k] + (b[k] - a[k]) * i / steps for k in range(3)], obstacle, margin
        )
        for i in range(steps + 1)
    )


def raised_route(q, target, obstacle):
    """Lift, retract, rotate at small radius, extend, then lower separately.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: q, target, obstacle.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    route = [
        [q[0], HOVER, q[2]],
        [q[0], HOVER, 0.15],
        [target[0], HOVER, 0.15],
        [target[0], HOVER, target[2]],
    ]
    current = q
    for waypoint in route:
        if not joint_path_safe(current, waypoint, obstacle):
            raise ValueError("No clear retract-rotate-extend approach")
        current = waypoint
    return route


@dataclass(frozen=True)
class Shot:
    """Immutable straight-shot geometry and acceleration/cruise timing parameters.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    ball: tuple
    goal: tuple
    speed: float = 1.9
    accel: float = 12.0
    runup: float = 0.38
    travel: float = 0.355

    @property
    def direction(self):
        """Return the XY unit vector toward the selected goal point.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        return unit(self.ball, self.goal)

    @property
    def start(self):
        """Place the tool behind the measured ball by the configured run-up distance.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        u = self.direction
        return self.ball[0] - self.runup * u[0], self.ball[1] - self.runup * u[1]

    @property
    def release_time(self):
        """Compute acceleration/cruise time at which the short follow-through ends.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: Instance state / no explicit arguments..
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        ta = self.speed / self.accel
        sa = 0.5 * self.accel * ta * ta
        return (
            math.sqrt(2 * self.travel / self.accel)
            if self.travel <= sa
            else ta + (self.travel - sa) / self.speed
        )

    def sample(self, t):
        """Return compensated joint command, nominal joint reference and tool speed at time t.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: t.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
        """
        t = clamp(t, 0.0, self.release_time)
        ta = self.speed / self.accel
        if t < ta:
            v, d = self.accel * t, 0.5 * self.accel * t * t
        else:
            v, d = self.speed, 0.5 * self.accel * ta * ta + self.speed * (t - ta)
        u, start = self.direction, self.start
        x, y = start[0] + d * u[0], start[1] + d * u[1]
        return velocity_command(x, y, v * u[0], v * u[1]), ik(x, y, CONTACT), v


def shot_safe(shot, obstacle):
    """Check ball/post clearance and sampled robot configurations throughout the shot.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: shot, obstacle.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    if not (0.4 <= shot.speed <= 2.0 and 8.0 <= shot.accel <= 20.0):
        return False
    u = shot.direction
    finish = (4.20, shot.goal[1] + 0.20 * u[1] / u[0])
    if not ball_path_safe(shot.ball, finish, obstacle):
        return False
    if (
        min(point_segment_distance((4.0, y), shot.ball, finish) for y in (-1.0, 1.0))
        < 0.23
    ):
        return False
    try:
        for i in range(41):
            cmd, desired, _ = shot.sample(shot.release_time * i / 40)
            if not configuration_safe(cmd, obstacle) or not configuration_safe(
                desired, obstacle
            ):
                return False
        return True
    except ValueError:
        return False


def choose_shot(ball, obstacle, speed=1.9, accel=12.0):
    # Prefer almost straight shots, then small deviations; keep clear of posts.
    """Search goal-mouth samples; return the preferred safe shot or None.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: ball, obstacle, speed, accel.
    Output: See the summary; callbacks update state, pure functions return a result.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """
    ys = [clamp(ball[1], -0.65, 0.65)] + [i * 0.05 for i in range(-13, 14)]
    ys = sorted(set(ys), key=lambda y: abs(y - ball[1]) + 0.03 * abs(y))
    for gy in ys:
        shot = Shot(tuple(ball[:2]), (4.0, gy), speed, accel)
        if shot_safe(shot, obstacle):
            return shot
    return None


@dataclass(frozen=True)
class Plan:
    """Optional lateral stage point together with the subsequent straight shot.

    Date: 2026-10-19.
    Developed by: Omer Kayra Bekar, with AI assistance.
    Input: See class fields and methods..
    Output: Instance with the documented responsibility.
    Additional info: Distances in metres, angles in radians, time in seconds.
    """

    stage: tuple | None
    shot: Shot


def choose_plan(ball, obstacle, speed=1.9, accel=12.0):
    """Finite candidate planner for THIS course's single box and spawn region.

    Direct goal lines first; otherwise move sideways in front of the box.
    It deliberately rejects arbitrary scenes instead of claiming global planning.

        Date: 2026-10-19.
        Developed by: Omer Kayra Bekar, with AI assistance.
        Input: ball, obstacle, speed, accel.
        Output: See the summary; callbacks update state, pure functions return a result.
        Additional info: Distances in metres, angles in radians, time in seconds.
    """
    direct = choose_shot(ball, obstacle, speed, accel)
    if direct:
        return Plan(None, direct)
    if obstacle is None:
        raise ValueError("No reachable direct shot")
    ey = obstacle.half * (abs(math.sin(obstacle.yaw)) + abs(math.cos(obstacle.yaw)))
    candidates = []
    for side in (-1.0, 1.0):
        # .65 nominal offset at yaw=0: .30 box + .10 ball + .25 buffer.
        for extra in (0.25, 0.20, 0.30):
            stage = (ball[0], obstacle.y + side * (ey + BALL_R + extra))
            if abs(stage[1]) > 0.70 or not ball_path_safe(ball, stage, obstacle):
                continue
            shot = choose_shot(stage, obstacle, speed, accel)
            if shot is None:
                continue
            u = unit(ball, stage)
            try:
                for i in range(41):
                    p = (
                        ball[0] + (stage[0] - ball[0]) * i / 40,
                        ball[1] + (stage[1] - ball[1]) * i / 40,
                    )
                    q = ik(p[0] - 0.125 * u[0], p[1] - 0.125 * u[1], CONTACT)
                    if not configuration_safe(q, obstacle):
                        raise ValueError("Blocked relocation")
                approach = ik(ball[0] - 0.24 * u[0], ball[1] - 0.24 * u[1])
                raised_route([0.0, HOVER, 0.15], approach, obstacle)
                raised_route(q, ik(*shot.start), obstacle)
            except ValueError:
                continue
            # Strong preference for nominal .65 clearance; then shortest move.
            cost = (
                abs(extra - 0.25) * 10
                + math.dist(ball[:2], stage)
                + 0.1 * abs(stage[1])
            )
            candidates.append((cost, Plan(stage, shot)))
    if not candidates:
        raise ValueError("No clear, reachable side-relocation/shot candidate")
    return min(candidates, key=lambda item: item[0])[1]
