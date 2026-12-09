"""What a v3 world is made of, and the rules every world must obey.

Frame: the DNS frame of ``dns/scenario.py`` (+x forward, +y right, metres).
Webots uses y = -y_dns; the writer converts, nothing else does.

Three kinds of thing
--------------------
``Collider``  a static body the drone can hit. It is part of the geometric
              collision test, the A* feasibility check and the analytic
              ray-cast reference, exactly like an obstacle in ``dns.scenario``.
``Decor``     drawn, never collided with. Allowed only where it cannot touch
              the drone: on the floor below the airframe, or overhead.
``Agent``     a moving body (pedestrian, cart, van) on a closed path at a
              constant speed. Its position is an exact function of time.

The band rule
-------------
The LiDAR is one horizontal plane at 1.14 m. Anything the drone can hit must
cross that plane, or the policy is punished for hitting what it was never
shown. ``dns.scenario.Scenario`` already enforces this for colliders (taller
than the plane plus a 0.10 m altitude allowance). v3 adds a floor and a
ceiling for decor, because realistic scenes have low and high objects:

* collider: top above ``COLLIDER_MIN_TOP_M`` (1.24 m);
* decor: top at or below ``DECOR_MAX_TOP_M`` (0.70 m), or bottom at or above
  ``OVERHEAD_MIN_BOTTOM_M`` (2.0 m);
* anything else -- a table, a sofa, a car bonnet -- is **forbidden** inside
  the arena. Those objects are hazards a single-plane LiDAR cannot see.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

import numpy as np

from dns.scenario import PlacedObstacle

# ---------------------------------------------------------------------------
# drone and sensor, as built (protos/DnsQuadcopter.proto, config/scenarios/)
# ---------------------------------------------------------------------------
DRONE_RADIUS_M = 0.18
CRUISE_ALTITUDE_M = 1.0
LIDAR_MOUNT_M = 0.14
SCAN_PLANE_M = CRUISE_ALTITUDE_M + LIDAR_MOUNT_M           # 1.14 m
LIDAR_RANGE_M = 5.0
ALTITUDE_MARGIN_M = 0.10                                    # Scenario.ALTITUDE_MARGIN_M
MAX_TILT_RAD = 0.45                                         # Scenario.MAX_TILT_RAD
BOUNDING_HALF_HEIGHT_M = 0.035                              # PROTO boundingObject, 0.07 m tall

# ---------------------------------------------------------------------------
# the band rule
# ---------------------------------------------------------------------------
#: Same threshold as ``Scenario._check_obstacle_visibility``.
COLLIDER_MIN_TOP_M = SCAN_PLANE_M + ALTITUDE_MARGIN_M       # 1.24 m

#: Lowest point of the airframe's bounding cylinder at the tilt limit:
#: 1.0 - 0.035 cos(0.45) - 0.18 sin(0.45) = 0.890 m. Minus the 0.10 m altitude
#: allowance gives 0.790 m; 0.70 m keeps another 0.09 m in hand.
LOWEST_AIRFRAME_M = (CRUISE_ALTITUDE_M - BOUNDING_HALF_HEIGHT_M * math.cos(MAX_TILT_RAD)
                     - DRONE_RADIUS_M * math.sin(MAX_TILT_RAD))
DECOR_MAX_TOP_M = 0.70
OVERHEAD_MIN_BOTTOM_M = 2.0

# ---------------------------------------------------------------------------
# episode protocol carried in every manifest
# ---------------------------------------------------------------------------
COMMAND_PERIOD_S = 0.2
HORIZON_STEPS = 150             # the benchmark's T = 150 (TVT 2026, Table III)
GOAL_TOLERANCE_M = 0.4          # ours, as in v2
BENCHMARK_GOAL_TOLERANCE_M = 1.0  # the benchmark's "arrive distance" (Table III)
#: Agents are checked against start, goal and each other over the episode
#: plus a margin, measured from simulation time zero.
CHECK_WINDOW_S = HORIZON_STEPS * COMMAND_PERIOD_S + 10.0      # 40 s
CHECK_DT_S = 0.1


@dataclass
class Collider:
    """A static body in the collision test. ``xy`` is the footprint centre."""
    id: str
    kind: str                     # wall, door, rack, storage, furniture, pillar, panel, vehicle
    asset: str                    # which writer draws it
    shape: str                    # "box" or "cylinder"
    xy: tuple[float, float]
    size_xy: tuple[float, float] = (0.0, 0.0)
    radius: float = 0.0
    yaw: float = 0.0
    top: float = 2.5
    look: dict = field(default_factory=dict)

    def placed(self) -> PlacedObstacle:
        if self.shape == "cylinder":
            return PlacedObstacle(centre=tuple(self.xy), shape="cylinder",
                                  radius_m=self.radius)
        half = (self.size_xy[0] / 2.0, self.size_xy[1] / 2.0)
        return PlacedObstacle(centre=tuple(self.xy), shape="box",
                              radius_m=math.hypot(*half), half_size=half,
                              yaw_rad=self.yaw)

    def record(self) -> dict:
        out = {"id": self.id, "kind": self.kind, "asset": self.asset,
               "shape": self.shape, "xy": _r(self.xy), "top_m": _r(self.top)}
        if self.shape == "box":
            out.update(size_xy=_r(self.size_xy), yaw_rad=_r(self.yaw))
        else:
            out["radius_m"] = _r(self.radius)
        return out


@dataclass
class Decor:
    """Drawn but never collided with. ``top``/``bottom`` are its height range."""
    id: str
    asset: str
    xy: tuple[float, float]
    yaw: float = 0.0
    top: float = 0.0
    bottom: float = 0.0
    look: dict = field(default_factory=dict)

    def record(self) -> dict:
        return {"id": self.id, "asset": self.asset, "xy": _r(self.xy),
                "z_range_m": _r((self.bottom, self.top))}


@dataclass
class Agent:
    """A body moving at constant speed around a closed path.

    The path semantics are those of Webots' own ``pedestrian`` controller: the
    body is at ``waypoints[0]`` at t = 0, walks to each waypoint in turn, and
    returns from the last waypoint straight to the first. Two waypoints give a
    back-and-forth walk. Vehicles keep a fixed heading ``yaw`` (they drive and
    reverse); pedestrians face the way they walk.
    """
    id: str
    kind: str                     # pedestrian, cart, van
    behaviour: str                # crossing, emerging, wandering, overtaking,
                                  # sweep, lane, stop_and_go, sudden_turn
    waypoints: list[tuple[float, float]]
    speed: float
    shape: str = "cylinder"
    radius: float = 0.30
    size_xy: tuple[float, float] = (0.0, 0.0)
    yaw: float = 0.0
    top: float = 1.8
    #: Distance from the Webots node's origin to this body's footprint centre,
    #: along the body's own heading. Vehicle PROTOs are not centred on their
    #: origin (a Sprinter's body sits 1.69 m ahead of it), so a checker reading
    #: ``node.getPosition()`` has to add this to land on the footprint centre
    #: the manifest describes. Zero for pedestrians and the platform cart.
    origin_offset: float = 0.0
    #: ``loop`` (people, pushed carts, scooters), ``shuttle`` (vehicles) or
    #: ``schedule`` (a walker who changes speed and stops, D-20).
    #: One implementation, used by the generator, the scene director, the
    #: audit, the runner and the ray caster, so they cannot drift apart (D-17).
    motion: str = "loop"
    accel: float = 1.0            # shuttle only, m/s^2
    dwell: float = 3.0            # shuttle only, s at each end
    phase: float = 0.0            # shuttle only, s of cycle offset
    #: ``schedule`` only. ``speeds`` is the speed on segment i -> i+1, the last
    #: entry closing the loop back to waypoint 0; ``dwells`` is the pause on
    #: arriving at waypoint i, so ``dwells[0]`` is the pause on returning to 0.
    #: Both are as long as ``waypoints``.
    speeds: list[float] = field(default_factory=list)
    dwells: list[float] = field(default_factory=list)
    #: Metres ahead of the loop's own phase. A roll cage shares its pusher's
    #: waypoints and leads by 0.8 m, which is what keeps the pair coupled
    #: without a second path to keep in step (F5 ``staff_with_cage``).
    lead: float = 0.0
    look: dict = field(default_factory=dict)

    def position(self, t: float) -> np.ndarray:
        if self.motion == "shuttle":
            return np.asarray(shuttle_position(
                self.waypoints[0], self.waypoints[-1], self.speed, self.accel,
                self.dwell, self.phase, t))
        if self.motion == "schedule":
            return np.asarray(schedule_position(
                self.waypoints, self.speeds, self.dwells, self.phase, t))
        lead_t = (self.lead / self.speed) if self.speed > 0.0 else 0.0
        return np.asarray(loop_position(self.waypoints, self.speed, t + lead_t))

    def heading(self, t: float) -> float:
        """Where the body faces at ``t``. Only ``schedule`` holds a heading
        through a pause; the others face the way they are travelling."""
        if self.motion == "schedule":
            return schedule_state(self.waypoints, self.speeds, self.dwells,
                                  self.phase, t)[2]
        if self.motion == "shuttle":
            return self.yaw
        step = 1e-3
        here, ahead = self.position(t), self.position(t + step)
        delta = ahead - here
        return float(math.atan2(delta[1], delta[0]))

    def paused(self, t: float) -> bool:
        """True while a scheduled walker is standing at a waypoint (W2)."""
        if self.motion != "schedule":
            return False
        return schedule_state(self.waypoints, self.speeds, self.dwells,
                              self.phase, t)[3]

    def motion_record(self) -> dict:
        """The manifest's description of how this body moves (F4.5)."""
        if self.motion == "shuttle":
            span = math.dist(self.waypoints[0], self.waypoints[-1])
            return {"type": "shuttle",
                    "a_xy": _r(self.waypoints[0]), "b_xy": _r(self.waypoints[-1]),
                    "span_m": _r(span), "v_max_mps": _r(self.speed),
                    "a_max_mps2": _r(self.accel), "dwell_s": _r(self.dwell),
                    "phase_s": _r(self.phase),
                    "period_s": _r(shuttle_period(span, self.speed, self.accel,
                                                  self.dwell))}
        if self.motion == "schedule":
            return {"type": "schedule",
                    "waypoints": [_r(w) for w in self.waypoints],
                    "speeds_mps": [_r(v) for v in self.speeds],
                    "dwell_s": [_r(d) for d in self.dwells],
                    "phase_s": _r(self.phase),
                    "period_s": _r(schedule_period(self.waypoints, self.speeds,
                                                   self.dwells))}
        return {"type": "loop", "waypoints": [_r(w) for w in self.waypoints],
                "speed_mps": _r(self.speed), "lead_m": _r(self.lead),
                "period_s": _r(self.perimeter / self.speed)}

    def placed(self, t: float) -> PlacedObstacle:
        c = self.position(t)
        if self.shape == "cylinder":
            return PlacedObstacle(centre=(float(c[0]), float(c[1])), shape="cylinder",
                                  radius_m=self.radius)
        half = (self.size_xy[0] / 2.0, self.size_xy[1] / 2.0)
        return PlacedObstacle(centre=(float(c[0]), float(c[1])), shape="box",
                              radius_m=math.hypot(*half), half_size=half, yaw_rad=self.yaw)

    @property
    def bounding_radius(self) -> float:
        if self.shape == "cylinder":
            return self.radius
        return math.hypot(self.size_xy[0] / 2.0, self.size_xy[1] / 2.0)

    @property
    def perimeter(self) -> float:
        if self.motion == "shuttle":
            return 2.0 * math.dist(self.waypoints[0], self.waypoints[-1])
        return loop_lengths(self.waypoints)[1]

    @property
    def period(self) -> float:
        if self.motion == "shuttle":
            return shuttle_period(math.dist(self.waypoints[0], self.waypoints[-1]),
                                  self.speed, self.accel, self.dwell)
        if self.motion == "schedule":
            return schedule_period(self.waypoints, self.speeds, self.dwells)
        return self.perimeter / self.speed

    def record(self) -> dict:
        out = {"id": self.id, "kind": self.kind, "behaviour": self.behaviour,
               "waypoints": [_r(w) for w in self.waypoints], "speed_mps": _r(self.speed),
               "loop_period_s": _r(self.period), "shape": self.shape,
               "top_m": _r(self.top), "node_origin_offset_m": _r(self.origin_offset),
               "motion": self.motion_record()}
        if self.shape == "cylinder":
            out["radius_m"] = _r(self.radius)
        else:
            out.update(size_xy=_r(self.size_xy), yaw_rad=_r(self.yaw))
        return out


# ---------------------------------------------------------------------------
# kinematics -- mirrored in controllers/dns_scene_director (tested to agree)
# ---------------------------------------------------------------------------
def loop_lengths(waypoints: Sequence[Sequence[float]]) -> tuple[list[float], float]:
    n = len(waypoints)
    lengths = [math.dist(waypoints[i], waypoints[(i + 1) % n]) for i in range(n)]
    return lengths, sum(lengths)


def loop_position(waypoints: Sequence[Sequence[float]], speed: float,
                  t: float) -> tuple[float, float]:
    """Where a body is after ``t`` seconds on its closed path."""
    lengths, perimeter = loop_lengths(waypoints)
    if perimeter <= 0.0:
        return float(waypoints[0][0]), float(waypoints[0][1])
    s = (speed * t) % perimeter
    n = len(waypoints)
    for i, length in enumerate(lengths):
        if s <= length or i == n - 1:
            a, b = waypoints[i], waypoints[(i + 1) % n]
            u = 0.0 if length <= 0.0 else min(s / length, 1.0)
            return (float(a[0] + u * (b[0] - a[0])), float(a[1] + u * (b[1] - a[1])))
        s -= length
    return float(waypoints[0][0]), float(waypoints[0][1])   # unreachable


# --- the timed closed loop (D-20) ------------------------------------------
# A walker who only ever holds one speed cannot be the pedestrian the benchmark
# names in gap G2: someone who stops, or turns on the spot, in front of the
# drone. ``schedule`` keeps the closed loop of ``loop_position`` and adds two
# things to it: a speed per segment, and a pause on arriving at each waypoint.
# Both stay exact functions of time -- no integrator, no state -- so the
# generator, the controller inside Webots, the W2 checker and the evaluation
# harness can each compute the same position without talking to one another.
# That is why the three functions below are copied verbatim into
# ``controllers/dns_pedestrian``, ``tests/client_validate_v3.py`` and
# ``dns/scenario.py`` rather than imported: those run in separate processes,
# and a test pins every copy to this one to 1e-6 m (D-20).
def schedule_period(waypoints: Sequence[Sequence[float]],
                    speeds_mps: Sequence[float],
                    dwell_s: Sequence[float]) -> float:
    """One full cycle: every segment walked, every pause taken."""
    n = len(waypoints)
    total = float(sum(dwell_s[i] for i in range(n)))
    for i in range(n):
        length = math.dist(waypoints[i], waypoints[(i + 1) % n])
        speed = speeds_mps[i]
        if speed > 0.0:
            total += length / speed
    return total


def schedule_state(waypoints: Sequence[Sequence[float]],
                   speeds_mps: Sequence[float],
                   dwell_s: Sequence[float],
                   phase_s: float, t: float) -> tuple[float, float, float, bool]:
    """``(x, y, heading_rad, paused)`` for a walker on a timed closed loop.

    At ``tau = 0`` the walker leaves waypoint 0 towards waypoint 1. On arriving
    at waypoint k it pauses ``dwell_s[k]`` seconds, holding the heading it came
    in on, then turns onto the next segment; ``dwell_s[0]`` is the pause on
    returning to waypoint 0, at the end of the cycle. A large angle at the end
    of a pause is the sudden turn (D-22).
    """
    n = len(waypoints)
    period = schedule_period(waypoints, speeds_mps, dwell_s)
    if period <= 0.0:
        return (float(waypoints[0][0]), float(waypoints[0][1]), 0.0, True)
    tau = (t + phase_s) % period
    for i in range(n):
        a, b = waypoints[i], waypoints[(i + 1) % n]
        length = math.dist(a, b)
        speed = speeds_mps[i]
        heading = (math.atan2(b[1] - a[1], b[0] - a[0]) if length > 0.0 else 0.0)
        walk = (length / speed) if speed > 0.0 else 0.0
        if tau < walk:
            u = tau / walk
            return (float(a[0] + u * (b[0] - a[0])),
                    float(a[1] + u * (b[1] - a[1])), heading, False)
        tau -= walk
        rest = dwell_s[(i + 1) % n]
        if tau < rest:
            return (float(b[0]), float(b[1]), heading, True)
        tau -= rest
    # Floating-point residue in the last pause: hold waypoint 0 on the heading
    # of the closing segment.
    a, b = waypoints[n - 1], waypoints[0]
    return (float(b[0]), float(b[1]),
            math.atan2(b[1] - a[1], b[0] - a[0]), True)


def schedule_position(waypoints: Sequence[Sequence[float]],
                      speeds_mps: Sequence[float],
                      dwell_s: Sequence[float],
                      phase_s: float, t: float) -> tuple[float, float]:
    """Where a scheduled walker is at time ``t``."""
    x, y, _heading, _paused = schedule_state(waypoints, speeds_mps, dwell_s,
                                             phase_s, t)
    return (x, y)


def shuttle_period(span: float, v_max: float, a_max: float, dwell: float) -> float:
    """How long one out-and-back shuttle cycle takes."""
    ramp = v_max / a_max                      # time to reach v_max
    ramp_distance = 0.5 * a_max * ramp * ramp
    if 2.0 * ramp_distance >= span:
        # Triangular profile: it never reaches v_max.
        leg = 2.0 * math.sqrt(span / a_max)
    else:
        leg = 2.0 * ramp + (span - 2.0 * ramp_distance) / v_max
    return 2.0 * (leg + dwell)


def shuttle_progress(span: float, v_max: float, a_max: float, dwell: float,
                     t: float) -> tuple[float, int]:
    """Distance along A->B at time ``t``, and +1 outbound or -1 returning.

    A trapezoidal speed profile: accelerate at ``a_max``, hold ``v_max``,
    decelerate, wait ``dwell``, then do the same in reverse. This is what a van
    manoeuvring in an aisle actually does, and unlike a constant-speed loop it
    never teleports the vehicle from one end back to the other.
    """
    ramp = v_max / a_max
    ramp_distance = 0.5 * a_max * ramp * ramp
    if 2.0 * ramp_distance >= span:
        ramp = math.sqrt(span / a_max)        # triangular
        ramp_distance = 0.5 * a_max * ramp * ramp
        cruise = 0.0
    else:
        cruise = (span - 2.0 * ramp_distance) / v_max
    leg = 2.0 * ramp + cruise

    period = 2.0 * (leg + dwell)
    phase = t % period
    if phase < leg:
        u, direction = phase, 1
    elif phase < leg + dwell:
        return (span, 1)                      # parked at B
    elif phase < 2.0 * leg + dwell:
        u, direction = phase - leg - dwell, -1
    else:
        return (0.0, -1)                      # parked at A

    if u <= ramp:
        travelled = 0.5 * a_max * u * u
    elif u <= ramp + cruise:
        travelled = ramp_distance + v_max * (u - ramp)
    else:
        rest = leg - u
        travelled = span - 0.5 * a_max * rest * rest
    travelled = min(max(travelled, 0.0), span)
    return (travelled if direction > 0 else span - travelled, direction)


def shuttle_position(a, b, v_max: float, a_max: float, dwell: float,
                     phase: float, t: float) -> tuple[float, float]:
    """Where a shuttling vehicle is at time ``t``.

    ``phase`` shifts the cycle so two vehicles on one lane do not move in
    lockstep. The heading is fixed along A->B: the vehicle drives forward to B
    and **reverses** back to A, which is why it needs no turning circle.
    """
    ax, ay = float(a[0]), float(a[1])
    bx, by = float(b[0]), float(b[1])
    span = math.hypot(bx - ax, by - ay)
    if span <= 0.0:
        return (ax, ay)
    travelled, _ = shuttle_progress(span, v_max, a_max, dwell, t + phase)
    u = travelled / span
    return (ax + u * (bx - ax), ay + u * (by - ay))


def round_corners(waypoints: Sequence[Sequence[float]], radius: float,
                  segment: float = 0.25) -> list[tuple[float, float]]:
    """Replace each corner of a closed polyline with a circular arc.

    A walker on a raw polyline changes direction instantly, which looks wrong
    and makes the heading jump. Cutting each corner with an arc of ``radius``
    and sampling it every ``segment`` metres keeps the path a constant-speed
    closed loop while the turn becomes gradual (D-17).
    """
    points = [tuple(map(float, p)) for p in waypoints]
    n = len(points)
    if n < 3 or radius <= 0.0:
        return points
    out: list[tuple[float, float]] = []
    for i in range(n):
        previous = np.asarray(points[(i - 1) % n], float)
        here = np.asarray(points[i], float)
        following = np.asarray(points[(i + 1) % n], float)
        into, away = here - previous, following - here
        len_in, len_out = float(np.linalg.norm(into)), float(np.linalg.norm(away))
        if len_in < 1e-9 or len_out < 1e-9:
            continue
        into, away = into / len_in, away / len_out
        turn = float(np.clip(np.dot(into, away), -1.0, 1.0))
        angle = math.acos(turn)
        # A straight-through or doubling-back corner has no arc to cut.
        if angle < 1e-3 or angle > math.pi - 1e-3:
            out.append(tuple(here))
            continue
        # How far back from the corner the arc starts, capped so neighbouring
        # arcs on a short leg cannot overlap.
        cut = min(radius / math.tan((math.pi - angle) / 2.0),
                  0.45 * len_in, 0.45 * len_out)
        if cut < 1e-3:
            out.append(tuple(here))
            continue
        start, end = here - into * cut, here + away * cut
        steps = max(2, int(math.ceil(angle * radius / segment)) + 1)
        for k in range(steps + 1):
            s = k / steps
            # Quadratic Bezier through the corner: a smooth, monotone turn
            # that stays inside the original corner.
            point = ((1 - s) ** 2) * start + 2 * (1 - s) * s * here + (s ** 2) * end
            candidate = (float(point[0]), float(point[1]))
            if not out or math.dist(out[-1], candidate) > 1e-6:
                out.append(candidate)
    return out or points


def check_times() -> np.ndarray:
    return np.arange(0.0, CHECK_WINDOW_S + 1e-9, CHECK_DT_S)


def band_violation(top: float, bottom: float = 0.0) -> str | None:
    """Why a decor height range is not allowed inside the arena, or None."""
    if top <= DECOR_MAX_TOP_M or bottom >= OVERHEAD_MIN_BOTTOM_M:
        return None
    return (f"z-range [{bottom:.2f}, {top:.2f}] m reaches into the drone's band "
            f"({DECOR_MAX_TOP_M} to {OVERHEAD_MIN_BOTTOM_M} m) without being a collider")


def _r(value):
    """Round for the manifest: millimetre precision, stable across platforms."""
    if isinstance(value, (tuple, list, np.ndarray)):
        return [round(float(v), 4) for v in value]
    return round(float(value), 4)
