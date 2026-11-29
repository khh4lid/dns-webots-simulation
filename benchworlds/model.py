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
    behaviour: str                # crossing, emerging, wandering, overtaking, sweep, lane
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
    look: dict = field(default_factory=dict)

    def position(self, t: float) -> np.ndarray:
        return np.asarray(loop_position(self.waypoints, self.speed, t))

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
        return loop_lengths(self.waypoints)[1]

    def record(self) -> dict:
        out = {"id": self.id, "kind": self.kind, "behaviour": self.behaviour,
               "waypoints": [_r(w) for w in self.waypoints], "speed_mps": _r(self.speed),
               "loop_period_s": _r(self.perimeter / self.speed), "shape": self.shape,
               "top_m": _r(self.top), "node_origin_offset_m": _r(self.origin_offset)}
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
