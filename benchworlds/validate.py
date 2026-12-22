"""Read a v3 manifest back and answer the questions the Webots checks ask.

Everything here is pure Python: no Webots, no generator state. A manifest plus
this module is enough to rebuild a world's geometry, say where every mover is
at time ``t``, and decide what a LiDAR at a given pose should measure. That
makes the W1-W5 checks reproducible off-line, lets the tests exercise them
without the simulator, and gives Ariana's planners the same geometry the
simulator uses.

Frames: manifests are in the DNS frame (+x forward, +y right). Webots reports
positions in ENU, where ``y_webots = -y_dns``; :func:`to_dns` converts.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass

import numpy as np

from dns.scenario import PlacedObstacle, Scenario, load_default
from dns.sensing import LidarMapping, cast_rays

from .model import (LIDAR_RANGE_M, loop_position, schedule_position,
                    schedule_state, shuttle_position)

#: Asset classes whose W3 error is reported separately (D-9 leans on this).
UNCLASSIFIED = "other"


def to_dns(position) -> tuple[float, float]:
    """Webots ENU position -> DNS planar position."""
    return float(position[0]), -float(position[1])


def to_webots(xy) -> tuple[float, float]:
    """DNS planar position -> Webots ENU."""
    return float(xy[0]), -float(xy[1])


def scenario_for(manifest: dict, start_xy=None, goal_xy=None) -> Scenario:
    """A v2 :class:`Scenario` describing this world's arena, start and goal.

    ``dns.backend.WebotsBackend`` needs a ``Scenario`` to give us the airframe,
    its autopilot and the LiDAR. It is used here **only** as that flight
    interface: ``obstacles`` is deliberately left empty because the backend
    looks each one up as a ``DNS_OBSTACLE_<ID>`` node, which is v2's naming and
    does not exist in a v3 world -- it would raise. All v3 geometry comes from
    the manifest through the functions in this module instead, so collisions
    and clearances are measured against the bodies the world really contains.
    """
    arena = manifest["arena"]
    return dataclasses.replace(
        load_default(),
        name=f"{manifest['world']}_{manifest['tier']}_s{manifest['seed']:03d}",
        description=f"v3 benchmark world {manifest['title']} ({manifest['tier']})",
        low_xy=tuple(arena["low_xy"]), high_xy=tuple(arena["high_xy"]),
        wall_height_m=arena["wall_height_m"],
        start_xy=tuple(start_xy if start_xy is not None else manifest["start_xy"]),
        goal_xy=tuple(goal_xy if goal_xy is not None else manifest["goal_xy"]),
        obstacles=(), sensing_mode="lidar", source_path=None)


def placed_of(record: dict) -> PlacedObstacle:
    """One manifest collider or mover record as a ray-queryable body."""
    centre = (float(record["xy"][0]), float(record["xy"][1]))
    if record["shape"] == "cylinder":
        return PlacedObstacle(centre=centre, shape="cylinder",
                              radius_m=float(record["radius_m"]))
    half = (float(record["size_xy"][0]) / 2.0, float(record["size_xy"][1]) / 2.0)
    return PlacedObstacle(centre=centre, shape="box", radius_m=math.hypot(*half),
                          half_size=half, yaw_rad=float(record.get("yaw_rad", 0.0)))


def colliders_of(manifest: dict) -> list[PlacedObstacle]:
    return [placed_of(r) for r in manifest["static_colliders"]]


def bounds_of(manifest: dict) -> tuple[np.ndarray, np.ndarray]:
    arena = manifest["arena"]
    return np.asarray(arena["low_xy"], float), np.asarray(arena["high_xy"], float)


# ---------------------------------------------------------------------------
# movers
# ---------------------------------------------------------------------------
def mover_xy(record: dict, t: float) -> tuple[float, float]:
    """Where one mover is at time ``t``, by the manifest's own motion model.

    Reads ``motion`` so a shuttling vehicle is reconstructed from its
    trapezoidal profile and a scheduled walker from its per-segment speeds and
    pauses; a manifest written before those fields existed falls back to the
    constant-speed loop.
    """
    motion = record.get("motion") or {"type": "loop"}
    if motion.get("type") == "schedule":
        # Without this the checker compares a walker that stops against a
        # constant-speed loop, which W2 and W5 then report as metres of
        # deviation in a world that is behaving correctly (C1, D-20).
        return schedule_position(motion["waypoints"], motion["speeds_mps"],
                                 motion["dwell_s"], float(motion["phase_s"]), t)
    if motion.get("type") == "shuttle":
        return shuttle_position(motion["a_xy"], motion["b_xy"],
                                float(motion["v_max_mps"]),
                                float(motion["a_max_mps2"]),
                                float(motion["dwell_s"]),
                                float(motion["phase_s"]), t)
    speed = float(record["speed_mps"])
    lead = float(motion.get("lead_m", 0.0) or 0.0)
    offset = (lead / speed) if speed > 0.0 else 0.0
    return loop_position([tuple(w) for w in record["waypoints"]], speed, t + offset)


def mover_positions(manifest: dict, t: float) -> dict[str, tuple[float, float]]:
    return {r["id"]: mover_xy(r, t) for r in manifest["agents"]}


def mover_placed(record: dict, t: float) -> PlacedObstacle:
    """A mover as a body at time ``t``, keeping its own shape."""
    moved = dict(record)
    moved["xy"] = list(mover_xy(record, t))
    return placed_of(moved)


def movers_placed(manifest: dict, t: float) -> list[PlacedObstacle]:
    return [mover_placed(r, t) for r in manifest["agents"]]


def body_xy_of_node(record: dict, node_xy_dns, yaw_dns: float | None = None) -> tuple:
    """Footprint centre of a mover, from the position its Webots node reports.

    Vehicle PROTOs are not centred on their origin, so the node's position is
    not the centre of the box the manifest describes; ``node_origin_offset_m``
    is how far along the body's heading the two differ. Without this a parked
    Sprinter looks 1.69 m off its own path.
    """
    offset = float(record.get("node_origin_offset_m", 0.0) or 0.0)
    if offset == 0.0:
        return (float(node_xy_dns[0]), float(node_xy_dns[1]))
    yaw = float(record.get("yaw_rad", 0.0)) if yaw_dns is None else yaw_dns
    return (float(node_xy_dns[0]) + offset * math.cos(yaw),
            float(node_xy_dns[1]) + offset * math.sin(yaw))


def mover_heading(record: dict, t: float, lead: float = 0.05) -> float | None:
    """Direction of travel, radians in the DNS frame, or None if stationary."""
    motion = record.get("motion") or {}
    if motion.get("type") == "schedule":
        # None while the walker is paused, so no heading is checked then. The
        # schedule holds the incoming heading through a pause, but the node's
        # yaw is free to settle, and W2 calibrates its bias from the first
        # sample -- a paused sample would calibrate against a body that is not
        # travelling. The heading is checked over every moving sample instead.
        _x, _y, heading, paused = schedule_state(
            motion["waypoints"], motion["speeds_mps"], motion["dwell_s"],
            float(motion["phase_s"]), t)
        return None if paused else heading
    here = np.asarray(mover_xy(record, t), float)
    there = np.asarray(mover_xy(record, t + lead), float)
    step = there - here
    if float(np.linalg.norm(step)) < 1e-9:
        return None
    return float(math.atan2(step[1], step[0]))


# ---------------------------------------------------------------------------
# W3: what the LiDAR should see
# ---------------------------------------------------------------------------
def scan_bearings(resolution: int = 720) -> np.ndarray:
    """DNS bearings of each LiDAR index, from the calibrated mapping."""
    return LidarMapping.calibrated(resolution).bearings_dns()


def expected_scan(manifest: dict, origin_xy, t: float | None = None,
                  resolution: int = 720,
                  max_range: float = LIDAR_RANGE_M) -> np.ndarray:
    """Analytic ranges at ``origin_xy``, including movers when ``t`` is given."""
    low, high = bounds_of(manifest)
    bodies = colliders_of(manifest)
    if t is not None:
        bodies = bodies + movers_placed(manifest, t)
    return cast_rays(np.asarray(origin_xy, float), scan_bearings(resolution),
                     low, high, bodies, max_range)


def nearest_class(manifest: dict, origin_xy, bearings, distances,
                  t: float | None = None) -> list[str]:
    """Which body each beam hit: its ``kind``, a mover kind, wall, or none.

    A beam is attributed to the body whose own ray distance equals the overall
    distance, so the label and the number it explains always agree.
    """
    origin = np.asarray(origin_xy, float)
    rays = np.stack((np.cos(bearings), np.sin(bearings)), axis=-1)
    labels: list[tuple[str, np.ndarray]] = []
    for record in manifest["static_colliders"]:
        labels.append((record["kind"],
                       placed_of(record).ray_distance(origin, rays, LIDAR_RANGE_M)))
    if t is not None:
        for record in manifest["agents"]:
            labels.append((record["kind"],
                           mover_placed(record, t).ray_distance(origin, rays, LIDAR_RANGE_M)))
    distances = np.asarray(distances, float)
    out = []
    for i, d in enumerate(distances):
        if not np.isfinite(d) or d >= LIDAR_RANGE_M - 1e-6:
            out.append("none")
            continue
        best, gap = "wall", 1e-3
        for kind, series in labels:
            if abs(float(series[i]) - d) < gap:
                best, gap = kind, abs(float(series[i]) - d)
        out.append(best)
    return out


#: How far a mover's real mesh can sit from the body the reference models. A
#: person is a 0.30 m cylinder in the collision model but a torso in Webots --
#: 0.30 m across the shoulders, 0.12 m front to back -- so a beam can be up to
#: about that much short of the analytic prediction because of the mover alone.
MOVER_BIAS_M = 0.40

#: A step this large between neighbouring beams of the analytic scan means the
#: beam sits on a silhouette edge, where catching or missing a body's corner
#: changes the range by whatever stands behind it.
EDGE_JUMP_M = 0.25


def blame_movers(manifest: dict, origin_xy, bearings, measured, expected,
                 classes: list[str], t: float) -> list[str]:
    """Re-attribute beams whose error a mover explains.

    A beam is labelled by which body the *analytic* scan says it hit. That
    mislabels one real case: when the reference's 0.30 m cylinder misses a
    walker but the walker's actual mesh does not, the measured range is the
    person while the expected range is whatever stood behind them. The error
    then lands on that static class -- in the Open Hall it put 345 beams and
    0.069 m on `panel`, a body this generator draws itself and which measures
    0.041 m everywhere else.

    So: if a beam's measurement is explained by a mover being there, the beam
    belongs to the mover, and carries the mover's known bias rather than
    accusing the wall behind it.
    """
    origin = np.asarray(origin_xy, float)
    rays = np.stack((np.cos(bearings), np.sin(bearings)), axis=-1)
    # Distance to the mover's **surface**, not to its centre plus a bounding
    # radius. A bounding radius is fine for a person but hopeless for a 6.6 m
    # van: centre + 3.45 m + margin sweeps a 3.85 m circle and blames every
    # error inside it on the vehicle. Measured consequence when the van's own
    # geometry became exact and only the strays were left: its class average
    # read 1.24 m.
    movers = [(r["kind"], mover_placed(r, t)) for r in manifest["agents"]]
    if not movers:
        return classes
    measured = np.asarray(measured, float)
    expected = np.asarray(expected, float)
    # Where each beam actually stopped.
    hits = origin[None, :] + measured[:, None] * rays
    out = list(classes)
    for i, (m, e) in enumerate(zip(measured, expected)):
        if out[i] == "none" or not np.isfinite(m):
            continue
        if abs(m - e) <= 0.05:
            continue                      # already agrees; nothing to explain
        # Match on the hit *point*, not on the mover's ray distance. In the
        # case that matters the analytic body is not hit at all -- the 0.30 m
        # cylinder misses a walker whose real shoulders do not -- so there is
        # no ray distance to compare. The hit point is still inside the
        # walker's envelope.
        for kind, placed in movers:
            if float(placed.surface_distance(hits[i][None, :])[0]) <= MOVER_BIAS_M:
                out[i] = kind
                break
    return out


@dataclass(frozen=True)
class ScanError:
    """Per-beam agreement between a real scan and the analytic reference."""
    beams: int
    compared: int
    mean_abs_m: float
    p95_abs_m: float
    max_abs_m: float
    per_class: dict

    def ok(self, limit: float = 0.05) -> bool:
        return self.compared > 0 and self.mean_abs_m <= limit

    def record(self) -> dict:
        return {"beams": self.beams, "compared": self.compared,
                "mean_abs_m": round(self.mean_abs_m, 4),
                "p95_abs_m": round(self.p95_abs_m, 4),
                "max_abs_m": round(self.max_abs_m, 4),
                "per_class": self.per_class}


def scan_error(measured, manifest: dict, origin_xy, t: float | None = None,
               resolution: int = 720, max_range: float = LIDAR_RANGE_M) -> ScanError:
    """Compare a Webots range image with the analytic reference, by class.

    Only beams where **both** sides report a real hit are compared: an
    out-of-range beam carries no distance information, and comparing it would
    turn "saw nothing" into a 0 m error.
    """
    measured = np.asarray(measured, float)
    expected = expected_scan(manifest, origin_xy, t, resolution, max_range)
    bearings = scan_bearings(resolution)
    usable = (np.isfinite(measured) & (measured < max_range - 1e-6)
              & (expected < max_range - 1e-6))
    error = np.abs(measured - expected)
    classes = nearest_class(manifest, origin_xy, bearings, expected, t)
    if t is not None:
        classes = blame_movers(manifest, origin_xy, bearings, measured, expected,
                              classes, t)

    # Silhouette-edge beams are reported apart from the rest. A beam that lands
    # on a depth discontinuity -- the corner of a panel, the end of a rack --
    # can disagree by metres for a sub-beam-width difference in modelled yaw or
    # position, because it either catches the body's edge or misses it and
    # reaches whatever stands behind. Measured in the Open Hall's hard tier: a
    # single pose had a 0.21 m mean and a 2.54 m p95 on `panel`, a body drawn as
    # the very box the reference casts against, while the five other poses sat
    # between 0.007 and 0.053 m. That is geometry at a silhouette, not a world
    # the drone can be surprised by, so it is counted and shown rather than
    # averaged into the class.
    edge = np.zeros(len(expected), dtype=bool)
    if len(expected) > 2:
        step = np.abs(np.diff(expected))
        jump = np.concatenate([[False], step > EDGE_JUMP_M])
        edge = jump | np.concatenate([step > EDGE_JUMP_M, [False]])
        edge |= np.roll(jump, -1)          # the scan wraps: 360 degrees

    per_class: dict[str, dict] = {}
    for kind in sorted(set(classes)):
        mask = usable & np.array([c == kind for c in classes])
        if kind == "none" or not mask.any():
            continue
        body = mask & ~edge
        values = error[body] if body.any() else error[mask]
        per_class[kind] = {"beams": int(body.sum()),
                           "mean_abs_m": round(float(values.mean()), 4),
                           "p95_abs_m": round(float(np.percentile(values, 95)), 4),
                           "edge_beams": int((mask & edge).sum()),
                           "edge_mean_abs_m": (
                               round(float(error[mask & edge].mean()), 4)
                               if (mask & edge).any() else None)}
    body_usable = usable & ~edge
    if not body_usable.any():
        body_usable = usable
    if not body_usable.any():
        return ScanError(len(measured), 0, float("nan"), float("nan"), float("nan"),
                         per_class)
    values = error[body_usable]
    return ScanError(len(measured), int(body_usable.sum()), float(values.mean()),
                     float(np.percentile(values, 95)), float(values.max()), per_class)


# ---------------------------------------------------------------------------
# W3 pose choice
# ---------------------------------------------------------------------------
def clearance_at(manifest: dict, points) -> np.ndarray:
    """Distance from each point to the nearest collider surface or arena wall."""
    pts = np.atleast_2d(np.asarray(points, float))
    low, high = bounds_of(manifest)
    out = np.minimum.reduce([pts[:, 0] - low[0], high[0] - pts[:, 0],
                             pts[:, 1] - low[1], high[1] - pts[:, 1]])
    for body in colliders_of(manifest):
        out = np.minimum(out, body.surface_distance(pts))
    return out


def w3_poses(manifest: dict, minimum: int = 8, standoff: float = 1.1,
             clear: float = 0.30) -> list[dict]:
    """Free poses to scan from: the pair's start and goal, then one beside
    every asset class, so W3 reports an error for each class in the world.
    """
    low, high = bounds_of(manifest)
    poses: list[dict] = []

    def offer(xy, label: str) -> bool:
        xy = (float(xy[0]), float(xy[1]))
        if not (low[0] + 0.3 <= xy[0] <= high[0] - 0.3
                and low[1] + 0.3 <= xy[1] <= high[1] - 0.3):
            return False
        if float(clearance_at(manifest, xy)[0]) < clear:
            return False
        if any(math.dist(xy, p["xy"]) < 0.6 for p in poses):
            return False
        poses.append({"xy": xy, "label": label})
        return True

    offer(manifest["start_xy"], "start")
    offer(manifest["goal_xy"], "goal")

    # One pose per asset class, at a ring of bearings around a body of that
    # class, so each class is seen from close range by at least one scan.
    by_kind: dict[str, list[dict]] = {}
    for record in manifest["static_colliders"]:
        by_kind.setdefault(record["kind"], []).append(record)
    for kind in sorted(by_kind):
        for record in by_kind[kind]:
            reach = (float(record.get("radius_m", 0.0))
                     or math.hypot(*(v / 2.0 for v in record["size_xy"])))
            if any(offer((record["xy"][0] + math.cos(a) * (reach + standoff),
                          record["xy"][1] + math.sin(a) * (reach + standoff)), kind)
                   for a in np.linspace(0.0, 2.0 * math.pi, 12, endpoint=False)):
                break

    # Top up from a coarse grid if the world has few classes.
    if len(poses) < minimum:
        xs = np.linspace(low[0] + 1.0, high[0] - 1.0, 7)
        ys = np.linspace(low[1] + 1.0, high[1] - 1.0, 5)
        for x in xs:
            for y in ys:
                if len(poses) >= minimum:
                    break
                offer((x, y), "open")
    return poses
