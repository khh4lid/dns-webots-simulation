"""Generate, check and write the v3 benchmark worlds.

One ``(world, seed)`` gives one layout, one start/goal pair and one set of
moving agents. The three tiers are cuts of that one draw, which is how the
benchmark pairs each dynamic scene with its static version:

``static``   the layout, start and goal, no agents
``dynamic``  plus the benchmark's pedestrian count for that scene
``hard``     plus a pedestrian that overtakes from behind and a moving vehicle

So a seed's three worlds differ only in what moves.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from dns.feasibility import Grid, astar, path_length

from . import SCHEMA, wbt
from .assets import (DEFAULT_URL_FORM, RAW_BASE, URL_FORMS, WEBOTS_COMMIT, WEBOTS_RELEASE,
                     tag_source_dir, verify_against_source)
from .designs import (DESIGNS, PANTS, SHIRTS, SHOES, SKIN, TIERS, VAN_COLOURS, Design,
                      footprint_gap, pick, wall_gap)
from .model import (BENCHMARK_GOAL_TOLERANCE_M, CHECK_DT_S, CHECK_WINDOW_S,
                    COLLIDER_MIN_TOP_M,
                    COMMAND_PERIOD_S, CRUISE_ALTITUDE_M, DECOR_MAX_TOP_M, DRONE_RADIUS_M,
                    GOAL_TOLERANCE_M, HORIZON_STEPS, LIDAR_RANGE_M, LOWEST_AIRFRAME_M,
                    OVERHEAD_MIN_BOTTOM_M, SCAN_PLANE_M, Agent, Collider, Decor, band_violation,
                    check_times, loop_lengths, loop_position, round_corners,
                    schedule_period, schedule_position, schedule_state,
                    shuttle_period, shuttle_position)

PROJECT_ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = PROJECT_ROOT / "worlds"
MANIFEST_DIR = PROJECT_ROOT / "config" / "benchmark_v3"

PLAN_RADIUS_M = DRONE_RADIUS_M + 0.04     # A* margin for the drone
START_GOAL_CLEARANCE_M = 0.60             # spawn and goal away from static bodies
START_AGENT_GAP_M = DRONE_RADIUS_M + 0.50  # no agent comes this close to the start
GOAL_AGENT_GAP_M = DRONE_RADIUS_M + 0.20   # nor parks on the goal
AGENT_AGENT_GAP_M = 0.05                   # agents never interpenetrate (within the window)
#: D-14. 18 m at 0.6 m/s -- half the drone's per-axis cap -- fits the 30 s
#: episode with margin, so no pair can be unreachable by construction.
MAX_ROUTE_M = 18.0
#: D-15. Every pair's reference route keeps this much clear of static bodies,
#: measured from the route centreline. The narrowest passage a route uses is
#: therefore at least 0.80 m, 2.2 times the drone's 0.36 m diameter.
ROUTE_CLEARANCE_M = 0.40
#: D-16. A collider narrower than this at the scan plane is not allowed inside
#: the arena: 0.10 m subtends two beams of the 720-beam scan even at 5 m, so
#: anything thinner can fall between beams and be invisible.
MIN_COLLIDER_WIDTH_M = 0.10
#: The episode length the required speed is measured against (150 x 0.2 s).
EPISODE_SECONDS = HORIZON_STEPS * COMMAND_PERIOD_S

PEDESTRIAN_RADIUS_M = 0.30
PEDESTRIAN_TOP_M = 1.80
CART_SIZE, CART_TOP = (0.9, 0.5), 1.455
VAN_SIZE, VAN_TOP = (6.6, 2.0), 2.69
#: Sprinter body centre ahead of the PROTO origin; mirrors wbt.VAN_BODY_OFFSET.
VAN_BODY_OFFSET = 1.69
#: Midi bus, close to R2025a's BusSimple bounding box (2.64 x 2.90 x 9.73 m).
BUS_SIZE, BUS_TOP = (9.7, 2.6), 2.9

#: Start/goal pairs per seed. Pair 0 is the one v3 shipped with, so a seed's
#: first episode stays comparable with the preview worlds and with v2 tooling.
PAIRS_PER_SEED = 10
#: Starts of different pairs are kept apart so the ten pairs spread over the
#: map instead of clustering in one roomy corner (the spread rule, §10.1).
PAIR_SPREAD_M = 1.5
#: Half a grid cell's diagonal plus the sampling jitter, added to every
#: mover-clearance threshold so the rule holds for the point actually chosen
#: and not merely for the cell centre it came from.
SAMPLE_MARGIN_M = 0.10

# ---------------------------------------------------------------------------
# v3.2 movers: the numbers behind rules R1-R7
# ---------------------------------------------------------------------------
#: R1 (D-23). The benchmark samples walking speed in this range (p. 8), so a
#: segment speed outside it would not be a pedestrian any more. A
#: ``stop_and_go`` walker must also hold one segment at or below
#: ``SLOW_SEGMENT_MAX`` and one at or above ``FAST_SEGMENT_MIN``, or "its speed
#: changes" would be true on paper and invisible in a scan.
WALK_SPEED_RANGE = (0.5, 1.5)
SLOW_SEGMENT_MAX = 0.7
FAST_SEGMENT_MIN = 1.2
#: R2 (D-24). Shorter than 1.5 s is a stumble rather than a stop, and longer
#: than 4.0 s and the drone has usually passed before the walker moves again.
#: R2 is now timing only: where a walker may pause or turn is settled by R3's
#: band, by R6 and by R7, which measure the same things exactly and over the
#: whole window (D-31). The old location rules -- 1.5 m from every start and
#: goal, no passage under 1.6 m -- duplicated those and between them left as
#: little as 0 legal cells in the Open Hall at seed 3000 and the Office at
#: 3022, which is what made the required walkers fail on test seeds.
DWELL_RANGE = (1.5, 4.0)
MAX_PAUSES = 2
#: R3 (D-25). Close enough that the drone meets the walker inside the 5 m the
#: LiDAR sees, far enough that it is never standing on the centreline. It must
#: hold for at least ``MEET_MIN_PAIRS`` of the seed's ten pairs, so the hazard
#: is not a private feature of one episode.
MEET_RANGE_M = (0.6, 1.5)
MEET_MIN_PAIRS = 3
#: R4 (D-21). A turn the drone cannot plan around: at least a right angle,
#: completed inside one 0.2 s control step.
TURN_RANGE_RAD = (math.pi / 2, math.pi)
#: R5 (D-27). Two walkers at 0.30 m radius touch at 0.60 m centre to centre,
#: so 0.65 m is the smallest separation that is never a collision. Sampled over
#: ``check_times()``, the window every existing mover is already held to, which
#: covers the 30 s episode and 10 s more; simulation time restarts at each
#: reset, so a longer window would measure a world no episode ever sees. Only
#: pairs that include a new walker are checked: two v3.1 walkers are frozen,
#: and in the Factory they already pass within 0.09 m of each other.
WALKER_GAP_M = 0.65
#: R7 (D-28). A route point blocked for longer than this has no free passage
#: left: at the drone's 0.6 m/s planning speed, 4.0 s is 2.4 m of its route.
#: The footprint is inflated by the D-15 route clearance, so "covered" means
#: the drone could not pass even on the centreline.
COVER_MAX_S = 4.0
COVER_HORIZON_S = EPISODE_SECONDS
COVER_DT_S = 0.1
ROUTE_SAMPLE_M = 0.2


# ---------------------------------------------------------------------------
# static geometry
# ---------------------------------------------------------------------------
class Space:
    """Clearance raster and exact queries over one layout."""

    def __init__(self, design: Design, colliders: list[Collider], step: float = 0.1):
        self.design = design
        self.colliders = colliders
        self._segment_cache: dict = {}
        self.placed = [c.placed() for c in colliders]
        boxes = [c for c in colliders if c.shape == "box"]
        discs = [c for c in colliders if c.shape == "cylinder"]
        self._box_c = np.array([c.xy for c in boxes], float).reshape(-1, 2)
        self._box_h = np.array([c.size_xy for c in boxes], float).reshape(-1, 2) / 2.0
        self._box_cos = np.cos([-c.yaw for c in boxes]).reshape(-1)
        self._box_sin = np.sin([-c.yaw for c in boxes]).reshape(-1)
        self._disc_c = np.array([c.xy for c in discs], float).reshape(-1, 2)
        self._disc_r = np.array([c.radius for c in discs], float).reshape(-1)
        low, high = np.asarray(design.low), np.asarray(design.high)
        xs = np.arange(low[0] + step / 2.0, high[0], step)
        ys = np.arange(low[1] + step / 2.0, high[1], step)
        gx, gy = np.meshgrid(xs, ys)
        clear = self.clearance(np.column_stack((gx.ravel(), gy.ravel())))
        self.grid = Grid(low_xy=(float(low[0]), float(low[1])), step_m=step,
                         clearance=clear.reshape(gy.shape), xs=xs, ys=ys)
        self.cells = np.column_stack((gx.ravel(), gy.ravel()))
        self.cell_clear = clear

    def clearance(self, points) -> np.ndarray:
        """Exact distance to the nearest surface or arena wall.

        Vectorised over all bodies; the same formulas as
        ``dns.scenario.PlacedObstacle.surface_distance`` (tested to agree).
        """
        pts = np.atleast_2d(np.asarray(points, dtype=float))
        d = self.design
        out = np.minimum.reduce([pts[:, 0] - d.low[0], d.high[0] - pts[:, 0],
                                 pts[:, 1] - d.low[1], d.high[1] - pts[:, 1]])
        if len(self._box_c):
            rel = pts[:, None, :] - self._box_c[None, :, :]
            lx = rel[..., 0] * self._box_cos - rel[..., 1] * self._box_sin
            ly = rel[..., 0] * self._box_sin + rel[..., 1] * self._box_cos
            ox = np.maximum(np.abs(lx) - self._box_h[:, 0], 0.0)
            oy = np.maximum(np.abs(ly) - self._box_h[:, 1], 0.0)
            out = np.minimum(out, np.sqrt(ox * ox + oy * oy).min(axis=1))
        if len(self._disc_c):
            rel = pts[:, None, :] - self._disc_c[None, :, :]
            radial = np.sqrt((rel * rel).sum(axis=2)) - self._disc_r
            out = np.minimum(out, np.maximum(radial, 0.0).min(axis=1))
        return out

    def segment_clearance(self, a, b, spacing: float = 0.04) -> float:
        # Cached per segment: a routed walk is re-measured once per timing
        # attempt, and the layout a Space describes never changes (D-32).
        key = (float(a[0]), float(a[1]), float(b[0]), float(b[1]), spacing)
        hit = self._segment_cache.get(key)
        if hit is not None:
            return hit
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / spacing)) + 1)
        out = float(self.clearance(a + np.linspace(0, 1, n)[:, None] * (b - a)).min())
        self._segment_cache[key] = out
        return out

    def visible(self, a, b) -> bool:
        """Line of sight from ``a`` to ``b`` past every static body."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        span = float(np.linalg.norm(b - a))
        if span < 1e-9:
            return True
        direction = ((b - a) / span)[None, :]
        return all(float(p.ray_distance(a, direction, span)[0]) >= span - 1e-6
                   for p in self.placed)

    def sample_free(self, rng, min_clear: float) -> np.ndarray | None:
        idx = np.flatnonzero(self.cell_clear >= min_clear)
        if idx.size == 0:
            return None
        jitter = rng.uniform(-0.04, 0.04, 2)
        return self.cells[int(rng.choice(idx))] + jitter

    def route(self, a, b, radius: float):
        path = astar(self.grid, a, b, radius)
        if path is None:
            return None
        path = [tuple(map(float, a))] + path[1:-1] + [tuple(map(float, b))]
        return simplify(self, path, radius)

    def route_clearance(self, path, spacing: float = 0.04) -> float:
        """Smallest distance from a route's centreline to any static surface."""
        if path is None or len(path) < 2:
            return 0.0
        return min(self.segment_clearance(p, q, spacing)
                   for p, q in zip(path[:-1], path[1:]))


def simplify(space: Space, path, margin: float) -> list[tuple[float, float]]:
    """Greedy line-of-sight shortcutting that keeps ``margin`` clearance."""
    if len(path) > 2:                    # keep only the turning points first
        pts = np.asarray(path, float)
        a, b = pts[1:-1] - pts[:-2], pts[2:] - pts[1:-1]
        cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        turn = [0] + [k + 1 for k in np.flatnonzero(np.abs(cross) > 1e-9)] + [len(pts) - 1]
        path = [tuple(pts[k]) for k in turn]
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and space.segment_clearance(path[i], path[j]) < margin:
            j -= 1
        out.append(path[j])
        i = j
    return [(float(x), float(y)) for x, y in out]


def polyline_point(points, fraction: float):
    """Point and unit tangent at ``fraction`` of the polyline's length."""
    pts = np.asarray(points, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    target = fraction * seg.sum()
    for k, length in enumerate(seg):
        if target <= length or k == len(seg) - 1:
            u = 0.0 if length == 0 else min(target / length, 1.0)
            tangent = (pts[k + 1] - pts[k]) / max(length, 1e-9)
            return pts[k] + u * (pts[k + 1] - pts[k]), tangent
        target -= length
    return pts[-1], (pts[-1] - pts[-2]) / max(np.linalg.norm(pts[-1] - pts[-2]), 1e-9)


def distance_to_polyline(point, points) -> float:
    p = np.asarray(point, float)
    best = math.inf
    for a, b in zip(points[:-1], points[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        ab = b - a
        u = 0.0 if not ab.any() else float(np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0))
        best = min(best, float(np.linalg.norm(p - (a + u * ab))))
    return best


# ---------------------------------------------------------------------------
# agents
# ---------------------------------------------------------------------------
#: Corner radius for rounded mover loops (D-17): 0.5 m for people and carts.
LOOP_CORNER_M = 0.5


def model_round(points, radius: float = LOOP_CORNER_M, space: "Space" = None,
                need: float = 0.0) -> list[tuple[float, float]]:
    """Round a closed mover loop's corners, keeping it walkable.

    Rounding cuts a corner towards the inside of the turn -- which is exactly
    where the body the route went around is standing. On a routed path through
    a supermarket aisle that put every staff loop inside a shelf and rejected
    it. So when a ``space`` is given, a rounded point is only kept while it
    holds ``need`` clearance; otherwise the original corner stays, square.
    """
    rounded = round_corners([tuple(map(float, q)) for q in points], radius)
    if space is None or need <= 0.0 or not rounded:
        return rounded
    import numpy as _np
    clear = space.clearance(_np.asarray(rounded, float))
    if (clear >= need).all():
        return rounded
    # Keep the rounding only where it is safe; fall back to the corner itself
    # for the rest, which is where the original path already was.
    safe = [p for p, c in zip(rounded, clear) if c >= need]
    originals = [tuple(map(float, q)) for q in points]
    merged = safe if len(safe) >= 3 else originals
    return merged if len(merged) >= 3 else originals


def positions(agent: Agent, times) -> np.ndarray:
    """Track of one mover over ``times``; bit-identical to ``agent.position``.

    Sampling one time at a time in Python was 59% of the Car Park's generation
    and 70% of the Office's, mostly because every sample recomputed
    ``schedule_period``. These two helpers run the same float operations in the
    same order over the whole array, so the result is identical rather than
    merely close, which a test checks with ``np.array_equal`` (D-32).

    A shuttle keeps the scalar path: its trapezoidal profile is used by the
    scene director too, and ``model.py`` and the controller copies stay as they
    are.
    """
    times = np.asarray(times, float)
    if agent.motion == "schedule":
        return _schedule_track(agent.waypoints, agent.speeds, agent.dwells,
                               agent.phase, times)
    if agent.motion == "shuttle":
        return np.array([agent.position(t) for t in times])
    lead_t = (agent.lead / agent.speed) if agent.speed > 0.0 else 0.0
    return _loop_track(agent.waypoints, agent.speed, times + lead_t)


def _schedule_track(waypoints, speeds, dwells, phase, times):
    n = len(waypoints)
    period = schedule_period(waypoints, speeds, dwells)
    out = np.empty((len(times), 2), float)
    if period <= 0.0:
        out[:] = (float(waypoints[0][0]), float(waypoints[0][1]))
        return out
    tau = np.remainder(times + phase, period)
    done = np.zeros(len(times), bool)
    for i in range(n):
        a, b = waypoints[i], waypoints[(i + 1) % n]
        length = math.dist(a, b)
        speed = speeds[i]
        walk = (length / speed) if speed > 0.0 else 0.0
        hit = ~done & (tau < walk)
        if hit.any():
            u = tau[hit] / walk
            out[hit, 0] = a[0] + u * (b[0] - a[0])
            out[hit, 1] = a[1] + u * (b[1] - a[1])
            done |= hit
        tau = np.where(done, tau, tau - walk)
        rest = dwells[(i + 1) % n]
        hold = ~done & (tau < rest)
        if hold.any():
            out[hold] = (float(b[0]), float(b[1]))
            done |= hold
        tau = np.where(done, tau, tau - rest)
    if not done.all():                      # the float residue case
        out[~done] = (float(waypoints[0][0]), float(waypoints[0][1]))
    return out


def _loop_track(waypoints, speed, times):
    lengths, perimeter = loop_lengths(waypoints)
    out = np.empty((len(times), 2), float)
    if perimeter <= 0.0:
        out[:] = (float(waypoints[0][0]), float(waypoints[0][1]))
        return out
    s = np.remainder(speed * times, perimeter)
    n = len(waypoints)
    done = np.zeros(len(times), bool)
    for i, length in enumerate(lengths):
        hit = ~done & ((s <= length) | (i == n - 1))
        if hit.any():
            a, b = waypoints[i], waypoints[(i + 1) % n]
            u = (np.zeros(int(hit.sum())) if length <= 0.0
                 else np.minimum(s[hit] / length, 1.0))
            out[hit, 0] = a[0] + u * (b[0] - a[0])
            out[hit, 1] = a[1] + u * (b[1] - a[1])
            done |= hit
        s = np.where(done, s, s - length)
    return out


def box_outline(size_xy, yaw, spacing: float = 0.1) -> np.ndarray:
    """Points round a box's edge, at most ``spacing`` apart, about its centre."""
    hx, hy = size_xy[0] / 2, size_xy[1] / 2
    corners = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
    pts = np.vstack([corners[i] + (corners[(i + 1) % 4] - corners[i]) * u
                     for i in range(4)
                     for u in np.linspace(0, 1, max(2, int(math.ceil(
                         np.linalg.norm(corners[(i + 1) % 4] - corners[i]) / spacing))),
                         endpoint=False)])
    c, s = math.cos(yaw), math.sin(yaw)
    return pts @ np.array([[c, s], [-s, c]])


def box_gap(size_xy, yaw: float, centres: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Distance from each point to the surface of a box centred at the matching centre."""
    c, s = math.cos(-yaw), math.sin(-yaw)
    local = np.abs((points - centres) @ np.array([[c, -s], [s, c]]).T)
    return np.linalg.norm(np.maximum(local - np.asarray(size_xy) / 2.0, 0.0), axis=1)


def surface_gap_series(agent: Agent, centres: np.ndarray, point) -> np.ndarray:
    """Distance from a fixed point to the agent's surface at each sample."""
    pts = np.broadcast_to(np.asarray(point, float), centres.shape)
    if agent.shape == "cylinder":
        return np.linalg.norm(pts - centres, axis=1) - agent.radius
    return box_gap(agent.size_xy, agent.yaw, centres, pts)


def agent_gap_series(a: Agent, pa: np.ndarray, b: Agent, pb: np.ndarray) -> np.ndarray:
    """Surface-to-surface distance between two agents at each sample."""
    if a.shape == "cylinder" and b.shape == "cylinder":
        return np.linalg.norm(pa - pb, axis=1) - a.radius - b.radius
    if a.shape == "cylinder":
        a, pa, b, pb = b, pb, a, pa
    if b.shape == "cylinder":
        return box_gap(a.size_xy, a.yaw, pa, pb) - b.radius
    gaps = [box_gap(a.size_xy, a.yaw, pa, pb + o) for o in box_outline(b.size_xy, b.yaw)]
    gaps += [box_gap(b.size_xy, b.yaw, pb, pa + o) for o in box_outline(a.size_xy, a.yaw)]
    return np.min(gaps, axis=0)


@dataclass
class Ctx:
    design: Design
    rng: np.random.Generator
    space: Space            # drone's view: colliders only
    walk: Space             # agents' view: colliders + floor clutter
    start: np.ndarray
    goal: np.ndarray
    route: list
    agents: list = field(default_factory=list)
    times: np.ndarray = field(default_factory=check_times)
    tracks: dict = field(default_factory=dict)
    #: The AgentSpec being seated, so a behaviour can read fields the
    #: three-argument signature does not carry (a group walker needs its id).
    spec: object = None
    #: All ten episodes, set only for the v3.2 stream-4 pass. When present,
    #: ``would_accept`` widens R6 from pair 0 to every pair (D-22): the pairs
    #: already exist by then, so a new mover can be held to all of them.
    episodes: list = field(default_factory=list)

    def would_accept(self, agent: Agent) -> bool:
        """Every rule an agent must meet, **without** letting it join.

        A coupled mover is deterministic given its prerequisite -- a cage
        copies its pusher's loop, a group member offsets its leader's -- so
        retrying the dependent on its own can never change the outcome. The
        prerequisite therefore checks its dependent here before committing,
        and rolls itself back with ``drop`` if the dependent will not fit.
        """
        loop = agent.waypoints + [agent.waypoints[0]]
        # Minimum leg. It used to be 0.3 m, which silently rejected every
        # rounded path: D-17 samples arcs every 0.25 m, so a rounded corner
        # always produces legs shorter than that. Webots' pedestrian controller
        # walks a polyline at constant speed and does not care how short a leg
        # is, so the guard only has to exclude duplicate waypoints.
        if min(math.dist(p, q) for p, q in zip(loop[:-1], loop[1:])) < 0.05:
            return False
        # Cheapest-first, because the answer does not depend on the order and a
        # v3.2 draw almost always dies on R5. The wall clearance of a routed
        # path was being re-measured for every timing attempt of the same
        # geometry, and the twenty keep-out series built before the check that
        # actually rejected it (D-32).
        track = positions(agent, self.times)
        # R5: a new walker keeps further from every other walker than the bare
        # no-overlap rule asks, over the same window as every other check.
        if agent.kind == "pedestrian" and self.episodes:
            for other in self.agents:
                if other.kind != "pedestrian":
                    continue
                if float(np.linalg.norm(track - self.tracks[other.id],
                                        axis=1).min()) < WALKER_GAP_M:
                    return False
        for other in self.agents:
            if agent_gap_series(agent, track, other, self.tracks[other.id]).min() \
                    < AGENT_AGENT_GAP_M:
                return False
        if agent.shape == "cylinder":
            need = agent.radius + 0.05
            for p, q in zip(loop[:-1], loop[1:]):
                if self.walk.segment_clearance(p, q) < need:
                    return False
        else:
            outline = box_outline(agent.size_xy, agent.yaw)
            for p, q in zip(loop[:-1], loop[1:]):
                n = max(2, int(math.dist(p, q) / 0.1) + 1)
                centres = np.asarray(p) + np.linspace(0, 1, n)[:, None] * (np.subtract(q, p))
                pts = (centres[:, None, :] + outline[None, :, :]).reshape(-1, 2)
                if self.walk.clearance(pts).min() < 0.05:
                    return False
        if surface_gap_series(agent, track, self.start).min() < START_AGENT_GAP_M:
            return False
        if surface_gap_series(agent, track, self.goal).min() < GOAL_AGENT_GAP_M:
            return False
        # R6, widened. Pair 0 is checked above because that is all v3.1 had;
        # the stream-4 pass knows all ten and holds a new mover to every one.
        for episode in self.episodes:
            if surface_gap_series(agent, track, episode.start).min() < START_AGENT_GAP_M:
                return False
            if surface_gap_series(agent, track, episode.goal).min() < GOAL_AGENT_GAP_M:
                return False
        return True

    def accept(self, agent: Agent) -> bool:
        """Check ``agent`` and, if it passes, let it join the world."""
        if not self.would_accept(agent):
            return False
        self.agents.append(agent)
        self.tracks[agent.id] = positions(agent, self.times)
        return True

    def drop(self, agent: Agent) -> None:
        """Undo an ``accept``, for when a mover's dependent will not fit."""
        if agent in self.agents:
            self.agents.remove(agent)
        self.tracks.pop(agent.id, None)


def pedestrian(ctx: Ctx, aid: str, behaviour: str, waypoints, speed) -> Agent:
    rng = ctx.rng
    return Agent(aid, "pedestrian", behaviour, [tuple(map(float, w)) for w in waypoints],
                 float(speed), radius=PEDESTRIAN_RADIUS_M, top=PEDESTRIAN_TOP_M,
                 look={"shirt": pick(rng, SHIRTS), "pants": pick(rng, PANTS),
                       "shoes": pick(rng, SHOES), "skin": pick(rng, SKIN)})


def with_phase(rng, a, b):
    """Two-point walk a<->b starting at a random point between them."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = float(rng.uniform(0.1, 0.9))
    s = a + u * (b - a)
    return [s, b, a] if rng.random() < 0.5 else [s, a, b]


def march(space: Space, origin, direction, limit: float, need: float):
    last = np.asarray(origin, float)
    for s in np.arange(0.05, limit, 0.05):
        q = np.asarray(origin) + direction * s
        if space.clearance(q)[0] < need:
            break
        last = q
    return last


def b_crossing(ctx, aid, speed):
    rng = ctx.rng
    for _ in range(40):
        p, t = polyline_point(ctx.route, float(rng.uniform(0.25, 0.75)))
        need = PEDESTRIAN_RADIUS_M + 0.08
        if ctx.walk.clearance(p)[0] < need:
            continue
        n = np.array([-t[1], t[0]])
        half = float(rng.uniform(2.0, 4.5))
        e1, e2 = march(ctx.walk, p, n, half, need), march(ctx.walk, p, -n, half, need)
        if math.dist(e1, e2) < 2.5:
            continue
        agent = pedestrian(ctx, aid, "crossing", with_phase(rng, e1, e2), speed)
        if ctx.accept(agent):
            return agent
    return None


def hidden_cells(ctx, near_route=(1.2, 5.0), need=PEDESTRIAN_RADIUS_M + 0.1, n=160):
    """Free cells near the route that the drone cannot see from the start."""
    idx = np.flatnonzero(ctx.walk.cell_clear >= need)
    idx = ctx.rng.permutation(idx)[:4 * n]
    out = []
    for i in idx:
        q = ctx.walk.cells[i]
        if not near_route[0] <= distance_to_polyline(q, ctx.route) <= near_route[1]:
            continue
        if not ctx.space.visible(ctx.start, q):
            out.append(q)
            if len(out) >= n:
                break
    return out


def b_emerging(ctx, aid, speed):
    """Starts hidden behind a static body and steps across the drone's route."""
    rng = ctx.rng
    for q in hidden_cells(ctx):
        best, p = math.inf, None
        for u in np.linspace(0.0, 1.0, 80):
            c, _ = polyline_point(ctx.route, u)
            dist = math.dist(c, q)
            if dist < best:
                best, p = dist, c
        if best < 0.5:
            continue
        across = (p - q) / best
        e = p + across * float(rng.uniform(1.0, 2.5))
        if not ctx.design.inside(e, 0.4):
            continue
        if ctx.walk.segment_clearance(q, e) < PEDESTRIAN_RADIUS_M + 0.05:
            continue
        agent = pedestrian(ctx, aid, "emerging", [q, e], speed)
        if ctx.accept(agent):
            return agent
    return b_crossing(ctx, aid, speed)


def routed_loop(ctx, points, radius: float = PEDESTRIAN_RADIUS_M + 0.06):
    """Closed walk through ``points``, each leg routed round static bodies.

    A genuine circuit, not an out-and-back: it returns to its first point by a
    different way. That matters for coupled pairs. On an out-and-back path a
    body 0.8 m "ahead" is 0.8 m back down the same corridor once the pusher
    turns, so the cage ends up inside the person pushing it -- measured as a
    0.30 m overlap before this was a circuit.
    """
    loop = []
    for a, b in zip(points, points[1:] + points[:1]):
        leg = ctx.walk.route(a, b, radius)
        if leg is None:
            return None
        loop.extend(leg[:-1])
    return loop


def b_wandering(ctx, aid, speed):
    """A random-waypoint loop, one waypoint close to the drone's route."""
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.15
    for _ in range(40):
        anchor, _ = polyline_point(ctx.route, float(rng.uniform(0.2, 0.8)))
        p0 = anchor + rng.uniform(-1.2, 1.2, 2)
        if ctx.walk.clearance(p0)[0] < need:
            continue
        pts = [p0]
        for _ in range(int(rng.integers(2, 4))):
            q = p0 + rng.uniform(-5.0, 5.0, 2)
            if ctx.design.inside(q, 0.5) and ctx.walk.clearance(q)[0] >= need:
                pts.append(q)
        if len(pts) < 3:
            continue
        loop = routed_loop(ctx, [tuple(map(float, x)) for x in pts])
        if loop is None or len(loop) < 3:
            continue
        perimeter = sum(math.dist(a, b) for a, b in zip(loop, loop[1:] + loop[:1]))
        if not 6.0 <= perimeter <= 45.0:
            continue
        shift = int(rng.integers(len(loop)))
        agent = pedestrian(ctx, aid, "wandering", loop[shift:] + loop[:shift], speed)
        if ctx.accept(agent):
            return agent
    return None


def b_sweep(ctx, aid, speed):
    """Back and forth along one axis, like the benchmark's T-scene walkers."""
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.08
    for _ in range(60):
        p = ctx.walk.sample_free(rng, need)
        if p is None:
            continue
        axis = np.array([1.0, 0.0]) if rng.random() < 0.75 else np.array([0.0, 1.0])
        e1 = march(ctx.walk, p, axis, float(rng.uniform(2.5, 6.0)), need)
        e2 = march(ctx.walk, p, -axis, float(rng.uniform(2.5, 6.0)), need)
        if math.dist(e1, e2) < 3.0:
            continue
        agent = pedestrian(ctx, aid, "sweep", with_phase(rng, e1, e2), speed)
        if ctx.accept(agent):
            return agent
    return None


def b_visiting(ctx, aid, speed):
    """Walks from one room to another through open doors and back."""
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.15
    for _ in range(40):
        a, b = ctx.walk.sample_free(rng, need), ctx.walk.sample_free(rng, need)
        if a is None or b is None or math.dist(a, b) < 4.0:
            continue
        if ctx.design.zone(a) == ctx.design.zone(b):
            continue
        path = ctx.walk.route(a, b, PEDESTRIAN_RADIUS_M + 0.06)
        if path is None or len(path) < 2:
            continue
        loop = path + path[-2:0:-1]
        shift = int(rng.integers(len(loop)))
        agent = pedestrian(ctx, aid, "visiting", loop[shift:] + loop[:shift], speed)
        if ctx.accept(agent):
            return agent
    return None


def b_overtaking(ctx, aid, speed):
    """Comes from behind the drone and cuts into its route ahead.

    The benchmark reports this as a failure case it cannot handle with a
    forward camera (pedestrians approaching from behind, p. 12). The walker
    starts in the half-plane behind the start (relative to the first leg of
    the route), is routed round static bodies to a point ahead on the route,
    walks faster than the drone's 1.2 m/s per axis, and returns the same way.
    """
    rng = ctx.rng
    ahead, _ = polyline_point(ctx.route, min(1.0, 1.0 / max(path_length(ctx.route), 1e-6)))
    d = np.asarray(ahead) - ctx.start
    d = d / max(np.linalg.norm(d), 1e-9)
    need = PEDESTRIAN_RADIUS_M + 0.12
    idx = np.flatnonzero(ctx.walk.cell_clear >= need)
    rel = ctx.walk.cells[idx] - ctx.start
    dist = np.linalg.norm(rel, axis=1)
    behind = (rel @ d < -0.4) & (dist >= 1.4) & (dist <= 4.5)
    if ctx.design.placement == "ordered":
        # Offset to one side of the drone's first leg. The walker's whole point
        # is to come from behind and cut in ahead, so its path runs along the
        # start, and in an open plaza A* takes it straight over the start --
        # where the 0.68 m mover keep-out rejects it every time. In the four
        # cluttered worlds the route has to detour and happens to clear it.
        # Starting beside the line is also how a person actually overtakes.
        side = np.array([-d[1], d[0]])
        behind &= np.abs(rel @ side) >= 0.9
    pool = idx[behind]
    if pool.size == 0:
        return None
    for i in rng.permutation(pool)[:60]:
        b = tuple(map(float, ctx.walk.cells[i]))
        q, _ = polyline_point(ctx.route, float(rng.uniform(0.35, 0.7)))
        path = ctx.walk.route(b, tuple(map(float, q)), PEDESTRIAN_RADIUS_M + 0.06)
        if path is None or len(path) < 2:
            continue
        loop = path + path[-2:0:-1]
        agent = pedestrian(ctx, aid, "overtaking", loop, speed)
        if ctx.accept(agent):
            return agent
    return None


# ---------------------------------------------------------------------------
# v3.2 behaviours: a walker who stops, a walker who turns, a van in a bay
# ---------------------------------------------------------------------------
def meeting_pairs(episodes, point) -> int:
    """How many of the seed's pairs a point is a hazard for (R3).

    "Hazard" is the D-25 band: far enough off the centreline that the walker is
    never standing on the route, close enough that the drone meets it.
    """
    low, high = MEET_RANGE_M
    return sum(1 for e in episodes
               if low <= distance_to_polyline(point, e.route) <= high)


def polyline_distances(points: np.ndarray, route) -> np.ndarray:
    """Distance from every point to a polyline. Vectorised ``distance_to_polyline``."""
    best = np.full(len(points), np.inf)
    for a, b in zip(route[:-1], route[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        along = b - a
        length2 = float(along @ along)
        if length2 <= 1e-18:
            best = np.minimum(best, np.linalg.norm(points - a, axis=1))
            continue
        u = np.clip(((points - a) @ along) / length2, 0.0, 1.0)
        foot = a + u[:, None] * along
        best = np.minimum(best, np.linalg.norm(points - foot, axis=1))
    return best


def hazard_points(ctx, need: float, n: int = 90,
                  clear_of_movers: bool = False) -> list[tuple[float, float]]:
    """Free cells a walker may pause or turn at, in random order.

    Sampling the hazard first and building the walk around it is what makes
    these behaviours placeable: picking a loop and hoping one of its corners
    lands in a 0.8 m-wide band beside three different routes almost never
    works. Done over the whole cell grid at once, because doing it cell by cell
    costs ten polyline distances per cell and dominated the generator.

    The screen is R3's band plus the D-25 route gap, and nothing else: R2 is
    timing only (D-31), and R6 and R7 hold the walker to the pairs and to free
    passage exactly, over the whole window, rather than by proxy.
    """
    idx = np.flatnonzero(ctx.walk.cell_clear >= need)
    if idx.size == 0:
        return []
    cells = ctx.walk.cells[idx]
    low, high = MEET_RANGE_M
    # Narrowed to where R3 and R7 can both hold -- see WALK_ROUTE_GAP_M.
    low = max(low, WALK_ROUTE_GAP_M)
    met = np.zeros(len(cells), int)
    keep = np.ones(len(cells), bool)
    for e in ctx.episodes:
        d = polyline_distances(cells, e.route)
        met += ((d >= low) & (d <= high)).astype(int)
        keep &= d >= WALK_ROUTE_GAP_M
    if clear_of_movers:
        # A walker that stands still has no timing left to save it: for the
        # seconds it is stopped it is a fixed body, so anyone whose path runs
        # through that spot will reach it sooner or later. The point is
        # therefore screened against every seated mover's whole path, not
        # against where it happens to be at some sampled instant (R5, D-27).
        for mover in ctx.agents:
            closed = list(mover.waypoints) + [mover.waypoints[0]]
            d = polyline_distances(cells, closed)
            if mover.kind == "pedestrian":
                keep &= d >= WALKER_GAP_M
            else:
                keep &= d >= (mover.bounding_radius + PEDESTRIAN_RADIUS_M
                              + AGENT_AGENT_GAP_M)
    ok = np.flatnonzero((met >= MEET_MIN_PAIRS) & keep)
    if ok.size == 0:
        return []
    picked = ctx.rng.permutation(ok)[:n]
    return [tuple(map(float, cells[i])) for i in picked]


def schedule_from_anchors(ctx, anchors, speeds, pauses, radius):
    """Route a closed walk through ``anchors`` and spread the schedule onto it.

    The brief's "3 to 5 waypoints" are these anchors: one speed per anchor-to-
    anchor leg, and a pause at the anchors named in ``pauses``. A straight leg
    between two anchors walks through walls in the Office, so each leg is routed
    the way every other walker's is, and every sub-segment of a leg inherits
    that leg's speed. The number of anchors is therefore still readable off the
    result, as the number of runs of equal speed (D-23).

    Returns ``(waypoints, segment_speeds, dwells)`` or ``None``.
    """
    waypoints: list[tuple[float, float]] = []
    segment_speeds: list[float] = []
    at: list[int] = []
    for i, (a, b) in enumerate(zip(anchors, anchors[1:] + anchors[:1])):
        leg = ctx.walk.route(a, b, radius)
        if leg is None or len(leg) < 2:
            return None
        at.append(len(waypoints))
        waypoints.extend(tuple(map(float, p)) for p in leg[:-1])
        segment_speeds.extend([speeds[i]] * (len(leg) - 1))
    if len(waypoints) < 3 or len(waypoints) != len(segment_speeds):
        return None
    # Duplicate vertices would make a zero-length segment, which is a divide by
    # zero in the schedule and a rejected leg in would_accept.
    closed = waypoints + waypoints[:1]
    if min(math.dist(p, q) for p, q in zip(closed[:-1], closed[1:])) < 0.05:
        return None
    dwells = [0.0] * len(waypoints)
    for i, hold in pauses.items():
        dwells[at[i]] = hold
    return waypoints, segment_speeds, dwells, at


def clears_mover_paths(ctx, xy, radius: float) -> bool:
    """Is a point clear of every seated mover's whole path? R5 in space alone.

    Stronger than R5 needs, because R5 compares positions at the same instant.
    Used while drawing, where it is far cheaper to keep a new walker's loop out
    of the existing traffic than to redraw its phase until the two happen to
    miss each other.
    """
    here = np.asarray([xy], float)
    for mover in ctx.agents:
        closed = list(mover.waypoints) + [mover.waypoints[0]]
        gap = float(polyline_distances(here, closed)[0])
        if mover.kind == "pedestrian":
            if gap < WALKER_GAP_M:
                return False
        elif gap < mover.bounding_radius + radius + AGENT_AGENT_GAP_M:
            return False
    return True


#: R3's band, raised to where a walker can satisfy R7 at the same time (D-28).
#: R3 asks for 0.6-1.5 m from a route centreline; a 0.30 m walker inflated by
#: the D-15 route clearance reaches 0.70 m, so anything inside 0.70 m covers
#: route points by construction. The band is therefore narrowed, never widened:
#: every point in it still satisfies R3 as written.
WALK_ROUTE_GAP_M = ROUTE_CLEARANCE_M + PEDESTRIAN_RADIUS_M


def path_clears_routes(ctx, waypoints, gap: float) -> bool:
    """Does a closed walk keep ``gap`` from every pair's route centreline?

    This is how a v3.2 walker satisfies R7 exactly rather than on average: if
    no point of the walk ever comes within the inflated footprint's reach of a
    route, no route point is covered for any time at all.

    Both directions are measured. Checking only the walk's vertices against the
    route would miss a long leg sliding past a route corner.
    """
    closed = list(waypoints) + [waypoints[0]]
    mine = np.asarray(closed, float)
    for e in ctx.episodes:
        theirs = np.asarray(e.route, float)
        if float(polyline_distances(mine, e.route).min()) < gap:
            return False
        if float(polyline_distances(theirs, closed).min()) < gap:
            return False
    return True


def point_clears_endpoints(ctx, xy, radius: float) -> bool:
    """R6 for one point: outside every pair's start and goal keep-out."""
    for e in ctx.episodes:
        if math.dist(xy, e.start) < START_AGENT_GAP_M + radius:
            return False
        if math.dist(xy, e.goal) < GOAL_AGENT_GAP_M + radius:
            return False
    return True


def path_clears_endpoints(ctx, waypoints, radius: float) -> bool:
    """R6 for a whole walk, measured against the path rather than its samples.

    A walker only ever occupies its own closed path, so the distance from each
    pair's start and goal to that path is the exact test; checking sampled
    positions, as ``would_accept`` does, can only be looser. Screening here is
    what makes these walkers placeable at all: R3 pulls them onto the route
    corridors, and the twenty start and goal points sit on those same routes.
    """
    if not ctx.episodes:
        return True
    closed = list(waypoints) + [waypoints[0]]
    starts = np.asarray([e.start for e in ctx.episodes], float)
    goals = np.asarray([e.goal for e in ctx.episodes], float)
    return (float(polyline_distances(starts, closed).min()) >= START_AGENT_GAP_M + radius
            and float(polyline_distances(goals, closed).min()) >= GOAL_AGENT_GAP_M + radius)


def turn_angle(waypoints, k: int) -> float:
    """Heading change at waypoint ``k`` of a closed walk, in radians."""
    n = len(waypoints)
    a, b, c = waypoints[(k - 1) % n], waypoints[k], waypoints[(k + 1) % n]
    into = math.atan2(b[1] - a[1], b[0] - a[0])
    away = math.atan2(c[1] - b[1], c[0] - b[0])
    return abs((away - into + math.pi) % (2.0 * math.pi) - math.pi)


def schedule_speeds(rng, n: int) -> list[float]:
    """``n`` segment speeds in the walking range, one slow and one brisk (R1)."""
    lo, hi = WALK_SPEED_RANGE
    speeds = [float(rng.uniform(lo, hi)) for _ in range(n)]
    slow = int(rng.integers(n))
    fast = int(rng.integers(n))
    while fast == slow:
        fast = int(rng.integers(n))
    speeds[slow] = float(rng.uniform(lo, SLOW_SEGMENT_MAX))
    speeds[fast] = float(rng.uniform(FAST_SEGMENT_MIN, hi))
    return speeds


def walker_look(rng) -> dict:
    return {"shirt": pick(rng, SHIRTS), "pants": pick(rng, PANTS),
            "shoes": pick(rng, SHOES), "skin": pick(rng, SKIN)}


def b_stop_and_turn(ctx, aid, speed):
    """One walker carrying both hazards: it stops, then turns on the spot.

    The Office only. At 108 m² with four v3.1 walkers it is at walker capacity:
    two separate new walkers fail in three of the eight seeds tried, and at
    seed 1 every rejection was R5. A pause whose outgoing heading is 90-180°
    from the incoming one is both R2's stop and R4's turn at the same point,
    which covers gap G2 with one body instead of two (D-30).

    ``schedule_state`` already holds the incoming heading through a pause and
    switches at the end of it, so this needs no new motion -- only the angle
    check after routing.
    """
    return b_stop_and_go(ctx, aid, speed, turning=True)


def b_stop_and_go(ctx, aid, speed, turning: bool = False):
    """A short circuit walked at changing speed, with one or two stops (D-23).

    The stop is the point of it: the benchmark names a pedestrian who halts in
    front of the drone as a failure case, and a walker holding one speed for
    ever can never produce one.

    With ``turning`` the walker leaves its first pause on a heading 90-180° from
    the one it arrived on, and takes only that one pause: the Office's combined
    walker (D-30).
    """
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.15
    radius = PEDESTRIAN_RADIUS_M + 0.06
    # Two passes. The first keeps the pause out of every existing mover's path,
    # which is what a walker standing still really needs. A world as tight as
    # the Office can leave no such cell at all, so the second pass drops that
    # screen and leans on redrawing the phase instead. If neither seats a
    # required walker, place_v32_agents raises (R8).
    for strict in (True, False):
        spots = hazard_points(ctx, need, n=40, clear_of_movers=strict)
        for stop in spots:
            for _ in range(6):
                count = int(rng.integers(3, 6))          # 3 to 5 anchors
                anchors = [stop]
                for _ in range(count - 1):
                    for _try in range(40):
                        q = np.asarray(stop, float) + rng.uniform(-3.0, 3.0, 2)
                        if (ctx.design.inside(q, 0.5)
                                and ctx.walk.clearance(q)[0] >= need
                                and point_clears_endpoints(ctx, q, PEDESTRIAN_RADIUS_M)
                                and (not strict
                                     or clears_mover_paths(ctx, q, PEDESTRIAN_RADIUS_M))):
                            anchors.append((float(q[0]), float(q[1])))
                            break
                if len(anchors) != count:
                    continue
                agent = _try_stop_and_go(ctx, aid, anchors, count, radius,
                                         turning)
                if agent is not None:
                    return agent
    return None


def _try_stop_and_go(ctx, aid, anchors, count, radius, turning: bool = False):
    """One stop_and_go geometry: route it once, then search its timing.

    Routing is by far the expensive part, so the speeds, the pause lengths and
    the phase are all redrawn against one routed path. In a world as tight as
    the Office that is the difference between placing this walker and not: the
    geometry is fine and only the timing has to miss four other walkers.
    """
    rng = ctx.rng
    made = schedule_from_anchors(ctx, anchors, [1.0] * count, {}, radius)
    if made is None:
        return None
    waypoints, _speeds, _dwells, at = made
    if not 5.0 <= loop_lengths(waypoints)[1] <= 40.0:
        return None
    if not path_clears_endpoints(ctx, waypoints, PEDESTRIAN_RADIUS_M):
        return None
    if turning:
        # The pause must also be the turn: the heading it leaves on is 90-180°
        # from the one it arrived on, measured on the routed path (D-30).
        low, high = TURN_RANGE_RAD
        if not low <= turn_angle(waypoints, at[0]) <= high:
            return None
    spare = [] if turning else [k for k in range(1, count)
                                if meeting_pairs(ctx.episodes,
                                                 anchors[k]) >= MEET_MIN_PAIRS]
    for attempt in range(48):
        legs = schedule_speeds(rng, count)
        # Spread the per-leg speeds back over the routed sub-segments.
        segment_speeds = []
        for i in range(count):
            upto = at[i + 1] if i + 1 < count else len(waypoints)
            segment_speeds.extend([legs[i]] * (upto - at[i]))
        # Later attempts prefer the short end of R2's range: a 1.5 s pause is
        # far easier to fit between four roaming walkers than a 4.0 s one, and
        # both are inside the rule.
        ceiling = DWELL_RANGE[1] if attempt < 16 else 2.5
        dwells = [0.0] * len(waypoints)
        # dwell_s[0] is the pause on returning to anchor 0, the hazard this
        # walk was built around. A second is allowed at another anchor that
        # also meets R3 and R2 -- never more, so R2's cap of two always holds.
        dwells[at[0]] = float(rng.uniform(DWELL_RANGE[0], ceiling))
        if spare and rng.random() < 0.5:
            dwells[at[int(rng.choice(spare))]] = float(
                rng.uniform(DWELL_RANGE[0], ceiling))
        agent = Agent(aid, "pedestrian",
                      "stop_and_turn" if turning else "stop_and_go", waypoints,
                      max(segment_speeds),
                      radius=PEDESTRIAN_RADIUS_M, top=PEDESTRIAN_TOP_M,
                      motion="schedule", speeds=segment_speeds, dwells=dwells,
                      phase=float(rng.uniform(0.0, 20.0)), look=walker_look(rng))
        if ctx.accept(agent):
            return agent
    return None


def b_sudden_turn(ctx, aid, speed):
    """A walker who changes heading by 90-180 degrees in one step (D-21).

    The corner is left sharp, which is the deliberate exception to D-17. In the
    four benchmark worlds walker loops were never rounded anyway -- D-17's arcs
    are applied to carts and to the unregistered worlds' movers -- so what is
    new here is that the angle is *forced* into the 90-180 degree band at a
    point the drone actually reaches, instead of being whatever the draw gave.
    """
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.15
    radius = PEDESTRIAN_RADIUS_M + 0.06
    low, high = TURN_RANGE_RAD
    # Two passes, as stop_and_go does. Keeping the turn and its two legs out of
    # the existing walkers' paths is what places this walker in a crowded
    # world: redrawing the phase cannot save a loop that crosses another
    # walker's loop, because sooner or later the two are there together.
    for strict in (True, False):
        for turn in hazard_points(ctx, need, n=40, clear_of_movers=strict):
            agent = _try_sudden_turn(ctx, aid, turn, need, radius, low, high,
                                     strict)
            if agent is not None:
                return agent
    return None


def _try_sudden_turn(ctx, aid, turn, need, radius, low, high, strict):
    """Draw a turn through ``turn`` and look for a timing that fits."""
    rng = ctx.rng
    for _ in range(8):
        heading = float(rng.uniform(0.0, 2.0 * math.pi))
        change = float(rng.uniform(low, high)) * float(pick(rng, (-1.0, 1.0)))
        into = np.array([math.cos(heading), math.sin(heading)])
        away = np.array([math.cos(heading + change), math.sin(heading + change)])
        a = np.asarray(turn, float) - into * float(rng.uniform(1.2, 3.0))
        b = np.asarray(turn, float) + away * float(rng.uniform(1.2, 3.0))
        if not (ctx.design.inside(a, 0.5) and ctx.design.inside(b, 0.5)):
            continue
        if min(ctx.walk.clearance(a)[0], ctx.walk.clearance(b)[0]) < need:
            continue
        if not (point_clears_endpoints(ctx, a, PEDESTRIAN_RADIUS_M)
                and point_clears_endpoints(ctx, b, PEDESTRIAN_RADIUS_M)):
            continue
        if strict and not (clears_mover_paths(ctx, a, PEDESTRIAN_RADIUS_M)
                           and clears_mover_paths(ctx, b, PEDESTRIAN_RADIUS_M)):
            continue
        anchors = [(float(a[0]), float(a[1])), turn, (float(b[0]), float(b[1]))]
        made = schedule_from_anchors(ctx, anchors, [1.0] * 3, {}, radius)
        if made is None:
            continue
        waypoints = made[0]
        # Routing the legs can soften the corner it was drawn for, so the angle
        # is measured on the path that will actually be walked. The turn
        # waypoint is anchor 1, and A* leaves anchors in place.
        try:
            k = waypoints.index(turn)
        except ValueError:
            continue
        if not low <= turn_angle(waypoints, k) <= high:
            continue
        if not path_clears_endpoints(ctx, waypoints, PEDESTRIAN_RADIUS_M):
            continue
        at = made[3]
        for _ in range(32):
            # Speed may change after the turn, so this is a schedule too, with
            # no pause: the hazard is the heading, not a stop.
            legs = [float(rng.uniform(*WALK_SPEED_RANGE)) for _ in range(3)]
            segment_speeds = []
            for i in range(3):
                upto = at[i + 1] if i + 1 < 3 else len(waypoints)
                segment_speeds.extend([legs[i]] * (upto - at[i]))
            agent = Agent(aid, "pedestrian", "sudden_turn", waypoints,
                          max(segment_speeds),
                          radius=PEDESTRIAN_RADIUS_M, top=PEDESTRIAN_TOP_M,
                          motion="schedule", speeds=segment_speeds,
                          dwells=[0.0] * len(waypoints),
                          phase=float(rng.uniform(0.0, 20.0)),
                          look=walker_look(rng))
            if ctx.accept(agent):
                return agent
    return None


def b_stroller(ctx, aid, speed):
    """A wandering walker drawn the v3.2 way: the fallback for an optional slot.

    ``b_crossing`` and ``b_wandering`` anchor on pair 0's route, because when
    they were written pair 0 was the only pair with keep-outs. Under the
    widened R6 they are refused far more often than they are placed. This is
    the same walker -- one constant speed, Webots' own pedestrian controller,
    recorded as ``wandering`` because that is what it is -- drawn with every
    pair's keep-out applied while the anchors are chosen (D-29).
    """
    rng = ctx.rng
    need = PEDESTRIAN_RADIUS_M + 0.15
    for strict in (True, False):
        for _ in range(30):
            anchors: list[tuple[float, float]] = []
            for _ in range(int(rng.integers(3, 6))):
                for _try in range(60):
                    q = ctx.walk.sample_free(rng, need)
                    if q is None:
                        continue
                    if not (ctx.design.inside(q, 0.5)
                            and point_clears_endpoints(ctx, q, PEDESTRIAN_RADIUS_M)):
                        continue
                    if strict and not clears_mover_paths(ctx, q, PEDESTRIAN_RADIUS_M):
                        continue
                    anchors.append((float(q[0]), float(q[1])))
                    break
            if len(anchors) < 3:
                continue
            loop = routed_loop(ctx, anchors)
            if loop is None or len(loop) < 3:
                continue
            if not 6.0 <= loop_lengths(loop)[1] <= 45.0:
                continue
            if not path_clears_endpoints(ctx, loop, PEDESTRIAN_RADIUS_M):
                continue
            for _ in range(12):
                shift = int(rng.integers(len(loop)))
                agent = pedestrian(ctx, aid, "wandering",
                                   loop[shift:] + loop[:shift], speed)
                if ctx.accept(agent):
                    return agent
    return None


def b_bay_vehicle(ctx, aid, speed):
    """A van reversing out of an empty bay and driving back in (D-26).

    A shuttle, so it keeps one heading and never needs a turning circle: it
    backs out towards the aisle, waits, and drives forward into the bay again.
    """
    rng = ctx.rng
    bays = ctx.design.free_bays(ctx.space.colliders)
    if not bays:
        return None
    for idx in rng.permutation(len(bays)):
        x, sign, parked_y = bays[int(idx)]
        for _ in range(24):
            # A little freedom across the bay and in how deep it sits: the
            # neighbouring vans are parked with a yaw jitter, so a bay is not
            # always square, and one free bay per seed is common.
            here = x + float(rng.uniform(-0.25, 0.25))
            deep = parked_y - sign * float(rng.uniform(0.0, 0.3))
            span = float(rng.uniform(1.5, 3.5))
            agent = Agent(aid, "van", "bay_vehicle",
                          [(here, deep), (here, deep - sign * span)],
                          float(min(speed, 1.4)), shape="box", size_xy=VAN_SIZE,
                          yaw=float(sign * math.pi / 2), top=VAN_TOP,
                          origin_offset=VAN_BODY_OFFSET, motion="shuttle",
                          accel=float(rng.uniform(0.5, 0.9)),
                          dwell=float(rng.uniform(*DWELL_RANGE)),
                          phase=float(rng.uniform(0.0, 20.0)),
                          look={"colour": pick(rng, VAN_COLOURS)})
            if ctx.accept(agent):
                return agent
    return None


# ---------------------------------------------------------------------------
# R7: free passage
# ---------------------------------------------------------------------------
def route_points(route) -> np.ndarray:
    """A route's centreline sampled every ``ROUTE_SAMPLE_M``."""
    pts = [np.asarray(route[0], float)]
    for a, b in zip(route[:-1], route[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        length = float(np.linalg.norm(b - a))
        steps = max(1, int(math.ceil(length / ROUTE_SAMPLE_M)))
        for k in range(1, steps + 1):
            pts.append(a + (b - a) * (k / steps))
    return np.asarray(pts, float)


def blocked_grid(agents, pts: np.ndarray) -> np.ndarray:
    """``(time, route point)`` mask: is the point inside an inflated footprint?"""
    times = np.arange(0.0, COVER_HORIZON_S + 1e-9, COVER_DT_S)
    blocked = np.zeros((len(times), len(pts)), bool)
    for agent in agents:
        track = positions(agent, times)
        if agent.shape == "cylinder":
            gap = np.linalg.norm(track[:, None, :] - pts[None, :, :], axis=2) - agent.radius
        else:
            centres = np.repeat(track, len(pts), axis=0)
            points = np.tile(pts, (len(times), 1))
            gap = box_gap(agent.size_xy, agent.yaw, centres,
                          points).reshape(len(times), len(pts))
        blocked |= gap < ROUTE_CLEARANCE_M
    return blocked


def block_profile(blocked: np.ndarray) -> np.ndarray:
    """Longest unbroken blockage per route point, in seconds.

    R7 is measured without breaks, not as a sum over the horizon, because the
    drone passes any one route point once. Adding up a walker who crosses at
    t = 2 s and crosses back a lap later says the point was blocked for 2.8 s
    when the drone was never delayed at all; an unbroken run is the time it
    would actually have to wait, or plan around (D-28).

    Neither reading is a property these worlds have with the v3.1 movers alone:
    the committed hard tier already reaches 12.9 s / 15.6 s / 9.5 s / 30.1 s in
    total, and 4.3 s / 3.4 s / 4.1 s / 30.1 s unbroken. Those movers are frozen,
    so R7a holds the new movers to 4.0 s and R7b forbids making any existing
    blockage longer.
    """
    if blocked.size == 0:
        return np.zeros(0)
    best = np.zeros(blocked.shape[1], int)
    run = np.zeros(blocked.shape[1], int)
    for row in blocked:
        run = np.where(row, run + 1, 0)
        best = np.maximum(best, run)
    return best * COVER_DT_S


def route_profile(agents, pts: np.ndarray) -> np.ndarray:
    return block_profile(blocked_grid(agents, pts))


def worst_coverage(episodes, agents) -> float:
    """R7a: the longest unbroken blockage of any route point, over every pair."""
    worst = 0.0
    for episode in episodes:
        profile = route_profile(agents, route_points(episode.route))
        if profile.size:
            worst = max(worst, float(profile.max()))
    return worst


def no_worsening(episodes, old: list[Agent], new: list[Agent]) -> bool:
    """R7b: the new movers never lengthen a blockage past 4.0 s or past what
    the v3.1 movers already made of that same route point."""
    for episode in episodes:
        pts = route_points(episode.route)
        was = route_profile(old, pts)
        now = route_profile(old + new, pts)
        if not bool((now <= np.maximum(COVER_MAX_S, was) + 1e-9).all()):
            return False
    return True


def permanent_patch(agent: Agent) -> Collider | None:
    """The floor a mover never leaves, or None.

    Only a shuttle can have one, because only a shuttle travels less than its
    own length: the Car Park van covers 5.4 m with a 6.6 m body, so a strip of
    the aisle is never clear. The patch is the footprint eroded by the travel
    in each of the body's own axes, which is exact for a body that translates
    on a fixed heading. A looping walker or cart returns to its waypoints by
    moving far further than its own size, so its intersection over time is
    empty (D-28, R7c).
    """
    if agent.shape != "box" or agent.motion != "shuttle":
        return None
    a = np.asarray(agent.waypoints[0], float)
    b = np.asarray(agent.waypoints[-1], float)
    travel = b - a
    along = np.array([math.cos(agent.yaw), math.sin(agent.yaw)])
    across = np.array([-math.sin(agent.yaw), math.cos(agent.yaw)])
    rx = agent.size_xy[0] / 2.0 - abs(float(travel @ along)) / 2.0
    ry = agent.size_xy[1] / 2.0 - abs(float(travel @ across)) / 2.0
    if rx <= 1e-6 or ry <= 1e-6:
        return None
    centre = a + travel / 2.0
    return Collider(f"{agent.id}_patch", "mover_patch", "", "box",
                    (float(centre[0]), float(centre[1])),
                    size_xy=(2.0 * rx, 2.0 * ry), yaw=float(agent.yaw),
                    top=agent.top)


#: D-33. Half a cell of the 0.05 m raster, added on a second planning attempt.
#: A* clears 0.40 m at cell centres; ``simplify`` then straightens the route and
#: can shave a patch corner by a fraction of a millimetre, which the strict
#: measurement rejects. Car Park seed 1218 missed by 0.2 mm at (7.84, -1.29) and
#: clears comfortably when planned 0.025 m wider.
R7C_RETRY_CLEARANCE_M = ROUTE_CLEARANCE_M + 0.025


def solvable_with_patches(design, colliders, episodes, agents) -> tuple[bool, list]:
    """R7c: every pair still has a 0.40 m-clear route once the floor a mover
    never leaves is treated as an obstacle.

    Returns ``(ok, rows)``, one row per pair: ``(id, reference_m, route_m,
    over_limit)``. ``route_m`` is None only when both planning attempts fail.
    A route longer than D-14's 18 m is flagged, never rejected.
    """
    patches = [p for p in (permanent_patch(a) for a in agents) if p is not None]
    if not patches:
        return True, [(e.id, path_length(e.route), path_length(e.route), False)
                      for e in episodes]
    blocked = Space(design, list(colliders) + patches, step=0.05)
    rows = []
    ok = True
    for e in episodes:
        route = None
        for margin in (ROUTE_CLEARANCE_M, R7C_RETRY_CLEARANCE_M):
            made = blocked.route(tuple(e.start), tuple(e.goal), margin)
            if made is not None and blocked.route_clearance(made) >= ROUTE_CLEARANCE_M - 1e-6:
                route = made
                break
        if route is None:
            rows.append((e.id, path_length(e.route), None, False))
            ok = False
            continue
        length = path_length(route)
        rows.append((e.id, path_length(e.route), length, length > MAX_ROUTE_M))
    return ok, rows


def r7c_blocked_pairs(design, colliders, episodes, agents) -> list[int]:
    """Which pairs have no 0.40 m route once ``agents``' patches are obstacles."""
    ok, rows = solvable_with_patches(design, colliders, episodes, agents)
    return [] if ok else [row[0] for row in rows if row[2] is None]


def b_lane(ctx, aid, speed, kind):
    rng = ctx.rng
    lanes = ctx.design.lane_candidates(rng, ctx.space.colliders)
    order = rng.permutation(len(lanes)) if lanes else []
    size, top = {"cart": (CART_SIZE, CART_TOP),
                 "van": (VAN_SIZE, VAN_TOP),
                 # A midi bus, close to the 9.73 m BusSimple in R2025a. Drawn
                 # as our own Solid rather than that mesh, so its section at
                 # 1.14 m is exactly the box the reference casts against.
                 "bus": (BUS_SIZE, BUS_TOP)}[kind]
    for idx in order:
        a, b, yaw = lanes[int(idx)]
        a, b = np.asarray(a, float), np.asarray(b, float)
        total = float(np.linalg.norm(b - a))
        along = (b - a) / total
        for _ in range(12):
            length = min(float(rng.uniform(4.0, 8.0)), total - 0.5)
            if length < 2.5:
                break
            s0 = float(rng.uniform(0.0, total - length))
            p, q = a + along * s0, a + along * (s0 + length)
            look = {"colour": pick(rng, VAN_COLOURS)} if kind == "van" else {}
            if kind in ("van", "bus"):
                # D-17: a vehicle shuttles. It drives A -> B, waits, then
                # reverses B -> A on a fixed heading, so it never needs a
                # turning circle and never teleports back to its start.
                # Only the Sprinter is a Webots PROTO whose origin is offset
                # from its body; the bus is drawn by us and so is centred.
                agent = Agent(aid, kind, "road_vehicle",
                              [tuple(map(float, p)), tuple(map(float, q))],
                              float(min(speed, 2.5)), shape="box", size_xy=size,
                              yaw=float(yaw), top=top,
                              # The van is the Sprinter PROTO, whose body sits
                              # 1.69 m ahead of its origin; the bus is drawn by
                              # us and is centred on its footprint.
                              origin_offset=(VAN_BODY_OFFSET if kind == "van" else 0.0),
                              motion="shuttle", accel=float(rng.uniform(0.6, 1.0)),
                              dwell=float(rng.uniform(3.0, 5.0)),
                              phase=float(rng.uniform(0.0, 20.0)), look=look)
            else:
                # A pushed cart stays a constant-speed loop, with its corners
                # rounded so it does not pivot on the spot.
                loop = model_round(with_phase(rng, p, q), LOOP_CORNER_M, ctx.walk, 0.3)
                agent = Agent(aid, kind, "lane", loop, float(speed), shape="box",
                              size_xy=size, yaw=float(yaw), top=top, look=look)
            if ctx.accept(agent):
                return agent
    return None


def b_shopper(ctx, aid, speed):
    """A shopper moving aisle to aisle: a routed loop between two zones.

    Slower than a corridor walker and routed round the shelving, so the drone
    meets people emerging from aisle mouths rather than crossing open floor.
    """
    agent = b_visiting(ctx, aid, speed)
    if agent is not None:
        agent.behaviour = "shopper"
        agent.waypoints = model_round(agent.waypoints, LOOP_CORNER_M, ctx.walk,
                                      PEDESTRIAN_RADIUS_M + 0.06)
        return agent
    return b_wandering(ctx, aid, speed)


def b_street_walker(ctx, aid, speed):
    """A plaza walker. Rounded corners, so the heading never snaps."""
    agent = b_wandering(ctx, aid, speed) or b_crossing(ctx, aid, speed)
    if agent is not None:
        agent.behaviour = "street_walker"
        agent.waypoints = model_round(
            agent.waypoints, LOOP_CORNER_M, ctx.walk, PEDESTRIAN_RADIUS_M + 0.06)
    return agent


def b_group(ctx, aid, speed):
    """One member of a group walking side by side (F5).

    The first member lays down a loop; later members take the same loop offset
    laterally by 0.7 m, keeping the same speed so the group stays together and
    the envelopes never touch. Offsetting a shared path is what keeps them in
    step: two independent loops at the same speed would drift apart.
    """
    gid = getattr(ctx.spec, "group", None) or "a"
    siblings = [a for a in ctx.agents
                if a.behaviour == "group" and a.look.get("group") == gid]
    if siblings:
        # Follow this group's own leader, offset sideways 0.7 m per rank, so
        # the envelopes never touch and the members stay in step. Matching on
        # the group id is what makes two groups of two instead of one of three
        # and a straggler.
        leader = siblings[0]
        rank = len(siblings)
        if rank <= 2:                       # groups of at most three
            shifted = offset_loop(leader.waypoints, 0.7 * rank)
            if shifted is not None:
                agent = pedestrian(ctx, aid, "group", shifted, leader.speed)
                agent.look["group"] = gid
                if ctx.accept(agent):
                    return agent
        return None
    # This walker is the group's leader: route a circuit with room beside it.
    rng = ctx.rng
    for _ in range(40):
        points = local_circuit_points(ctx, rng, GROUP_ROUTE_M, span=5.5)
        if points is None:
            continue
        loop = routed_loop(ctx, points, GROUP_ROUTE_M)
        if loop is None or len(loop) < 3:
            continue
        loop = model_round(loop, LOOP_CORNER_M, ctx.walk, GROUP_ROUTE_M - 0.1)
        if len(loop) < 3:
            continue
        shift = int(rng.integers(len(loop)))
        agent = pedestrian(ctx, aid, "group", loop[shift:] + loop[:shift], speed)
        agent.look["group"] = gid
        if not ctx.accept(agent):
            continue
        # Keep it only if a companion 0.7 m to the side also fits.
        companion = offset_loop(agent.waypoints, 0.7)
        if companion is not None:
            trial = pedestrian(ctx, f"{aid}_mate", "group", companion, agent.speed)
            if ctx.would_accept(trial):
                return agent
        ctx.drop(agent)
    return None


#: The cage is 0.72 x 0.82 m, so its half-diagonal is 0.55 m. Its pusher's loop
#: has to be routed for that, not for a 0.30 m walker, or the cage cannot follow
#: where the person can go.
CAGE_ROUTE_M = 0.70
#: A supermarket roll cage, and how far ahead of its pusher it runs (F5).
CAGE_FOOTPRINT = (0.72, 0.82)
CAGE_LEAD_M = 0.8
#: Corner radius for a cage-and-pusher loop; see the note in b_staff_with_cage.
CAGE_CORNER_M = 1.0
#: A group walks two or three abreast at 0.7 m spacing, so a leader's loop
#: needs room for the offset copies beside it. Demanding that of the leader,
#: rather than hoping the follower fits, is what gives Street two groups of two.
GROUP_ROUTE_M = 1.10


def local_circuit_points(ctx, rng, need: float, span: float, tries: int = 40):
    """Three free points close together, away from the start and the goal.

    A circuit through three points drawn from the whole arena spans it, and a
    mover's loop has to stay 0.68 m from every start and 0.38 m from every
    goal for the whole 40 s window. Measured in the Supermarket: 108 of 118
    hall-spanning circuits were rejected on exactly that. Keeping the points
    inside ``span`` of each other, and away from pair 0, makes the loop local
    -- which is also what staff and shoppers really do: they work a zone.
    """
    for _ in range(tries):
        anchor = ctx.walk.sample_free(rng, need)
        if anchor is None:
            return None
        anchor = np.asarray(anchor, float)
        if (math.dist(anchor, ctx.start) < 2.0
                or math.dist(anchor, ctx.goal) < 1.6):
            continue
        points = []
        for _ in range(14):
            q = anchor + rng.uniform(-span, span, 2)
            if not ctx.design.inside(q, need + 0.2):
                continue
            if float(ctx.walk.clearance(q)[0]) < need:
                continue
            if math.dist(q, ctx.start) < 1.4 or math.dist(q, ctx.goal) < 1.2:
                continue
            if all(math.dist(q, p) >= 2.2 for p in points):
                points.append(tuple(map(float, q)))
            if len(points) == 3:
                return points
    return None


def b_staff_with_cage(ctx, aid, speed):
    """The staff member who pushes a roll cage. The cage is a separate body.

    Routed wide enough for the cage, because the cage shares these waypoints.
    A loop that only a person fits through would put the cage through a shelf.
    """
    rng = ctx.rng
    # Prefer a circuit the world itself names -- in a supermarket, a rectangle
    # around one gondola run. Falling back to sampled points keeps the
    # behaviour usable in a world that names none.
    candidates = list(ctx.design.cage_loops(rng, ctx.space.colliders,
                                            CAGE_ROUTE_M + 0.1))
    for attempt in range(40):
        if candidates and attempt < 2 * len(candidates):
            points = candidates[attempt % len(candidates)]
            if any(ctx.walk.clearance(q)[0] < CAGE_ROUTE_M for q in points):
                continue
        else:
            points = local_circuit_points(ctx, rng, CAGE_ROUTE_M, span=4.5)
            if points is None:
                continue
        loop = routed_loop(ctx, points, CAGE_ROUTE_M)
        if loop is None or len(loop) < 3:
            continue
        # Wider corners than a free walker uses. The cage leads by 0.8 m of
        # arc, and on a 0.5 m-radius corner the straight-line distance over
        # 0.8 m of arc is only 2*0.5*sin(0.8) = 0.717 m -- so the cage closed to
        # 0.007 m of its pusher and failed the 0.05 m separation rule every
        # time. At 1.0 m the chord is 0.779 m and the gap is 0.069 m. A person
        # pushing a loaded cage does take corners wide.
        loop = model_round(loop, CAGE_CORNER_M, ctx.walk, CAGE_ROUTE_M - 0.06)
        perimeter = sum(math.dist(a, b) for a, b in zip(loop, loop[1:] + loop[:1]))
        if not 6.0 <= perimeter <= 30.0:
            continue
        shift = int(rng.integers(len(loop)))
        agent = pedestrian(ctx, aid, "staff_with_cage",
                           loop[shift:] + loop[:shift], speed)
        if not ctx.accept(agent):
            continue
        # Keep this loop only if the cage that follows it also fits.
        if ctx.would_accept(trial_cage(agent)):
            return agent
        ctx.drop(agent)
    return None


def trial_cage(pusher: Agent, aid: str = "cage_trial") -> Agent:
    """The cage a pusher would carry, so the pusher can check it in advance."""
    return Agent(aid, "cage", "staff_with_cage", list(pusher.waypoints),
                 pusher.speed, shape="box", size_xy=CAGE_FOOTPRINT,
                 yaw=0.0, top=1.7, lead=CAGE_LEAD_M, look={"pusher": pusher.id})


def b_cage(ctx, aid, speed):
    """A roll cage, 0.8 m ahead of its pusher on the pusher's own loop.

    It shares the walker's waypoints and leads by arc length, so the pair stays
    coupled with one path between them. Being 1.6-1.8 m tall it is a proper
    collider, unlike a shopping trolley, whose 1.0 m top falls in the blind
    band and is why trolleys are decor outside reach only.
    """
    pushers = [a for a in ctx.agents if a.behaviour == "staff_with_cage"
               and not any(c.look.get("pusher") == a.id for c in ctx.agents)]
    if not pushers:
        return None
    pusher = pushers[-1]
    agent = Agent(aid, "cage", "staff_with_cage", list(pusher.waypoints),
                  pusher.speed, shape="box", size_xy=CAGE_FOOTPRINT,
                  yaw=0.0, top=float(ctx.rng.uniform(1.6, 1.8)),
                  lead=CAGE_LEAD_M, look={"pusher": pusher.id})
    if ctx.accept(agent):
        return agent
    return None


def b_scooter(ctx, aid, speed):
    """A scooter rider on a rounded loop, corners at least 1.5 m (F5)."""
    rng = ctx.rng
    need = 0.6
    for _ in range(60):
        anchor, _ = polyline_point(ctx.route, float(rng.uniform(0.2, 0.8)))
        points = []
        for _ in range(4):
            q = anchor + rng.uniform(-6.0, 6.0, 2)
            if ctx.design.inside(q, 1.2) and ctx.walk.clearance(q)[0] >= need:
                points.append(tuple(map(float, q)))
        if len(points) < 3:
            continue
        # Reject on the straight-line circuit before paying for A*. Routing
        # four points costs four A* runs, and the profile had b_scooter
        # spending 4.9 s of the 7.0 s in place_agents on loops it then threw
        # away for being the wrong length. A routed loop is never shorter than
        # the straight one, so this cannot discard a candidate that would pass.
        straight = sum(math.dist(a, b)
                       for a, b in zip(points, points[1:] + points[:1]))
        if not 8.0 <= straight <= 60.0:
            continue
        loop = routed_loop(ctx, points)
        if loop is None or len(loop) < 3:
            continue
        rounded = round_corners(loop, 1.5)
        perimeter = sum(math.dist(a, b)
                        for a, b in zip(rounded, rounded[1:] + rounded[:1]))
        if not 12.0 <= perimeter <= 60.0:
            continue
        agent = Agent(aid, "scooter", "scooter", rounded, float(speed), shape="box",
                      size_xy=(0.62, 1.5), yaw=0.0, top=1.9)
        if ctx.accept(agent):
            return agent
    return None


def offset_loop(waypoints, offset: float):
    """A closed loop shifted sideways by ``offset`` metres.

    Each point moves along the outward normal of its own corner, so the shape
    is kept and the two paths stay a constant distance apart.
    """
    points = np.asarray(waypoints, float)
    n = len(points)
    if n < 3:
        return None
    out = []
    for i in range(n):
        before = points[(i - 1) % n]
        after = points[(i + 1) % n]
        along = after - before
        length = float(np.linalg.norm(along))
        if length < 1e-9:
            return None
        normal = np.array([-along[1], along[0]]) / length
        out.append(tuple(points[i] + normal * offset))
    return out


#: Seating order for the ``ordered`` strategy, most constrained first. A body
#: that has almost no freedom has to choose before the ones that can fit
#: anywhere, or it finds the room already taken:
#:
#:   0  vehicles        a 9.7 m bus needs a whole lane
#:   1  staff_with_cage its loop must be wide enough for the cage that follows
#:   2  cage            copies that loop, so the pusher must exist first
#:   3  scooter         a long rounded loop with 1.5 m corners
#:   4  overtaking      needs free floor *behind* the drone's start
#:   5  groups          need room for two or three abreast
#:   6  free walkers    fit in whatever is left
_SEAT_ORDER = {"road_vehicle": 0, "lane": 0, "staff_with_cage": 1, "cage": 2,
               "scooter": 3, "overtaking": 4, "group": 5}
#: Fresh-sample retries per mover before the layout is abandoned. Each
#: behaviour already samples internally; this restarts it with new draws, which
#: is what rescues a mover that was simply unlucky.
SEAT_RETRIES = 20
#: Fresh draws per v3.2 mover. Lower than ``SEAT_RETRIES`` because each v3.2
#: behaviour already searches a list of hazard points internally.
V32_SEAT_RETRIES = 10
#: Whether the stream-4 pass runs. On since the spec became 3.2 and the worlds
#: were regenerated in the same commit; it was off while the machinery was
#: landing, because turning it on changes the hard tier of every world and the
#: committed manifests were still the 3.1 spec. The static and dynamic tiers are
#: unaffected either way.
V32_MOVERS = True


def _place_ordered(ctx: Ctx, specs, ids) -> list[Agent] | None:
    """Seat movers most-constrained-first, retrying each before giving up.

    Only the worlds that declare ``placement = "ordered"`` use this. The four
    benchmark worlds keep the original single-pass order so their generated
    files stay byte-identical, which ``tests/test_benchworlds.py`` checks.

    The returned list is in **spec** order, not seating order, so the
    ``dynamic`` tier stays a prefix of ``hard`` and dropping the extras can
    never break what remains.
    """
    order = sorted(range(len(specs)),
                   key=lambda i: (_SEAT_ORDER.get(specs[i].behaviour, 6), i))
    placed: dict[int, Agent] = {}
    for i in order:
        spec = specs[i]
        key = "overtaking" if spec.behaviour == "overtaking" else spec.kind
        agent = None
        for _ in range(SEAT_RETRIES):
            speed = float(ctx.rng.uniform(*SPEEDS[key]))
            ctx.spec = spec
            if spec.behaviour in ("lane", "road_vehicle"):
                agent = b_lane(ctx, ids[i], speed, spec.kind)
            else:
                agent = BEHAVIOURS[spec.behaviour](ctx, ids[i], speed)
            if agent is not None:
                break
        if agent is None:
            return None
        placed[i] = agent
    return [placed[i] for i in range(len(specs))]


BEHAVIOURS = {"crossing": b_crossing, "emerging": b_emerging,
              "wandering": b_wandering, "sweep": b_sweep, "visiting": b_visiting,
              "overtaking": b_overtaking, "shopper": b_shopper,
              "street_walker": b_street_walker, "group": b_group,
              "staff_with_cage": b_staff_with_cage, "cage": b_cage,
              "scooter": b_scooter,
              # v3.2, placed by the stream-4 pass only.
              "stop_and_go": b_stop_and_go, "sudden_turn": b_sudden_turn,
              "bay_vehicle": b_bay_vehicle, "stroller": b_stroller,
              "stop_and_turn": b_stop_and_turn}
#: The v3.2 behaviours, which only ``place_v32_agents`` may seat.
V32_BEHAVIOURS = ("stop_and_go", "sudden_turn", "bay_vehicle")

SPEEDS = {"pedestrian": (0.5, 1.5),       # the benchmark's sampled range (p. 8)
          "overtaking": (1.3, 1.8),       # faster than the drone's 1.2 m/s per axis
          "cart": (0.5, 1.0), "van": (0.8, 1.4),
          # F5's table. Shoppers are slower than corridor walkers; vehicles and
          # scooters stay at or under 3.0 m/s so a 1.2 m/s drone can still react
          # inside the 5 m the LiDAR sees.
          "shopper": (0.4, 1.0), "staff_with_cage": (0.6, 1.0),
          "cage": (0.6, 1.0), "street_walker": (0.6, 1.6),
          "group": (0.8, 1.2), "bus": (1.5, 2.5), "scooter": (1.5, 3.0)}


#: R8. The walkers Raina's review asks for. Each is planned first in its slot
#: and only falls back if it cannot be seated (D-34); the guarantee that it is
#: never a fallback lives in ``scripts/sweep_v32.py``, which fails any benchmark
#: seed whose required slot fell back or stayed empty. Every manifest records
#: what each slot actually got.
V32_REQUIRED = ("stop_and_go", "sudden_turn", "stop_and_turn")
#: Every v3.2 slot tries its planned mover first, then these, in order (D-29,
#: D-34). A second cart needs a free lane and the bay van a free bay, and
#: neither is guaranteed by every seed. A required walker falls back to another
#: walker that still carries part of the hazard: a seed that cannot hold a
#: stop_and_turn keeps the stop if it can hold a stop_and_go, which is better
#: than a stroller that carries neither. If nothing seats, the slot stays empty
#: and is recorded as empty -- the generator never raises, because a world that
#: always generates with its gaps written down needs nothing from the trainer.
V32_FALLBACKS = {
    ("lane", "cart"): (("lane", "cart"), ("stroller", "pedestrian"),
                       ("sudden_turn", "pedestrian"),
                       ("stop_and_go", "pedestrian")),
    ("bay_vehicle", "van"): (("bay_vehicle", "van"), ("lane", "van"),
                             ("stroller", "pedestrian"),
                             ("sudden_turn", "pedestrian"),
                             ("stop_and_go", "pedestrian")),
    ("stop_and_turn", "pedestrian"): (("stop_and_turn", "pedestrian"),
                                      ("stop_and_go", "pedestrian"),
                                      ("sudden_turn", "pedestrian"),
                                      ("stroller", "pedestrian")),
    ("stop_and_go", "pedestrian"): (("stop_and_go", "pedestrian"),
                                    ("sudden_turn", "pedestrian"),
                                    ("stroller", "pedestrian")),
    ("sudden_turn", "pedestrian"): (("sudden_turn", "pedestrian"),
                                    ("stop_and_go", "pedestrian"),
                                    ("stroller", "pedestrian")),
}


def place_v32_agents(ctx: Ctx, specs, existing: list[Agent]) -> list[Agent]:
    """Seat the v3.2 movers from stream 4, after the ten pairs exist (D-22).

    This pass may reject or redraw a **new** mover. It never redraws a layout,
    never changes a pair and never touches an existing mover, which is what
    keeps every v3.1 manifest field bit-identical.

    R7 is measured over the movers this pass adds, not over the whole tier.
    The whole-tier reading cannot be met and never could: measured on the
    committed v3.1 worlds, one route point is already covered for 12.9 s
    (Open Hall), 15.6 s (Factory), 9.5 s (Office) and 30.1 s (Car Park), the
    last because a 6.6 m van shuttles over a span shorter than its own body and
    so never clears the point. Those movers are frozen, so holding the tier to
    4.0 s would mean editing them. The threshold itself is unchanged (D-28).

    Returns ``(seated, slots)``. Every slot is recorded -- the mover planned for
    it and the one that actually took it, or ``None`` if the slot stayed empty
    -- and the record goes into the hard-tier manifest, so a thinner rush hour
    can never be read as a full one (D-34).
    """
    prefix = {"pedestrian": "ped", "cart": "cart", "van": "van"}
    counts: dict[str, int] = {}
    for agent in existing:
        counts[agent.kind] = counts.get(agent.kind, 0) + 1
    seated: list[Agent] = []
    slots: list[dict] = []
    for spec in specs:
        chain = V32_FALLBACKS.get((spec.behaviour, spec.kind),
                                  ((spec.behaviour, spec.kind),))
        chosen = None
        for behaviour, kind in chain:
            number = counts.get(kind, 0) + 1
            aid = f"{prefix[kind]}_{number}"
            for _ in range(V32_SEAT_RETRIES):
                ctx.spec = spec
                key = kind if behaviour in ("lane", "bay_vehicle") else "pedestrian"
                speed = float(ctx.rng.uniform(*SPEEDS[key]))
                if behaviour == "lane":
                    candidate = b_lane(ctx, aid, speed, kind)
                else:
                    candidate = BEHAVIOURS[behaviour](ctx, aid, speed)
                if candidate is None:
                    continue
                # R7a: the new movers alone leave 4.0 s of free passage.
                # R7b: and they never lengthen a blockage the v3.1 movers
                # already made of that same route point.
                if not (worst_coverage(ctx.episodes, seated + [candidate]) <= COVER_MAX_S
                        and no_worsening(ctx.episodes, existing, seated + [candidate])):
                    ctx.drop(candidate)
                    continue
                # R7c, as a no-worsening rule (D-33). Only a mover with a
                # permanent patch can take a route away, and only a shuttle
                # that travels less than its own body has one, so nothing is
                # re-planned for a walker.
                if permanent_patch(candidate) is not None:
                    before = set(r7c_blocked_pairs(ctx.design, ctx.space.colliders,
                                                   ctx.episodes, existing + seated))
                    after = set(r7c_blocked_pairs(ctx.design, ctx.space.colliders,
                                                  ctx.episodes,
                                                  existing + seated + [candidate]))
                    if after - before:
                        ctx.drop(candidate)
                        continue
                chosen = candidate
                break
            if chosen is not None:
                counts[kind] = number
                seated.append(chosen)
                break
        slots.append({"planned": f"{spec.behaviour}/{spec.kind}",
                      "seated": (f"{chosen.behaviour}/{chosen.kind}"
                                 if chosen is not None else None),
                      "id": chosen.id if chosen is not None else None})
    return seated, slots


def place_agents(ctx: Ctx, specs) -> list[Agent] | None:
    """Place every agent, or return None if one cannot be placed.

    Vehicles are placed first because they are the least flexible (a 6.6 m van
    in a 4 m lane); pedestrians are then drawn around them. The returned list
    is in ``specs`` order, so the ``dynamic`` tier is always a prefix of the
    ``hard`` tier and removing the extras can never create a conflict.
    """
    prefix = {"pedestrian": "ped", "cart": "cart", "van": "van",
              "bus": "bus", "cage": "cage", "scooter": "scooter"}
    counts: dict[str, int] = {}
    ids = []
    for spec in specs:
        counts[spec.kind] = counts.get(spec.kind, 0) + 1
        ids.append(f"{prefix[spec.kind]}_{counts[spec.kind]}")

    # Placement order, least flexible first, and dependents last:
    #   0 vehicles      a 6.6 m van in a 6 m aisle has almost no freedom
    #   1 scooters      a long rounded loop needs room before people fill it
    #   2 people        drawn around whatever is already there
    #   3 cages         copy a pusher's loop, so the pusher must exist first
    if ctx.design.placement == "ordered":
        return _place_ordered(ctx, specs, ids)

    rank = {"van": 0, "bus": 0, "cart": 0, "scooter": 1, "pedestrian": 2, "cage": 3}
    order = sorted(range(len(specs)), key=lambda i: (rank[specs[i].kind], i))

    behaviours = BEHAVIOURS
    placed: dict[int, Agent] = {}
    for i in order:
        spec = specs[i]
        key = "overtaking" if spec.behaviour == "overtaking" else spec.kind
        speed = float(ctx.rng.uniform(*SPEEDS[key]))
        if spec.behaviour in ("lane", "road_vehicle"):
            agent = b_lane(ctx, ids[i], speed, spec.kind)
        else:
            agent = behaviours[spec.behaviour](ctx, ids[i], speed)
        if agent is None:
            return None
        placed[i] = agent
    return [placed[i] for i in range(len(specs))]


# ---------------------------------------------------------------------------
# start/goal pairs
# ---------------------------------------------------------------------------
@dataclass
class Episode:
    """One start/goal task inside a seed's layout.

    ``route`` is the **reference route** (D-15): A* for a 0.40 m disc on the
    fine grid, so its centreline is at least 0.40 m from every static body.
    That is what ``route_waypoints`` publishes and what the 18 m cap (D-14)
    applies to. The drone itself only needs ``PLAN_RADIUS_M``; the wider
    reference route is the guarantee that a comfortable path exists, not a
    limit on how the drone may fly.
    """
    id: int
    start: np.ndarray
    goal: np.ndarray
    route: list
    zones: tuple[str, str]
    clearance: float = 0.0

    def record(self, space: "Space") -> dict:
        straight = math.dist(self.start, self.goal)
        length = float(path_length(self.route))
        return {
            "id": self.id,
            "start_xy": [round(float(v), 4) for v in self.start],
            "goal_xy": [round(float(v), 4) for v in self.goal],
            "route_waypoints": [[round(x, 4), round(y, 4)] for x, y in self.route],
            "astar_length_m": round(length, 3),
            # D-14: what average speed the route demands of a 30 s episode.
            "required_speed_mps": round(length / EPISODE_SECONDS, 3),
            # D-15: measured, not assumed.
            "route_clearance_m": round(float(self.clearance), 3),
            "route_disc_radius_m": ROUTE_CLEARANCE_M,
            "straight_line_m": round(straight, 3),
            "tortuosity": round(length / straight, 3) if straight > 0 else None,
            "straight_line_blocked": bool(
                space.segment_clearance(self.start, self.goal) < DRONE_RADIUS_M),
            "zones": list(self.zones),
        }


def free_component(space: Space, radius: float, seed_xy) -> np.ndarray:
    """Boolean grid of the free region reachable from ``seed_xy``.

    A start or goal in a sealed pocket is unusable even though it is clear and
    far enough away, so every pair is required to sit in the one region that
    pair 0 lives in (§7.3).
    """
    clear = space.cell_clear.reshape(len(space.grid.ys), len(space.grid.xs))
    free = clear >= radius
    ix = int(np.clip(np.searchsorted(space.grid.xs, seed_xy[0]) - 0, 0, free.shape[1] - 1))
    iy = int(np.clip(np.searchsorted(space.grid.ys, seed_xy[1]) - 0, 0, free.shape[0] - 1))
    if not free[iy, ix]:          # snap to the nearest free cell
        candidates = np.argwhere(free)
        if candidates.size == 0:
            return free
        distances = np.hypot(candidates[:, 0] - iy, candidates[:, 1] - ix)
        iy, ix = candidates[int(np.argmin(distances))]
    reached = np.zeros_like(free)
    stack = [(int(iy), int(ix))]
    reached[iy, ix] = True
    while stack:
        y, x = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ny, nx = y + dy, x + dx
            if (0 <= ny < free.shape[0] and 0 <= nx < free.shape[1]
                    and free[ny, nx] and not reached[ny, nx]):
                reached[ny, nx] = True
                stack.append((ny, nx))
    return reached


def mover_gap_grid(space: Space, agents: list[Agent], times) -> np.ndarray:
    """Per-cell smallest distance to any mover's surface over the window.

    Pairs 1-9 are drawn after the movers are placed (§7.2), so what they need
    is one number per cell: how close any mover ever gets to it between t = 0
    and the end of the check window.
    """
    gaps = np.full(len(space.cells), np.inf)
    if not agents:
        return gaps
    for agent in agents:
        track = positions(agent, times)
        for centre in track:
            if agent.shape == "cylinder":
                gap = np.linalg.norm(space.cells - centre, axis=1) - agent.radius
            else:
                gap = box_gap(agent.size_xy, agent.yaw,
                              np.broadcast_to(centre, space.cells.shape), space.cells)
            np.minimum(gaps, gap, out=gaps)
    return gaps


def reference_route(fine: Space, start, goal) -> tuple[list, float] | None:
    """The D-15 route for a pair, or None if no 0.40 m-clear route exists.

    Planned for a 0.40 m disc on the 0.05 m grid and simplified with the same
    margin, so shortcutting cannot quietly cut the clearance. Khaled's ruling:
    the 0.40 m is measured from the centreline and the drone's own 0.22 m disc
    is **not** added, so a 1.0 m doorway needs 0.80 m and the Office passes.
    """
    route = fine.route(start, goal, ROUTE_CLEARANCE_M)
    if route is None:
        return None
    clearance = fine.route_clearance(route)
    if clearance < ROUTE_CLEARANCE_M - 1e-6:
        return None
    if path_length(route) > MAX_ROUTE_M:
        return None
    return route, clearance


def sample_pairs(design: Design, space: Space, walk: Space, fine: Space,
                 agents: list[Agent], first: Episode, rng) -> list[Episode] | None:
    """Pair 0 plus nine more, every rule in §7.3 enforced on each.

    Returns ``None`` if the layout cannot supply ten pairs, which asks the
    caller for a different layout rather than shipping a short list.
    """
    if not agents:
        raise ValueError("pairs must be sampled after the movers are placed (§7.2)")
    times = check_times()
    gaps = mover_gap_grid(walk, agents, times)
    reachable = free_component(space, PLAN_RADIUS_M, first.start).reshape(-1)
    usable = (walk.cell_clear >= START_GOAL_CLEARANCE_M) & reachable
    # The mover-gap grid is sampled at cell centres on a 0.1 m raster and the
    # chosen point is then jittered by up to 0.03 m, so a cell that looks
    # exactly on the limit can be about 0.07 m inside it. Without this margin
    # the guarantee held only on average: a Room goal came out 0.3692 m from a
    # walker against a 0.38 m rule.
    starts = np.flatnonzero(usable & (gaps >= START_AGENT_GAP_M + SAMPLE_MARGIN_M))
    goals = np.flatnonzero(usable & (gaps >= GOAL_AGENT_GAP_M + SAMPLE_MARGIN_M))
    if starts.size == 0 or goals.size == 0:
        return None

    episodes = [first]
    # The spread rule is a preference, not a hard requirement. A tight world
    # like the Office has far less free floor than the Car Park, and insisting
    # on 1.5 m between every pair there would reject the layout -- which would
    # move pair 0 and break compatibility with the preview worlds. So relax the
    # spacing in steps and only give up if even loose spacing cannot find ten.
    for spread in (PAIR_SPREAD_M, 1.0, 0.6):
        for _ in range(3000):
            if len(episodes) >= PAIRS_PER_SEED:
                break
            s = walk.cells[int(rng.choice(starts))] + rng.uniform(-0.03, 0.03, 2)
            g = walk.cells[int(rng.choice(goals))] + rng.uniform(-0.03, 0.03, 2)
            distance = math.dist(s, g)
            if not design.min_start_goal_m <= distance <= design.max_start_goal_m:
                continue
            if not design.zones_ok(s, g):
                continue
            if any(math.dist(s, e.start) < spread for e in episodes):
                continue
            if any(math.dist(g, e.goal) < spread for e in episodes):
                continue
            # The jitter can push a point a few centimetres into a tighter spot.
            if min(float(walk.clearance(s)[0]), float(walk.clearance(g)[0])) \
                    < START_GOAL_CLEARANCE_M:
                continue
            made = reference_route(fine, s, g)
            if made is None:
                continue
            route, clearance = made
            episodes.append(Episode(len(episodes), np.asarray(s, float),
                                    np.asarray(g, float), route,
                                    (design.zone(s), design.zone(g)), clearance))
        if len(episodes) >= PAIRS_PER_SEED:
            return episodes
    return None


# ---------------------------------------------------------------------------
# one world
# ---------------------------------------------------------------------------
@dataclass
class World:
    design: Design
    seed: int
    layout_attempt: int
    colliders: list[Collider]
    decor: list[Decor]
    blockers: list[Collider]
    start: np.ndarray
    goal: np.ndarray
    route: list
    agents: list[Agent]
    space: Space
    episodes: list[Episode] = field(default_factory=list)
    fine: Space | None = None
    #: How many movers came from streams 2 and 3, i.e. everything v3.1 had.
    #: The v3.2 movers are the tail after it, so the identity test can compare
    #: the head against the committed manifests.
    n_v31: int = 0
    #: R7c, one row per pair: ``(id, reference_m, route_m, over_limit)``.
    detours: list = field(default_factory=list)
    #: One entry per v3.2 slot: what was planned, what took it, or None (D-34).
    v32_slots: list = field(default_factory=list)
    #: Pairs with no 0.40 m route once the *frozen* v3.1 movers' patches are
    #: obstacles. Nothing here can unblock them, so they are recorded (D-33).
    r7c_v31_blocked_pairs: list = field(default_factory=list)

    def agents_for(self, tier: str) -> list[Agent]:
        n = len(self.design.dynamic)
        return {"static": [], "dynamic": self.agents[:n], "hard": self.agents}[tier]

    @property
    def v31_agents(self) -> list[Agent]:
        return self.agents[:self.n_v31]

    @property
    def v32_agents(self) -> list[Agent]:
        return self.agents[self.n_v31:]


def sample_start_goal(design: Design, space: Space, walk: Space, fine: Space, rng):
    """Pair 0: the same rules as every other pair, including D-14 and D-15."""
    idx = np.flatnonzero(walk.cell_clear >= START_GOAL_CLEARANCE_M)
    for _ in range(800):
        s = walk.cells[int(rng.choice(idx))]
        g = walk.cells[int(rng.choice(idx))]
        d = math.dist(s, g)
        if not design.min_start_goal_m <= d <= design.max_start_goal_m:
            continue
        if not design.zones_ok(s, g):
            continue
        made = reference_route(fine, s, g)
        if made is None:
            continue
        route, clearance = made
        return np.asarray(s, float), np.asarray(g, float), route, clearance
    return None


def generate(key: str, seed: int) -> World:
    design = DESIGNS[key]
    for layout_attempt in range(20):
        rng = np.random.default_rng([design.index, seed, 0, layout_attempt])
        colliders, decor, blockers = design.layout(rng)
        space = Space(design, colliders)
        walk = Space(design, colliders + blockers)
        # One fine raster per layout: the D-15 reference routes are planned on
        # it, and audit() reuses it for the exact feasibility check.
        fine = Space(design, colliders, step=0.05)
        rng_sg = np.random.default_rng([design.index, seed, 1, layout_attempt])
        rng_ag = np.random.default_rng([design.index, seed, 2, layout_attempt])
        # A separate stream for pairs 1-9, drawn only after the movers exist.
        # Keeping it separate is what makes pair 0 and every mover bit-identical
        # to the preview worlds: nothing new is pulled from the old streams.
        rng_pairs = np.random.default_rng([design.index, seed, 3, layout_attempt])
        for _ in range(12):
            pair = sample_start_goal(design, space, walk, fine, rng_sg)
            if pair is None:
                break
            start, goal, route, clearance = pair
            ctx = Ctx(design, rng_ag, space, walk, start, goal, route)
            agents = place_agents(ctx, design.dynamic + design.extras)
            if agents is None:
                continue
            first = Episode(0, start, goal, route,
                            (design.zone(start), design.zone(goal)), clearance)
            episodes = sample_pairs(design, space, walk, fine, agents, first, rng_pairs)
            if episodes is None:
                continue          # this layout cannot hold ten spread-out tasks
            # v3.2: a fourth stream, drawn only once the ten pairs exist, so a
            # walker who stops or turns can be put where the drone will meet it
            # (R3) and held to every pair's keep-outs (R6). Nothing above this
            # line reads it, which is what keeps v3.1 bit-identical (D-22).
            v32: list[Agent] = []
            slots: list = []
            detours: list = []
            blocked_v31: list[int] = []
            if V32_MOVERS and design.extras_v32:
                rng_v32 = np.random.default_rng([design.index, seed, 4, layout_attempt])
                ctx_v32 = Ctx(design, rng_v32, space, walk, start, goal, route,
                              agents=list(agents), times=ctx.times,
                              tracks=dict(ctx.tracks), episodes=episodes)
                v32, slots = place_v32_agents(ctx_v32, design.extras_v32, agents)
                # R7c is a no-worsening rule (D-33): a pair the frozen v3.1
                # movers already block is recorded, not treated as a failure,
                # because nothing here can unblock it. The new movers are held
                # to it per candidate, inside the pass.
                blocked_v31 = r7c_blocked_pairs(design, colliders, episodes, agents)
                _ok, detours = solvable_with_patches(design, colliders, episodes,
                                                     agents + v32)
            return World(design, seed, layout_attempt, colliders, decor, blockers,
                         start, goal, route, agents + v32, space, episodes, fine,
                         n_v31=len(agents), detours=detours, v32_slots=slots,
                         r7c_v31_blocked_pairs=blocked_v31)
    raise RuntimeError(f"{key} seed {seed}: no valid world after 20 layouts")


# ---------------------------------------------------------------------------
# checks and manifest
# ---------------------------------------------------------------------------
def audit(world: World) -> dict:
    """The facts every manifest records, and every rule re-checked from scratch."""
    d, space = world.design, world.space
    problems = []
    for c in world.colliders:
        if c.top < COLLIDER_MIN_TOP_M:
            problems.append(f"{c.id}: collider top {c.top} m is below {COLLIDER_MIN_TOP_M} m")
        # D-16: a collider thinner than 0.10 m at the scan plane can fall
        # between two of the 720 beams at range and be invisible to the drone.
        narrowest = (2.0 * c.radius if c.shape == "cylinder" else min(c.size_xy))
        if narrowest < MIN_COLLIDER_WIDTH_M - 1e-9:
            problems.append(f"{c.id}: {narrowest:.3f} m across at the scan plane is "
                            f"below the {MIN_COLLIDER_WIDTH_M} m thin-object limit")
    for item in world.decor:
        reason = band_violation(item.top, item.bottom)
        if reason:
            problems.append(f"{item.id}: {reason}")
    structural = {"wall", "door"}
    for i, a in enumerate(world.colliders):
        if wall_gap(d, a) < -1e-6:
            problems.append(f"{a.id}: outside the arena")
        for b in world.colliders[i + 1:]:
            if a.kind in structural and b.kind in structural:
                continue            # partitions are meant to meet
            if footprint_gap(a, b) <= 0.0:
                problems.append(f"{a.id} overlaps {b.id}")
    start_clear = float(space.clearance(world.start)[0])
    goal_clear = float(space.clearance(world.goal)[0])
    if min(start_clear, goal_clear) < START_GOAL_CLEARANCE_M - 1e-6:
        problems.append("start or goal too close to a static body")
    fine = Space(d, world.colliders, step=0.05)
    exact = astar(fine.grid, world.start, world.goal, DRONE_RADIUS_M)
    if exact is None:
        problems.append("no A* path for the drone's 0.18 m disc")
    straight = math.dist(world.start, world.goal)
    astar_len = path_length(exact) if exact else math.inf
    agents = []
    for a in world.agents:
        t0 = np.asarray(a.waypoints[0])
        hidden = (not space.visible(world.start, t0)) or math.dist(world.start, t0) > LIDAR_RANGE_M
        near_route = min(distance_to_polyline(loop_position(a.waypoints, 1.0, u * a.perimeter),
                                              world.route)
                         for u in np.linspace(0.0, 1.0, 60))
        agents.append({"id": a.id, "hidden_from_start_at_t0": bool(hidden),
                       "closest_approach_to_route_m": round(near_route, 3)})
    return {
        "problems": problems,
        "start_static_clearance_m": round(start_clear, 3),
        "goal_static_clearance_m": round(goal_clear, 3),
        "straight_line_m": round(straight, 3),
        "astar_length_m": round(astar_len, 3) if exact else None,
        "tortuosity": round(astar_len / straight, 3) if exact else None,
        "straight_line_blocked": bool(space.segment_clearance(world.start, world.goal)
                                      < DRONE_RADIUS_M),
        "goal_visible_from_start": bool(space.visible(world.start, world.goal)
                                        and straight <= LIDAR_RANGE_M),
        "agents": agents,
    }


def canonical(obj) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


# ---------------------------------------------------------------------------
# frozen seed lists
# ---------------------------------------------------------------------------
#: Which seeds belong to which split, for every world (§7.7). Test seeds are
#: never trained on; 30 test seeds x 10 pairs = 300 episodes per world and
#: tier, the benchmark's episode count.
SPLITS = {"train": (1000, 2000), "validation": (2000, 2050), "test": (3000, 3030)}
SEEDS_PATH = MANIFEST_DIR / "seeds.json"


def seed_lists() -> dict:
    """The frozen split definition, with a hash over the seeds themselves."""
    worlds = {}
    for key in sorted(DESIGNS):
        worlds[key] = {name: list(range(low, high))
                       for name, (low, high) in SPLITS.items()}
    body = {
        "schema": "dns-bench-seeds-v1",
        "note": ("Frozen seed lists. A seed fixes one layout; each layout carries "
                 f"{PAIRS_PER_SEED} start/goal pairs. Test seeds are never used for "
                 "training. 30 test seeds x 10 pairs = 300 episodes per world and tier."),
        "pairs_per_seed": PAIRS_PER_SEED,
        "ranges": {name: {"first": low, "last": high - 1, "count": high - low}
                   for name, (low, high) in SPLITS.items()},
        "worlds": worlds,
    }
    body["sha256"] = hashlib.sha256(canonical(body["worlds"]).encode()).hexdigest()
    return body


def write_seeds(path: Path = SEEDS_PATH) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(seed_lists(), indent=1, sort_keys=True) + "\n",
                    encoding="utf8")
    return path


def seeds(world: str, split: str) -> list[int]:
    """Seeds of one split for one world (Spencer's API, §15.1)."""
    if world not in DESIGNS:
        raise KeyError(f"{world!r} is not one of {sorted(DESIGNS)}")
    if split not in SPLITS:
        raise KeyError(f"{split!r} is not one of {sorted(SPLITS)}")
    low, high = SPLITS[split]
    return list(range(low, high))


def stem(world: World, tier: str) -> str:
    return f"BENCH3_{world.design.title}_{tier}_s{world.seed:03d}"


def manifest(world: World, tier: str, facts: dict,
             url_form: str = DEFAULT_URL_FORM) -> dict:
    d = world.design
    name = stem(world, tier)
    body = {
        "schema": SCHEMA,
        # D-19: this PR freezes the world spec. Any later change is 3.2 or
        # later, with a changelog, and every method must be re-run.
        "spec_version": "3.2",
        "rules": {"max_route_m": MAX_ROUTE_M,
                  "route_clearance_m": ROUTE_CLEARANCE_M,
                  "min_collider_width_m": MIN_COLLIDER_WIDTH_M,
                  "episode_seconds": EPISODE_SECONDS},
        "status": ("preview: generated and statically checked by tests/test_benchworlds.py; "
                   "not yet opened in Webots"),
        "world": d.key, "title": d.title, "tier": tier, "seed": world.seed,
        "layout_attempt": world.layout_attempt,
        "benchmark_scene": d.paper_scene,
        "frame": "DNS: +x forward, +y right, metres. Webots: y = -y_dns, yaw = -yaw_dns.",
        "webots": {"release": WEBOTS_RELEASE, "assets_verified_against_commit": WEBOTS_COMMIT,
                   "world_file": f"worlds/{name}.wbt", "asset_url_form": url_form,
                   "asset_url_base": RAW_BASE if url_form == "raw" else "webots://",
                   "first_open_needs_internet": url_form == "raw"},
        "arena": {"low_xy": list(d.low), "high_xy": list(d.high), "wall_height_m": d.wall_height},
        "drone": {"collision_radius_m": DRONE_RADIUS_M, "altitude_m": CRUISE_ALTITUDE_M,
                  "scan_plane_m": SCAN_PLANE_M, "lidar_range_m": LIDAR_RANGE_M, "fixed_yaw_rad": 0.0},
        "protocol": {"command_period_s": COMMAND_PERIOD_S, "horizon_steps": HORIZON_STEPS,
                     "goal_tolerance_m": GOAL_TOLERANCE_M,
                     "benchmark_goal_tolerance_m": BENCHMARK_GOAL_TOLERANCE_M,
                     "agent_check_window_s": CHECK_WINDOW_S,
                     "agent_time_origin": "simulation time 0"},
        "band_rule_m": {"collider_min_top": COLLIDER_MIN_TOP_M, "decor_max_top": DECOR_MAX_TOP_M,
                        "overhead_min_bottom": OVERHEAD_MIN_BOTTOM_M,
                        "lowest_airframe_point_at_tilt_limit": round(LOWEST_AIRFRAME_M, 3)},
        # Pair 0, kept at the top level so readers of the preview schema still
        # work. The full list is in "episodes".
        "start_xy": [round(float(v), 4) for v in world.start],
        "goal_xy": [round(float(v), 4) for v in world.goal],
        "route_waypoints": [[round(x, 4), round(y, 4)] for x, y in world.route],
        "pairs_per_seed": len(world.episodes),
        "episodes": [e.record(world.space) for e in world.episodes],
        "static_colliders": [c.record() for c in world.colliders],
        "decor": [x.record() for x in world.decor],
        "agents": [a.record() for a in world.agents_for(tier)],
        "checks": {k: v for k, v in facts.items() if k != "agents"}
        | {"agents": [a for a in facts["agents"]
                      if a["id"] in {x.id for x in world.agents_for(tier)}]},
    }
    if tier == "hard" and world.design.extras_v32:
        # What rush hour actually got, slot by slot, so a seed that fell back or
        # left a slot empty can never be read as a full one (D-34). And the
        # pairs the frozen v3.1 movers already block under R7c, which nothing
        # in this pass can unblock (D-33).
        body["v32_slots"] = world.v32_slots
        body["r7c_v31_blocked_pairs"] = list(world.r7c_v31_blocked_pairs)
    body["manifest_path"] = f"config/benchmark_v3/{name}.json"
    body["sha256"] = hashlib.sha256(canonical(body).encode()).hexdigest()
    return body


def write(world: World, tier: str, facts: dict | None = None,
          world_dir: Path = WORLD_DIR, manifest_dir: Path = MANIFEST_DIR,
          url_form: str = DEFAULT_URL_FORM, detailed_visual: bool = True,
          stem_suffix: str = "") -> tuple[Path, Path]:
    facts = facts or audit(world)
    if facts["problems"]:
        raise ValueError(f"{stem(world, tier)}: " + "; ".join(facts["problems"]))
    m = manifest(world, tier, facts, url_form)
    world_dir.mkdir(parents=True, exist_ok=True)
    manifest_dir.mkdir(parents=True, exist_ok=True)
    wpath = world_dir / f"{stem(world, tier)}{stem_suffix}.wbt"
    mpath = manifest_dir / f"{stem(world, tier)}{stem_suffix}.json"
    mpath.write_text(json.dumps(m, indent=1, sort_keys=True) + "\n", encoding="utf8")
    wpath.write_text(wbt.world_text(world, tier, m, url_form, detailed_visual),
                     encoding="utf8", newline="\n")
    return wpath, mpath


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m benchworlds", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("world", nargs="?", choices=sorted(DESIGNS))
    parser.add_argument("tier", nargs="?", choices=TIERS)
    parser.add_argument("seed", nargs="?", type=int, default=1)
    parser.add_argument("--all", action="store_true", help="every world and tier for --seeds")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1])
    parser.add_argument("--maps", action="store_true", help="also draw the top-down maps")
    parser.add_argument("--write-seeds", action="store_true",
                        help="write the frozen seed lists to "
                             "config/benchmark_v3/seeds.json and exit")
    parser.add_argument("--verify-assets", metavar="WEBOTS_SRC",
                        help="check the asset table against a Webots source checkout")
    parser.add_argument("--verify-assets-tag", nargs="?", const=WEBOTS_RELEASE,
                        metavar="TAG",
                        help=f"check the table against the Webots release tag checkout "
                             f"made by scripts/fetch_webots_protos.py "
                             f"(default {WEBOTS_RELEASE})")
    parser.add_argument("--url-form", choices=URL_FORMS, default=DEFAULT_URL_FORM,
                        help="how EXTERNPROTO names Webots assets: 'raw' absolute URLs "
                             "(works on a plain installation), or 'webots' webots:// paths "
                             "(needs a Webots source checkout)")
    args = parser.parse_args(argv)
    source = args.verify_assets
    if args.verify_assets_tag:
        if args.verify_assets_tag != WEBOTS_RELEASE:
            print(f"the asset table is pinned to {WEBOTS_RELEASE}, not "
                  f"{args.verify_assets_tag}. Change WEBOTS_RELEASE in "
                  f"benchworlds/assets.py to move it, then re-verify.")
            return 1
        source = tag_source_dir()
        if not Path(source).is_dir():
            print(f"{source} is missing. Run: python scripts/fetch_webots_protos.py")
            return 1
    if source:
        problems = verify_against_source(source)
        print("\n".join(problems)
              or f"asset table matches the Webots source at {source}")
        return 1 if problems else 0
    if args.write_seeds:
        path = write_seeds()
        body = seed_lists()
        print(f"{path.relative_to(PROJECT_ROOT)}  sha256 {body['sha256'][:16]}…")
        for name, span in body["ranges"].items():
            print(f"  {name:<11} {span['first']}-{span['last']} ({span['count']} seeds)")
        return 0
    jobs = []
    if args.all:
        jobs = [(k, s) for k in DESIGNS for s in args.seeds]
    elif args.world:
        jobs = [(args.world, args.seed)]
    else:
        parser.error("give a world, or --all")
    for key, seed in jobs:
        world = generate(key, seed)
        facts = audit(world)
        tiers = TIERS if (args.all or not args.tier) else (args.tier,)
        for tier in tiers:
            wpath, mpath = write(world, tier, facts, url_form=args.url_form)
            print(f"{wpath.relative_to(PROJECT_ROOT)}  "
                  f"(route {facts['astar_length_m']} m, {len(world.agents_for(tier))} agents)")
    if args.maps:
        from . import maps
        for path in maps.draw_all(sorted({k for k, _ in jobs}), args.seeds):
            print(path.relative_to(PROJECT_ROOT))
    return 0
