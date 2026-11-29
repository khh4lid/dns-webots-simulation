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
from .model import (BENCHMARK_GOAL_TOLERANCE_M, CHECK_WINDOW_S, COLLIDER_MIN_TOP_M,
                    COMMAND_PERIOD_S, CRUISE_ALTITUDE_M, DECOR_MAX_TOP_M, DRONE_RADIUS_M,
                    GOAL_TOLERANCE_M, HORIZON_STEPS, LIDAR_RANGE_M, LOWEST_AIRFRAME_M,
                    OVERHEAD_MIN_BOTTOM_M, SCAN_PLANE_M, Agent, Collider, Decor, band_violation,
                    check_times, loop_position, round_corners,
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
# static geometry
# ---------------------------------------------------------------------------
class Space:
    """Clearance raster and exact queries over one layout."""

    def __init__(self, design: Design, colliders: list[Collider], step: float = 0.1):
        self.design = design
        self.colliders = colliders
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
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / spacing)) + 1)
        return float(self.clearance(a + np.linspace(0, 1, n)[:, None] * (b - a)).min())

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
    """Track of one mover. Routed through ``Agent.position`` so a shuttling
    vehicle is sampled with its trapezoidal profile and not as a loop."""
    return np.array([agent.position(t) for t in times])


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
        track = positions(agent, self.times)
        if surface_gap_series(agent, track, self.start).min() < START_AGENT_GAP_M:
            return False
        if surface_gap_series(agent, track, self.goal).min() < GOAL_AGENT_GAP_M:
            return False
        for other in self.agents:
            if agent_gap_series(agent, track, other, self.tracks[other.id]).min() \
                    < AGENT_AGENT_GAP_M:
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
              "scooter": b_scooter}

SPEEDS = {"pedestrian": (0.5, 1.5),       # the benchmark's sampled range (p. 8)
          "overtaking": (1.3, 1.8),       # faster than the drone's 1.2 m/s per axis
          "cart": (0.5, 1.0), "van": (0.8, 1.4),
          # F5's table. Shoppers are slower than corridor walkers; vehicles and
          # scooters stay at or under 3.0 m/s so a 1.2 m/s drone can still react
          # inside the 5 m the LiDAR sees.
          "shopper": (0.4, 1.0), "staff_with_cage": (0.6, 1.0),
          "cage": (0.6, 1.0), "street_walker": (0.6, 1.6),
          "group": (0.8, 1.2), "bus": (1.5, 2.5), "scooter": (1.5, 3.0)}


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

    def agents_for(self, tier: str) -> list[Agent]:
        n = len(self.design.dynamic)
        return {"static": [], "dynamic": self.agents[:n], "hard": self.agents}[tier]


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
            return World(design, seed, layout_attempt, colliders, decor, blockers,
                         start, goal, route, agents, space, episodes, fine)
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
        "spec_version": "3.1",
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
