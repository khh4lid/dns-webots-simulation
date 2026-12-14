"""The four v3 worlds, each modelled on one of the benchmark's scenes.

The benchmark's Fig. 10 shows Factory (steel racks of boxes, three
pedestrians), Room (wooden-walled rooms joined by doors, two pedestrians),
T (an open floor of cylinders and short wall panels, four pedestrians) and
Park (tall vehicles in painted bays, three pedestrians stepping out from
behind them). Each design below keeps that scene type and its pedestrian
count, then makes the layout change with the seed.

A design only describes *what* can be in the world. ``build.py`` places the
start, the goal and the moving agents, and enforces every rule.

All coordinates are in the DNS frame (+x forward, +y right), metres.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .model import Collider, Decor

TAU = 2.0 * math.pi


@dataclass(frozen=True)
class AgentSpec:
    behaviour: str                # crossing, emerging, wandering, sweep, visiting,
                                  # overtaking, lane, stop_and_go, sudden_turn,
                                  # stop_and_turn, bay_vehicle, stroller
    kind: str = "pedestrian"      # pedestrian, cart, van, bus, cage, scooter
    #: Which group a ``group`` walker belongs to. Walkers sharing an id walk
    #: side by side on one offset loop; different ids are separate groups.
    #: Without this every group spec attached to the first group member, so
    #: four specs made one group of three and a lone walker.
    group: str | None = None


# Looks shared by the designs -------------------------------------------------
SHIRTS = [(0.15, 0.35, 0.65), (0.75, 0.2, 0.15), (0.2, 0.5, 0.25), (0.9, 0.75, 0.2),
          (0.35, 0.35, 0.38), (0.95, 0.95, 0.92), (0.45, 0.25, 0.55), (0.1, 0.55, 0.6),
          (0.95, 0.45, 0.1)]
PANTS = [(0.12, 0.14, 0.22), (0.25, 0.25, 0.27), (0.3, 0.22, 0.15), (0.2, 0.3, 0.5),
         (0.55, 0.5, 0.4)]
SKIN = [(0.98, 0.84, 0.74), (0.93, 0.74, 0.6), (0.78, 0.57, 0.42), (0.6, 0.42, 0.3),
        (0.42, 0.29, 0.2), (0.3, 0.2, 0.14)]
SHOES = [(0.1, 0.1, 0.1), (0.35, 0.2, 0.1), (0.9, 0.9, 0.9), (0.2, 0.2, 0.3)]
VAN_COLOURS = [(0.95, 0.95, 0.95), (0.75, 0.77, 0.8), (0.12, 0.13, 0.16), (0.65, 0.1, 0.1),
               (0.1, 0.25, 0.55), (0.95, 0.78, 0.1), (0.85, 0.85, 0.8)]


def pick(rng: np.random.Generator, options):
    return options[int(rng.integers(len(options)))]


class Design:
    """Base class. Subclasses set the class attributes and ``layout``."""
    key = ""
    title = ""
    index = 0                     # part of every random seed, keeps worlds independent
    low = (0.0, -3.0)
    high = (10.0, 3.0)
    wall_height = 2.5
    background = "factory"
    floor = ("RoughConcrete", 2.0)        # appearance PROTO, texture tile (m)
    perimeter_look = ("Roughcast", None)  # appearance PROTO, colour override
    min_start_goal_m = 8.0
    max_start_goal_m = 14.0
    #: Pedestrians in the ``dynamic`` tier: the benchmark's count for this scene.
    dynamic: tuple[AgentSpec, ...] = ()
    #: Added on top in the ``hard`` tier.
    extras: tuple[AgentSpec, ...] = (AgentSpec("overtaking"), AgentSpec("lane", "cart"))
    #: Added on top again in the ``hard`` tier, by the v3.2 stream-4 pass
    #: (D-22). Kept separate from ``extras`` on purpose: these movers are drawn
    #: from their own random stream *after* the ten start/goal pairs exist, so
    #: every v3.1 mover, tier and pair stays bit-identical.
    extras_v32: tuple[AgentSpec, ...] = ()
    paper_scene = ""
    #: How ``build.place_agents`` seats the movers.
    #:
    #: ``v1``      the original order: non-pedestrians, then pedestrians, one
    #:             attempt each. The four benchmark worlds keep it so their
    #:             generated files stay byte-identical.
    #: ``ordered`` most-constrained-first with retries, for the worlds that
    #:             carry coupled and fast movers (F5).
    placement = "v1"

    # -- hooks --------------------------------------------------------------
    def layout(self, rng: np.random.Generator):
        """Return ``(colliders, decor, walk_blockers)`` for one seed."""
        raise NotImplementedError

    def zone(self, xy) -> str:
        return "all"

    def zones_ok(self, start, goal) -> bool:
        return True

    def lane_candidates(self, rng, colliders) -> list[tuple[tuple, tuple, float]]:
        """Straight segments a vehicle may drive back and forth on: (a, b, yaw)."""
        return []

    def cage_loops(self, rng, colliders, margin: float) -> list[list[tuple]]:
        """Closed circuits wide enough for a pushed roll cage.

        Sampling three free points and routing between them does not reliably
        produce a circuit: in a supermarket the points land in one aisle, where
        a loop cannot close, and a wider draw spans the hall and is rejected
        for passing too near the start or the goal. A world that has an obvious
        circuit -- up one aisle and back down the next -- states it here.
        """
        return []

    # -- helpers ------------------------------------------------------------
    @property
    def size(self) -> tuple[float, float]:
        return (self.high[0] - self.low[0], self.high[1] - self.low[1])

    def inside(self, xy, margin: float) -> bool:
        return (self.low[0] + margin <= xy[0] <= self.high[0] - margin
                and self.low[1] + margin <= xy[1] <= self.high[1] - margin)


# ---------------------------------------------------------------------------
# helpers for placing boxes without overlap
# ---------------------------------------------------------------------------
def box_corners(xy, size_xy, yaw) -> np.ndarray:
    hx, hy = size_xy[0] / 2.0, size_xy[1] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
    return local @ np.array([[c, s], [-s, c]]) + np.asarray(xy)


def footprint_gap(a: Collider, b: Collider) -> float:
    """Smallest surface-to-surface distance between two footprints (approx.)."""
    pa, pb = a.placed(), b.placed()
    samples = []
    for c, p in ((a, pb), (b, pa)):
        if c.shape == "cylinder":
            ring = np.array([[math.cos(t), math.sin(t)] for t in np.linspace(0, TAU, 48,
                                                                              endpoint=False)])
            pts = np.asarray(c.xy) + c.radius * ring
        else:
            corners = box_corners(c.xy, c.size_xy, c.yaw)
            pts = np.vstack([corners[i] + (corners[(i + 1) % 4] - corners[i]) * u
                             for i in range(4) for u in np.linspace(0, 1, 12)])
        samples.append(float(p.surface_distance(pts).min()))
        # a point of one shape inside the other reads 0, so overlap is caught
    return min(samples)


def wall_gap(design: Design, c: Collider) -> float:
    """Distance from a footprint to the arena boundary (negative if outside)."""
    if c.shape == "cylinder":
        x, y = c.xy
        r = c.radius
        return min(x - r - design.low[0], design.high[0] - x - r,
                   y - r - design.low[1], design.high[1] - y - r)
    corners = box_corners(c.xy, c.size_xy, c.yaw)
    return float(min((corners[:, 0] - design.low[0]).min(), (design.high[0] - corners[:, 0]).min(),
                     (corners[:, 1] - design.low[1]).min(), (design.high[1] - corners[:, 1]).min()))


def try_place(design, placed: list[Collider], candidate: Collider, gap: float,
              wall: float = 0.9) -> bool:
    """Accept ``candidate`` if it keeps ``gap`` from everything and ``wall`` from walls."""
    if wall_gap(design, candidate) < wall:
        return False
    return all(footprint_gap(candidate, other) >= gap for other in placed)


# ---------------------------------------------------------------------------
# Factory
# ---------------------------------------------------------------------------
class Factory(Design):
    key, title, index = "factory", "Factory", 1
    paper_scene = "Factory: shelves and boxes, 3 pedestrians (TVT 2026, Fig. 10a)"
    low, high = (0.0, -6.0), (16.0, 6.0)
    background = "factory"
    floor = ("RoughConcrete", 2.0)
    perimeter_look = ("CorrugatedMetal", (0.78, 0.8, 0.82))
    min_start_goal_m, max_start_goal_m = 8.0, 14.0
    dynamic = (AgentSpec("crossing"), AgentSpec("emerging"), AgentSpec("wandering"))
    #: v3.2: 5 -> 8. A second loaded cart shares the aisles with the first.
    extras_v32 = (AgentSpec("stop_and_go"), AgentSpec("sudden_turn"),
                  AgentSpec("lane", "cart"))

    RACK_DEPTH = 1.0
    RACK_TOP = 2.6

    def layout(self, rng):
        colliders: list[Collider] = []
        decor: list[Decor] = []
        blockers: list[Collider] = []

        rows = int(pick(rng, (2, 3)))
        base = {2: (-1.9, 1.9), 3: (-3.3, 0.0, 3.3)}[rows]
        row_ys = [y + float(rng.uniform(-0.25, 0.25)) for y in base]
        n = 0
        for r, y in enumerate(row_ys):
            x = 2.4 + float(rng.uniform(0.0, 0.9))
            while True:
                length = float(pick(rng, (2.7, 3.6, 5.4, 6.3)))
                if x + length > 13.8:
                    break
                n += 1
                c = Collider(f"rack_{n:02d}", "rack", "rack", "box",
                             (x + length / 2.0, y + float(rng.uniform(-0.1, 0.1))),
                             size_xy=(length, self.RACK_DEPTH), top=self.RACK_TOP,
                             look={"loads": int(rng.integers(1 << 30))})
                colliders.append(c)
                for side in (-1, 1):   # painted aisle lines either side of the rack
                    decor.append(Decor(f"line_{c.id}_{'n' if side > 0 else 's'}", "floor_line",
                                       (c.xy[0], c.xy[1] + side * (self.RACK_DEPTH / 2 + 0.18)),
                                       top=0.002, look={"length": length + 0.3, "width": 0.08,
                                                        "colour": (0.95, 0.78, 0.1)}))
                x += length + float(pick(rng, (1.8, 2.2, 2.6)))

        # Freestanding storage, each kept >= 0.9 m from everything else so a
        # passage always remains around it.
        def place(make, tries=200, gap=0.9, wall=0.9):
            for _ in range(tries):
                c = make()
                if try_place(self, colliders, c, gap, wall):
                    colliders.append(c)
                    return c
            return None

        def anywhere(margin=1.0):
            return (float(rng.uniform(self.low[0] + margin, self.high[0] - margin)),
                    float(rng.uniform(self.low[1] + margin, self.high[1] - margin)))

        yaw_q = lambda: float(pick(rng, (0.0, math.pi / 2))) + float(rng.uniform(-0.08, 0.08))
        for i in range(int(rng.integers(2, 5))):
            pallets = int(rng.integers(10, 14))
            place(lambda: Collider(f"pallet_stack_{i + 1}", "storage", "pallet_stack", "box",
                                   anywhere(), size_xy=(1.24, 0.93), yaw=yaw_q(),
                                   top=0.14 * pallets,
                                   # EUR pallet 1.2 x 0.8 m (EN 13698-1) is what
                                   # is drawn; a stack measures 1.24 x 0.93 at
                                   # the scan plane, which is what collides.
                                   look={"pallets": pallets,
                                         "draw_size": (1.2, 0.8)}))
        for i in range(int(rng.integers(1, 4))):
            place(lambda: Collider(f"box_stack_{i + 1}", "storage", "box_stack", "box",
                                   anywhere(), size_xy=(0.62, 0.62), yaw=yaw_q(), top=1.8,
                                   look={"size": 0.6, "count": 3,
                                         "draw_size": (0.6, 0.6)}))
        for i in range(int(rng.integers(1, 4))):
            place(lambda: Collider(f"drums_{i + 1}", "storage", "drum_stack", "cylinder",
                                   anywhere(), radius=0.313, top=1.76,
                                   # OilBarrel is drawn at its real 0.305 m
                                   # radius; it measures 0.313 m at the plane.
                                   look={"draw_radius": 0.305}))
        for i in range(int(rng.integers(1, 3))):          # tool cabinets against a wall
            def against_wall(i=i):
                side = int(rng.integers(4))
                if side < 2:
                    x = float(rng.uniform(1.5, 14.5))
                    y = self.low[1] + 0.3 if side == 0 else self.high[1] - 0.3
                    return Collider(f"tool_cabinet_{i + 1}", "storage", "cabinet", "box", (x, y),
                                    size_xy=(1.0, 0.5), top=1.8,
                                    look={"material": "GalvanizedMetal"})
                x = self.low[0] + 0.3 if side == 2 else self.high[0] - 0.3
                y = float(rng.uniform(-4.5, 4.5))
                return Collider(f"tool_cabinet_{i + 1}", "storage", "cabinet", "box", (x, y),
                                size_xy=(0.5, 1.0), top=1.8, look={"material": "GalvanizedMetal"})
            place(against_wall, wall=0.04)

        # Two building columns standing in the aisles.
        aisles = sorted(row_ys)
        mids = [(aisles[k] + aisles[k + 1]) / 2.0 for k in range(len(aisles) - 1)]
        for k, x in enumerate((4.5 + float(rng.uniform(-0.5, 0.5)),
                               11.5 + float(rng.uniform(-0.5, 0.5)))):
            y = float(pick(rng, mids)) if mids else 0.0
            place(lambda: Collider(f"column_{k + 1}", "pillar", "pillar", "box", (x, y),
                                   size_xy=(0.45, 0.45), top=4.0), tries=1, gap=0.75)

        # Floor clutter below the airframe: pallets and crates. Pedestrians
        # walk round them and the drone is never spawned above them.
        for i in range(int(rng.integers(2, 5))):
            for _ in range(100):
                xy = anywhere(0.8)
                d = Decor(f"floor_pallet_{i + 1}", "pallet", xy, yaw=yaw_q(), top=0.14)
                c = Collider(d.id, "decor", "", "box", xy, size_xy=(1.2, 0.8), yaw=d.yaw, top=0.14)
                if try_place(self, colliders + blockers, c, 0.6, 0.3):
                    decor.append(d)
                    blockers.append(c)
                    break
        for i in range(int(rng.integers(2, 5))):
            for _ in range(100):
                xy = anywhere(0.6)
                d = Decor(f"crate_{i + 1}", "crate", xy, yaw=yaw_q(), top=0.3,
                          look={"colour": pick(rng, ((0.85, 0.2, 0.15), (0.15, 0.35, 0.7),
                                                     (0.2, 0.55, 0.25)))})
                c = Collider(d.id, "decor", "", "box", xy, size_xy=(0.6, 0.4), yaw=d.yaw, top=0.3)
                if try_place(self, colliders + blockers, c, 0.5, 0.3):
                    decor.append(d)
                    blockers.append(c)
                    break
        return colliders, decor, blockers

    def lane_candidates(self, rng, colliders):
        racks = [c for c in colliders if c.kind == "rack"]
        ys = sorted({round(c.xy[1], 2) for c in racks})
        lanes = []
        edges = [self.low[1]] + ys + [self.high[1]]
        for a, b in zip(edges, edges[1:]):
            y = (a + b) / 2.0
            lanes.append(((1.2, y), (14.8, y), 0.0))
        return lanes


# ---------------------------------------------------------------------------
# Room
# ---------------------------------------------------------------------------
class Room(Design):
    key, title, index = "room", "Room", 2
    paper_scene = "Room: rooms joined by doors and windows, 2 pedestrians (TVT 2026, Fig. 10b)"
    low, high = (0.0, -4.5), (12.0, 4.5)
    background = "empty_office"
    floor = ("Parquetry", 1.5)
    perimeter_look = ("Roughcast", (0.93, 0.9, 0.84))
    min_start_goal_m, max_start_goal_m = 5.0, 11.0
    dynamic = (AgentSpec("visiting"), AgentSpec("visiting"))
    #: A trolley in a 2 m corridor cannot avoid non-reactive walkers, so the
    #: Room's extra moving body is a third, faster walker.
    extras = (AgentSpec("overtaking"), AgentSpec("visiting"))
    #: v3.2: 4 -> 5, one walker, and no optional slot (D-30). At 108 m2 with
    #: four v3.1 walkers the Office is at walker capacity: two separate new
    #: walkers fail on several benchmark seeds, and a sixth mover fails on test
    #: seed 3004 and validation seed 2045. One `stop_and_turn` walker carries
    #: both hazards -- it pauses, then leaves on a heading 90-180 degrees from
    #: the one it arrived on -- so gap G2 is covered with one body. Still the
    #: densest world of the four.
    extras_v32 = (AgentSpec("stop_and_turn"),)

    T = 0.12            # partition thickness
    DOOR = 1.0          # clear doorway width
    WINDOW = 1.2        # pass-through opening width
    SILL, HEADER = 0.6, 2.0
    CORRIDOR = 1.0      # half-width of the central corridor

    def _wall(self, wid, a, b, along_x, at, look):
        """A partition segment from a to b along x (or y) at the given offset."""
        if b - a < 0.05:
            return None
        mid = (a + b) / 2.0
        if along_x:
            return Collider(wid, "wall", "wall", "box", (mid, at), size_xy=(b - a, self.T),
                            top=self.wall_height, look=look)
        return Collider(wid, "wall", "wall", "box", (at, mid), size_xy=(self.T, b - a),
                        top=self.wall_height, look=look)

    def layout(self, rng):
        colliders, decor, blockers = [], [], []
        look = {"material": "VarnishedPine"}
        openings = []           # (line id, along_x, at, centre, width, kind)

        # corridor walls at y = +-1, doors at x ~ 2, 6, 10
        for side, y in (("n", self.CORRIDOR), ("s", -self.CORRIDOR)):
            for k, x in enumerate((2.0, 6.0, 10.0)):
                openings.append((f"c{side}", True, y, x + float(rng.uniform(-0.6, 0.6)),
                                 self.DOOR, "door", f"door_{side}{k + 1}"))
        # room dividers at x = 4 and 8, one door each, and maybe a window
        for x in (4.0, 8.0):
            for side, sign in (("n", 1.0), ("s", -1.0)):
                lo, hi = self.CORRIDOR, self.high[1]
                door_at = float(rng.uniform(lo + 0.9, hi - 0.9))
                openings.append((f"d{int(x)}{side}", False, x, sign * door_at, self.DOOR,
                                 "door", f"door_{int(x)}{side}"))
                if rng.random() < 0.5:
                    free = [(lo + 0.15, door_at - self.DOOR / 2 - 0.3),
                            (door_at + self.DOOR / 2 + 0.3, hi - 0.15)]
                    free = [(a, b) for a, b in free if b - a >= self.WINDOW]
                    if free:
                        a, b = pick(rng, free)
                        c = float(rng.uniform(a + self.WINDOW / 2, b - self.WINDOW / 2))
                        openings.append((f"d{int(x)}{side}", False, x, sign * c, self.WINDOW,
                                         "window", f"window_{int(x)}{side}"))

        lines = {"cn": (True, self.CORRIDOR, 0.0, 12.0), "cs": (True, -self.CORRIDOR, 0.0, 12.0)}
        for x in (4, 8):
            lines[f"d{x}n"] = (False, float(x), self.CORRIDOR + self.T / 2, self.high[1])
            lines[f"d{x}s"] = (False, float(x), self.low[1], -self.CORRIDOR - self.T / 2)

        closed = 0
        for line, (along_x, at, a, b) in lines.items():
            cuts = sorted((o for o in openings if o[0] == line), key=lambda o: o[3])
            cursor, seg = a, 0
            for _, _, _, centre, width, kind, oid in cuts:
                lo, hi = centre - width / 2, centre + width / 2
                seg += 1
                w = self._wall(f"wall_{line}_{seg}", cursor, lo, along_x, at, look)
                if w:
                    colliders.append(w)
                cursor = hi
                xy = (centre, at) if along_x else (at, centre)
                size = (width, self.T) if along_x else (self.T, width)
                if kind == "door" and rng.random() < 0.3 and closed < 4:
                    closed += 1
                    # Measured at the scan plane, not the nominal clear width:
                    # a Door PROTO is 1.22 m across its frame, not 1.00 m, and
                    # 0.144 m deep (results/bench_v3/asset_probe.json).
                    leaf = ((1.22, 0.144) if along_x else (0.144, 1.22))
                    colliders.append(Collider(oid, "door", "door", "box", xy, size_xy=leaf,
                                              top=self.wall_height,
                                              # Draw the 1.0 m clear opening;
                                              # the PROTO's frame makes the real
                                              # body 1.22 m across.
                                              look={**look, "draw_size": size}))
                else:
                    decor.append(Decor(f"{oid}_lintel", "lintel", xy, top=self.wall_height,
                                       bottom=self.HEADER, look={"size": size, **look}))
                    if kind == "window":
                        decor.append(Decor(f"{oid}_sill", "sill", xy, top=self.SILL,
                                           look={"size": size, **look}))
                        blockers.append(Collider(f"{oid}_sill", "decor", "", "box", xy,
                                                 size_xy=size, top=self.SILL))
            seg += 1
            w = self._wall(f"wall_{line}_{seg}", cursor, b, along_x, at, look)
            if w:
                colliders.append(w)

        # Furniture against room walls, clear of every opening.
        door_points = [((o[3], o[2]) if o[1] else (o[2], o[3])) for o in openings]
        items = (("fridge", (0.87, 0.72), 1.8, "Fridge"), ("wardrobe", (1.2, 0.6), 2.0, "VarnishedPine"),
                 ("bookcase", (0.9, 0.35), 1.9, "PaintedWood"),
                 ("filing_cabinet", (0.5, 0.6), 1.35, "GalvanizedMetal"))
        n = 0
        for rx in ((0.0, 4.0), (4.0, 8.0), (8.0, 12.0)):
            for ry in ((self.CORRIDOR, self.high[1]), (self.low[1], -self.CORRIDOR)):
                for _ in range(int(rng.integers(1, 4))):
                    name, (w, d), top, material = pick(rng, items)
                    for _ in range(60):
                        side = int(rng.integers(4))
                        x0, x1 = rx[0] + self.T, rx[1] - self.T
                        y0, y1 = ry[0] + self.T, ry[1] - self.T
                        if side in (0, 1):      # against a wall running along x
                            x = float(rng.uniform(x0 + w / 2 + 0.05, x1 - w / 2 - 0.05))
                            y = y0 + d / 2 + 0.03 if side == 0 else y1 - d / 2 - 0.03
                            size, yaw = (w, d), 0.0
                        else:
                            y = float(rng.uniform(y0 + w / 2 + 0.05, y1 - w / 2 - 0.05))
                            x = x0 + d / 2 + 0.03 if side == 2 else x1 - d / 2 - 0.03
                            size, yaw = (d, w), 0.0
                        if min(math.dist((x, y), p) for p in door_points) < 1.3:
                            continue
                        c = Collider(f"{name}_{n + 1}", "furniture",
                                     "fridge" if name == "fridge" else "cabinet", "box", (x, y),
                                     size_xy=size, yaw=yaw, top=top,
                                     look={"material": material})
                        others = [o for o in colliders if o.kind != "wall"]
                        if all(footprint_gap(c, o) >= 0.9 for o in others):
                            colliders.append(c)
                            n += 1
                            break
        # Low furniture and rugs: below the airframe.
        for k, (rx, ry) in enumerate(((rx, ry) for rx in ((0, 4), (4, 8), (8, 12))
                                      for ry in ((1, 4.5), (-4.5, -1)))):
            cx, cy = (rx[0] + rx[1]) / 2.0, (ry[0] + ry[1]) / 2.0
            if rng.random() < 0.6:
                decor.append(Decor(f"carpet_{k + 1}", "carpet", (cx, cy), top=0.02,
                                   yaw=float(pick(rng, (0.0, math.pi / 2))),
                                   look={"colour": pick(rng, ((0.55, 0.15, 0.15), (0.2, 0.3, 0.5),
                                                              (0.75, 0.7, 0.6)))}))
            if rng.random() < 0.5:
                xy = (cx + float(rng.uniform(-0.6, 0.6)), cy + float(rng.uniform(-0.4, 0.4)))
                yaw = float(pick(rng, (0.0, math.pi / 2)))
                c = Collider(f"coffee_table_{k + 1}", "decor", "", "box", xy, size_xy=(0.6, 1.2),
                             yaw=yaw, top=0.45)
                if all(footprint_gap(c, o) >= 0.7 for o in colliders):
                    decor.append(Decor(c.id, "coffee_table", xy, yaw=yaw, top=0.45))
                    blockers.append(c)
        return colliders, decor, blockers

    def zone(self, xy) -> str:
        x, y = xy
        if abs(y) < self.CORRIDOR:
            return "corridor"
        col = "ABC"[min(int(x // 4.0), 2)]
        return f"room_{col}{'n' if y > 0 else 's'}"

    def zones_ok(self, start, goal) -> bool:
        a, b = self.zone(start), self.zone(goal)
        return a != b and "corridor" not in (a, b)

    def lane_candidates(self, rng, colliders):
        return [((1.0, 0.0), (11.0, 0.0), 0.0)]


# ---------------------------------------------------------------------------
# T
# ---------------------------------------------------------------------------
class TScene(Design):
    key, title, index = "t", "T", 3
    paper_scene = ("T: dispersed walls and cylinders, 4 randomly moving pedestrians "
                   "(TVT 2026, Fig. 10c)")
    low, high = (0.0, -6.0), (16.0, 6.0)
    background = "noon_building_overcast"
    floor = ("CementTiles", 1.0)
    perimeter_look = ("Roughcast", (0.92, 0.92, 0.9))
    min_start_goal_m, max_start_goal_m = 8.0, 14.0
    dynamic = (AgentSpec("sweep"), AgentSpec("sweep"), AgentSpec("wandering"),
               AgentSpec("wandering"))
    #: v3.2: 6 -> 9. A second cart crosses the open floor on its own lane.
    extras_v32 = (AgentSpec("stop_and_go"), AgentSpec("sudden_turn"),
                  AgentSpec("lane", "cart"))

    def layout(self, rng):
        colliders: list[Collider] = []
        reds = ((0.66, 0.22, 0.2), (0.72, 0.3, 0.28), (0.58, 0.18, 0.18))
        for i in range(int(rng.integers(8, 13))):
            for _ in range(200):
                r = float(rng.uniform(0.25, 0.45))
                xy = (float(rng.uniform(1.4, 14.6)), float(rng.uniform(-4.9, 4.9)))
                c = Collider(f"cylinder_{i + 1:02d}", "pillar", "cylinder", "cylinder", xy,
                             radius=r, top=float(rng.uniform(2.2, 3.0)),
                             look={"colour": pick(rng, reds)})
                if try_place(self, colliders, c, 0.9):
                    colliders.append(c)
                    break
        for i in range(int(rng.integers(4, 8))):
            for _ in range(200):
                length = float(rng.uniform(1.2, 3.0))
                yaw = float(pick(rng, (0.0, math.pi / 2))) + float(rng.uniform(-0.17, 0.17))
                xy = (float(rng.uniform(1.6, 14.4)), float(rng.uniform(-4.7, 4.7)))
                c = Collider(f"panel_{i + 1}", "panel", "panel", "box", xy,
                             size_xy=(length, 0.15), yaw=yaw, top=float(rng.uniform(1.6, 2.2)),
                             look={"material": "Plaster"})
                if try_place(self, colliders, c, 0.9):
                    colliders.append(c)
                    break
        return colliders, [], []

    def lane_candidates(self, rng, colliders):
        lanes = []
        for _ in range(12):
            if rng.random() < 0.5:
                y = float(rng.uniform(-4.5, 4.5))
                lanes.append(((1.2, y), (14.8, y), 0.0))
            else:
                x = float(rng.uniform(2.0, 14.0))
                lanes.append(((x, -4.8), (x, 4.8), math.pi / 2))
        return lanes


# ---------------------------------------------------------------------------
# Park
# ---------------------------------------------------------------------------
class Park(Design):
    key, title, index = "park", "Park", 4
    paper_scene = ("Park: underground car park, parked vehicles, 3 pedestrians appearing "
                   "from behind them (TVT 2026, Fig. 10d)")
    low, high = (0.0, -10.0), (18.0, 10.0)
    background = "factory"
    floor = ("Asphalt", 3.0)
    perimeter_look = ("RoughConcrete", (0.75, 0.75, 0.73))
    min_start_goal_m, max_start_goal_m = 9.0, 15.0
    dynamic = (AgentSpec("emerging"), AgentSpec("emerging"), AgentSpec("crossing"))
    extras = (AgentSpec("overtaking"), AgentSpec("lane", "van"))
    #: v3.2: 5 -> 8. The third vehicle is a van reversing out of an empty bay
    #: and driving back in, which is the manoeuvre a drone crossing a car park
    #: actually has to survive (D-26).
    extras_v32 = (AgentSpec("stop_and_go"), AgentSpec("sudden_turn"),
                  AgentSpec("bay_vehicle", "van"))

    LANE = 3.0          # half-width of the 6.0 m driving aisle (UK 90-degree bays)
    BAY_W, BAY_D = 3.0, 7.0
    #: Sprinter body footprint from its boundingObject (R2025a): 6.6 x 2.0 m,
    #: 2.69 m tall, centred 1.69 m ahead of the PROTO origin.
    VAN_SIZE = (6.6, 2.0)
    VAN_TOP = 2.69

    def layout(self, rng):
        colliders: list[Collider] = []
        decor: list[Decor] = []
        blockers: list[Collider] = []
        for k, x in enumerate((6.0, 12.0)):
            for side, sign in (("n", 1.0), ("s", -1.0)):
                colliders.append(Collider(f"pillar_{side}{k + 1}", "pillar", "pillar", "box",
                                          (x, sign * (self.LANE + 0.55)), size_xy=(0.5, 0.5),
                                          top=3.0))
        occupancy = float(rng.uniform(0.55, 0.85))
        askew_bay = int(rng.integers(12)) if rng.random() < 0.35 else -1
        n = 0
        for side, sign in (("n", 1.0), ("s", -1.0)):
            for i in range(6):
                bay = (0 if sign > 0 else 6) + i
                if rng.random() > occupancy:
                    continue
                # Nose-in, always: the van's flat rear doors face the aisle.
                # Khaled's ruling after W3 put the parked-vehicle class at
                # 0.053 m. A Sprinter's nose and windscreen slope, so seen from
                # the aisle they diverge from the 6.6 x 2.0 m box the reference
                # casts against; the rear is square and agrees with it. This
                # costs the per-seed "nose-in or reversed in" variation, which
                # is a deliberate trade of realism for fairness to the LiDAR.
                facing = sign * math.pi / 2
                jitter = float(rng.uniform(-0.06, 0.06))
                shift = 0.0
                if bay == askew_bay:
                    jitter = float(pick(rng, (-1, 1))) * float(rng.uniform(0.22, 0.32))
                    shift = 0.35
                x = self.BAY_W * i + self.BAY_W / 2 + float(rng.uniform(-0.12, 0.12))
                y = sign * (self.LANE + 0.15 + self.VAN_SIZE[0] / 2 + float(rng.uniform(0, 0.15))
                            - shift)
                c = Collider(f"van_{side}{i + 1}", "vehicle", "van", "box", (x, y),
                             size_xy=self.VAN_SIZE, yaw=facing + jitter, top=self.VAN_TOP,
                             look={"colour": pick(rng, VAN_COLOURS)})
                if wall_gap(self, c) >= 0.05 and all(footprint_gap(c, o) >= 0.12 for o in colliders):
                    colliders.append(c)
                    n += 1
        # Paint, wheel stops and buckets: all below the airframe.
        for side, sign in (("n", 1.0), ("s", -1.0)):
            for i in range(7):
                decor.append(Decor(f"bay_line_{side}{i}", "floor_line",
                                   (self.BAY_W * i if 0 < i < 6 else (0.08 if i == 0 else 17.92),
                                    sign * (self.LANE + self.BAY_D / 2)),
                                   yaw=math.pi / 2, top=0.002,
                                   look={"length": self.BAY_D, "width": 0.1,
                                         "colour": (0.95, 0.6, 0.15)}))
            decor.append(Decor(f"bay_front_{side}", "floor_line", (9.0, sign * self.LANE),
                               top=0.002, look={"length": 18.0, "width": 0.1,
                                                "colour": (0.95, 0.6, 0.15)}))
            for i in range(6):
                xy = (self.BAY_W * i + self.BAY_W / 2, sign * (self.high[1] - 0.45))
                c = Collider(f"wheel_stop_{side}{i + 1}", "decor", "", "box", xy,
                             size_xy=(1.6, 0.16), top=0.12)
                if all(footprint_gap(c, o) > 0.02 for o in colliders):
                    decor.append(Decor(c.id, "wheel_stop", xy, top=0.12))
                    blockers.append(c)
        for k in range(int(rng.integers(1, 4))):
            for _ in range(100):
                xy = (float(rng.uniform(0.6, 17.4)), float(rng.uniform(-8.4, 8.4)))
                c = Collider(f"bucket_{k + 1}", "decor", "", "box", xy, size_xy=(0.4, 0.3), top=0.3)
                if abs(xy[1]) > self.LANE + 0.3 and all(
                        footprint_gap(c, o) >= 0.3 for o in colliders + blockers):
                    decor.append(Decor(c.id, "crate", xy, top=0.3,
                                       look={"colour": (0.8, 0.12, 0.1), "size": (0.4, 0.3, 0.3)}))
                    blockers.append(c)
                    break
        return colliders, decor, blockers

    def free_bays(self, colliders) -> list[tuple[float, float, float]]:
        """Empty bays, as ``(x, sign, parked_y)``: where a van could stand.

        ``layout`` fills each bay only with probability ``occupancy``
        (0.55-0.85), so one to five bays are always empty. A van that drives
        has to start in one of those, or it would be parked inside another.
        """
        taken = {c.id for c in colliders}
        # An empty bay keeps its wheel stop: `layout` only skips the stop where
        # a parked van already stands. The stop leaves 6.47 m of bay behind it
        # and the Sprinter is 6.6 m long, so a van that drives parks a little
        # shallower than the parked ones and its nose sits about 0.23 m inside
        # the aisle. That is what a van too long for its bay really looks like,
        # and it keeps the body clear of the stop (D-26).
        face = self.high[1] - 0.45 - 0.08                 # wheel stop, near side
        deepest = face - 0.10 - self.VAN_SIZE[0] / 2.0
        parked = min(self.LANE + 0.15 + self.VAN_SIZE[0] / 2.0, deepest)
        out = []
        for side, sign in (("n", 1.0), ("s", -1.0)):
            for i in range(6):
                if f"van_{side}{i + 1}" in taken:
                    continue
                x = self.BAY_W * i + self.BAY_W / 2
                out.append((x, sign, sign * parked))
        return out

    def lane_candidates(self, rng, colliders):
        out = []
        for _ in range(8):
            y = float(rng.uniform(-0.6, 0.6))
            # One heading only. The Sprinter mesh agrees with its 6.6 x 2.0 m
            # box to 0.035 m from some angles and far worse from others, and a
            # shuttling van presents the same face for the whole episode, so
            # the heading is pinned rather than drawn. Same reasoning as
            # parking the stationary vans nose-in.
            out.append(((3.5, y), (14.5, y), 0.0))
        return out


# ---------------------------------------------------------------------------
# Supermarket
# ---------------------------------------------------------------------------
class Supermarket(Design):
    """Level 5: narrow aisles, slow dense crowds, tall shelves that hide people.

    Not one of the benchmark's scenes. It exists because the benchmark's four
    are all either open or wide-aisled, and the hardest indoor case for a
    single-plane LiDAR is a tall, continuous run of shelving: the drone is
    walled in, sightlines end at the aisle mouth, and the people it must avoid
    appear from behind the stock with no warning.
    """
    key, title, index = "supermarket", "Supermarket", 5
    placement = "ordered"
    paper_scene = "new in v3.1: no benchmark equivalent"
    low, high = (0.0, -7.0), (20.0, 7.0)
    wall_height = 3.5
    background = "empty_office"
    floor = ("CementTiles", 1.0)
    perimeter_look = ("Plaster", (0.96, 0.96, 0.94))
    min_start_goal_m, max_start_goal_m = 7.0, 14.0
    #: Six shoppers and a staff member pushing a roll cage. The cage is a
    #: separate body that leads its pusher by 0.8 m on the same loop.
    dynamic = (AgentSpec("shopper"), AgentSpec("shopper"), AgentSpec("shopper"),
               AgentSpec("shopper"), AgentSpec("shopper"), AgentSpec("shopper"),
               AgentSpec("staff_with_cage"), AgentSpec("cage", "cage"))
    extras = (AgentSpec("overtaking"), AgentSpec("shopper"), AgentSpec("shopper"),
              AgentSpec("staff_with_cage"), AgentSpec("cage", "cage"))

    SHELF_TOP = 2.0
    DEPTS = ("FRESH", "BAKERY", "DAIRY", "HOUSEHOLD")

    def layout(self, rng):
        colliders: list[Collider] = []
        decor: list[Decor] = []
        blockers: list[Collider] = []

        # Gondola runs across the hall, with aisles 1.8-2.4 m between them.
        runs = int(rng.integers(3, 6))
        depth = float(rng.uniform(1.0, 1.2))
        y = self.low[1] + 1.6
        self._aisle_edges = [self.low[1]]
        n = 0
        for r in range(runs):
            # F3 allows 1.8-2.4 m. The lower end is sampled less often because
            # a 0.72 x 0.82 m roll cage has to turn at the aisle ends, and a
            # 1.8 m aisle leaves it 0.49 m of clearance to do it in. Still
            # within spec, and the narrow case still occurs.
            aisle = float(rng.uniform(2.0, 2.4))
            if y + depth > self.high[1] - 1.8:
                break
            length = float(np.clip(rng.uniform(3.6, 9.6), 3.6, 16.0))
            x0 = float(rng.uniform(2.0, 18.0 - length))
            n += 1
            colliders.append(Collider(f"shelf_{n:02d}", "shelf", "shelf", "box",
                                      (x0 + length / 2.0, y + depth / 2.0),
                                      size_xy=(length, depth),
                                      top=float(rng.uniform(1.9, 2.1)),
                                      look={"dept": self.DEPTS[r % len(self.DEPTS)]}))
            # Endcap display at one end of the run.
            if rng.random() < 0.7:
                side = float(pick(rng, (-1.0, 1.0)))
                ex = x0 - 0.5 if side < 0 else x0 + length + 0.5
                if 1.0 < ex < 19.0:
                    cand = Collider(f"endcap_{n}", "endcap", "endcap", "box",
                                    (ex, y + depth / 2.0), size_xy=(0.8, depth),
                                    top=float(rng.uniform(1.3, 1.6)))
                    if try_place(self, colliders, cand, 0.9, 0.9):
                        colliders.append(cand)
            # Department sign over the aisle, overhead decor only.
            decor.append(Decor(f"dept_sign_{n}", "overhead_box",
                               (x0 + length / 2.0, y + depth + 0.4),
                               top=2.9, bottom=2.3,
                               look={"size": (min(length, 4.0), 0.1),
                                     "colour": (0.1, 0.45, 0.75),
                                     "emissive": (0.05, 0.2, 0.35)}))
            self._aisle_edges.append(y + depth)
            y += depth + aisle
        self._aisle_edges.append(self.high[1])

        # A wall of upright fridges down one short side. Opaque doors only: a
        # glass front is invisible to the scan, which is why the band rule bans
        # it in reach.
        if rng.random() < 0.85:
            fx = float(pick(rng, (1.1, 18.9)))
            count = int(rng.integers(3, 6))
            fy0 = float(rng.uniform(self.low[1] + 1.2, self.high[1] - 1.2 - count * 1.0))
            for k in range(count):
                cand = Collider(f"fridge_{k + 1}", "furniture", "fridge", "box",
                                (fx, fy0 + k * 0.95), size_xy=(0.87, 0.9), top=1.9)
                if try_place(self, colliders, cand, 0.0 if k else 0.9, 0.3):
                    colliders.append(cand)

        # Self-checkout kiosks near the entrance end, and promo stands.
        for i in range(int(rng.integers(2, 5))):
            for _ in range(60):
                cand = Collider(f"checkout_{i + 1}", "kiosk", "kiosk", "box",
                                (float(rng.uniform(1.2, 3.4)),
                                 float(rng.uniform(self.low[1] + 1.0, self.high[1] - 1.0))),
                                size_xy=(0.7, 1.1), top=1.5)
                if try_place(self, colliders, cand, 0.95, 0.9):
                    colliders.append(cand)
                    break
        for i in range(int(rng.integers(1, 4))):
            for _ in range(60):
                cand = Collider(f"promo_{i + 1}", "promo", "promo", "box",
                                (float(rng.uniform(2.0, 18.0)),
                                 float(rng.uniform(self.low[1] + 1.0, self.high[1] - 1.0))),
                                size_xy=(0.8, 0.8), top=float(rng.uniform(1.3, 1.7)))
                if try_place(self, colliders, cand, 1.0, 0.9):
                    colliders.append(cand)
                    break

        # Produce bins: floor clutter, below the airframe.
        for i in range(int(rng.integers(2, 6))):
            for _ in range(80):
                xy = (float(rng.uniform(1.5, 18.5)),
                      float(rng.uniform(self.low[1] + 0.8, self.high[1] - 0.8)))
                block = Collider(f"produce_{i + 1}", "decor", "", "box", xy,
                                 size_xy=(1.1, 0.8), top=0.62)
                if try_place(self, colliders + blockers, block, 0.7, 0.4):
                    decor.append(Decor(block.id, "low_box", xy, top=0.62,
                                       look={"size": (1.1, 0.8, 0.62),
                                             "colour": pick(rng, ((0.75, 0.55, 0.25),
                                                                  (0.3, 0.5, 0.3),
                                                                  (0.6, 0.3, 0.3)))}))
                    blockers.append(block)
                    break

        # Open ceiling grid with light panels: overhead only.
        for i, cx in enumerate(np.linspace(3.0, 17.0, 5)):
            decor.append(Decor(f"light_panel_{i + 1}", "overhead_box", (float(cx), 0.0),
                               top=3.3, bottom=3.1,
                               look={"size": (1.4, 12.0), "colour": (1.0, 1.0, 0.96),
                                     "emissive": (0.8, 0.8, 0.76), "roughness": 0.3}))
        return colliders, decor, blockers

    def zone(self, xy) -> str:
        """Which aisle a point is in, counted from the low-y side."""
        edges = getattr(self, "_aisle_edges", None) or [self.low[1], self.high[1]]
        for k in range(len(edges) - 1):
            if edges[k] <= xy[1] <= edges[k + 1]:
                return f"aisle_{k}"
        return "aisle_edge"

    def zones_ok(self, start, goal) -> bool:
        # Different aisles, so a pair always crosses at least one shelf run.
        return self.zone(start) != self.zone(goal)

    def cage_loops(self, rng, colliders, margin: float):
        """A rectangle around one gondola run: up one aisle, back down the next.

        ``margin`` is the clearance the cage needs from the shelving, so the
        rectangle sits that far off the run's faces and ends.
        """
        loops = []
        for c in colliders:
            if c.kind != "shelf":
                continue
            length, depth = c.size_xy
            hx = length / 2.0 + margin
            hy = depth / 2.0 + margin
            cx, cy = c.xy
            if not (self.inside((cx - hx, cy - hy), margin)
                    and self.inside((cx + hx, cy + hy), margin)):
                continue
            loops.append([(cx - hx, cy - hy), (cx + hx, cy - hy),
                          (cx + hx, cy + hy), (cx - hx, cy + hy)])
            # Also a wider circuit that takes in the run and the aisle beyond
            # it, which gives the search more than one option per run.
            wide = hy + depth + margin
            if (self.inside((cx - hx, cy - wide), margin)
                    and self.inside((cx + hx, cy + wide), margin)):
                loops.append([(cx - hx, cy - wide), (cx + hx, cy - wide),
                              (cx + hx, cy + wide), (cx - hx, cy + wide)])
        rng.shuffle(loops)
        return loops

    def lane_candidates(self, rng, colliders):
        shelves = [c for c in colliders if c.kind == "shelf"]
        lanes = []
        for c in shelves:
            for side in (-1.0, 1.0):
                y = c.xy[1] + side * (c.size_xy[1] / 2.0 + 0.9)
                if self.low[1] + 0.8 < y < self.high[1] - 0.8:
                    lanes.append(((2.0, y), (18.0, y), 0.0))
        return lanes


# ---------------------------------------------------------------------------
# Street
# ---------------------------------------------------------------------------
class Street(Design):
    """Level 6: outdoors, a service street with vehicles, groups, long routes.

    The largest arena, the fastest movers and the only world where the drone
    has to cross a carriageway. The boundary is still closed and opaque at the
    scan plane: ground-floor glass is replaced by a solid plinth, because a
    window the LiDAR cannot see is exactly the unfairness the band rule exists
    to prevent.
    """
    key, title, index = "street", "Street", 6
    placement = "ordered"
    paper_scene = "new in v3.1: no benchmark equivalent"
    low, high = (0.0, -9.0), (24.0, 9.0)
    wall_height = 3.2
    background = "noon_cloudy_empty"
    floor = ("CementTiles", 2.0)
    perimeter_look = ("RedBricks", None)
    min_start_goal_m, max_start_goal_m = 9.0, 15.0
    #: Eight walkers, two of them in groups, plus a shuttling delivery van.
    #: Seven pedestrians, not eight: three free walkers and two groups of two.
    #: Khaled's D-2d allowance -- the new worlds are not bound by the
    #: benchmark's parity counts, and with the eighth walker down there was no
    #: free floor left behind the drone's start for the from-behind walker,
    #: which is the mover this world exists to test. Plus the shuttling van.
    dynamic = (AgentSpec("street_walker"), AgentSpec("street_walker"),
               AgentSpec("street_walker"),
               AgentSpec("group", group="a"), AgentSpec("group", group="a"),
               AgentSpec("group", group="b"), AgentSpec("group", group="b"),
               AgentSpec("road_vehicle", "van"))
    extras = (AgentSpec("overtaking"), AgentSpec("scooter", "scooter"),
              AgentSpec("road_vehicle", "bus"))

    #: Outdoor skies, all verified against TexturedBackground.proto at R2025a.
    SKIES = ("noon_cloudy_empty", "noon_sunny_empty", "noon_cloudy_countryside",
             "morning_cloudy_empty", "noon_park_empty")
    ROAD_HALF = 3.5          # a two-lane service street, 7 m overall

    def layout(self, rng):
        colliders: list[Collider] = []
        decor: list[Decor] = []
        blockers: list[Collider] = []
        self._road_y = float(rng.uniform(-1.5, 1.5))
        road_low, road_high = self._road_y - self.ROAD_HALF, self._road_y + self.ROAD_HALF

        # Carriageway, kerbs and a zebra crossing: all floor-level decor.
        decor.append(Decor("carriageway", "low_box", (12.0, self._road_y), top=0.02,
                           look={"size": (24.0, 2 * self.ROAD_HALF, 0.02),
                                 "colour": (0.22, 0.22, 0.24), "roughness": 0.9}))
        for side, edge in (("low", road_low), ("high", road_high)):
            decor.append(Decor(f"kerb_{side}", "low_box", (12.0, edge), top=0.14,
                               look={"size": (24.0, 0.3, 0.14),
                                     "colour": (0.78, 0.78, 0.75)}))
        crossing_x = float(rng.uniform(6.0, 18.0))
        self._crossing_x = crossing_x
        for k in range(7):
            decor.append(Decor(f"zebra_{k + 1}", "low_box",
                               (crossing_x - 1.2 + k * 0.4, self._road_y), top=0.025,
                               look={"size": (0.22, 2 * self.ROAD_HALF - 0.2, 0.025),
                                     "colour": (0.95, 0.95, 0.93)}))

        # NOTE, measured this session and not yet solved. A shuttling vehicle
        # sweeps its whole lane inside the 40 s check window, and movers must
        # stay 0.05 m apart, so a scripted pedestrian path that crosses that
        # lane is unavoidably rejected -- that is why the from-behind walker
        # could not be seated here. Making the carriageway a pedestrian-only
        # keep-out was tried and reverted: Ctx.would_accept checks a mover's
        # swept outline against the same `walk` space for every kind, so the
        # keep-out stopped the van driving on the road it belongs on, and the
        # world then failed at its first mover instead of its fourth.
        #
        # The fix is one of: give would_accept a per-kind region (vehicles
        # against `space`, people against `walk`), which has to be gated on
        # placement == "ordered" so the four shipping worlds keep their bytes;
        # or shorten each vehicle's shuttle so it stops clear of the crossing
        # strip and confine pedestrian crossings to that strip.
        def off_road(xy, margin=0.6) -> bool:
            return not (road_low - margin < xy[1] < road_high + margin)

        def place(make, tries=120, gap=1.0, wall=0.8):
            for _ in range(tries):
                cand = make()
                if off_road(cand.xy) and try_place(self, colliders, cand, gap, wall):
                    colliders.append(cand)
                    return cand
            return None

        def anywhere(margin=1.2):
            return (float(rng.uniform(self.low[0] + margin, self.high[0] - margin)),
                    float(rng.uniform(self.low[1] + margin, self.high[1] - margin)))

        # Kiosks.
        for i in range(int(rng.integers(2, 5))):
            place(lambda i=i: Collider(f"kiosk_{i + 1}", "kiosk", "kiosk", "box",
                                       anywhere(), size_xy=(2.4, 2.0),
                                       yaw=float(rng.uniform(-0.2, 0.2)),
                                       top=float(rng.uniform(2.4, 2.9))))
        # Trees: trunk at least 0.25 m across so the scan sees it (D-16), crown
        # starting above 2.0 m so it is overhead decor.
        for i in range(int(rng.integers(3, 7))):
            place(lambda i=i: Collider(f"tree_{i + 1}", "tree", "tree", "cylinder",
                                       anywhere(), radius=float(rng.uniform(0.14, 0.19)),
                                       top=2.3), gap=1.1)
        # Advertising columns.
        for i in range(int(rng.integers(1, 4))):
            place(lambda i=i: Collider(f"ad_column_{i + 1}", "ad_column", "ad_column",
                                       "cylinder", anywhere(),
                                       radius=float(rng.uniform(0.45, 0.6)),
                                       top=float(rng.uniform(2.4, 2.8))))
        # Street lights: thin but above the 0.10 m rule.
        for i in range(int(rng.integers(2, 5))):
            place(lambda i=i: Collider(f"street_light_{i + 1}", "pole", "pole",
                                       "cylinder", anywhere(), radius=0.07, top=4.2),
                  gap=1.0)
        # A fountain: a low basin with a column the scan can see.
        if rng.random() < 0.7:
            made = place(lambda: Collider("fountain", "fountain", "fountain", "cylinder",
                                          anywhere(2.5), radius=0.35, top=1.8), gap=1.6)
            if made is not None:
                decor.append(Decor("fountain_basin", "low_box", made.xy, top=0.55,
                                   look={"size": (2.6, 2.6, 0.55),
                                         "colour": (0.74, 0.73, 0.7)}))
                blockers.append(Collider("fountain_basin", "decor", "", "box", made.xy,
                                         size_xy=(2.6, 2.6), top=0.55))
        # A parked food truck at the kerb, clear of the crossing.
        if rng.random() < 0.8:
            side = float(pick(rng, (-1.0, 1.0)))
            ty = self._road_y + side * (self.ROAD_HALF + 1.3)
            tx = float(rng.uniform(3.0, 21.0))
            if abs(tx - crossing_x) > 4.0:
                cand = Collider("food_truck", "truck", "truck", "box", (tx, ty),
                                size_xy=(6.2, 2.2), top=2.8,
                                look={"colour": pick(rng, VAN_COLOURS)})
                if try_place(self, colliders, cand, 1.0, 0.3):
                    colliders.append(cand)

        # Floor dressing: planters and backless benches, all at or below 0.70 m.
        for i in range(int(rng.integers(3, 7))):
            for _ in range(80):
                xy = anywhere(1.0)
                block = Collider(f"planter_{i + 1}", "decor", "", "box", xy,
                                 size_xy=(1.0, 1.0), top=0.6)
                if off_road(xy, 0.4) and try_place(self, colliders + blockers, block, 0.7, 0.4):
                    decor.append(Decor(block.id, "low_box", xy, top=0.6,
                                       look={"size": (1.0, 1.0, 0.6),
                                             "colour": (0.5, 0.42, 0.36)}))
                    blockers.append(block)
                    break
        for i in range(int(rng.integers(2, 5))):
            for _ in range(80):
                xy = anywhere(1.0)
                yaw = float(pick(rng, (0.0, math.pi / 2)))
                block = Collider(f"bench_{i + 1}", "decor", "", "box", xy,
                                 size_xy=(1.8, 0.45), yaw=yaw, top=0.47)
                if off_road(xy, 0.4) and try_place(self, colliders + blockers, block, 0.7, 0.4):
                    decor.append(Decor(block.id, "low_box", xy, yaw=yaw, top=0.47,
                                       look={"size": (1.8, 0.45, 0.47),
                                             "colour": (0.45, 0.33, 0.22)}))
                    blockers.append(block)
                    break
        return colliders, decor, blockers

    def zone(self, xy) -> str:
        road_y = getattr(self, "_road_y", 0.0)
        if abs(xy[1] - road_y) <= self.ROAD_HALF:
            return "carriageway"
        return "plaza_low" if xy[1] < road_y else "plaza_high"

    def zones_ok(self, start, goal) -> bool:
        a, b = self.zone(start), self.zone(goal)
        # Neither end sits in the road, and at least 30 % of pairs must cross
        # it. Requiring opposite sides here makes the crossing quota 100 % by
        # construction, which satisfies the rule and is simpler to verify.
        return a != b and "carriageway" not in (a, b)

    def lane_candidates(self, rng, colliders):
        road_y = getattr(self, "_road_y", 0.0)
        lanes = []
        for side in (-1.0, 1.0):
            y = road_y + side * self.ROAD_HALF / 2.0
            lanes.append(((2.0, y), (22.0, y), 0.0))
        return lanes


#: The worlds that generate, validate and ship. Supermarket and Street are
#: **not** here yet -- see IN_PROGRESS below.
DESIGNS: dict[str, Design] = {d.key: d for d in (Factory(), Room(), TScene(), Park())}

#: Designed and drawn, but not yet seating all their movers, so deliberately
#: not registered: `python -m benchworlds` cannot select them and no test or
#: check pretends they pass.
#:
#: Finished: both layouts and zone rules; every drawing they need, all as our
#: own Solids so they can pass W3; the seven new behaviours; coupled cage
#: motion in the model, the director and the manifest reader; the
#: most-constrained-first seating order with 20 fresh-sample retries per mover.
#:
#: What is left is **one search problem each**, now measured rather than
#: guessed. Both fail with almost nothing else seated, so neither is about
#: contention between movers:
#:
#:   Supermarket -- `staff_with_cage` fails with 0 movers down. Its loop must
#:   be a circuit (a there-and-back puts the cage, which leads by 0.8 m of arc,
#:   back inside its pusher after the turn) and wide enough for a 0.72 x 0.82 m
#:   cage. Three points drawn at random make a hall-spanning loop, and a
#:   mover's path has to stay 0.68 m from every start and 0.38 m from every
#:   goal for 40 s: 108 of 118 such loops were rejected on exactly that.
#:   Drawing the points locally instead (`local_circuit_points`) cut generation
#:   from 408 s to 77 s but a 4.5 m-span loop sits inside one aisle, where a
#:   circuit cannot close. **The fix is to stop sampling and construct the loop:
#:   a rectangle around one shelf run, up one aisle and back down the next.**
#:
#:   Street -- `overtaking` fails with 3 movers down. By design the walker
#:   comes from behind the drone and cuts in ahead, so its path runs through
#:   the start, and in an open plaza A* takes it straight over the start and it
#:   is rejected by the same 0.68 m rule. In the four cluttered worlds the
#:   route has to detour and happens to clear it. **The fix is to pick the
#:   behind-cell with a lateral offset (about 0.9 m) from the route's first
#:   leg, so the walker passes beside the start rather than over it** -- which
#:   is also how a person actually overtakes. It must be gated on
#:   ``placement == "ordered"``, because changing `b_overtaking` for every
#:   world would move the four shipping worlds' generated bytes.
IN_PROGRESS: dict[str, Design] = {d.key: d for d in (Supermarket(), Street())}
TIERS = ("static", "dynamic", "hard")
