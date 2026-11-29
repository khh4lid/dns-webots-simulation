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
    behaviour: str                # crossing, emerging, wandering, sweep, visiting, overtaking, lane
    kind: str = "pedestrian"      # pedestrian, cart, van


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
    paper_scene = ""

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
                facing = float(pick(rng, (math.pi / 2, -math.pi / 2)))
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

    def lane_candidates(self, rng, colliders):
        out = []
        for _ in range(8):
            y = float(rng.uniform(-0.6, 0.6))
            out.append(((3.5, y), (14.5, y), float(pick(rng, (0.0, math.pi)))))
        return out


DESIGNS: dict[str, Design] = {d.key: d for d in (Factory(), Room(), TScene(), Park())}
TIERS = ("static", "dynamic", "hard")
