"""Top-down maps of the v3 worlds, drawn from the generated geometry.

These are SCHEMATIC figures: they show exactly what the manifest says
(footprints, start, goal, reference route, agent paths), seen from above in
the Webots frame (x east, y north), which is how the world looks in Webots'
top view. They are not Webots renders.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT / "scripts"))
import dns_style as S                                              # noqa: E402

import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.patches import Circle, Polygon                     # noqa: E402

from .build import World, audit, generate                          # noqa: E402
from .designs import DESIGNS, box_corners                          # noqa: E402
from .model import BENCHMARK_GOAL_TOLERANCE_M, GOAL_TOLERANCE_M, LIDAR_RANGE_M  # noqa: E402

OUT_DIR = PROJECT_ROOT / "assets" / "figures" / "benchmark_v3"

FILL = {"wall": S.WALL, "door": "#8a5a2b", "rack": "#46607e", "storage": "#9a7b55",
        "furniture": "#9a7b55", "pillar": S.STATIC_OBSTACLE, "panel": "#c9ccd1",
        "vehicle": "#56606b"}
#: Start is green and goal is blue everywhere, so agents never use those hues.
AGENT_COLOURS = [S.OKABE_ITO["orange"], S.OKABE_ITO["purple"], S.OKABE_ITO["sky"],
                 S.OKABE_ITO["vermillion"], "#8c6d1f", "#4a5056"]


def w(xy):
    """DNS -> Webots planar, for plotting."""
    return np.asarray(xy, float) * np.array([1.0, -1.0])


def footprint(axis, shape, xy, size_xy=(0, 0), radius=0.0, yaw=0.0, **style):
    if shape == "cylinder":
        axis.add_patch(Circle(tuple(w(xy)), radius, **style))
    else:
        axis.add_patch(Polygon(w(box_corners(xy, size_xy, yaw)), closed=True, **style))


def draw_world(axis, world: World, tier: str = "hard", facts: dict | None = None,
               legend: bool = False) -> None:
    d = world.design
    facts = facts or audit(world)
    (lx, ly), (hx, hy) = d.low, d.high
    axis.add_patch(Polygon(w([(lx, ly), (hx, ly), (hx, hy), (lx, hy)]), closed=True,
                           facecolor="#f6f6f4", edgecolor=S.WALL, linewidth=2.2, zorder=1))
    for item in world.decor:
        if item.asset == "floor_line":
            footprint(axis, "box", item.xy, (item.look["length"], item.look["width"]), yaw=item.yaw,
                      facecolor=item.look["colour"], edgecolor="none", alpha=0.8, zorder=2)
        elif item.asset in ("pallet", "crate", "coffee_table", "wheel_stop"):
            size = {"pallet": (1.2, 0.8), "crate": item.look.get("size", (0.6, 0.4))[:2],
                    "coffee_table": (0.6, 1.2), "wheel_stop": (1.6, 0.16)}[item.asset]
            footprint(axis, "box", item.xy, size, yaw=item.yaw, facecolor="#ddd3c0",
                      edgecolor="#b3a58a", linewidth=0.5, zorder=2)
        elif item.asset == "carpet":
            footprint(axis, "box", item.xy, (2.4, 1.6), yaw=item.yaw, facecolor="#ece6f0",
                      edgecolor="none", zorder=1.5)
        elif item.asset == "sill":
            footprint(axis, "box", item.xy, item.look["size"], facecolor="#bfe3f5",
                      edgecolor=S.OKABE_ITO["sky"], linewidth=0.6, zorder=3)
    for c in world.colliders:
        colour = FILL.get(c.kind, S.STATIC_OBSTACLE)
        if c.asset == "cylinder":
            colour = tuple(c.look.get("colour", (0.6, 0.2, 0.2)))
        if c.asset == "van":
            colour = tuple(0.35 + 0.5 * v for v in c.look["colour"])
        footprint(axis, c.shape, c.xy, c.size_xy, c.radius, c.yaw, facecolor=colour,
                  edgecolor=S.STATIC_EDGE, linewidth=0.6, zorder=4)
        if c.asset == "van":           # mark the front
            front = np.asarray(c.xy) + 2.9 * np.array([math.cos(c.yaw), math.sin(c.yaw)])
            axis.plot(*w(front), marker="o", markersize=2.2, color="white", zorder=5)
    route = np.array([w(p) for p in world.route])
    axis.plot(route[:, 0], route[:, 1], linestyle=(0, (4, 2)), color=S.ASTAR, linewidth=1.3,
              zorder=6)
    for k, a in enumerate(world.agents_for(tier)):
        colour = AGENT_COLOURS[k % len(AGENT_COLOURS)]
        loop = np.array([w(p) for p in a.waypoints + [a.waypoints[0]]])
        axis.plot(loop[:, 0], loop[:, 1], color=colour, linewidth=1.4, alpha=0.9, zorder=7)
        p0, p1 = w(a.waypoints[0]), w(a.waypoints[1])
        step = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9)
        axis.annotate("", xy=tuple(p0 + 0.9 * step), xytext=tuple(p0),
                      arrowprops={"arrowstyle": "-|>", "color": colour, "lw": 1.4}, zorder=8)
        footprint(axis, a.shape, a.waypoints[0], a.size_xy, a.radius, a.yaw, facecolor=colour,
                  edgecolor="white", linewidth=0.8, zorder=8)
        axis.text(*(p0 + np.array([0.25, 0.25])), a.behaviour, fontsize=6.0, color=S.INK,
                  zorder=9, bbox={"boxstyle": "round,pad=0.15", "facecolor": "white",
                                  "edgecolor": "none", "alpha": 0.75})
    s, g = w(world.start), w(world.goal)
    axis.add_patch(Circle(tuple(s), LIDAR_RANGE_M, facecolor="none", edgecolor=S.START,
                          linestyle=":", linewidth=0.7, alpha=0.45, zorder=5))
    axis.add_patch(Circle(tuple(g), BENCHMARK_GOAL_TOLERANCE_M, facecolor="none",
                          edgecolor=S.GOAL, linestyle="--", linewidth=0.8, zorder=9))
    axis.add_patch(Circle(tuple(g), GOAL_TOLERANCE_M, facecolor=S.GOAL, edgecolor="white",
                          linewidth=0.8, zorder=10))
    axis.add_patch(Circle(tuple(s), 0.3, facecolor=S.START, edgecolor="white", linewidth=0.8,
                          zorder=10))
    axis.text(*(s + np.array([0.35, -0.55])), "start", fontsize=7, color=S.START,
              fontweight="bold", zorder=11)
    axis.text(*(g + np.array([0.45, -0.55])), "goal", fontsize=7, color=S.GOAL,
              fontweight="bold", zorder=11)
    axis.set_xlim(lx - 0.4, hx + 0.4)
    axis.set_ylim(-hy - 0.4, -ly + 0.4)
    axis.set_aspect("equal")
    axis.set_xticks([])
    axis.set_yticks([])
    for side in ("left", "bottom"):
        axis.spines[side].set_visible(False)
    S.scale_bar(axis, 2.0, origin=(lx + 0.4, -hy + 0.35))
    n = len(world.agents_for(tier))
    axis.set_title(f"{d.title}  ·  seed {world.seed}  ·  {tier} tier", loc="left", pad=16)
    axis.text(0.0, 1.012, f"{d.size[0]:g} × {d.size[1]:g} m · route {facts['astar_length_m']} m "
              f"(A*) · straight line {'blocked' if facts['straight_line_blocked'] else 'open'}"
              f" · {n} moving", transform=axis.transAxes, fontsize=7.0, color=S.INK_SOFT,
              va="bottom")


def legend(figure) -> None:
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [Patch(facecolor=S.WALL, label="wall"), Patch(facecolor="#46607e", label="rack"),
               Patch(facecolor="#9a7b55", label="storage / furniture"),
               Patch(facecolor="#56606b", label="parked van"),
               Patch(facecolor="#8a5a2b", label="closed door"),
               Patch(facecolor="#ddd3c0", edgecolor="#b3a58a", label="floor clutter (below the drone)"),
               Line2D([], [], color=S.ASTAR, linestyle=(0, (4, 2)), label="reference route (A*)"),
               Line2D([], [], color=S.OKABE_ITO["orange"], label="moving agent path"),
               Line2D([], [], color=S.START, linestyle=":", label="LiDAR range at start (5 m)"),
               Line2D([], [], color=S.GOAL, linestyle="--", label="benchmark goal radius (1 m)")]
    figure.legend(handles=handles, loc="lower center", ncol=5, fontsize=7,
                  bbox_to_anchor=(0.5, -0.01))


def draw_overview(seed: int = 1, tier: str = "hard") -> Path:
    S.apply()
    figure, axes = plt.subplots(2, 2, figsize=(11.5, 10.2))
    for axis, key in zip(axes.ravel(), ("factory", "room", "t", "park")):
        world = generate(key, seed)
        draw_world(axis, world, tier)
    legend(figure)
    figure.suptitle("Benchmark worlds v3 — the four scenes of the TVT 2026 benchmark, rebuilt "
                    "for Webots with a new start, goal and layout per seed", x=0.01, ha="left",
                    fontsize=10.5, fontweight="bold")
    figure.text(0.01, 0.962, "SCHEMATIC · drawn from the generated manifests, not a Webots "
                "render · Webots top view (x east, y north)", ha="left", va="top",
                fontsize=7.0, color=S.INK_MUTED)
    figure.tight_layout(rect=(0, 0.06, 1, 0.95), h_pad=2.5)
    return _save(figure, f"BENCH3_overview_s{seed:03d}_{tier}")


def draw_variability(key: str, seeds=(1, 2, 3), tier: str = "hard") -> Path:
    S.apply()
    design = DESIGNS[key]
    wide = design.size[0] >= design.size[1]
    figure, axes = plt.subplots(1, len(seeds), figsize=(5.2 * len(seeds), 4.6 if wide else 5.6))
    for axis, seed in zip(np.atleast_1d(axes), seeds):
        draw_world(axis, generate(key, seed), tier)
    figure.suptitle(f"{design.title}: three seeds — layout, start, goal and moving agents all "
                    "change", x=0.01, ha="left", fontsize=10, fontweight="bold")
    figure.text(0.01, 0.93, "SCHEMATIC · drawn from the generated manifests, not a Webots "
                "render · Webots top view (x east, y north)", ha="left", va="top",
                fontsize=7.0, color=S.INK_MUTED)
    figure.tight_layout(rect=(0, 0.0, 1, 0.9))
    return _save(figure, f"BENCH3_{design.title}_seeds")


def _save(figure, name: str) -> Path:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / f"{name}.png"
    figure.savefig(path, dpi=170)
    plt.close(figure)
    return path


def draw_all(keys, seeds) -> list[Path]:
    out = [draw_overview(seeds[0])]
    for key in keys:
        out.append(draw_variability(key, tuple(seeds) if len(seeds) >= 3 else (1, 2, 3)))
    return out
