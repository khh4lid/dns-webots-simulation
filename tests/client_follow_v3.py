"""W7: fly a v3 world's start/goal pairs with the A* follower.

**This is an environment test tool, not a navigation method and not a
baseline.** It plans on ground truth from the manifest and tracks the plan with
a pure-pursuit controller. Its only job is to answer "is this layout actually
flyable?", which is a property of the world, not of any policy. Never report
its numbers as a result.

``dns.backend.WebotsBackend`` supplies the airframe, its autopilot and the
LiDAR, through an obstacle-free :class:`Scenario`
(:func:`benchworlds.validate.scenario_for` explains why it is empty). Planning,
clearance and collision all come from the manifest geometry instead.

Usage (through the harness)::

    python scripts/with_webots.py --world worlds/BENCH3_T_static_s001.wbt \\
        tests/client_follow_v3.py -- \\
        --manifest config/benchmark_v3/BENCH3_T_static_s001.json \\
        --out results/bench_v3/validation/raw/follow_BENCH3_T_static_s001.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from dns.feasibility import Grid, astar, path_length          # noqa: E402

from benchworlds import validate as V                          # noqa: E402
from benchworlds.model import (COMMAND_PERIOD_S, DRONE_RADIUS_M,  # noqa: E402
                               GOAL_TOLERANCE_M, HORIZON_STEPS)

PLAN_RADIUS_M = DRONE_RADIUS_M + 0.04
LOOKAHEAD_M = 0.9
SLEW_PER_STEP = 0.25
SPEED_MIN, SPEED_MAX = 0.35, 0.85      # fraction of the 1.2 m/s cap
FULL_SPEED_CLEAR_M = 0.45


def clearance_grid_of(manifest: dict, step: float = 0.05) -> Grid:
    """Clearance raster over the manifest's colliders, for A*."""
    low, high = V.bounds_of(manifest)
    xs = np.arange(low[0] + step / 2.0, high[0], step)
    ys = np.arange(low[1] + step / 2.0, high[1], step)
    gx, gy = np.meshgrid(xs, ys)
    points = np.column_stack((gx.ravel(), gy.ravel()))
    clear = V.clearance_at(manifest, points).reshape(gy.shape)
    return Grid(low_xy=(float(low[0]), float(low[1])), step_m=step,
                clearance=clear, xs=xs, ys=ys)


def smooth(points: list, grid: Grid, passes: int = 3) -> np.ndarray:
    """Round the A* staircase off, but never into a wall.

    Plain smoothing cuts corners, and a corner in a 1.0 m doorway or a 1.8 m
    factory aisle is a wall: the first run of this follower timed out in the
    Factory and clipped a wall in the Office for exactly that reason. So each
    smoothed point is only accepted while it keeps the planning clearance.
    """
    pts = np.asarray(points, float)
    for _ in range(passes):
        if len(pts) < 3:
            break
        candidate = 0.5 * pts[1:-1] + 0.25 * pts[:-2] + 0.25 * pts[2:]
        keep = np.empty_like(candidate)
        for i, point in enumerate(candidate):
            ix, iy = grid.index_of(point)
            clear = float(grid.clearance[iy, ix])
            keep[i] = point if clear >= PLAN_RADIUS_M else pts[i + 1]
        pts = np.vstack([pts[:1], keep, pts[-1:]])
    return pts


def fly(backend, manifest: dict, grid: Grid, start_xy, goal_xy,
        raw=None, pair: int = 0) -> dict:
    """Track an A* plan from ``start_xy`` to ``goal_xy``. Returns the outcome."""
    from dns.spencer_link import SPEED

    plan = astar(grid, np.asarray(start_xy, float), np.asarray(goal_xy, float),
                 PLAN_RADIUS_M)
    if plan is None:
        return {"pass": False, "outcome": "unplannable",
                "note": "A* found no route for the 0.22 m disc"}
    points = smooth(plan, grid)
    legs = np.linalg.norm(np.diff(points, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(legs)])

    backend.reset(0, manifest["tier"])
    frame = backend.record if hasattr(backend, "record") else None
    position = np.asarray(start_xy, float)
    commanded = np.zeros(2)
    progress = 0
    nearest_clear = math.inf
    worst_overlap = 0.0
    partner = None
    trace = []

    for step_index in range(HORIZON_STEPS):
        t = backend.robot.getTime()
        position = np.asarray(V.to_dns(backend.drone.getPosition()), float)

        # Step 7: the raw scan at this control step, before anything is
        # commanded -- the frame a policy would actually be shown.
        if raw is not None and backend.lidar is not None:
            image = backend.lidar.getRangeImage()
            if image:
                raw.add(image, t, position, yaw=0.0,
                        tag=f"pair{pair}:step{step_index}")

        # Collisions and clearance are judged against the real bodies, movers
        # included, because the flight interface knows nothing about them.
        bodies = V.colliders_of(manifest) + V.movers_placed(manifest, t)
        gaps = [float(b.surface_distance(position[None, :])[0]) for b in bodies]
        clear = min(gaps) if gaps else math.inf
        nearest_clear = min(nearest_clear, clear)
        if clear < DRONE_RADIUS_M:
            overlap = DRONE_RADIUS_M - clear
            if overlap > worst_overlap:
                worst_overlap = overlap
                index = int(np.argmin(gaps))
                statics = len(manifest["static_colliders"])
                partner = (manifest["static_colliders"][index]["kind"] if index < statics
                           else manifest["agents"][index - statics]["kind"])

        remaining = float(np.linalg.norm(np.asarray(goal_xy, float) - position))
        if remaining <= GOAL_TOLERANCE_M:
            return {"pass": True, "outcome": "goal", "steps": step_index,
                    "duration_s": round(step_index * COMMAND_PERIOD_S, 2),
                    "plan_length_m": round(float(path_length(plan)), 3),
                    "min_clearance_m": round(nearest_clear, 4),
                    "collided": worst_overlap > 0.0, "collision_partner": partner,
                    "final_goal_distance_m": round(remaining, 4),
                    "trace": trace}

        # Pure pursuit: advance along the plan, then aim a lookahead ahead.
        window = np.linalg.norm(points[progress:progress + 40] - position, axis=1)
        progress += int(np.argmin(window))
        # Look further ahead in the open and closer in a doorway: a long
        # lookahead in a narrow aisle aims across the corner, into the rack.
        reach = LOOKAHEAD_M * float(np.clip(clear / 0.9, 0.35, 1.0))
        ahead = int(np.searchsorted(arc, arc[progress] + reach))
        target = points[min(ahead, len(points) - 1)]

        delta = target - position
        distance = float(np.linalg.norm(delta))
        ramp = float(np.clip((clear - DRONE_RADIUS_M) / FULL_SPEED_CLEAR_M, 0.0, 1.0))
        scale = SPEED_MIN + ramp * (SPEED_MAX - SPEED_MIN)
        action = delta / max(distance, 1e-9) * scale
        if remaining < 0.8:
            action = action * max(0.35, remaining / 0.8)
        action = np.clip(action, -1.0, 1.0)
        action = commanded + np.clip(action - commanded, -SLEW_PER_STEP, SLEW_PER_STEP)
        commanded = action

        frame = backend.advance(action * SPEED, COMMAND_PERIOD_S)
        trace.append({"t_s": round(frame.time_s, 3),
                      "x_m": round(float(frame.xy[0]), 4),
                      "y_m": round(float(frame.xy[1]), 4),
                      "clear_m": round(clear, 4)})

    return {"pass": False, "outcome": "timeout", "steps": HORIZON_STEPS,
            "duration_s": round(HORIZON_STEPS * COMMAND_PERIOD_S, 2),
            "plan_length_m": round(float(path_length(plan)), 3),
            "min_clearance_m": round(nearest_clear, 4),
            "collided": worst_overlap > 0.0, "collision_partner": partner,
            "final_goal_distance_m": round(
                float(np.linalg.norm(np.asarray(goal_xy, float) - position)), 4),
            "trace": trace}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--pairs", type=int, default=3,
                        help="how many start/goal pairs to fly")
    parser.add_argument("--raw-scans", type=Path, default=None,
                        help="record the 720-beam scan at every control step "
                             "of every flight here (.npz), for the sensor team")
    args = parser.parse_args(argv)

    manifest = json.loads(args.manifest.read_text(encoding="utf8"))
    episodes = manifest.get("episodes") or [
        {"id": 0, "start_xy": manifest["start_xy"], "goal_xy": manifest["goal_xy"]}]
    episodes = episodes[:args.pairs]

    from dns.backend import WebotsBackend                     # noqa: E402
    backend = WebotsBackend(V.scenario_for(manifest))
    grid = clearance_grid_of(manifest)

    raw = None
    if args.raw_scans is not None:
        from tests.raw_scan import RawScanLog
        raw = RawScanLog(manifest, f"{manifest['world']}/{manifest['tier']}")

    runs = []
    for episode in episodes:
        backend.scenario = V.scenario_for(manifest, episode["start_xy"], episode["goal_xy"])
        result = fly(backend, manifest, grid, episode["start_xy"], episode["goal_xy"],
                     raw=raw, pair=episode["id"])
        result["pair"] = episode["id"]
        result["start_xy"] = [round(float(v), 4) for v in episode["start_xy"]]
        result["goal_xy"] = [round(float(v), 4) for v in episode["goal_xy"]]
        runs.append(result)
        print(f"FOLLOW pair {episode['id']}: {result['outcome']} "
              f"(min clearance {result.get('min_clearance_m')} m)", flush=True)

    reached = sum(1 for r in runs if r["pass"])
    out = {"tool": "A* follower -- environment test tool, not a navigation method",
           "world": manifest["world"], "tier": manifest["tier"], "seed": manifest["seed"],
           "manifest_sha256": manifest["sha256"],
           "pairs_flown": len(runs), "pairs_reached": reached,
           "pass": reached == len(runs) and len(runs) > 0,
           "runs": runs}
    if raw is not None:
        out["raw_scans"] = raw.write(args.raw_scans)
        print(f"CHECK raw scans: {out['raw_scans']['frames']} frame(s), "
              f"{out['raw_scans']['bytes'] / 1e6:.2f} MB -> {args.raw_scans}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n", encoding="utf8")
    print(f"CHECK W7: {'pass' if out['pass'] else 'FAIL'} ({reached}/{len(runs)} reached)")
    print(f"CHECK wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
