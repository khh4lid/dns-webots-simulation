"""Measure what each Webots asset really looks like at the LiDAR plane (D-9).

The band rule and W3 both turn on one question: at 1.14 m, what cross-section
does a body actually present? Appendix B of the brief gives expected heights,
but a PROTO is a mesh, and the generator's reference ray-caster models every
body as the box or cylinder its manifest records. Where the two disagree, W3
fails -- not because the world is wrong, but because the description of it is.

So: put one of each asset alone in an empty arena, fly the drone around it in
a ring, and keep the beams that hit it. The hit points, rotated into the
asset's own frame, give its measured footprint at the scan plane:

* ``half_x`` / ``half_y``  the axis-aligned half-extents of the hit cloud
* ``radius``               the largest distance from the asset's centre

Writes JSON for ``scripts/probe_assets.py`` to tabulate.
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

from benchworlds import validate as V                    # noqa: E402
from benchworlds.model import CRUISE_ALTITUDE_M, LIDAR_RANGE_M   # noqa: E402

from controller import Supervisor                        # noqa: E402

#: Ring of viewpoints around each asset, and how far out.
BEARINGS = 12
STANDOFF_M = 2.6


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, required=True,
                        help="JSON written by scripts/probe_assets.py")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)

    plan = json.loads(args.plan.read_text(encoding="utf8"))
    robot = Supervisor()
    ts = int(robot.getBasicTimeStep())
    drone = robot.getFromDef("DNS_DRONE")
    lidar = robot.getDevice("lidar")
    lidar.enable(ts)
    robot.step(ts)

    bearings = V.scan_bearings(int(lidar.getHorizontalResolution()))
    results = []

    for asset in plan["assets"]:
        centre = np.asarray(asset["xy"], float)
        yaw = float(asset["yaw_rad"])
        # Only beams landing near this asset count; everything else is the
        # arena floor or wall, which would otherwise dominate the cloud.
        window = float(asset["window_m"])
        cloud = []
        hits = 0
        for k in range(BEARINGS):
            angle = 2.0 * math.pi * k / BEARINGS
            eye = centre + STANDOFF_M * np.array([math.cos(angle), math.sin(angle)])
            x, y = V.to_webots(eye)
            drone.getField("translation").setSFVec3f([x, y, CRUISE_ALTITUDE_M])
            drone.getField("rotation").setSFRotation([0.0, 0.0, 1.0, 0.0])
            drone.resetPhysics()
            for _ in range(3):
                drone.getField("translation").setSFVec3f([x, y, CRUISE_ALTITUDE_M])
                robot.step(ts)
            origin = np.asarray(V.to_dns(drone.getPosition()), float)
            image = np.asarray(lidar.getRangeImage(), float)
            good = np.isfinite(image) & (image < LIDAR_RANGE_M - 1e-6)
            points = origin + image[good, None] * np.stack(
                (np.cos(bearings[good]), np.sin(bearings[good])), axis=-1)
            near = points[np.linalg.norm(points - centre, axis=1) <= window]
            hits += len(near)
            cloud.extend(near.tolist())

        entry = {"asset": asset["asset"], "proto": asset["proto"],
                 "expected": asset["expected"], "hit_points": hits,
                 "xy": [round(float(v), 3) for v in centre]}
        if len(cloud) >= 12:
            local = np.asarray(cloud, float) - centre
            c, s = math.cos(-yaw), math.sin(-yaw)
            rotated = local @ np.array([[c, -s], [s, c]]).T
            entry["measured"] = {
                "half_x_m": round(float(np.abs(rotated[:, 0]).max()), 4),
                "half_y_m": round(float(np.abs(rotated[:, 1]).max()), 4),
                "radius_m": round(float(np.linalg.norm(local, axis=1).max()), 4),
                "p95_radius_m": round(
                    float(np.percentile(np.linalg.norm(local, axis=1), 95)), 4),
            }
        else:
            entry["measured"] = None
            entry["note"] = "too few beams hit this asset to measure it"
        results.append(entry)
        print(f"PROBE {asset['asset']:<22} hits={hits:<5} "
              f"{entry['measured'] or 'not measurable'}", flush=True)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"assets": results}, indent=1) + "\n", encoding="utf8")
    print(f"PROBE wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
