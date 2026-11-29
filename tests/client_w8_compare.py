"""W8 sub-tests 2, 3 and 5: record one run so TRUE and FALSE can be compared.

The drone's looks cannot be switched inside a running world, so each variant is
a separately generated world that differs in nothing but ``detailedVisual``.
This client records a fingerprint of one variant; ``scripts/run_w8.py`` runs it
twice and diffs the two files.

What is recorded
----------------
``scans``       the full 720-beam range image at 8 fixed poses (sub-test 2)
``trajectory``  the pose after each of 100 identical velocity commands,
                 20 s at 0.2 s (sub-test 3)
``timing``      simulated seconds per wall-clock second (sub-test 5)

The command sequence is a fixed analytic function of the step index, so both
runs are driven identically without needing a policy.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import validate as V                       # noqa: E402
from benchworlds.model import COMMAND_PERIOD_S, CRUISE_ALTITUDE_M   # noqa: E402

from controller import Supervisor                           # noqa: E402


def command(step: int) -> tuple[float, float]:
    """A fixed, repeatable manoeuvre: a slow lissajous inside +-1."""
    t = step * COMMAND_PERIOD_S
    return (0.6 * math.sin(0.5 * t), 0.45 * math.sin(0.31 * t + 0.7))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--label", required=True)
    parser.add_argument("--steps", type=int, default=100)
    args = parser.parse_args(argv)

    manifest = json.loads(args.manifest.read_text(encoding="utf8"))
    robot = Supervisor()
    ts = int(robot.getBasicTimeStep())
    drone = robot.getFromDef("DNS_DRONE")
    lidar = robot.getDevice("lidar")
    lidar.enable(ts)
    robot.step(ts)

    translation = drone.getField("translation")
    rotation = drone.getField("rotation")

    def pin(xy, altitude=CRUISE_ALTITUDE_M):
        x, y = V.to_webots(xy)
        translation.setSFVec3f([x, y, float(altitude)])
        rotation.setSFRotation([0.0, 0.0, 1.0, 0.0])

    # -- sub-test 2: scans at fixed poses -----------------------------------
    poses = V.w3_poses(manifest)[:8]
    scans = []
    for pose in poses:
        pin(pose["xy"])
        drone.resetPhysics()
        for _ in range(3):
            pin(pose["xy"])
            robot.step(ts)
        pin(pose["xy"])
        robot.step(ts)
        image = lidar.getRangeImage()
        scans.append({"xy": [round(v, 4) for v in pose["xy"]],
                      "ranges": [float(r) for r in image]})

    # -- sub-test 3: the same commands, and sub-test 5: the timing ----------
    # Driven through the autopilot, because that is the only path a velocity
    # command ever takes; a kinematic teleport would not exercise the mass or
    # inertia the visual change must not touch.
    from dns.backend import WebotsBackend                   # noqa: E402

    backend = WebotsBackend(V.scenario_for(manifest), robot=robot)
    backend.reset(0, manifest["tier"])
    trajectory = []
    wall0 = time.perf_counter()
    sim0 = robot.getTime()
    for step in range(args.steps):
        ax, ay = command(step)
        backend.advance(np.array([ax * 1.2, ay * 1.2]), COMMAND_PERIOD_S)
        position = drone.getPosition()
        trajectory.append([round(float(v), 9) for v in position])
    wall = time.perf_counter() - wall0
    sim = robot.getTime() - sim0

    out = {"label": args.label, "world": manifest["world"], "tier": manifest["tier"],
           "beams": len(scans[0]["ranges"]) if scans else 0,
           "scans": scans, "trajectory": trajectory,
           "timing": {"sim_s": round(sim, 3), "wall_s": round(wall, 3),
                      "real_time_factor": round(sim / wall, 4) if wall > 0 else None}}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out) + "\n", encoding="utf8")
    print(f"W8-cmp {args.label}: {len(scans)} scans, {len(trajectory)} steps, "
          f"rtf {out['timing']['real_time_factor']}x")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
