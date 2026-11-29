"""W8 sub-test 1: can the drone see itself?

The LiDAR is a rendering sensor, so it sees any visible geometry -- including
the airframe it is bolted to. That is the one way a purely visual change to the
drone could corrupt a measurement, so it is tested directly: put the drone in
an empty world with nothing within 6 m, and no beam may report anything close.

In an empty world the only thing a short return can be is the drone. The
threshold is 0.30 m, well beyond the 0.18 m collision radius and the 0.045 m
LiDAR housing, so a real self-hit cannot hide under it.

Two mount models are checked, because they fail differently:

``stabilised``   the mount is counter-rotated to hold the scan plane level, so
                 the plane never meets the floor. **No beam may return at all**:
                 every one must be at or beyond maxRange.
``body-fixed``   the mount tilts with the airframe, so at 0.45 rad the plane
                 cuts the floor at about 1.0/tan(0.45) = 2.0 m. Floor hits are
                 therefore expected and correct; only self-hits are failures.

Nine attitudes are forced through the supervisor: roll and pitch each in
{-0.45, 0, +0.45} rad, the tilt limit the autopilot is allowed.

Usage::

    python scripts/with_webots.py --world worlds/_w8_empty_true.wbt \\
        tests/client_w8_selfscan.py -- --out <file> --label detailed
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from controller import Supervisor  # noqa: E402

SELF_HIT_M = 0.30
TILTS = (-0.45, 0.0, 0.45)


def axis_angle(roll: float, pitch: float) -> list[float]:
    """Roll about +x then pitch about +y, as one axis-angle rotation."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    # quaternion product q_pitch * q_roll
    w = cp * cr
    x = cp * sr
    y = sp * cr
    z = sp * sr
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-12:
        return [0.0, 0.0, 1.0, 0.0]
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    return [x / norm, y / norm, z / norm, angle]


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--label", required=True, help="detailed or plain")
    parser.add_argument("--hover-s", type=float, default=10.0)
    args = parser.parse_args(argv)

    robot = Supervisor()
    ts = int(robot.getBasicTimeStep())
    drone = robot.getFromDef("DNS_DRONE")
    lidar = robot.getDevice("lidar")
    lidar.enable(ts)
    max_range = lidar.getMaxRange()
    robot.step(ts)

    translation = drone.getField("translation")
    rotation = drone.getField("rotation")
    # The DNS_LIDAR_MOUNT node is an internal PROTO DEF and is read-only --
    # Webots raises on a write (tests/client_gimbal_probe.py established that).
    # The exposed lidarMountRotation field is the writable path, and it is what
    # dns/autopilot.py drives for the stabilised mount.
    mount_rotation = drone.getField("lidarMountRotation")
    if mount_rotation is None:
        raise SystemExit("the drone PROTO has no lidarMountRotation field")
    home = list(translation.getSFVec3f())

    def scan() -> list[float]:
        robot.step(ts)
        return list(lidar.getRangeImage())

    results = {"label": args.label, "max_range_m": max_range,
               "self_hit_threshold_m": SELF_HIT_M, "cases": []}

    def record(mode: str, roll: float, pitch: float, ranges: list[float]) -> None:
        close = [r for r in ranges if r is not None and r <= SELF_HIT_M]
        returns = [r for r in ranges if r is not None and r < max_range - 1e-6]
        results["cases"].append({
            "mount": mode, "roll_rad": round(roll, 3), "pitch_rad": round(pitch, 3),
            "beams": len(ranges), "self_hits": len(close),
            "nearest_m": round(min(close), 4) if close else None,
            "returns_below_max": len(returns),
            "nearest_return_m": round(min(returns), 4) if returns else None,
        })

    for mode in ("stabilised", "body-fixed"):
        # Hover first: the drone is pinned level and left alone, which is the
        # state every episode starts in.
        translation.setSFVec3f(home)
        rotation.setSFRotation([0.0, 0.0, 1.0, 0.0])
        mount_rotation.setSFRotation([0.0, 1.0, 0.0, 0.0])
        drone.resetPhysics()
        steps = max(1, int(args.hover_s * 1000.0 / ts))
        worst: list[float] = []
        for _ in range(steps):
            translation.setSFVec3f(home)
            rotation.setSFRotation([0.0, 0.0, 1.0, 0.0])
            ranges = scan()
            if ranges:
                close = [r for r in ranges if r <= SELF_HIT_M]
                if close:
                    worst = ranges
        record(mode, 0.0, 0.0, worst or scan())

        for roll in TILTS:
            for pitch in TILTS:
                translation.setSFVec3f(home)
                rotation.setSFRotation(axis_angle(roll, pitch))
                # The stabilised mount cancels the airframe attitude; the
                # body-fixed mount keeps identity and tilts with it.
                if mode == "stabilised":
                    mount_rotation.setSFRotation(axis_angle(-roll, -pitch))
                else:
                    mount_rotation.setSFRotation([0.0, 1.0, 0.0, 0.0])
                drone.resetPhysics()
                for _ in range(3):
                    translation.setSFVec3f(home)
                    rotation.setSFRotation(axis_angle(roll, pitch))
                    robot.step(ts)
                record(mode, roll, pitch, scan())

    problems = []
    for case in results["cases"]:
        if case["self_hits"]:
            problems.append(f"{case['mount']} roll {case['roll_rad']} pitch "
                            f"{case['pitch_rad']}: {case['self_hits']} beam(s) at "
                            f"<= {SELF_HIT_M} m, nearest {case['nearest_m']} m")
        if case["mount"] == "stabilised" and case["returns_below_max"]:
            problems.append(f"stabilised roll {case['roll_rad']} pitch "
                            f"{case['pitch_rad']}: {case['returns_below_max']} beam(s) "
                            f"returned below maxRange in an empty world "
                            f"(nearest {case['nearest_return_m']} m)")
    results["problems"] = problems
    results["pass"] = not problems

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(results, indent=1) + "\n", encoding="utf8")
    print(f"W8-1 {args.label}: {'pass' if results['pass'] else 'FAIL'} "
          f"({len(results['cases'])} cases)")
    for problem in problems[:6]:
        print(f"    - {problem}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
