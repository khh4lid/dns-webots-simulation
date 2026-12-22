"""hy's live capture: two consecutive real Webots LiDAR frames.

Runs as an external client through scripts/with_webots.py. It loads a real
DNS world, lets WebotsBackend produce two consecutive 0.2 s frames from the
720-beam Lidar (getRangeImage -> calibrated bearings -> Spencer's pack_scan),
then writes a fixed-yaw-frd-sectors-v1 handoff packet plus the raw beams.

Run from repo root::

    python scripts/with_webots.py --world worlds/DNS_L00_C.wbt \
        --port 1240 tests/client_hy_capture.py -- \
        --layout L00 --mode C --variant 0 --out results/hy_capture.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from dns.scenario import Scenario                        # noqa: E402
from dns.backend import WebotsBackend                    # noqa: E402
from dns.sensing import LidarMapping                     # noqa: E402
from dns.spencer_link import (                           # noqa: E402
    DT, RANGE, SECTORS, SPEED, SCHEMA, Frame, Navigation, observation,
    pack_scan, find_ppo_dir,
)

SCENARIOS = ROOT / "config" / "scenarios"
TEST_START = 200_000_000


def serial(frame: Frame) -> dict:
    return {k: (v.tolist() if isinstance(v, np.ndarray) else v)
            for k, v in vars(frame).items()}


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--layout", default="L00")
    p.add_argument("--mode", default="C", choices=("B", "C"))
    p.add_argument("--variant", type=int, default=0)
    p.add_argument("--action", nargs=2, type=float, default=[0.5, -0.25])
    p.add_argument("--out", type=Path, default=ROOT / "results" / "hy_capture.json")
    args = p.parse_args()

    scenario = Scenario.load(SCENARIOS / f"{args.layout}_{args.mode}.json")
    backend = WebotsBackend(scenario)
    env = Navigation(backend)
    action = np.asarray(args.action, dtype=float)
    seed = TEST_START + args.variant
    scene = "moving" if args.mode == "C" else "static"

    obs0, _ = env.reset(seed, scene)
    frame0 = backend.record
    # The LiDAR image is taken by _build() inside reset(); read it now before
    # advancing so it is the scan that produced frame0.
    mapping = LidarMapping.calibrated(backend.lidar.getHorizontalResolution())
    bearings = mapping.bearings_dns()
    image0 = np.asarray(backend.lidar.getRangeImage(), dtype=float)

    obs1, reward, term, trunc, info = env.step(action)
    frame1 = backend.record
    image1 = np.asarray(backend.lidar.getRangeImage(), dtype=float)

    def raw(image, packed_ranges, packed_valid):
        # Serialisation contract (v2): keep JSON strictly finite and record
        # Webots `inf` (no return beyond maxRange) in a separate mask. The old
        # version wrote inf as 0.0, which replays as a phantom near obstacle.
        valid = ~np.isnan(image)
        no_return = np.isposinf(image) & valid
        # NaN beams carry no distance; 0.0 is only a placeholder (valid=False).
        distances = np.where(np.isfinite(image), np.clip(image, 0.0, RANGE), 0.0)
        distances = np.where(valid, distances, 0.0)
        return {
            "angles_rad": bearings.tolist(),
            "distances_m": distances.tolist(),
            "no_return": no_return.tolist(),
            "valid": valid.tolist(),
            "packed_ranges": np.asarray(packed_ranges).tolist(),
            "packed_valid": np.asarray(packed_valid).tolist(),
        }

    raw0 = raw(image0, frame0.ranges, frame0.valid)
    raw1 = raw(image1, frame1.ranges, frame1.valid)

    # Cross-check: our own pack_scan on the live raw image must equal the
    # sectors WebotsBackend produced from the same scan.
    for image, packed in ((image0, frame0), (image1, frame1)):
        v = ~np.isnan(image)
        c = np.where(np.isfinite(image), np.clip(image, 0.0, RANGE), np.inf)
        r, s = pack_scan(bearings, c, v)
        np.testing.assert_allclose(r, packed.ranges, atol=1e-9)
        np.testing.assert_array_equal(s, packed.valid)

    f0 = Frame(time_s=frame0.time_s, xy=np.asarray(frame0.xy),
               goal_xy=np.asarray(frame0.goal_xy), velocity=np.asarray(frame0.velocity),
               ranges=np.asarray(frame0.ranges), valid=np.asarray(frame0.valid),
               collision=bool(frame0.collision))
    f1 = Frame(time_s=frame1.time_s, xy=np.asarray(frame1.xy),
               goal_xy=np.asarray(frame1.goal_xy), velocity=np.asarray(frame1.velocity),
               ranges=np.asarray(frame1.ranges), valid=np.asarray(frame1.valid),
               collision=bool(frame1.collision))

    packet = {
        "schema": SCHEMA,
        "source": "webots-dns-LIVE",
        "scenario": f"{args.layout}_{args.mode}",
        "dynamics": scenario.dynamics_mode,
        "sensing": "lidar",
        "lidar_mount": scenario.lidar_mount_mode,
        "lidar_beams": int(mapping.resolution),
        "webots_version": "R2025a",
        "seed": seed,
        "scene": scene,
        "frames": [serial(f0), serial(f1)],
        "commanded_velocity_mps": (action * SPEED).tolist(),
        "action": action.tolist(),
        "expected": {
            "reset_obs": obs0.tolist(),
            "next_obs": obs1.tolist(),
            "reward": float(reward),
            "terminated": bool(term),
            "truncated": bool(trunc),
            "outcome": info["outcome"],
        },
        "provenance": {
            "bearing_map": mapping.to_dict(),
            "raw_beams": [raw0, raw1],
            "raw_beam_encoding": "v2-no-return-mask",
            "note": ("Live Webots getRangeImage() at runtime-read beam count, "
                     "converted with Khaled's measured mapping and Spencer's "
                     "unmodified pack_scan. distances_m holds only finite "
                     "values; no_return=True marks an inf/no-return beam "
                     "(observed clear), valid=False marks a dropped NaN beam."),
        },
    }

    out = args.out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(packet, indent=2), encoding="utf8")
    print(f"[hy-capture] world={args.layout}_{args.mode} beams={mapping.resolution} "
          f"gap={f1.time_s - f0.time_s:.6f}s outcome={info['outcome']}")
    print(f"[hy-capture] reset_obs={len(obs0)} next_obs={len(obs1)} reward={reward:.4f}")
    print(f"[hy-capture] wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
