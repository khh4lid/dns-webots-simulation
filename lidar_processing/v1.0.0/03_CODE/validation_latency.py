"""Measure LiDAR Processing v1.0 latency on the repository's recorded data.

Run from the repo root (or set DNS_REPO_ROOT to the checkout):

    python validation_latency.py

Prints mean / p95 / max microseconds per frame and the number of corrected
frames. Requires numpy and the sensor package on PYTHONPATH.
"""
from __future__ import annotations

import glob
import os
import time
from pathlib import Path

import numpy as np

from sensor.processing_v1 import correct_sectors

ROOT = Path(os.environ.get("DNS_REPO_ROOT", Path.cwd()))
RUNS = ROOT / "results" / "v2_S6" / "runs"


def main() -> None:
    files = sorted(glob.glob(str(RUNS / "*" / "lidar.npz")))
    if not files:
        raise SystemExit(f"no lidar.npz found under {RUNS}")
    latency_us: list[float] = []
    corrected = 0
    frames = 0
    for path in files:
        data = np.load(path)
        ranges, valid = data["sector_ranges_m"], data["sector_valid"]
        for t in range(len(ranges)):
            prev_r, prev_v = (ranges[t - 1], valid[t - 1]) if t else (None, None)
            start = time.perf_counter()
            out = correct_sectors(ranges[t], valid[t], prev_r, prev_v)
            latency_us.append((time.perf_counter() - start) * 1e6)
            frames += 1
            corrected += bool(out.rejected_sectors)
    a = np.asarray(latency_us)
    print(f"runs={len(files)} frames={frames} corrected_frames={corrected}")
    print(f"latency_us mean={a.mean():.3f} p50={np.percentile(a, 50):.3f} "
          f"p95={np.percentile(a, 95):.3f} max={a.max():.3f}")


if __name__ == "__main__":
    main()
