# LiDAR processing v1.0.0 on the 60 archived Phase 1 runs

Her validation, re-run here with `python scripts/check_lidar_processing.py --set v2`. Her package is imported as delivered; nothing of hers was edited.

| | Tao Wan | Here |
|---|---|---|
| Runs | 60 | 60 |
| Frames | 2,624 | 2,624 |
| Frames changed | 1 | 1 |
| Latency, mean | 4.206 µs | 7.646 µs |
| Latency, p95 | 6.3 µs | 9.4 µs |

The latency was measured on a different machine (AMD64 Family 23 Model 113 Stepping 0, AuthenticAMD, Python 3.15.2), so the two columns are not expected to match. Even the slowest frame here, 73.7 µs, is a small fraction of the 0.2 s command step.

## The one frame that changes

`L00_B_reactive_v00`, step 38, sector 10: 0.053567 m becomes `(0.0, False)` — unknown, not a distance.

## What that sector really was

| How the truth is measured | Range |
|---|---|
| Her method: 60 bearings across sector 10 (285°–315°), nearest | **3.9303 m** |
| `dns.sensing.geometric_scan`, the sub-rays W3 uses | 4.04 m |
| The sector's centre ray alone | 4.3837 m |
| What the LiDAR recorded | 0.053567 m |

Her reported figure is 3.9303 m, and her method reproduces here to four decimal places. The three ways of measuring differ because they sample the 30° sector at different densities; all of them put the nearest real surface about 4 m away, so the recorded reading is wrong by roughly that much.

## What this does not say

The archive holds packed sectors only, so it still cannot name the beam behind the reading. The v3.2 raw scans (`results/bench_v3/raw_scans_v3.2/`) keep every beam, which is what her open question needs.
