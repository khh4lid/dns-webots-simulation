# For Tao Wan — your processing is in, and what it does on the v3.2 worlds

## 1. What is ready for you

- **Your v1.0.0 is in the repository, exactly as you delivered it**, under
  [`lidar_processing/v1.0.0/`](../../lidar_processing/v1.0.0/), with a
  `SHA256SUMS` over all twenty files. Nothing of yours was edited.
- **It is pinned.** `dns/lidar_processing.py` refuses to run unless the version
  is 1.0.0 and every delivered file still matches its hash, so a result can
  always say exactly which code produced it.
- **It is opt-in,** and off by default:

  ```python
  ranges, valid = sensing.lidar_scan(image, mapping)                        # today
  ranges, valid = sensing.lidar_scan(image, mapping,
                                     processing="lidar_processing-1.0.0")   # yours
  ```

  The harness takes `--processing lidar_processing-1.0.0`, and the record says
  which was used.
- **How it fits our sensor,** row by row with the bridge for each:
  [`lidar_processing/README.md`](../../lidar_processing/README.md#how-it-fits-our-sensor).
  Every row matched without changing your code. The one bridge is a rename, and
  it lives in our adapter: our recordings call the beams `range_m` where your
  decoder expects `distances_m`.
- **The raw scans you asked for** are recorded:
  [`results/bench_v3/raw_scans_v3.2/`](../../results/bench_v3/raw_scans_v3.2/),
  20 files, 3.5 MB. Each frame holds `range_m` (float32, **`inf` kept**),
  `no_return`, `t_s`, `pose_xy`, `yaw_rad`, the twelve packed sectors, and the
  ray-cast truth for those sectors. The archive's missing beams are no longer a
  limit: the beam behind a spike can now be named.

### The 0.0536 m case

| | |
|---|---|
| Your figure for the analytic truth | **3.9303 m** |
| The same method, re-run here | **3.9303 m** — to four decimal places |
| `dns.sensing.geometric_scan`, the sub-rays W3 uses | 4.04 m |
| The sector's centre ray alone | 4.3837 m |
| What the LiDAR recorded | 0.053567 m |

The three ways of measuring differ only in how densely they sample the 30°
sector; all of them put the nearest real surface about 4 m away. Your count
reproduces exactly too: 1 frame changed in 2,624, in the run and step you named
([detail](../../results/lidar_processing/v1.0.0/v2_runs/SUMMARY.md)).

### What it does on the v3.2 worlds

Over 1,676 recorded frames
([detail](../../results/lidar_processing/v1.0.0/v3_worlds/SUMMARY.md)):

| | |
|---|--:|
| Frames changed | 35 |
| Sectors changed | 82 |
| Walker sightings in range | 1,497 |
| Walker sightings lost | 2 |
| Latency, mean / p95 | 10.0 / 13.2 µs |

**The safety count is 47, not zero**, and it splits in two:

- **20 frames where the drone really was inside 0.18 m** of something. The near
  reading was broadly right and was silenced anyway, because the recorder
  passed no collision flag and your `collision` escape could not fire. The
  harness now passes it (D-39); these frames are yours to leave alone by design.
- **27 where the near reading was false** but the sector still held a real
  surface between 0.2 m and 2 m. Refusing the reading is right; the cost is
  that the sector reads *unknown* instead of naming the surface further out.
  This is the coverage your own limitations section predicts, measured.

Every one of the 47 is listed with its world, time, sector, truth and
measurement.

## 2. How to start

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python tests/test_lidar_processing.py          # our contract test, 14 checks

cd lidar_processing/v1.0.0/03_CODE
DNS_REPO_ROOT=../../.. PYTHONPATH=../../.. python -m unittest     sensor.tests.test_lidar_processing sensor.tests.test_processing_v1     sensor.tests.test_capture_serialization
# Ran 21 tests ... OK (skipped=1)
```

Your suite needs `DNS_REPO_ROOT` to find the recorded runs; without it four
more tests skip, which is why running it from your folder alone reports five
skips rather than one. The remaining skip is the live capture, which lives in
your `06_LIVE_CAPTURE/` rather than in `results/`.

To measure a change you make:

```bash
python scripts/check_lidar_processing.py --set v2    # the archived runs
python scripts/check_lidar_processing.py --set v3    # the v3.2 recordings
```

## 3. Your next task

From the research plan,
[WP-SENS](../RESEARCH_PLAN.md#wp-sens-lidar-processing-tao-wan):

2. **Extended representation (output 2).** Finer bins, and motion cues from
   consecutive scans — frame differences, or clustered moving returns — with
   per-bin validity. The raw scans now carry everything this needs.
3. **The uncertainty model (O6):** Gaussian range noise, beam dropout, fewer
   usable returns at range, and a body-fixed mount that tilts with the drone
   instead of today's ideal gimbal.
5. **The forward-only mask for E7:** keep only the front 90° of the scan, the
   field of view of the benchmark's camera.

**Done when:** "sensor v3 passes its contract test, matches today's sectors on
the logged runs (output 1), and comes with a documented noise model and its
parameters." The first two hold for 1.0.0; the noise model is what is left.

## 4. What to send back

A folder the same way, with the version number raised: everything it needs to
run, no edits expected to anything of ours, and a note of what changed. We hash
it, pin it, and the switch takes the new name. If a bridge is needed, tell us
what the field is called and we write it on our side.

## 5. Questions

Khaled ([@khh4lid](https://github.com/khh4lid)). Open an issue on the repository, or ask directly.

