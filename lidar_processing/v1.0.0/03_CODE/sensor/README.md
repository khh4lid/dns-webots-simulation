# LiDAR processing — hy (sensor owner)

**Version 1.0.0** · self-contained · numpy only · no Webots or PPO needed to test.

This is the sensor owner's processing contribution to the shared DNS
repository. It implements the LiDAR pipeline that feeds Spencer's PPO, behind a
version string Khaled can pin when he integrates it into Webots.

## Why a package here

Khaled's note in `docs/team/FOR_SENSOR_TEAM.md` owns sensor **mounting and
configuration**; this package owns raw sensor **processing**. It does not edit
`dns/`, `protos/`, `config/`, `worlds/` or any PPO code. The swap point remains
`dns/sensing.lidar_scan`; Khaled can call `sensor.process_range_image()` from
there or keep his equivalent — both are byte-identical (see parity below).

## What it does

```
Webots Lidar.getRangeImage()  ->  12 sector ranges + 12 validity flags
```

1. `LidarConfig.from_device(lidar)` reads the beam count at run time — never
   hard-coded. `LidarConfig.calibrated(n)` supplies the measured bearing map
   (`direction=+1`, `offset=+pi`); the recorded RMS is **0.01468 m** over 641
   finite beams in `results/calibration.json`.
2. `range_image_to_beams()` applies the validity rule: `NaN` dropped, `inf`
   kept as "observed clear", finite clipped to 5 m.
3. `pack_sectors()` bins to 12 × 30° sectors, nearest valid return wins.
4. `validate_sector_frame()` rejects the one corrupting case: an unknown
   sector carrying a non-zero distance.
5. `sensor.handoff` builds and checks the two-frame `fixed-yaw-frd-sectors-v1`
   packet Spencer validates, and decodes both v2 and legacy capture JSON.
6. `sensor.processing_v1.correct_sectors()` applies the evidence-driven v1.0
   correction to false short returns, marking them unknown rather than
   inventing a distance.

Sector order: **0 = front, 3 = right, 6 = back, 9 = left**.

## Parity — no drift from the running pipeline

`spencer_parity(image, config)` compares this implementation with
`dns.sensing.lidar_scan` and Spencer's `pack_scan` at run time. A clean result
is `max_abs_diff == 0` and `valid_mismatches == 0`. It degrades gracefully when
those dependencies are absent, so this package is testable on its own.

## Test

```powershell
# from the repository root
python -m unittest sensor.tests.test_lidar_processing sensor.tests.test_processing_v1 sensor.tests.test_capture_serialization -v
# expected: Ran 21 tests ... OK (skipped=1)
```

The suite checks the cardinal sectors, `inf`/`NaN` handling, the exact encoding
rule, recorded sectors from `results/v2_S6/runs/*/lidar.npz`, the live capture
packet when present, and parity with the live functions when importable.

## Capturing new handoffs — do not serialise `inf` as `0.0`

An earlier capture client wrote Webots `inf` (beyond max range) as `0.0` in
`provenance.raw_beams[*].distances_m`. That loses the "observed clear" meaning:
replaying those beams through the pipeline gives sectors of 0 m instead of
5 m. When writing new captures, keep `inf` as a JSON non-finite value or emit a
parallel `no_return` mask; never collapse it to zero. `minRange` is 0.05 m, so a
genuinely valid 0.0 return cannot occur, which is why the offline test can safely
restore legacy zeroes to `inf`.

## Integration note for Khaled

Version to pin: **1.0.0**. Only `sensor/` and `docs/team/SENSOR_PROCESSING_HY.md`
are added; no existing environment file is changed. Rerun the simulations after
integrating and record this version beside the results.
