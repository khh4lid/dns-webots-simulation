# LiDAR processing contribution — hy (Tao Wan)

**Owner:** hy · **Version pinned for integration: 1.0.0** · **Label:** sensor

> [!NOTE]
> Khaled owns sensor mounting/configuration; this document and `sensor/`
> own raw sensor **processing**. No existing file under `dns/`, `protos/`,
> `config/`, `worlds/` or Spencer's PPO package is modified.

## What was added

| Path | Purpose |
|---|---|
| `sensor/lidar_processing.py` | Range image → beams → 12 sectors, numpy only |
| `sensor/handoff.py` | Two-frame `fixed-yaw-frd-sectors-v1` builder + decoder for v2/legacy capture JSON |
| `sensor/processing_v1.py` | Versioned v1.0 correction for the reproduced false short returns |
| `sensor/tests/` | 21 offline tests (no Webots / GPU / PPO run needed) |
| `tests/client_hy_capture.py` | Fixed capture client: `v2-no-return-mask`, no `inf → 0.0` loss |
| `validation_latency.py` | Latency benchmark over all archived `lidar.npz` runs |
| `sensor/README.md`, `sensor/CHANGELOG.md` | Usage and version history |

## Interface implemented

Input: Webots `Lidar.getRangeImage()`, name `"lidar"`. Output: 12 nearest
sector distances (m) + 12 validity flags in the DNS frame.

| Property | Value | Source in this repository |
|---|---|---|
| Beams | 720 over 360°, 0.5° spacing, read at run time | `docs/team/FOR_SENSOR_TEAM.md`, `protos/DnsQuadcopter.proto` |
| Range cap / min | 5.0 m / 0.05 m | PROTO, asserted against scenario |
| Sectors | 12 × 30°, 0=front, 3=right, 6=back, 9=left | `navigation.SECTORS`, verified per layout |
| Bearing map | `+2*pi*i/n + pi` (direction +1, offset +180°) | measured by `dns/sensing.py::fit_lidar_mapping`; `results/calibration.json`: RMS **0.01468 m**, 641 finite beams |
| Scan plane | 1.14 m above floor, ideal gimbal | `docs/team/FOR_SENSOR_TEAM.md` |
| Command period | 0.2 s (25 × 8 ms physics steps) | `dns/spencer_link.py::DT` |
| Observation | 52 features = 4 + 4×12 | `dns/spencer_link.py::OBS_DIM` |

## Processing rules

1. Read the beam count from `getHorizontalResolution()`; never hard-code 720.
2. `valid = ~isnan(distance)`. `inf` (beyond max range) stays valid and packs
   as `(5.0, True)` = observed clear. `NaN` is dropped.
3. Bin with the unmodified nearest-return rule; sector with no valid beam is
   `(0.0, False)` = *unknown*, **not** a near obstacle.
4. Validate before handoff: `valid=False` must carry `range=0`.
5. Two consecutive frames are 0.2 s apart; the previous frame is what lets
   PPO perceive moving obstacles.

## Verification evidence

- Parity function compares this module with `dns.sensing.lidar_scan` and
  Spencer's `pack_scan`: clean result is zero absolute difference and zero
  flag mismatches.
- Offline tests read `results/v2_S6/runs/*/lidar.npz` (60 recorded runs) and
  assert the 12-sector encoding on every sampled frame.
- Live two-frame packets (720 raw beams per frame) pass the structural check
  and Spencer's `handoff.py` (`PASS: command, timing, 52 features, reward,
  and episode flags`).
- Independent accuracy against a 720-bearings analytic ray caster: cart sector
  MAE **0.01935 m** over 650 samples, `results/v2_S6/lidar_cart_consistency.csv`.

## 0.0536 m anomaly — reproduced and handled in v1.0

Khaled flagged v1 L00 Mode B: sensed clearance 0.0536 m vs the documented
0.62 m ground truth. Offline reproduction from
`results/v2_S6/runs/L00_B_reactive_v00/lidar.npz` localises it to **step 38,
t = 7.6 s, sector 10 (300°)**: measured 0.0536 m vs a full-sector analytic ray
cast of **3.9303 m**. It is the only valid sector below 0.08 m across all 60
archived runs; neighbouring frames agree with the analytic truth within ~0.01 m.
The value sits at the Webots near clip (`minRange = 0.05 m`) and inside the
0.18 m airframe radius, so v1.0 treats a valid sub-floor return with no
collision flag as a false self/short return and marks it `(0.0, False)` =
unknown. It never substitutes an invented distance.

The **physical beam** responsible cannot be named from the archive because
`lidar.npz` stores only packed sectors, not raw `getRangeImage()` beams. Logging
raw scans in a rerun remains an open item for Khaled.

## Integration steps for Khaled

1. Review/merge this branch; pin **version 1.0.0** beside the run manifest.
2. Keep `dns/sensing.lidar_scan()` as the base pipeline. After it returns, call
   `sensor.processing_v1.correct_sectors(ranges, valid, prev_ranges, prev_valid,
   collision)` before `navigation.validate()` / `observation()`. Clean sectors
   are returned bit-for-bit unchanged.
3. Use `tests/client_hy_capture.py` for new captures (`raw_beam_encoding:
   v2-no-return-mask`). Old v1 JSON files remain readable through
   `sensor.handoff.decode_raw_beams()`.
4. Rerun `L00_B / reactive / variant 0` and confirm step 38 sector 10 becomes
   `(0.0, False)`, then rerun the S6 suite with version 1.0.0 recorded.

## Test command

```powershell
python -m unittest sensor.tests.test_lidar_processing sensor.tests.test_processing_v1 sensor.tests.test_capture_serialization -v
# Ran 21 tests ... OK (skipped=1)
```
