# `lidar_processing/` — Tao Wan's LiDAR processing, as delivered

LiDAR processing **v1.0.0**, written by **Tao Wan** (she signs her files `hy`),
delivered on 9 December 2026 and added here unmodified. It takes the 12-sector
scan this repository already produces and marks a reading that cannot be real as
*unknown*, rather than inventing a distance for it.

**It is opt-in.** Nothing changes unless a run asks for it:

```python
from dns import sensing
ranges, valid = sensing.lidar_scan(range_image, mapping)                       # today
ranges, valid = sensing.lidar_scan(range_image, mapping,
                                   processing="lidar_processing-1.0.0")        # with hers
```

`None` is the default. Phase 1 and `reproduce.py` stay on `None`, so every
recorded Phase 1 number is reproduced exactly as before.

| | |
|---|---|
| **Her files** | [`v1.0.0/`](v1.0.0/), exactly as delivered, with [`SHA256SUMS`](SHA256SUMS) over every one |
| **Our adapter** | [`dns/lidar_processing.py`](../dns/lidar_processing.py) — refuses to run unless the version is 1.0.0 and every hash matches |
| **Our test** | [`tests/test_lidar_processing.py`](../tests/test_lidar_processing.py), no Webots needed |
| **Her guide** | [`v1.0.0/04_TEAM_DOC/docs/team/SENSOR_PROCESSING_HY.md`](v1.0.0/04_TEAM_DOC/docs/team/SENSOR_PROCESSING_HY.md) |
| **Our start page for her** | [`docs/team/FOR_SENSOR_TEAM.md`](../docs/team/FOR_SENSOR_TEAM.md) |

## What it does

Two rules, each tied to a piece of evidence, applied to one already-packed
12-sector frame:

| Rule | When it fires | What it does |
|---|---|---|
| `self_return_floor` | a valid sector reads closer than 0.18 m, the airframe's `collisionRadius`, and no collision is flagged | marks the sector `(0.0, False)` — unknown |
| `temporal_spike` | the same sector read 0.5 m or more one 0.2 s step earlier and has dropped by 0.6 m or more to below the floor | the same |

A rejected reading is never replaced by an invented distance, and every other
sector comes back bit for bit unchanged. She deliberately added nothing else:
the configured noise is 0.0, and the binning was already verified against the
analytic ray cast.

## How it fits our sensor

Her package reads the beam count at run time and carries its own copy of the
constants, so it loads without `dns/` or Spencer's package. Each row below is
our setting, what she assumed, and the bridge where one is needed. **Every
bridge lives in our adapter; none of her files were edited.**

| Our setting | Value | Her assumption | Matches? | Bridge |
|---|---|---|---|---|
| Beams | 720 over 360°. Each world sets `lidarResolution 720`; the PROTO's default is 360, so never assume it | `LidarConfig.resolution` is read from `getHorizontalResolution()`, and `range_image_to_beams` raises if the image disagrees | **yes** | none |
| Range | 5.0 m. No return is `inf` in Webots | `RANGE_M = 5.0`; `inf` is kept and packs as "observed clear to 5 m" | **yes** | none |
| Sectors | 12 × 30°, with order and bearings as `dns.sensing.sector_bearings_dns` | her own `bearings_dns()`, `direction=+1`, `offset=+π` — the map our `fit_lidar_mapping` measured | **yes** | none; her `spencer_parity()` reports the difference against our functions, and it is zero |
| Packing | Spencer's `pack_scan` gives `(range, valid)`; unknown is `(0.0, False)` (`dns/spencer_link.py`) | her `pack_sectors` implements the same nearest-return rule, and `validate_sector_frame` rejects an unknown sector carrying a distance | **yes** | none |
| Timing | One scan per 0.2 s step; the policy sees the last 2 frames | `DT_S = 0.2`; the `temporal_spike` rule uses exactly the previous frame, which the observation already carries | **yes** | the adapter holds the previous frame per episode and clears it at reset |
| Scan plane | A single plane at 1.14 m, with the drone at 1.0 m | documented at 1.14 m, ideal gimbal | **yes** | none |
| Old recordings | v2 JSON with `inf` written as 0.0; `lidar.npz` holds 12 sectors (`results/v2_S6/runs/`) | `decode_raw_beams()` restores a valid 0.0 to `inf`, which is sound because `minRange` is 0.05 m | **yes** | none; we read the packed sectors straight from the archive |
| New recordings | `results/bench_v3/raw_scans_v3.2/`: `range_m` (float32, `inf` kept), `no_return`, `t_s`, `pose_xy`, `yaw_rad`, the 12 packed sectors and the ray-cast truth | `decode_raw_beams()` expects `distances_m`, `valid` and `no_return` | **after a rename** | the adapter passes `range_m` as `distances_m` and supplies `valid`; the values themselves need no conversion, because we already keep `inf` |

Nothing in her package needed changing to make these fit.

## What we measured

`python scripts/check_lidar_processing.py --set v2` and `--set v3`, written to
[`results/lidar_processing/v1.0.0/`](../results/lidar_processing/v1.0.0/).

**Her own validation reproduces.** On the 60 archived Phase 1 runs: 60 runs,
2,624 frames, **exactly 1 frame changed** — the
same one, `L00_B_reactive_v00` step 38 sector
10, reading 0.053567 m. Her
method of measuring that sector's truth reproduces here to four decimals at
3.9303 m against her
3.9303 m. Latency is slower on this machine
(7.646 µs mean, 9.4 µs p95, against her
4.206 and 6.300), which is a different CPU, not a different result
([summary](../results/lidar_processing/v1.0.0/v2_runs/SUMMARY.md)).

**On the v3.2 worlds** (1,676 frames over the 20 raw-scan files):
35 frames and 82 sectors changed; the mean
sector error against the ray-cast truth falls in every file it changes anything in;
of 1,497 walker sightings it costs
2
([summary](../results/lidar_processing/v1.0.0/v3_worlds/SUMMARY.md)).

**The safety count is not zero,** and it splits in two:

- **20 frames where the drone really was inside
  0.18 m** of something. The reading was broadly right and was silenced anyway,
  because the A* follower flies through a kinematic walker without stopping and the
  recorder passed no collision flag. Her code has the escape —
  `correct_sectors(..., collision=True)` leaves such a frame alone — so **the harness
  must pass it** (D-39).
- **27 frames
  where the reading was false** but the sector still had a real surface between 0.2 m
  and 2 m. Refusing the reading is right; the cost is that the sector says *unknown*
  rather than naming the surface further out. This is the coverage loss her own
  limitations section predicts, measured here for the first time.

Every one of those frames is listed in the summary, with its world, time, sector,
truth, measurement and what was nearest.
