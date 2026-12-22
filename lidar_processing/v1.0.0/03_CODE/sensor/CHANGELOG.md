# Changelog — LiDAR processing (hy)

## 1.0.0 — initial contribution

- Self-contained range-image → 12-sector pipeline (`sensor/lidar_processing.py`),
  numpy only, no import of `dns/` or Spencer's PPO package.
- `LidarConfig` reads beam count at run time via `getHorizontalResolution()`;
  carries the measured `direction=+1`, `offset=+pi` bearing map.
- Explicit `inf` (observed clear to 5 m) and `NaN`/unknown (`range=0,
  valid=False`) handling with a validator that rejects the corrupting case.
- `sensor.handoff`: two-frame `fixed-yaw-frd-sectors-v1` builder and structural
  checker (schema, 0.2 s timing, 12-sector encoding, 52 features).
- `spencer_parity()` optional runtime diff against `dns.sensing.lidar_scan` and
  `navigation.pack_scan`.
- Offline unit tests against recorded `lidar.npz` runs and the live capture.
- Teammate-facing guide at `docs/team/SENSOR_PROCESSING_HY.md`.

### 1.0.0 — validation and capture fix (2026-12-09)

- Added `sensor/processing_v1.py`: narrow `self_return_floor` and
  `temporal_spike` rules; reproduced anomaly becomes `(0.0, False)`; clean
  sectors are unchanged.
- Added `sensor.handoff.decode_raw_beams()` with `v2-no-return-mask` support and
  legacy `inf → 0.0` restoration; fixed `tests/client_hy_capture.py`.
- Added 11 tests (7 processing + 4 serialization); full suite is 21 tests,
  `OK (skipped=1)`. Measured latency: mean 4.206 µs, p95 6.300 µs per frame.
