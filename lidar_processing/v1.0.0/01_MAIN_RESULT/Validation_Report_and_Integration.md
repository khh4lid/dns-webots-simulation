# Validation Report + Integration Instructions — Phase 4

**Owner:** hy · **Processing version:** LiDAR Processing v1.0 · **Date:** 2026-12-09
**Scope:** validate the targeted correction against the repository's recorded data and hand it to Khaled.

---

## 1. What changed (v1.0)

Two rules were added on top of the **existing** `dns/sensing.lidar_scan` →
`navigation.pack_scan` output. Nothing in `dns/`, `protos/`, `config/`, `worlds/`
or Spencer's PPO package is modified.

| Rule | Condition | Action |
|---|---|---|
| `self_return_floor` | valid sector < 0.18 m (airframe `collisionRadius`) and no collision flag | mark `(0.0, False)` = unknown |
| `temporal_spike` | previous same sector ≥ 0.5 m, drop ≥ 0.6 m in one 0.2 s step, new value below floor | mark `(0.0, False)` = unknown |

A rejected reading is **never replaced with an invented distance**. Other sectors
are returned bit-for-bit unchanged.

Why these rules and no others: noise is configured `0.0`, binning was verified
against the analytic ray cast (neighbouring frames agree within ~0.01 m), and the
bad value 0.0536 m lies inside the drone's own 0.18 m collision cylinder. Adding
noise filters or sector-boundary rewrites would change clean frames without
evidence.

---

## 2. Before / after on the recorded data

All numbers below come from files in `khh4lid/dns-webots-simulation` at `main = 74ae915`.

| Metric | Before | After | Evidence |
|---|---|---|---|
| False near-obstacle reading (< 0.08 m) in the 60 archived `lidar.npz` runs | **1 frame** (step 38, sector 10, 0.0536 m) | **0 frames** | full scan of all 60 runs; unit test `test_real_anomaly_is_the_only_correction_in_the_run` |
| That sector vs analytic truth | 0.0536 m vs 3.9303 m → **3.8767 m error** | marked unknown; no false obstacle enters the observation | `L00_B_reactive_v00`, full-sector ray cast with `dns/sensing.cast_rays` |
| Frames changed in the 91-frame anomaly run | — | **1 of 91** | unit test over every frame of `L00_B_reactive_v00` |
| Frames changed in the other 59 runs | — | **0** | scan found no other sector < 0.08 m |
| Encoding validity after correction | — | all unknown sectors have `range = 0`, all ranges in [0, 5] | unit test `test_no_valid_sector_becomes_a_false_obstacle` |
| Historical baseline accuracy (unchanged by v1.0 on clean frames) | MAE 0.01935 m, RMSE 0.08344 m, p95 0.04578 m, n = 650 | same | `results/v2_S6/lidar_cart_consistency.csv`; v1.0 leaves clean sectors untouched |
| Detection consistency across the spike | 3.97 → 0.0536 → 1.24 m (isolated outlier) | 3.97 → unknown → 1.24 m (no phantom obstacle) | sector 10 time series, steps 37–39 |

### Processing latency — measured

Measured with `validation_latency.py` over all 60 archived `lidar.npz` runs
(2,624 frames):

| Metric | Value (measured on hy's machine, 2026-12-09) |
|---|---|
| Mean | **4.206 µs/frame** |
| p50 | 3.700 µs/frame |
| p95 | **6.300 µs/frame** |
| Max | 36.800 µs/frame |
| Corrected frames | 1 of 2,624 |

Compared with the 0.2 s (200,000 µs) command period, even the worst case is
~0.02% of a control step, so the correction is comfortably real-time. The
previous frame is already present in the 52-dimension PPO observation, so the
temporal rule adds no new data path. The script is included at
`validation_latency.py` and can be rerun with `python validation_latency.py`.

---

## 3. Impact on the three consumers

- **PPO observation:** the phantom 0.011 (=0.0536/5) feature is replaced by 0.0
  with `valid=False`, which Spencer's `validate()` already defines as unknown.
  No network or reward-code change is needed.
- **`gap_rule` baseline:** the peak repulsive norm 1.8654 at step 38 disappears;
  the baseline no longer reverses command because of a 5 cm phantom. This
  directly affects the traditional-vs-DRL comparison.
- **Reward shaping:** `min(ranges[valid])` no longer sees 0.0536 m, so the
  proximity penalty is not spuriously maximised for that step.

---

## 4. Integration instructions for Khaled

1. **Version to pin:** `LiDAR Processing v1.0` (code: `sensor/processing_v1.py`,
   `CorrectionConfig` defaults; changelog: `sensor/CHANGELOG.md`).
2. **Where it sits:** it wraps the output of the existing `dns/sensing.lidar_scan`;
   it does not change that function. The swap point remains
   `dns/sensing.lidar_scan`.
3. **Suggested hook (Khaled applies it, per repo ownership rules):** after
   `lidar_scan()` returns `(ranges, valid)`, call
   `correct_sectors(ranges, valid, prev_ranges, prev_valid, collision)` and pass
   the returned `ranges_m` / `valid` to `navigation.validate()` and `observation()`.
   Keep the previous frame in the same place the PPO observation already keeps it.
4. **Re-run:** apply to the same scenario (`L00_B`, `reactive`, variant 0) and
   confirm step 38 sector 10 becomes `(0.0, False)`. Then rerun the 540-episode
   S6 suite and record this version beside the results.
5. **Raw-scan recording (still open):** to identify the exact beam that produced
   the spike, log `Lidar.getRangeImage()` next to the packed sectors in the
   validation client. The archived `.npz` cannot answer that question.

---

## 5. Known limitations

- The correction is deliberately narrow. Other anomalies (e.g. grazing edge
  returns of 0.2–0.5 m, or the v3.1 detailed-visual rotor artefacts documented
  in `DnsQuadcopter.proto`) are not addressed by v1.0.
- Marking a sector unknown reduces coverage for that one frame. This is the
  conservative choice: unknown is explicitly distinct from clear or obstructed
  in Spencer's contract.
- The `temporal_spike` rule needs the previous frame; with a single frame only
  the self-return floor applies. This is safe because the floor alone catches
  the reproduced anomaly.
- No raw per-beam range image is available offline, so the physical cause of the
  spike (self-return vs transient Webots artefact) remains unproven.

---

## 5b. Capture serialization fix (completed 2026-12-09)

The `inf -> 0.0` defect in `tests/client_hy_capture.py` is fixed:

- New encoding `v2-no-return-mask`: `distances_m` stays strictly finite, and a
  parallel `no_return: bool[720]` marks Webots `inf` beams (observed clear).
  `valid=False` still marks dropped NaN beams.
- `sensor.handoff.decode_raw_beams()` replays **both** v2 and legacy v1 packets:
  for v1 it restores `valid=True, distance=0.0` to `inf` (physically required,
  since `minRange = 0.05 m` makes a genuine 0.0 return impossible).
- Verified by 4 dedicated serialization tests; full suite is 21 tests,
  `OK (skipped=1)`. Fixed client passes `py_compile`.
- No new v2 live capture was recorded: Webots is not executable on this machine
  and the 3D view had a black-screen issue. The two existing v1 JSON files
  remain valid and are decoded correctly by the compatibility path.

## 6. Deliverables checklist

| Deliverable | File |
|---|---|
| Sensor Configuration Report (Phase 1) | `Sensor_Configuration_Report.md` |
| LiDAR Anomaly Investigation Report (Phase 2) | `LiDAR_Anomaly_Investigation_Report.md` |
| Processing v1.0 code (Phase 3) | `sensor_contrib/sensor/processing_v1.py` |
| v1.0 tests (Phase 3, 7 tests) | `sensor_contrib/sensor/tests/test_processing_v1.py` |
| Validation Report + Integration Instructions (Phase 4) | this file |
| Latency measurement helper | `validation_latency.py` |
| Fixed capture client (v2 encoding) | `tests/client_hy_capture.py` |
| Serialization round-trip tests (4) | `sensor_contrib/sensor/tests/test_capture_serialization.py` |

---

## 7. What to send to Khaled

Send **one message + one zip package**, not just a single document.

- Message: the copy/paste text in Section 8 below (also in
  `README_START_HERE.md` inside the zip).
- Package: `hy_lidar_processing_v1.0.zip`, containing:

| Item | Purpose |
|---|---|
| `01_MAIN_RESULT/Validation_Report_and_Integration.md` | Main result: before/after, latency, integration steps |
| `02_EVIDENCE/Sensor_Configuration_Report.md` | Phase 1 evidence: real 720-beam / 360° configuration |
| `02_EVIDENCE/LiDAR_Anomaly_Investigation_Report.md` | Phase 2 evidence: 0.0536 m event reproduction |
| `03_CODE/sensor/` | Version 1.0.0 package, tests, decoder, correction rule |
| `03_CODE/tests/client_hy_capture.py` | Fixed capture client (`v2-no-return-mask`) |
| `03_CODE/validation_latency.py` | Reproducible latency measurement |
| `04_TEAM_DOC/docs/team/SENSOR_PROCESSING_HY.md` | Team-facing integration doc |
| `05_EXPERIMENTS/EXPERIMENTS_HY.md` | Local run commands and status |
| `06_LIVE_CAPTURE/` | Two legacy v1 Webots captures, still decodable |

The Word report and PowerPoint are for the professor; they are **not** what
Khaled needs for code integration.

## 8. Message to Khaled (copy/paste)

```text
Hi Khaled,

I've completed LiDAR Processing v1.0 and validated it against the archived runs.
The 0.0536 m false obstacle is a single-frame, single-sector spike
(L00_B_reactive_v00, step 38, sector 10); analytic truth is 3.9303 m. v1.0 marks
that reading as unknown (0.0, False) instead of inventing a distance.

Validation: 21 tests pass (1 skipped); 60 runs / 2624 frames, only 1 frame
corrected; latency mean 4.206 us, p95 6.300 us per frame (~0.02% of a 0.2 s step).

I also fixed the capture client's inf -> 0.0 serialization defect with a
v2-no-return-mask, and added a decoder that still reads the old JSON files.
No existing dns/, protos/, config/ or worlds/ files were changed; please pin
version 1.0.0 when you rerun the simulations.

Note: the archived lidar.npz has no raw per-beam images, so I cannot yet name
the exact beam that produced the spike. I can add raw-scan recording if useful.

Thanks,
hy
```
