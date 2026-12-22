# Sensor Configuration Report — Phase 1

**Owner:** hy (LiDAR processing, sensor validation, integration)
**Repository:** `khh4lid/dns-webots-simulation`, reviewed at `main` = `74ae915`
**Scope:** confirm the *actual* LiDAR configuration from repository files, before writing any processing code.
**Status:** configuration confirmed; two documentation inconsistencies found and flagged for Khaled.

---

## 1. Headline result — the 360 vs 720 question is resolved

| Layer | Value | Evidence |
|---|---|---|
| `DnsQuadcopter.proto` field **default** | `lidarResolution 360` | `protos/DnsQuadcopter.proto:67` |
| Generated world instances (what actually runs) | `lidarResolution 720` | `worlds/DNS_L00_C.wbt:683`, `worlds/DNS_L00_B.wbt:683` |
| Scenario definition | `"beams": 720` | `config/scenarios/L00_C.json:205`, `config/scenarios/L00_B.json:205` |
| World generator | writes `lidarResolution {scenario.lidar_resolution}` | `dns/worldgen.py:337` |
| Scenario parser | `lidar_resolution=int(sensing.get("beams", 720))` | `dns/scenario.py:549` |
| Measured calibration from a real Webots scan | `resolution: 720`, 641 finite beams | `results/calibration.json` |
| Teammate guide | 720 beams over 360°, 0.5° spacing | `docs/team/FOR_SENSOR_TEAM.md` |

**Conclusion:** the simulation runs **720 beams**. The `360` in the PROTO is only a
default that every generated world overrides with the scenario's `beams: 720`.
The historical `lidar.npz` runs used 720 beams, so any processing code must keep
reading the resolution at run time via `getHorizontalResolution()` and must not
hard-code either number. The PROTO default is a documentation trap worth fixing
in a separate Khaled-owned change.

---

## 2. Confirmed sensor configuration

| Property | Value | Source |
|---|---|---|
| Device | Webots `Lidar`, name `"lidar"` | `protos/DnsQuadcopter.proto:628`; `dns/backend.py` reads by name |
| Beams | 720 in all generated worlds; read at run time | worlds + scenarios + `calibration.json` |
| Beam spacing | 0.5° (360° / 720) | derived, matches `FOR_SENSOR_TEAM.md` |
| Horizontal FOV | 2π rad = 360°, `projection "cylindrical"` | `DnsQuadcopter.proto:631-633` |
| Vertical FOV | 0.01 rad, `numberOfLayers 1` | `DnsQuadcopter.proto:634-635` |
| Max range | `5.0 m` (`lidarMaxRange`, matches `navigation.RANGE`) | `DnsQuadcopter.proto:66,639`; `dns/spencer_link.py` |
| Min range / near clip | 0.05 m | `DnsQuadcopter.proto:637-638` |
| Mount height | 0.14 m above body origin | `DnsQuadcopter.proto:76,624` |
| Scan plane | 1.14 m above floor (1.0 m cruise + 0.14 m) | derived; `FOR_SENSOR_TEAM.md` |
| Gimbal | ideal stabilisation every control tick | `dns/autopilot.py::stabilise_lidar`; `FOR_SENSOR_TEAM.md` |
| Noise | 0.0 (ideal) | `DnsQuadcopter.proto:68,640` |
| Sectors | 12 × 30° | `navigation.SECTORS`; `dns/spencer_link.py` |
| Sector order | 0 = front, 3 = right, 6 = back, 9 = left | `FOR_SENSOR_TEAM.md`, verified per layout |
| Physics step | 8 ms | `results/v2_S6/runs/*/manifest.json` |
| Command period | 0.2 s = 25 physics steps | `dns/spencer_link.py::DT`; manifests |
| Observation | 52 features = 4 + 4 × 12 | `dns/spencer_link.py::OBS_DIM` |
| Handoff schema | `fixed-yaw-frd-sectors-v1` | `dns/spencer_link.py::SCHEMA` |

---

## 3. Bearing mapping — measured, not assumed

`dns/sensing.py::fit_lidar_mapping` searches sweep direction and angular origin
against an analytic ray cast from a known pose in known geometry, and reports the
residual:

```
bearing_dns(i) = direction * (2*pi*i / resolution) + offset
direction = +1.0, offset = +pi (180.000 deg)
```

**Measured values in `results/calibration.json`:** direction `+1.0`, offset
`180.0°`, RMS residual **0.01468 m**, 641 finite beams at probe DNS (1.600, 1.097).

**Inconsistency A (flag to Khaled):** `dns/sensing.py::LidarMapping.calibrated()`
hard-codes `rms_error_m = 0.0274` and its docstring says "321 finite beams", while
the repository's `results/calibration.json` records 0.01468 m over 641 finite beams.
These are stale calibration notes; the direction and offset agree. Processing code
should read `calibration.json` rather than trust the hard-coded RMS.

**Convention note:** `+y` is right in the DNS frame but `-y` in Webots world
coordinates; the sign is isolated in `dns/scenario.py::to_dns` / `to_webots`.

---

## 4. Current processing path

```
Webots getRangeImage() -> dns/sensing.lidar_scan()
  valid = ~isnan(distance)
  finite -> clip [0, 5]; inf -> keep inf
  bearings from LidarMapping.calibrated(resolution)
  -> navigation.pack_scan()  [Spencer, unmodified]
  -> 12 ranges + 12 flags -> navigation.observation() -> 52-dim PPO input
```

`pack_scan` (`navigation.py`) takes the nearest valid distance per 30° bin;
a valid `inf` yields `(5.0, True)` = observed clear; a bin with no valid beam
yields `(0.0, False)` = unknown. `validate()` enforces `valid=False => range=0`.
This is the pipeline to *improve*, not to replace with an unrelated filter.

---

## 5. Accuracy evidence already in the repository

| Metric | Value | Source |
|---|---|---|
| Cart-sector MAE (pooled, 18 runs) | 0.01935 m | `results/v2_S6/lidar_cart_consistency.csv`, 650 rows; `FOR_SENSOR_TEAM.md` |
| RMSE | 0.08344 m | same |
| p95 / max absolute error | 0.04578 m / 1.48734 m | same |
| Calibration RMS from one real scan | 0.01468 m | `results/calibration.json` |
| Recorded runs available offline | 540 | `results/v2_S6/runs/` |

---

## 6. Data limitation for Phase 2

`results/v2_S6/runs/<run_id>/lidar.npz` contains `t_s`, `pose_xy`,
`sector_ranges_m` (T × 12), `sector_valid` (T × 12), `obstacle_centres_xy`
(T × N × 2), `sector_count` and a note field. **It does not contain the raw
per-beam range image** — only the already-packed 12 sectors the policy received.
Therefore the 0.0536 m anomaly can be reproduced at sector level offline, but
identifying *which beam* produced it requires recording raw scans in a new
validation run. This must be stated explicitly in the Phase 2 report.

---

## 7. Open anomaly to reproduce (Phase 2)

`FOR_SENSOR_TEAM.md`: in v1 L00 Mode B, `min_sensed_clearance_m = 0.0536 m`
while supervisor ground truth at the same instant was 0.62 m. Because
`gap_rule` repulsion scales with `1.45 - range`, a spurious short return creates
a very large repulsive force. Candidate causes noted by Khaled: airframe return
(rotor tip radius 0.1773 m, `minRange` 0.05 m), grazing edge return, or a sector
binning edge case. Not yet explained; do not assume a cause in Phase 1.

Relevant historical clue in `DnsQuadcopter.proto:70-75`: at the old lidar height
0.075 m the levelled plane clipped the rear rotor and two sectors read a constant
0.177 m (rotor tip radius). The mount was raised to 0.14 m to fix that. Worth
checking whether the 0.0536 m event is a related self-detection case or something
else.

---

## 8. Inconsistencies to raise with Khaled

1. `DnsQuadcopter.proto` default `lidarResolution 360` vs 720 in every generated
   world / scenario / calibration / guide. Confirm 720 is the production value
   and whether the PROTO default should be corrected.
2. `dns/sensing.py::calibrated()` hard-coded RMS 0.0274 m and "321 finite beams"
   vs `results/calibration.json` 0.01468 m and 641 finite beams.
3. No raw per-beam range images in the archived `.npz`; approve adding raw-scan
   recording to the validation client for Phase 2.
4. Confirm submission workflow: repo guidance says teammate code lives in
   separate repositories, but the latest message invites branches and PRs here.

---

## 9. Phase 1 conclusion

The sensor is a 720-beam, 360° horizontal, 5 m, single-layer ideal LiDAR with a
measured `+1 / +pi` bearing map, packed into 12 sectors by Spencer's unmodified
`pack_scan`. The processing target is the existing `dns/sensing.lidar_scan`
pipeline. The next action is Phase 2: reproduce the 0.0536 m anomaly and determine
whether it is a self-return, an edge grazing return, a binning artefact, or a
data-recording artefact — and only then decide which processing improvements are
justified.
