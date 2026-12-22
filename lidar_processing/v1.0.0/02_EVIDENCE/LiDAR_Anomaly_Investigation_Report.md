# LiDAR Anomaly Investigation Report — Phase 2

**Owner:** hy (LiDAR processing, sensor validation, integration)
**Repository:** `khh4lid/dns-webots-simulation` at `main` = `74ae915`
**Anomaly:** `0.0536 m` sensed clearance vs `0.62 m` ground truth, flagged in `docs/team/FOR_SENSOR_TEAM.md`
**Method:** offline reproduction from the repository's own recorded runs; no Webots GUI required.

---

## 1. Result in one paragraph

The anomaly is **reproduced and explained as a single-frame, single-sector false
short return**. It is not a genuine obstacle and not a systematic calibration
error. In run `L00_B_reactive_v00` at step 38 (t = 7.6 s), sector 10 (300°,
rear-left) reports **0.0536 m** while an independent analytic ray cast over the
same 30° sector at the same drone pose gives **3.93 m** — a 3.88 m false obstacle.
It occurs exactly once across all 60 archived `lidar.npz` runs (~1500 frames),
and the value sits essentially at `minRange = 0.05 m`, the Webots near clip. It is
therefore a sensor-level artefact that the existing processing pipeline passes
straight through to PPO and to `gap_rule`.

---

## 2. How it was reproduced

Khaled's suggested Webots command reproduces the *scenario*, but the archived
data already contains the same event, so the investigation can be done offline:

```python
import numpy as np
from dns.scenario import Scenario
from dns import sensing

d = np.load("results/v2_S6/runs/L00_B_reactive_v00/lidar.npz")
sc = Scenario.load("config/scenarios/L00_B.json")
step = 38
pos = d["pose_xy"][step]

# analytic truth over all 60 bearings that fall inside sector 10 (285..315 deg)
bearings = np.radians(285) + np.linspace(0, 30, 60, endpoint=False) * np.pi / 180
truth = sensing.cast_rays(pos, bearings, np.asarray(sc.low_xy),
                          np.asarray(sc.high_xy), sc.placed_at(float(d["t_s"][step]))).min()

print(float(d["sector_ranges_m"][step][10]), float(truth))
# 0.05356728285551071  3.9303...
```

Ground-truth source: `results/v2_S6/runs/L00_B_reactive_v00/lidar.npz`
(`pose_xy`, `t_s`, `sector_ranges_m`) and `config/scenarios/L00_B.json`
(obstacles), ray-cast with `dns/sensing.py::cast_rays`. The same event is recorded
in `results/v2_S6/reactive_gnron_analysis.json` at
`layouts.L00.reactive_mode_b.trace[38]`.

---

## 3. Evidence

### 3.1 It is unique

Scan of every archived run with a `lidar.npz` (60 runs):

| Check | Result |
|---|---|
| Runs scanned | 60 |
| Frames with any valid sector < 0.08 m | **1** |
| Its value / sector | 0.0536 m, sector 10 |
| Any other occurrence of 0.0536 in the archive | none in the sector logs |

A real obstacle 5 cm from the airframe would appear repeatedly while the drone
moves near it. A single occurrence is characteristic of a transient artefact.

### 3.2 It is a single-frame spike

Sector 10 time series, run `L00_B_reactive_v00`:

| step | t (s) | measured (m) | analytic sector truth (m) | error (m) |
|---:|---:|---:|---:|---:|
| 36 | 7.2 | 4.0105 | — | — |
| 37 | 7.4 | 3.9699 | 3.9584 | +0.0115 |
| **38** | **7.6** | **0.0536** | **3.9303** | **−3.8767** |
| 39 | 7.8 | 1.2403 | 1.2341 | +0.0061 |
| 40 | 8.0 | 1.2089 | — | — |

Every neighbouring frame agrees with the analytic ray cast to within ~1 cm.
Only step 38 disagrees, by 3.88 m. The 1.20–1.52 m readings at steps 32–34 and
39–42 are *not* errors — they are genuine nearer returns inside the same 30°
sector (the full-sector ray cast reproduces them), which is why a centre-ray-only
comparison would wrongly flag many frames.

### 3.3 It is not explained by sector binning

Using only the sector-centre ray (300°) gives truth 4.3837 m. Using all 60 beams
in the 285°–315° sector gives 3.9303 m. Neither is remotely close to 0.0536 m.
Binning the nearest return is therefore behaving correctly; the bad value enters
*before* binning, at the raw-beam level.

### 3.4 Its value points to the Webots near clip

`minRange = 0.05 m` in `DnsQuadcopter.proto:638`. The reported 0.0536 m is 3.6 mm
above it. `results/v2_S6/reactive_gnron_analysis.json` records the same frame with
`min_sector_m = 0.0536`, `dominant_sector = 10`, and `repel_norm = 1.8654` — the
peak repulsive force in the trace (a unit attractive vector, so repulsion is 1.87×
larger than attraction and reverses the command).

### 3.5 Airframe attitude is not a clean explanation

`trajectory.csv` at step 38: pitch 0.0173 rad, roll −0.0010 rad (nearly level).
The neighbouring steps are pitched 0.20–0.30 rad. So the spike occurs when the
stabilised LiDAR plane is *most* level, which argues against a simple "tilt made
the plane clip a rotor" explanation (the PROTO's earlier 0.075 m mount did clip
rotors at 0.177 m; the mount was raised to 0.14 m to prevent that). A transient
self-return from a visual part during the gimbal re-levelling cannot be ruled out
without raw beams, but it is not established by the archived data.

---

## 4. Data limitation (explicit)

`results/v2_S6/runs/*/lidar.npz` stores only the **packed 12 sectors**
(`sector_ranges_m`, `sector_valid`), drone pose, time and supervisor obstacle
centres. It contains **no raw per-beam range image**. Consequently this report
identifies the bad *sector value* and its *effect*, but cannot name the exact
beam index that produced it. To do that, Khaled's validation client must record
`getRangeImage()` alongside the packed sectors for a rerun of the same scenario
(`L00_B`, `reactive`, variant 0); this was raised as question 3 to Khaled.

---

## 5. Impact on the stack

- **PPO observation:** sector 10 of the current frame becomes 0.0536/5 ≈ 0.011
  instead of ~0.79. With 48 of 52 features coming from two LiDAR frames, one bad
  sector corrupts ~2% of the observation.
- **Reward shaping:** `navigation.reward_terms` uses `min(ranges[valid])`, so the
  proximity penalty spikes.
- **Reactive baseline:** `gap_rule` repulsion scales with `1.45 − range`; at
  0.0536 m it produces the 1.8654 peak and reverses the commanded direction.
  This is why the anomaly matters for the traditional-algorithm comparison.

---

## 6. What this justifies for Phase 3

The evidence supports **one narrow, targeted processing change**, not a suite of
filters:

1. **Temporal consistency is the justified fix.** A valid return that is < 0.08 m
   while the same sector was ~4 m one frame earlier and ~1.2 m one frame later,
   in a run whose minimum truth clearance is 0.624 m, is physically impossible.
   The previous frame is already in the PPO observation contract, so a temporal
   check costs no new sensor and adds no latency.
2. **Do not add noise filtering, self-detection geometry or boundary rewriting**
   yet. Noise is configured to 0.0, the mount was raised specifically to avoid
   rotor returns, and binning was shown correct. Adding those would change clean
   frames for no measured benefit.
3. Keep the decoder rule intact: unknown sectors stay `(0.0, False)`; a rejected
   spike must be marked *unknown*, never replaced with a fabricated distance.

Implementation and before/after metrics follow in Phase 3 / Phase 4.
