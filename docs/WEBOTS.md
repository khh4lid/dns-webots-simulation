# Webots: what we use, what we do not, and how to run it

Webots R2025a is the only simulator in this project. This page is the setup and
troubleshooting reference. Who owns what is listed in the research plan
([WP-ENV and WP-EVAL](RESEARCH_PLAN.md)).

## 1. Setup

| | |
|---|---|
| Version | **R2025a** (ADR-001). Other versions are untested; the asset URLs are pinned to this tag. |
| Python | 3.15.2 on the development PC |
| Install location | `WEBOTS_HOME`, or one of the usual install paths probed by `dns/launcher.py` |
| Asset verification | `python scripts/fetch_webots_protos.py` then `python -m benchworlds --verify-assets-tag R2025a` |

### The first open of a world needs internet

A Webots **installation does not have to contain the PROTO sources**, and the
R2025a Windows install contains none: every asset folder holds only a
`webots.yaml`, and `projects/**/*.proto` is empty. The worlds therefore name
every Webots asset by absolute URL at the release tag, exactly as Webots' own
R2025a worlds do:

```
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/apartment_structure/protos/Wall.proto"
```

So **the first open of a world downloads its assets.** Webots caches them under
`%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets` and later opens are offline.
Measured here: the first cold open took over **240 s**; once the cache was warm
every world opened in about **12 s**. Warm the cache once before timing
anything:

```powershell
python scripts/warm_webots_cache.py
```

PROTOs are **referenced, never copied** into this repository.

### Why not `webots://`

`webots://` resolves against `WEBOTS_HOME`. With no PROTO files there, Webots
finds nothing and **drops the node without logging anything** — a world then
loads with no walls and no floor while the log stays clean. Measured on
`BENCH3_Factory_static_s001`: the file declares 44 root nodes and Webots built
**15**; the LiDAR returned a hit on 162 of 720 beams because there was no arena
boundary. With absolute URLs the same world builds **44 of 44** and the LiDAR
returns **612** hits.

`webots://` is still available for a full Webots *source* checkout:
`python -m benchworlds --url-form webots`. It is off by default.

Because a clean log cannot detect this failure, **W1 counts nodes**: it compares
what Webots built against what the `.wbt` declares
([`benchworlds/census.py`](../benchworlds/census.py)).

The Phase 1 worlds are unaffected — they reference only the project's own
`../protos/DnsQuadcopter.proto`, so they always did load offline.

## 2. Running a world

World files must sit **directly in `worlds/`**: the relative `../protos/` and
`controllers/` paths depend on it.

```powershell
# headless, with a Python client attached as the drone's controller
python scripts/with_webots.py --world worlds/BENCH3_T_static_s001.wbt tests/client_smoke.py

# with the window, longer boot wait, and arguments for the client
python scripts/with_webots.py --gui --boot-wait 30 --timeout 900 `
    --world worlds/BENCH3_T_hard_s001.wbt tests/client_validate_v3.py -- `
    --manifest config/benchmark_v3/BENCH3_T_hard_s001.json --out results/out.json
```

- Headless mode is `--batch --mode=fast --no-rendering --minimize`. **Capture
  runs need rendering on**, so they do not use `--no-rendering`.
- The Webots log goes to `results/webots.log` (git-ignored).
- The `--` before the client's own flags matters: without it the harness's
  argument parser claims `--manifest` and `--out` as its own and exits 2.
- The drone's controller is `<extern>`: Webots waits for the client to attach.
  Always go through `scripts/with_webots.py`, which runs the client as a
  subprocess with a timeout — a bare `Supervisor()` blocks forever when no
  matching robot is waiting.

## 3. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| A world loads with **no walls or floor**, and the log is empty | `webots://` asset URLs. Regenerate with the default `raw` URL form (section 1). W1 catches it. |
| Webots sits for minutes at **1–2 s CPU** with an empty log | A stale Webots instance is holding the IPC port. `Get-Process -Name "webots*" \| Stop-Process -Force`, then relaunch. A real cold asset fetch burns CPU and grows the asset cache; a port collision does neither. |
| **People stand still** | The `pedestrian` controller was not found. Webots ships it inside its own installation, under projects → humans → pedestrian → controllers; if it is missing there, vendor it unchanged into this repository's `controllers/` tree as `pedestrian` (D-10). W2 checks that people really walk. |
| A **client times out** with "world is not yet ready, pending until loading is done" | The assets are still downloading. Raise `--boot-wait` and `--timeout`, or warm the cache first. |
| **Blank MP4s** from the built-in movie recorder; `exportImage` gives a flat colour | Known on this PC. Use the offscreen `Camera` rig instead; it returns real pixels even headless. |
| **Supervisor labels missing** from captured images | They never appear in `Camera` images. Draw overlays afterwards with Pillow. |
| A test fails **only on Windows** | Check line endings, path separators, float formatting and locale. Fix the code; never weaken the check. |

## 4. Webots features: used and not used

| Used | Where and why |
|---|---|
| Webots **R2025a** | the simulator (ADR-001) |
| our own `DnsQuadcopter` PROTO | rigid-body quadrotor with explicit mass and inertia; four `Propeller` nodes with `RotationalMotor`; collision cylinder r = 0.18 m |
| `Lidar` device | fixed type, cylindrical projection, 360°, 1 layer, 720 beams in v3 worlds, 5 m range, on a stabilised mount 0.14 m above the body (ADR-007) |
| `GPS`, `Gyro`, `InertialUnit` | the autopilot's state at 125 Hz, and the policy's goal vector and velocity |
| Supervisor API | resets, poses, logging, moving vehicles and cages (the scene director), the camera rig |
| `Pedestrian` PROTO + `pedestrian` controller | walking people on closed paths |
| Webots asset PROTOs (vehicles, factory, furniture, buildings, nature) | referenced by URL from the R2025a tag, never copied |
| `Camera` | **only** on the capture rig and the optional demo camera — never as an input to any controller |

| Not used | Why |
|---|---|
| Camera, RGB-D or `RangeFinder` as navigation input | the project is LiDAR-only (O1) |
| multi-layer 3D LiDAR, `Radar`, `DistanceSensor` | a single-plane scan matches the 2D task, and the band rule keeps it fair |
| physics contact for people and vehicles | they are kinematic; collisions are geometric (ADR-006) |
| ROS / ROS 2 | plain Python controllers through `<extern>` |
| Webots' built-in movie recorder | blank files on our PC; the camera rig instead |
| wind or fluid effects | not modelled |
| Webots' `Mavic2Pro` | we use our own calibrated quadrotor |

## 5. Licences

Webots is Apache-2.0. Its asset PROTOs are used under Cyberbotics' asset
licence and are referenced by URL, never copied here. If the `pedestrian`
controller is ever vendored (D-10) it keeps its Apache-2.0 header and a
`NOTICE` entry recording the source URL and commit.
