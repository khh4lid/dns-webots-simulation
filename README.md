# DNS: LiDAR-only drone navigation in Webots

<p align="center">
  <a href="docs/worlds/GALLERY_V3_PREVIEW.md"><img src="assets/worlds_v3/worlds_preview.jpg" width="900" alt="Four benchmark worlds rendered in Webots: Open Hall with red columns and wall panels, Factory with loaded racks and pallet stacks, Office with six rooms and doors, Car Park with vans in bays and pillars; people walk in all four"></a>
</p>

<p align="center">
  <b>A quadrotor that sees only a 360° LiDAR flies to a new goal every episode,<br>among obstacles that change and people and vehicles that move.</b>
</p>

<p align="center">
  Built in Webots R2025a · benchmarked against <a href="https://doi.org/10.1109/TVT.2025.3614493">Wang, Zhou &amp; Wu, <i>IEEE Transactions on Vehicular Technology</i>, 2026</a> · aimed at a Q1 journal
</p>

<p align="center">
  <img alt="Webots R2025a" src="https://img.shields.io/badge/Webots-R2025a-0072B2">
  <img alt="Verified with Python 3.15.2" src="https://img.shields.io/badge/Python-3.15.2-3776AB">
  <img alt="Webots checks W1 to W8 pass in all four worlds" src="https://img.shields.io/badge/Webots%20checks-W1–W8%20pass-009E73">
  <img alt="The world rules hold over 324 benchmark worlds" src="https://img.shields.io/badge/seed%20sweep-324%2F324-009E73">
  <img alt="Generator tests 26 of 26 and world tests 48 of 48 pass" src="https://img.shields.io/badge/tests-26%2F26%20·%2048%2F48-009E73">
</p>

<p align="center">
  <a href="#status-who-does-what-next">Status</a> ·
  <a href="#objectives">Objectives</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#the-benchmark">The benchmark</a> ·
  <a href="#the-worlds">The worlds</a> ·
  <a href="#what-the-drone-must-avoid">Obstacles</a> ·
  <a href="#checked-in-webots">Checked in Webots</a> ·
  <a href="#lidar-processing-tao-wan">LiDAR processing</a> ·
  <a href="#run-any-method-on-the-worlds">Run a method</a> ·
  <a href="#team">Team</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#archive">Archive</a>
</p>

---

## Status: who does what next

Where each part stands today. A row says **done** only once its pull request has merged.

| Part | Status | Next | Who |
|---|---|---|---|
| Worlds v3.2 | **done**, checked in Webots | Supermarket and Street, if asked | [Khaled](docs/RESEARCH_PLAN.md#wp-env-dynamic-worlds-khaled) |
| Harness on v3.2 | **done**, every method runs on every world | reset gate D2; the 300-episode runs | [Khaled](docs/RESEARCH_PLAN.md#wp-eval-one-harness-one-standard-khaled-used-by-all) |
| LiDAR processing | **done**, v1.0.0 added and checked | output 2, the noise model, the forward-only mask | [Tao Wan](docs/team/FOR_SENSOR_TEAM.md) |
| PPO policy | ready to start on v3.2 | WP-PPO tasks 1–3 | [Spencer](docs/team/FOR_SPENCER.md) |
| A\*/RRT baselines | ready to start on v3.2 | WP-BASE tasks 1–3 | [Ariana](docs/team/FOR_ARIANA.md) |
| Benchmark review | worlds reviewed (5 Dec) | the protocol check | [Raina](docs/team/FOR_RAINA.md) |
| Decisions | — | gate D4 (L04) | [the supervisor](docs/team/FOR_SUPERVISOR.md) |

---

## Objectives

<img src="assets/diagrams/objectives.png" width="100%" alt="The goal: a drone that flies to a new goal every episode using only a 360-degree LiDAR and beats classical planners under the benchmark's protocol. Seven objectives: O1 LiDAR only; O2 dynamic tasks in four benchmark worlds; O3 hard moving obstacles; O4 a better PPO; O5 benchmark-grade evaluation; O6 robust to LiDAR errors; O7 verified and reproducible. Outcome: a Q1 journal paper.">

**Research question.** Can a PPO policy that sees only a 360° LiDAR fly a quadrotor to a new goal every episode, among changing obstacles and moving people and vehicles, more reliably than classical planners, under the benchmark's own protocol? Each objective's "done when" test is in the [research plan](docs/RESEARCH_PLAN.md#objectives).

---

## How it works

<img src="assets/diagrams/architecture.png" width="100%" alt="System diagram: the Webots world feeds the quadrotor, its 360-degree LiDAR and the LiDAR processing; a navigation method, either the PPO policy or the A* and RRT baselines, sends a velocity command back every 0.2 s. Every episode is logged to the evaluation harness, which produces the paper's results. A benchmark review checks the worlds and the protocol against the benchmark paper.">

<table>
<tr>
<td width="50%" valign="top"><img src="assets/worlds_v3/4_car_park/flight.gif" width="100%" alt="Car Park: the drone, circled, moves from START to GOAL between vans while people walk"><br><b>The drone crosses the Car Park</b></td>
<td width="50%" valign="top"><img src="assets/worlds_v3/3_office/closeup.jpg" width="100%" alt="Close-up of the quadrotor hovering in an office room: blue body, LiDAR on top, four arms with rotors"><br><b>The drone up close:</b> the LiDAR sits on top</td>
</tr>
</table>

<sub>Webots R2025a captures. The capture script moves the drone along the A\* reference route: a view of the world, not a navigation run.</sub>

Three clocks nest exactly: **8 ms** physics, **125 Hz** attitude loop, **5 Hz** commands ([ADR-008](docs/decisions/ADR-008-5-hz-velocity-commands-125-hz-loop-8-ms-step.md)). Evaluation always runs in Webots.

---

## The benchmark

**H. Wang, F. Zhou and Q. Wu**, "A Robust and Intelligent Obstacle Avoidance Method for Uncrewed Aerial Vehicles Under the Complex and Dynamic Environment", *IEEE Transactions on Vehicular Technology*, vol. 75, no. 3, pp. 4019–4031, 2026. **[doi:10.1109/TVT.2025.3614493](https://doi.org/10.1109/TVT.2025.3614493)**

<img src="assets/diagrams/benchmark.png" width="100%" alt="The benchmark paper next to our study: a forward RGB-D camera becomes a 360-degree 2D LiDAR; Gazebo becomes Webots; D3QN with 8 discrete actions becomes PPO with continuous velocity commands; a fixed goal becomes a new start and goal every episode; a fixed layout becomes a new layout every seed; 2 to 4 pedestrians on fixed paths become walkers on new paths plus one from behind and a vehicle; testing on the training scenes becomes held-out test seeds; success within 1 m becomes within 0.4 m and 1 m; point estimates become Wilson intervals and Holm-corrected tests.">

Their camera sees only forward, and they report collisions with pedestrians who come from behind or turn suddenly (pp. 12–13): our 360° LiDAR is aimed at exactly that case. The full analysis, the 19 gaps we confirmed and how we compare fairly: [BENCHMARK_TVT2025.md](docs/benchmark/BENCHMARK_TVT2025.md). Which weak points the worlds now cover, and which stay open, is reviewed in [WEAK_POINTS_REVIEW.md](docs/benchmark/WEAK_POINTS_REVIEW.md).

---

## The worlds

Four worlds matched to the benchmark's scenes. Every seed gives a new layout, and every episode a new start and goal. A Supermarket and a Street are designed in [`benchworlds/designs.py`](benchworlds/designs.py) but not registered, so no test or result uses them.

<table>
<tr>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#1--open-hall"><img src="assets/worlds_v3/1_open_hall/card.gif" width="100%" alt="Open Hall: the drone crosses an exhibition hall with red columns while people walk"></a><br><b>1 · Open Hall</b> · 16 × 12 m · <i>benchmark: T</i><br>columns, wall panels, a box cart · <b>9 moving at rush hour</b></td>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#2--factory"><img src="assets/worlds_v3/2_factory/card.gif" width="100%" alt="Factory: the drone flies between racks and pallet stacks while people walk"></a><br><b>2 · Factory</b> · 16 × 12 m · <i>benchmark: Factory</i><br>loaded racks, pallet and carton stacks, drums · <b>8 moving at rush hour</b></td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#3--office"><img src="assets/worlds_v3/3_office/card.gif" width="100%" alt="Office: the drone flies from one room through the corridor into another"></a><br><b>3 · Office</b> · 12 × 9 m · <i>benchmark: Room</i><br>six rooms off a corridor, doors, furniture · <b>5 moving at rush hour</b></td>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#4--car-park"><img src="assets/worlds_v3/4_car_park/card.gif" width="100%" alt="Car Park: the drone flies between vans while people cross and a van drives"></a><br><b>4 · Car Park</b> · 18 × 20 m · <i>benchmark: Park</i><br>vans in bays, pillars, crates · <b>8 moving at rush hour</b></td>
</tr>
</table>

<sub>Click a world for all its screenshots and GIFs. The count on each card is rush hour, the busiest version.</sub>

**Three versions of every world**, one layout and the same ten start/goal pairs in all three:

| Version | What moves |
|---|---|
| **empty** (`static`) | nothing: the layout alone |
| **with people** (`dynamic`) | the benchmark's crowd, 2 to 4 walkers on steady paths |
| **rush hour** (`hard`) | 5 to 9 at once: the crowd, a walker from behind, one who stops, one who turns, and a cart or a van |

**At rush hour** every world has a walker who stops and a walker who turns suddenly; in the Office one walker does both, pausing and then leaving on a new heading. The third slot takes a second cart where one fits — the Open Hall on 35 of the 81 benchmark seeds, the Factory on 6 — and a walker otherwise. The Office has no vehicle at all: its corridors are 2 m wide. ([the counts](docs/benchmark/WORLDS_V3.md#the-counts), [the seed sweep](results/bench_v3/sweep_v3.2/README.md))

**A stop and a sudden turn, close up** (real time, seed 1):

<table>
<tr>
<td width="25%"><img src="assets/worlds_v3/1_open_hall/stopturn.gif" width="100%" alt="Open Hall: a walker stops among the columns, and another turns on the spot"><br><sub><b>Open Hall</b> · stops 2.53 s, then a 147° turn</sub></td>
<td width="25%"><img src="assets/worlds_v3/2_factory/stopturn.gif" width="100%" alt="Factory: a walker stops between the racks, and another turns on the spot"><br><sub><b>Factory</b> · stops 3.98 s, then a 175° turn</sub></td>
<td width="25%"><img src="assets/worlds_v3/3_office/stopturn.gif" width="100%" alt="Office: a walker stops in the corridor and leaves the way it came"><br><sub><b>Office</b> · stops 3.23 s, then leaves 174° round</sub></td>
<td width="25%"><img src="assets/worlds_v3/4_car_park/stopturn.gif" width="100%" alt="Car Park: a walker stops beside a pillar, and another turns on the spot"><br><sub><b>Car Park</b> · stops 2.09 s, then a 164° turn</sub></td>
</tr>
</table>

### 3D maps

<table>
<tr>
<td width="50%"><img src="assets/worlds_v3/1_open_hall/map3d.jpg" width="100%" alt="Open Hall 3D map with START and GOAL tags"></td>
<td width="50%"><img src="assets/worlds_v3/2_factory/map3d.jpg" width="100%" alt="Factory 3D map with START and GOAL tags"></td>
</tr>
<tr>
<td width="50%"><img src="assets/worlds_v3/3_office/map3d.jpg" width="100%" alt="Office 3D map with START and GOAL tags"></td>
<td width="50%"><img src="assets/worlds_v3/4_car_park/map3d.jpg" width="100%" alt="Car Park 3D map with START and GOAL tags"></td>
</tr>
</table>

### What changes, and what moves

<table>
<tr>
<td width="50%" valign="top"><img src="assets/worlds_v3/4_car_park/points.gif" width="100%" alt="Car Park top view: the ten start/goal pairs of seed 1 one after another, each with its planned route"><br><b>A new start and goal every episode:</b> 10 pairs per seed; every planned route is at most 18 m and stays at least 0.40 m from every obstacle</td>
<td width="50%" valign="top"><img src="assets/worlds_v3/4_car_park/movers.gif" width="100%" alt="Car Park: a white van drives along the aisle, stops and reverses while people walk between the vans"><br><b>People and vehicles move:</b> the van drives, stops and reverses; people cross between the vans, one comes from behind, one stops and one turns on the spot</td>
</tr>
</table>

**The Factory in its three versions**, same camera, same moment:

<img src="assets/worlds_v3/2_factory/tiers.jpg" width="100%" alt="The Factory three times from the same camera: empty, with people, and at rush hour">

### What the drone must avoid

Every kind of thing in the four worlds, close up. Same rig, same worlds, seed 1.

<table>
<tr>
<td width="33%"><img src="assets/worlds_v3/obstacles/columns_and_panels.jpg" width="100%" alt="Round columns and a wall panel in the Open Hall"><br><sub><b>Columns and wall panels</b> · Open Hall · fixed</sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/racks.jpg" width="100%" alt="Racks loaded with boxes in the Factory"><br><sub><b>Racks with boxes</b> · Factory · fixed</sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/stacks.jpg" width="100%" alt="Pallet and carton stacks in the Factory"><br><sub><b>Pallet and carton stacks</b> · Factory · fixed</sub></td>
</tr>
<tr>
<td width="33%"><img src="assets/worlds_v3/obstacles/rooms_doors_furniture.jpg" width="100%" alt="Rooms, doors and furniture in the Office"><br><sub><b>Rooms, doors and furniture</b> · Office · fixed</sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/parked_vans.jpg" width="100%" alt="Vans parked in their bays in the Car Park"><br><sub><b>Parked vans</b> · Car Park · fixed</sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/pillars.jpg" width="100%" alt="Pillars in the Car Park"><br><sub><b>Pillars</b> · Car Park · fixed</sub></td>
</tr>
<tr>
<td width="33%"><img src="assets/worlds_v3/obstacles/people_walking.jpg" width="100%" alt="People walking in the Factory"><br><sub><b>People walking</b> · Factory · <b>moving</b></sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/pushed_carts.jpg" width="100%" alt="A pushed cart in the Open Hall"><br><sub><b>A pushed cart</b> · Open Hall · <b>moving</b></sub></td>
<td width="33%"><img src="assets/worlds_v3/obstacles/van_driving.jpg" width="100%" alt="A van driving out of its bay in the Car Park"><br><sub><b>The van that drives</b> · Car Park · <b>moving</b></sub></td>
</tr>
</table>

### Checked in Webots

Seven checks, run on all three versions of all four worlds.

| World | W1 loads complete | W2 movers follow their paths | W3 LiDAR matches the geometry | W4 real-time speed | W5 clean reset | W6 media recorded | W7 flown start → goal |
|---|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| Open Hall | ✓ | ✓ | ✓ 0.0097 m | ✓ 3.3× | ✓ | ✓ | ✓ 3/3 |
| Factory | ✓ | ✓ | ✓ 0.0107 m | ✓ 3.6× | ✓ | ✓ | ✓ 3/3 |
| Office | ✓ | ✓ | ✓ 0.0060 m | ✓ 4.8× | ✓ | ✓ | ✓ 3/3 |
| Car Park | ✓ | ✓ | ✓ 0.0239 m | ✓ 3.3× | ✓ | ✓ | ✓ 3/3 |

**W8 (pass):** one check on the drone, not on a world — the detailed 3D look is visual only, so it is run in two static worlds and has no per-world column ([`w8.json`](results/bench_v3/validation_v3.2/w8.json)).

The W3 figure is `non_exempt_mean_m` at rush hour, the beam-weighted mean error against an exact ray cast of the collision shapes, over the classes the check gates; the limit is 0.05 m and the worst class is the parked vans at 0.029 m. People are exempt and reported separately: they are a 0.30 m cylinder in the manifest against the Webots human mesh, by design. Per class: [W3_BY_CLASS.md](results/bench_v3/validation_v3.2/W3_BY_CLASS.md). W4 is the slowest of the three versions. Seeds are frozen: training 1000–1999, validation 2000–2049, test 3000–3029 ([`seeds.json`](config/benchmark_v3/seeds.json)).

Beyond seed 1, the world rules were checked on every benchmark seed (324 worlds, all passing) and on 500 training seeds per world ([sweep](results/bench_v3/sweep_v3.2/README.md)).

[Validation summary](results/bench_v3/validation_v3.2/SUMMARY.md) · [design and rules](docs/benchmark/WORLDS_V3.md) · **[every screenshot and GIF →](docs/worlds/GALLERY_V3_PREVIEW.md)**

---

## LiDAR processing (Tao Wan)

Her **v1.0.0**, delivered on 9 December 2026 and added here unmodified, reads the twelve-sector scan this repository already produces and marks a reading that cannot be real as *unknown* rather than inventing a distance for it. Two rules: a valid sector closer than the airframe's own 0.18 m radius, and a sector that drops by 0.6 m or more into that band in one 0.2 s step. Every other sector comes back unchanged.

The case she was given: in `L00_B_reactive_v00` the scan reads **0.0536 m** at step 38, sector 10, where the geometry says about **3.93 m**. v1.0.0 turns that into `(0.0, False)`.

| | Frames | Changed | Walker sightings | Cost | Latency, mean / p95 |
|---|--:|--:|--:|--:|---|
| The 60 archived Phase 1 runs | 2,624 | **1** | — | — | 7.646 µs / 9.4 µs |
| The 20 v3.2 raw-scan recordings | 1,676 | 35 | 1,497 | 2 sightings | 10.022 µs / 13.2 µs |

Her own machine measured 4.206 µs and 6.300 µs; a 0.2 s command step is 200,000 µs either way. Her count of exactly one changed frame in the archive reproduces here. **The safety count is not zero:** 20 of the silenced sectors were frames where the drone really was inside 0.18 m of something, which her `collision` escape is designed to leave alone — the harness must pass that flag (D-39) — and 27 were false near readings whose sector still had a real surface between 0.2 m and 2 m. Every one is listed.

**Switching it on** is per run and never global:

```bash
python tests/test_lidar_processing.py                      # the contract, no Webots
python scripts/check_lidar_processing.py --set v3          # the measurements above
```

```python
ranges, valid = sensing.lidar_scan(image, mapping)                               # today
ranges, valid = sensing.lidar_scan(image, mapping,
                                   processing="lidar_processing-1.0.0")          # with hers
```

`None` is the default, so Phase 1 and `reproduce.py` are untouched. The adapter refuses to run unless the version is 1.0.0 and every delivered file still matches `lidar_processing/SHA256SUMS`.

[What it is, how it fits our sensor, and what we measured →](lidar_processing/README.md)

---

## Run any method on the worlds

One command runs a navigation method over a world, a version and a seed split,
and writes one evaluation record per episode:

```bash
python scripts/run_harness_v3.py --controller reactive --world park \
    --tier hard --split validation --count 2
```

Every record carries the world, tier, seed and pair with the manifest's
SHA-256; the controller and the hash of the file it came from; the processing
it ran with; the outcome; success at 0.4 m and at 1 m; the collision partner
with its kind and behaviour; minimum clearance, path length, time to goal and
steps. The fields are fixed by a
[contract](docs/RESEARCH_PLAN.md#the-evaluation-record) and checked by
`tests/test_harness_v3.py` without Webots.

The controllers are the Phase 1 ones, called unmodified — Spencer's checkpoints
through his own `predict`, his `gap_rule` and `goal_direct` — plus the A\*
follower, which is this repository's test tool and says so in every record it
writes. Worlds that are not committed are generated on demand. **The test split
is held back:** `--split test` refuses to run without `--yes-test`.

**[The smoke test →](results/harness_v3/smoke/SUMMARY.md)** runs every method on
every world, one episode each, with the sensor processing on:
16 records, 4 of them reaching the goal, in
5 minutes. It is a smoke test, not a result: it says
the harness drives every method on every world, and nothing about how well any
of them navigates. The 300-episode protocol runs come after gate D2.

---

## Team

<img src="assets/diagrams/team.png" width="100%" alt="Who does what: Khaled builds the worlds and runs the evaluation; Spencer trains the PPO policy; Tao Wan processes the LiDAR; Ariana builds the A* and RRT baselines; Raina reviews the worlds and the protocol against the benchmark; the supervisor sets the direction.">

| Person | Work | Start here |
|---|---|---|
| **Khaled** ([@khh4lid](https://github.com/khh4lid)) | worlds, Webots checks, evaluation harness | [research plan](docs/RESEARCH_PLAN.md) |
| **Spencer** | PPO policy | [start here](docs/team/FOR_SPENCER.md) |
| **Tao Wan** | LiDAR processing | [start here](docs/team/FOR_SENSOR_TEAM.md) |
| **Ariana** | A\* and RRT baselines | [start here](docs/team/FOR_ARIANA.md) |
| **Raina** | benchmark review, with Khaled | [start here](docs/team/FOR_RAINA.md) |
| **The supervisor** | direction and decisions | [one page](docs/team/FOR_SUPERVISOR.md) |

Spencer's PPO stays in his repository, pinned by SHA-256; Tao Wan's LiDAR processing v1.0.0 and Ariana's A\*/RRT prototype are included unmodified. New contributors: [CONTRIBUTING](CONTRIBUTING.md).

---

## Quick start

Needs Webots R2025a and Python 3.15. The first time a world opens, Webots downloads its assets once ([setup](docs/WEBOTS.md)).

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python -m pip install -r requirements.txt

python tests/test_benchworlds.py        # the 48 world checks, no Webots needed
python -m benchworlds park hard 7       # make any world, version and seed
```

Then open `worlds/BENCH3_Park_hard_s001.wbt` in Webots. Running a policy needs Spencer's `DroneNavPPO` tree beside this repository, or `DNS_PPO_DIR` pointing at it.

<details>
<summary><b>All commands</b></summary>

| What | Command | Needs Webots |
|---|---|---|
| v3 world tests | `python tests/test_benchworlds.py` (48 checks) | no |
| LiDAR processing contract | `python tests/test_lidar_processing.py` (14 checks) | no |
| Harness contract | `python tests/test_harness_v3.py` (8 checks) | no |
| Run a method on a v3.2 world | `python scripts/run_harness_v3.py --controller reactive --world park` | yes |
| Phase 1 generator tests | `python tests/test_generator.py` (26 checks) | no |
| Regenerate the v3 worlds and maps | `python -m benchworlds --all --maps` | no |
| Re-analyse the benchmark's numbers, then rebuild the Phase 2 claims | `python scripts/benchmark_reanalysis.py` then `python scripts/make_claims_phase2.py` | no |
| Check the world rules over many seeds | `python scripts/sweep_v32.py --set benchmark` | no |
| Rebuild the diagrams | `python scripts/make_diagrams.py` | no |
| Check the documentation links | `python scripts/check_docs.py` | no |
| Run the Webots checks on the v3 worlds | `python scripts/validate_worlds_v3.py` | yes |
| Capture the screenshots and GIFs | `python scripts/media/capture_preview.py` | yes |
| Re-run all 540 Phase 1 episodes | `python reproduce.py --full` (~19 min) | yes |

</details>

<details>
<summary><b>Repository map</b></summary>

```
benchworlds/   v3 world generator: four benchmark scenes, seeded
worlds/        Webots worlds: BENCH3_* (v3) and DNS_L0* (Phase 1)
config/        benchmark_v3/ manifests and frozen seeds; scenarios/ (Phase 1)
controllers/   scene director (carts, vans), camera rig, diagnostics
dns/           simulation package: scenario, backend, autopilot, sensing, generator,
               lidar_processing (the adapter for a teammate's package)
protos/        DnsQuadcopter.proto: airframe, rotors, LiDAR mount
baselines/     Ariana's A*/RRT prototype (notebook, report, slides)
lidar_processing/  Tao Wan's LiDAR processing v1.0.0, as delivered, with SHA256SUMS
docs/          benchmark analysis, research plan, worlds, team guides, decisions, archive
results/       Webots validation (bench_v3/), harness runs (harness_v3/), Phase 1 runs
               (v2_S6/), the benchmark's numbers
scripts/       runners, diagrams and media, re-analysis, documentation checks
tests/         generator tests, world tests, Webots clients
evidence/      claims → files → scripts; hashes; environment
assets/        diagrams, screenshots, GIFs, figures
```

</details>

---

## Archive

<table>
<tr>
<td width="40%"><a href="docs/archive/PHASE1.md"><img src="assets/gifs/hero_l00_success.gif" width="100%" alt="Phase 1: a quadcopter flying through a warehouse past a moving cart to the goal"></a></td>
<td valign="top"><b>Phase 1 (v2): the warehouse study</b><br>One 10 × 6 m warehouse, one moving cart, six test layouts and 540 logged episodes, completed before the benchmark phase.<br><br><a href="docs/archive/PHASE1.md"><b>Results</b></a> · <a href="docs/archive/README_v2_phase1.md">full write-up</a> · <a href="docs/meetings/2026-11-27/DNS_SimEnv_FINAL_2026-11-27.pdf">27 Nov meeting deck</a> · <a href="docs/archive/README.md">everything archived</a> · <a href="CHANGELOG.md">changelog</a></td>
</tr>
</table>

---

## Cite and references

- **Citation:** [CITATION.cff](CITATION.cff). **Licence:** no licence file, so default copyright applies; the repository is public by the team's decision (28 Nov 2026).
- **Acknowledgements:** supervised at Taylor's University, Malaysia. The PPO policy, the LiDAR processing and the classical-planner prototype are teammates' work.

**Key references**

- Wang, H., Zhou, F. & Wu, Q. (2026). A robust and intelligent obstacle avoidance method for uncrewed aerial vehicles under the complex and dynamic environment. *IEEE Trans. Veh. Technol.* **75**(3), 4019–4031. [doi:10.1109/TVT.2025.3614493](https://doi.org/10.1109/TVT.2025.3614493)
- Michel, O. (2004). Webots: Professional Mobile Robot Simulation. *Int. J. Adv. Robot. Syst.* **1**(1), 39–42. [doi:10.5772/5618](https://doi.org/10.5772/5618)
- Schulman, J. et al. (2017). Proximal Policy Optimization Algorithms. [arXiv:1707.06347](https://arxiv.org/abs/1707.06347)
- Wilson, E. B. (1927). Probable inference, the law of succession, and statistical inference. *JASA* **22**(158), 209–212. [doi:10.1080/01621459.1927.10502953](https://doi.org/10.1080/01621459.1927.10502953)
- Newcombe, R. G. (1998). Interval estimation for the difference between independent proportions: comparison of eleven methods. *Statistics in Medicine* **17**, 873–890.
- Holm, S. (1979). A simple sequentially rejective multiple test procedure. *Scand. J. Statist.* **6**(2), 65–70. [JSTOR 4615733](https://www.jstor.org/stable/4615733)
- Henderson, P. et al. (2018). Deep Reinforcement Learning That Matters. *AAAI-18*. [arXiv:1709.06560](https://arxiv.org/abs/1709.06560)
- Cobbe, K. et al. (2019). Quantifying Generalization in Reinforcement Learning. *ICML*. [arXiv:1812.02341](https://arxiv.org/abs/1812.02341)

The full Phase 1 reference list is in the [archived write-up](docs/archive/README_v2_phase1.md#references).
