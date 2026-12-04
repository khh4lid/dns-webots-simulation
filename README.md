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
  <img alt="Four worlds pass the Webots checks" src="https://img.shields.io/badge/Webots%20checks-4%20worlds%20pass-009E73">
  <img alt="Generator tests 26 of 26 and world tests 33 of 33 pass" src="https://img.shields.io/badge/tests-26%2F26%20·%2033%2F33-009E73">
</p>

<p align="center">
  <a href="#objectives">Objectives</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#the-benchmark">The benchmark</a> ·
  <a href="#the-worlds">The worlds</a> ·
  <a href="#team">Team</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#archive">Archive</a>
</p>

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

Their camera sees only forward, and they report collisions with pedestrians who come from behind (pp. 12–13): our 360° LiDAR is aimed at exactly that case. The full analysis, the 19 gaps we confirmed and how we compare fairly: [BENCHMARK_TVT2025.md](docs/benchmark/BENCHMARK_TVT2025.md).

---

## The worlds

Four worlds matched to the benchmark's scenes. Every seed gives a new layout, and every episode a new start and goal. A Supermarket and a Street are on the [`feature/six-worlds-v3`](https://github.com/khh4lid/dns-webots-simulation/tree/feature/six-worlds-v3) branch.

<table>
<tr>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#1--open-hall"><img src="assets/worlds_v3/1_open_hall/card.gif" width="100%" alt="Open Hall: the drone crosses an exhibition hall with red columns while people walk"></a><br><b>1 · Open Hall</b> · 16 × 12 m · <i>benchmark: T</i><br>columns, wall panels, a box cart · 4 walkers</td>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#2--factory"><img src="assets/worlds_v3/2_factory/card.gif" width="100%" alt="Factory: the drone flies between racks and pallet stacks while people walk"></a><br><b>2 · Factory</b> · 16 × 12 m · <i>benchmark: Factory</i><br>loaded racks, pallet and carton stacks, drums · 3 walkers</td>
</tr>
<tr>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#3--office"><img src="assets/worlds_v3/3_office/card.gif" width="100%" alt="Office: the drone flies from one room through the corridor into another"></a><br><b>3 · Office</b> · 12 × 9 m · <i>benchmark: Room</i><br>six rooms off a corridor, doors, furniture · 2 walkers</td>
<td width="50%" valign="top"><a href="docs/worlds/GALLERY_V3_PREVIEW.md#4--car-park"><img src="assets/worlds_v3/4_car_park/card.gif" width="100%" alt="Car Park: the drone flies between vans while people cross and a van drives"></a><br><b>4 · Car Park</b> · 18 × 20 m · <i>benchmark: Park</i><br>vans in bays, pillars, crates · 3 walkers</td>
</tr>
</table>

<sub>Click a world for all its screenshots and GIFs. Rush hour adds a fast walker who comes from behind the drone, and a cart, a van or a third walker.</sub>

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
<td width="50%" valign="top"><img src="assets/worlds_v3/4_car_park/movers.gif" width="100%" alt="Car Park: a white van drives along the aisle, stops and reverses while people walk between the vans"><br><b>People and vehicles move:</b> the van drives, stops and reverses; people cross between the vans, and one comes from behind</td>
</tr>
</table>

**Three versions of every world, with the same layout and the same start/goal pairs: empty · with people · rush hour**

<img src="assets/worlds_v3/2_factory/tiers.jpg" width="100%" alt="The Factory three times from the same camera: empty, with people, and at rush hour">

### Checked in Webots

| World | Loads complete | Movers follow their paths | LiDAR matches the geometry | Real-time speed | Clean reset | Flown start → goal |
|---|:-:|:-:|:-:|:-:|:-:|:-:|
| Open Hall | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| Factory | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| Office | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| Car Park | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |

Every LiDAR beam is compared with an exact ray cast of the collision shapes: every object type agrees within 0.05 m (the worst, the parked vans, 0.029 m). People are a 0.30 m cylinder by design, the usual human radius in crowd-navigation work, and their difference is reported separately. Seeds are frozen: training 1000–1999, validation 2000–2049, test 3000–3029 ([`seeds.json`](config/benchmark_v3/seeds.json)).

[Validation summary](results/bench_v3/validation/SUMMARY.md) · [design and rules](docs/benchmark/WORLDS_V3.md) · **[every screenshot and GIF →](docs/worlds/GALLERY_V3_PREVIEW.md)**

---

## Team

<img src="assets/diagrams/team.png" width="100%" alt="Who does what: Khaled builds the worlds and runs the evaluation; Spencer trains the PPO policy; Tao Wan processes the LiDAR; Ariana builds the A* and RRT baselines; Raina reviews the worlds and the protocol against the benchmark; the supervisor sets the direction.">

| Person | Work | Start here |
|---|---|---|
| **Khaled** ([@khh4lid](https://github.com/khh4lid)) | worlds, Webots checks, evaluation harness | [research plan](docs/RESEARCH_PLAN.md) |
| **Spencer** | PPO policy | [PPO guide](docs/team/FOR_SPENCER.md) |
| **Tao Wan** | LiDAR processing | [sensor guide](docs/team/FOR_SENSOR_TEAM.md) |
| **Ariana** | A\* and RRT baselines | [baselines](baselines/traditional/README.md) |
| **Raina** | benchmark review, with Khaled | [benchmark analysis](docs/benchmark/BENCHMARK_TVT2025.md) |
| **The supervisor** | direction and decisions | [one-page summary](docs/team/FOR_SUPERVISOR.md) |

Teammates' code stays in their own repositories; this one records the interfaces and the SHA-256 of each file it ran against. New contributors: [CONTRIBUTING](CONTRIBUTING.md).

---

## Quick start

Needs Webots R2025a and Python 3.15. The first time a world opens, Webots downloads its assets once ([setup](docs/WEBOTS.md)).

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python -m pip install -r requirements.txt

python tests/test_benchworlds.py        # the 33 world checks, no Webots needed
python -m benchworlds park hard 7       # make any world, version and seed
```

Then open `worlds/BENCH3_Park_hard_s001.wbt` in Webots. Running a policy needs Spencer's `DroneNavPPO` tree beside this repository, or `DNS_PPO_DIR` pointing at it.

<details>
<summary><b>All commands</b></summary>

| What | Command | Needs Webots |
|---|---|---|
| v3 world tests | `python tests/test_benchworlds.py` (33 checks) | no |
| Phase 1 generator tests | `python tests/test_generator.py` (26 checks) | no |
| Regenerate the v3 worlds and maps | `python -m benchworlds --all --maps` | no |
| Re-analyse the benchmark's numbers, then rebuild the Phase 2 claims | `python scripts/benchmark_reanalysis.py` then `python scripts/make_claims_phase2.py` | no |
| Rebuild the diagrams | `python scripts/make_diagrams.py` | no |
| Check the documentation links | `python scripts/check_docs.py` | no |
| Run the Webots checks on the v3 worlds | `python scripts/validate_worlds_v3.py` | yes |
| Re-run all 540 Phase 1 episodes | `python reproduce.py --full` (~19 min) | yes |

</details>

<details>
<summary><b>Repository map</b></summary>

```
benchworlds/   v3 world generator: four benchmark scenes, seeded
worlds/        Webots worlds: BENCH3_* (v3) and DNS_L0* (Phase 1)
config/        benchmark_v3/ manifests and frozen seeds; scenarios/ (Phase 1)
controllers/   scene director (carts, vans), camera rig, diagnostics
dns/           simulation package: scenario, backend, autopilot, sensing, generator
protos/        DnsQuadcopter.proto: airframe, rotors, LiDAR mount
baselines/     Ariana's A*/RRT prototype (notebook, report, slides)
docs/          benchmark analysis, research plan, worlds, team guides, decisions, archive
results/       Webots validation (bench_v3/), Phase 1 runs (v2_S6/), the benchmark's numbers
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
