<div align="center">

# DNS — LiDAR-only drone navigation in Webots

**A quadcopter that sees only a 360° LiDAR flies to a different goal every episode, among obstacles that change and people and vehicles that move. We benchmark it against Wang, Zhou & Wu, *IEEE Transactions on Vehicular Technology* (2026), and the target is a Q1 journal paper.**

![Simulator: Webots R2025a](https://img.shields.io/badge/Webots-R2025a-0072B2)
![Verified with Python 3.15.2](https://img.shields.io/badge/Python-3.15.2-0072B2)
![Phase 2: benchmark, from 28 Nov 2026](https://img.shields.io/badge/phase%202-benchmark-E69F00)
![Phase 1 (v2) study: complete and frozen](https://img.shields.io/badge/phase%201%20(v2)-frozen-009E73)
![Generator tests 26 of 26 and v3 world tests 16 of 16 pass](https://img.shields.io/badge/tests-26%2F26%20·%2016%2F16-009E73)
![Public repository, licence not yet decided](https://img.shields.io/badge/public-licence%20not%20yet%20decided-9aa0a6)

<img src="assets/gifs/hero_l00_success.gif" width="760" alt="A quadcopter flying through a warehouse past two storage racks while an orange cart crosses the aisle, reaching the blue goal pad">

<sub>Phase 1: PPO checkpoint `seed7` reaching the goal while a cart sweeps the aisle · WEBOTS CAPTURE · run `L00_C_ppo_seed7_v01`</sub>

</div>

> [!NOTE]
> **Where we are (28 Nov 2026).**
> - **Phase 1 (v2) is complete and frozen.** It is a verified 10 × 6 m warehouse world with one moving cart, six test layouts and 540 logged episodes; [results below](#phase-1-results-v2-frozen).
> - **Phase 2 (benchmark) has started.** The benchmark paper has been read in full and its gaps are listed. Four worlds matching its scenes now exist as a **preview**: generated and checked, but **not yet opened in Webots**.

**On this page:** [Objectives](#objectives) · [The benchmark and its gaps](#the-benchmark-and-its-gaps) · [The four worlds](#the-four-worlds-v3-preview) · [How it works](#how-it-works) · [Team](#team-and-work-packages) · [Plan](#plan-and-decision-gates) · [Phase 1 results](#phase-1-results-v2-frozen) · [Quick start](#quick-start) · [Repository map](#repository-map) · [Archive](#archive-and-history)

---

## Objectives

**Research question.** Can a PPO policy that sees only a 360° 2D LiDAR fly a quadrotor in Webots to a new goal every episode, among changing obstacles and moving people and vehicles, including those that appear from behind cover or from behind the drone? Can it do so more reliably than classical planners, under the benchmark's own evaluation protocol?

**Where the objectives come from:**
- the supervisor's direction for this phase: the benchmark paper, LiDAR input, Webots, dynamic obstacles, a dynamic start and goal, an improved PPO, and a Q1 journal;
- the gaps we confirmed in the benchmark ([G1–G19](docs/benchmark/BENCHMARK_TVT2025.md#7-weaknesses-and-gaps-confirmed));
- Ariana's planning study, whose next step is the same planners in Webots with moving obstacles;
- what Phase 1 taught us: verify the world, count distinct configurations, report intervals.

| # | Objective | Closes | Done when | Owner |
|---|---|---|---|---|
| **O1** | **LiDAR only.** Navigate with the 360° LiDAR, the goal vector and the drone's own velocity. No camera, no map, no privileged sensor at test time. | G1, G3 | every result in the paper uses only these inputs | Sensor teammate, Spencer |
| **O2** | **Dynamic tasks.** A new start, goal and obstacle layout in every episode, in four worlds matched to the benchmark's scenes. | G5, G6 | PPO trained on one set of seeds and tested on a disjoint set, in all four v3 worlds | Khaled |
| **O3** | **Hard moving obstacles.** Walkers who step out from behind cover, walkers who come from behind the drone, and moving vehicles. The benchmark reports that collisions still occur when people approach from behind. | G2, G4, G10, G11 | success and collision rates reported separately for each of these cases | Khaled, Spencer |
| **O4** | **A better PPO that generalises.** It must beat the v2 PPO and the A\*/RRT baselines on worlds it never trained on. | G7, G15 | ≥ 5 training seeds per variant; the gain over each baseline separated at 95 % after Holm correction; one ablation per change | Spencer, Ariana |
| **O5** | **A benchmark-grade evaluation.** Use the benchmark's protocol, add the uncertainty it omits, and use metrics that do not depend on any method's reward. | G8, G12–G16 | 300 episodes per method and scene; 150-step horizon; success at 1 m *and* 0.4 m; collision type, clearance, near misses, path efficiency, time, speed near obstacles; Wilson intervals; Holm-corrected tests | Khaled (harness), everyone |
| **O6** | **Robust to LiDAR errors.** Range noise, missing beams and a tilting mount. | sensor realism | success against at least 4 levels of each error, with intervals | Sensor teammate |
| **O7** | **Verified and reproducible.** Every world solvable, every number traceable, everything public. | G17, G18 | every world passes the A\* check and the Webots checks W1–W6; every published number has a row in a claims register ([Phase 1](evidence/CLAIMS_EVIDENCE.csv), [Phase 2](evidence/CLAIMS_EVIDENCE_PHASE2.csv)) | Khaled |

**The paper's intended contributions.** We claim each one only if the experiments support it.
1. An open, verified Webots benchmark with the benchmark's four scene types. It draws a new start, goal and layout every episode, and includes occlusion and from-behind cases (O2, O3, O7).
2. An improved LiDAR-only PPO, with ablations that show which changes matter (O1, O4, O6).
3. A comparison with classical planners under identical sensing, and under the benchmark's protocol, with intervals and corrected tests (O5).

---

## The benchmark and its gaps

**H. Wang, F. Zhou and Q. Wu, "A Robust and Intelligent Obstacle Avoidance Method for Uncrewed Aerial Vehicles Under the Complex and Dynamic Environment", *IEEE Trans. Veh. Technol.* 75(3), 4019–4031, 2026.** It reports 85–91 % success in dynamic scenes, ahead of NavRL, Navdream, SAC, D3QN, a B-spline planner and two human testers.

| | Benchmark (TVT 2026) | This project |
|---|---|---|
| **Sensor** | one forward RGB-D camera, 90° × 60° | **360° 2D LiDAR**, 720 beams, 5 m |
| **Simulator** | Gazebo with ROS, Hector quadrotor | **Webots R2025a**, verified rigid-body quadrotor |
| **Learning** | D3QN with a 14 M-parameter perception network; 8 discrete actions | **PPO**, continuous velocity commands |
| **Goal** | fixed at (10, 0) | **new every episode** |
| **Obstacle layout** | fixed per scene | **new every episode** |
| **Moving obstacles** | 2–4 pedestrians on fixed paths | 2–4 walkers on new paths every episode, plus a walker from behind and a vehicle |
| **Tested on** | the same 4 scenes it trained on | **held-out** seeds and layouts |
| **Statistics** | point estimates only | **intervals and corrected tests** |

**The gaps that matter most** (19 in total, each with its page: [full analysis](docs/benchmark/BENCHMARK_TVT2025.md#7-weaknesses-and-gaps-confirmed)):
- **Forward camera only.** The authors list LiDAR as future work and admit collisions with pedestrians who come from behind (pp. 12–13).
- **One fixed goal and one fixed layout per scene**, and training and testing in the same four scenes (pp. 8–9). Generalisation is never tested.
- **Pedestrians on fixed paths that never react** (p. 12).
- **No intervals, seeds or significance tests**, and metrics built from each method's own reward (pp. 9–10).

**What their own numbers support.** We re-analysed their Tables IV and V with 95 % intervals and a Holm correction ([§6](docs/benchmark/BENCHMARK_TVT2025.md#6-re-analysis-what-their-own-numbers-support)):
- The lead over NavRL, Navdream and B-spline is solid in Factory, Room and T. In Park, the lead over NavRL and Navdream does not survive the correction.
- The chosen weight α = 0.1 cannot be told apart from α = 0.05 in any scene.
- The gain from their intrinsic reward survives the correction in Factory only.

---

## The four worlds (v3, preview)

![Top-down maps of the four v3 worlds for seed 1, hard tier: Factory with racks and storage, Room with six rooms and a corridor, T with cylinders and panels, Park with vans in bays; start, goal, reference route and walker paths marked](assets/figures/benchmark_v3/BENCH3_overview_s001_hard.png)

<sub>SCHEMATIC, drawn from the generated manifests, not a Webots render. Seeds 1–3 of each world: [Factory](assets/figures/benchmark_v3/BENCH3_Factory_seeds.png) · [Room](assets/figures/benchmark_v3/BENCH3_Room_seeds.png) · [T](assets/figures/benchmark_v3/BENCH3_T_seeds.png) · [Park](assets/figures/benchmark_v3/BENCH3_Park_seeds.png)</sub>

| World | Like the benchmark's | What the seed changes | Who moves (`dynamic` → `hard`) |
|---|---|---|---|
| **Factory** 16 × 12 m | steel racks with boxes | rack rows and gaps, pallet/box/drum stacks, columns | 3 walkers → + walker from behind + loaded cart |
| **Room** 12 × 9 m | rooms joined by doors and windows | which doors are closed, windows, furniture | 2 walkers → + walker from behind + a third walker |
| **T** 16 × 12 m | open floor of cylinders and wall panels | every cylinder and panel | 4 walkers → + walker from behind + cart |
| **Park** 18 × 18 m | car park, walkers stepping out from behind vehicles | which bays hold vans, their colour and direction | 3 walkers → + walker from behind + moving van |

- **Every seed** gives a new start and goal, a new layout, and new paths, speeds and clothes for the walkers. The `static`, `dynamic` and `hard` versions of a seed share one layout, start and goal.
- **Realistic Webots assets:** racks, pallet stacks, doors, textured walls and floors, Mercedes Sprinter vans and animated pedestrians. Every asset and field was checked against the Webots R2025a source.
- **Fair to a single-plane LiDAR.** Anything the drone can hit crosses the 1.14 m scan plane, and floor clutter stays below the airframe.
- **Status: preview.** 12 worlds and 16 automated checks pass. Opening them in Webots is the next step: [checklist W1–W6](docs/benchmark/WORLDS_V3.md#first-run-in-webots-checklist).

```bash
python -m benchworlds --all          # regenerate the 12 committed worlds (seed 1, three tiers each)
python -m benchworlds park hard 7    # any world, tier and seed
python tests/test_benchworlds.py     # the 16 checks, about 1 minute, no Webots needed
```

Design, rules and assets: **[docs/benchmark/WORLDS_V3.md](docs/benchmark/WORLDS_V3.md)**.

---

## How it works

```mermaid
flowchart LR
  G["benchworlds<br/>seeded v3 world:<br/>start, goal, layout, walkers"] --> W["Webots R2025a<br/>8 ms physics · 125 Hz autopilot"]
  W -->|"raw scan<br/>720 beams, 360°"| P["LiDAR processing<br/>(sensor teammate)"]
  P -->|"observation"| C{"controller"}
  C -->|"PPO (Spencer)"| A["velocity command<br/>every 0.2 s"]
  C -->|"A* / RRT (Ariana)"| A
  A --> W
  W --> L["per-episode logs"] --> E["evaluation harness<br/>benchmark protocol + intervals"] --> R["paper tables<br/>and figures"]
  style G fill:#e8f1f8,stroke:#0072B2
  style P fill:#fdf0e6,stroke:#E69F00
  style C fill:#e9f7f1,stroke:#009E73
```

Three clocks nest exactly: **8 ms** physics, **125 Hz** attitude loop, **5 Hz** commands ([ADR-008](docs/decisions/ADR-008-5-hz-velocity-commands-125-hz-loop-8-ms-step.md)). Evaluation always runs in Webots. PPO may train in a faster surrogate only if it passes gate D3.

---

## Team and work packages

| Person | Role | Work package | Next deliverable |
|---|---|---|---|
| **Khaled** ([@khh4lid](https://github.com/khh4lid)) | Simulation environment | **WP-ENV** worlds, **WP-EVAL** harness | open the v3 worlds in Webots (W1–W6); connect the manifests to the harness; pass the reset gate |
| **Spencer** *(handle to confirm)* | PPO policy | **WP-PPO** | document the current PPO; train on v3 seeds; ≥ 5 seeds per variant |
| *(name to confirm)* | Sensor and perception | **WP-SENS** | sensor v3 output; LiDAR noise model; check W3 |
| **Ariana** *(spelling and handle to confirm)* | Traditional algorithms and evaluation | **WP-BASE** | A\* and RRT on the v3 worlds, with an oracle map and with LiDAR replanning |
| **The supervisor** | Supervision | — | decision D1 (comparison mode) and the open Phase 1 decisions |

**Start here, by role:**
- **Everyone:** the [Objectives](#objectives) above, then the [research plan](docs/RESEARCH_PLAN.md).
- **Supervisor:** the [benchmark analysis](docs/benchmark/BENCHMARK_TVT2025.md) and the [Phase 1 summary](docs/team/FOR_SUPERVISOR.md).
- **Spencer:** [WP-PPO](docs/RESEARCH_PLAN.md#wp-ppo-an-improved-policy-spencer) and the [PPO contract](docs/team/FOR_SPENCER.md).
- **Sensor:** [WP-SENS](docs/RESEARCH_PLAN.md#wp-sens-lidar-processing-the-sensor-teammate) and the [sensor guide](docs/team/FOR_SENSOR_TEAM.md).
- **Ariana:** [WP-BASE](docs/RESEARCH_PLAN.md#wp-base-traditional-baselines-in-webots-ariana) and [her baselines folder](baselines/traditional/README.md).
- **New contributor:** [CONTRIBUTING](CONTRIBUTING.md) and the [decision records](docs/decisions/README.md).

Teammates' code stays in their own repositories. This one records the interfaces and the SHA-256 of each file it ran against. Ariana's prototype is included unmodified and credited. **Still to confirm:** my full name for `CITATION.cff`, Spencer's surname and handle, the sensor teammate's name and handle, and the spelling of Ariana's name and her handle.

---

## Plan and decision gates

| When (weeks from the start of Phase 2) | Khaled | Sensor | Spencer | Ariana |
|---|---|---|---|---|
| 0–1 | W1–W6 in Webots; gate D1; v3 contracts | sensor v3 contract | document PPO v2 | plan the port |
| 2–5 | harness v3; reset gate D2 | noise model; output 2 | PPO v3 variants, 5 seeds each | A\*/RRT on v3 worlds |
| 6–7 | run the experiments E1–E6 | robustness sweeps | ablations | baseline runs |
| 8–10 | paper: environment, evaluation | paper: sensing | paper: learning | paper: baselines |

| Gate | Question | Status |
|---|---|---|
| **D1** | Compare protocol-matched, or re-implement the benchmark? | **protocol-matched recommended** ([why](docs/benchmark/BENCHMARK_TVT2025.md#9-how-we-will-compare-fairly-decision-d1)); team to agree |
| **D2** | Does the deterministic reset pass the strict order-independence gate? | open: fails 1 of 5 targets (2.139e-04 m) |
| **D3** | Does a training surrogate agree with Webots? | proposed: ≤ 0.05 m sector error, ≥ 90 % outcome agreement |
| **D4** | L04: keep it excluded, or run a longer diagnostic? | the supervisor's decision |
| **W1–W6** | Do the v3 worlds behave in Webots as the manifests say? | not yet run |

Full plan: work packages, experiments E1–E6, paper outline, risks: **[docs/RESEARCH_PLAN.md](docs/RESEARCH_PLAN.md)**.

---

## Phase 1 results (v2, frozen)

One 10 × 6 m warehouse with a moving cart, and six layouts on a ladder from "barely changed" to "deliberately hard". Each layout was validated and frozen before any controller saw it. **540 episodes, 480 distinct configurations.** The full write-up is [archived here](docs/archive/README_v2_phase1.md).

| Layout | What changes | PPO, pooled over 3 checkpoints [Wilson 95 %] | Reference traversal |
|---|---|---|---|
| **L00** training | — | **24/45 = 0.533** [0.391, 0.671] | goal, 50 steps |
| **L01** perturbed | positions ±0.3 m, yaw ±10° | **20/45 = 0.444** [0.309, 0.588] | goal, 50 steps |
| **L02** mirrored | reflected about y = 0 | **24/45 = 0.533** [0.391, 0.671] | goal, 51 steps |
| **L03** aisle shift | racks moved, sides swapped | **20/45 = 0.444** [0.309, 0.588] | goal, 52 steps |
| **L04** clutter | extra crate stacks | *0/45, excluded:* the reference never reached the goal either | not reached |
| **L05** hard | narrow gate, hidden goal | **0/45** [0.000, 0.079] | goal, 56 steps |

- **Mirror test:** the same success on the exact mirror image of the training layout (24/45 on both), flown by a genuinely different route. This is no sign of left–right memorisation, but it does not prove there is none.
- **Generalisation limit:** 0/45 on L05, a layout the reference traversal proved passable.
- **Verification:**
  - the observation interval is 0.200000 s;
  - the LiDAR matches an analytic ray cast to 0.048 m per beam, and the moving cart to 0.0193 m (n = 650);
  - L00 reproduces 10/10 cells of v1 when the session is replayed in order, while a single episode run in isolation can drift up to 0.287 m ([detail](docs/verification/RESET_DETERMINISM.md));
  - six defects were found by these checks: five are fixed, and the reset is still open.

> [!IMPORTANT]
> **The Wilson intervals are approximate.** A Wilson interval assumes independent trials. The 15 cart-phase variants inside a cell are run back to back and are coupled through residual airframe state across the reset (`docs/verification/RESET_DETERMINISM.md`), so they are not strictly independent draws, and the intervals should be read as indicative rather than exact. Six layouts with one seed per family is a pilot; no trend is fitted.

Results data: `results/v2_S6/`; every claim traced to a file: [`evidence/CLAIMS_EVIDENCE.csv`](evidence/CLAIMS_EVIDENCE.csv); the 27 Nov deck: [`DNS_SimEnv_FINAL_2026-11-27.pdf`](docs/meetings/2026-11-27/DNS_SimEnv_FINAL_2026-11-27.pdf).

---

## Quick start

**Needs:**
- Webots R2025a;
- Python 3.15 (verified with 3.15.2) and `requirements.txt`;
- for anything that runs a policy, Spencer's `DroneNavPPO` tree beside this repository, or `DNS_PPO_DIR` pointing at it. That tree is not included here.

```powershell
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python -m pip install -r requirements.txt
```

| What | Command | Needs Webots |
|---|---|---|
| Phase 1 generator tests | `python tests/test_generator.py` (26 checks) | no |
| v3 world tests | `python tests/test_benchworlds.py` (16 checks) | no |
| Regenerate the v3 worlds and maps | `python -m benchworlds --all --maps` | no |
| Re-analyse the benchmark's numbers, then rebuild the Phase 2 claims | `python scripts/benchmark_reanalysis.py` then `python scripts/make_claims_phase2.py` | no |
| Open a v3 world | Webots → `worlds/BENCH3_Factory_hard_s001.wbt` | yes |
| Verify one Phase 1 layout | `python scripts/run_gates.py L00` | yes |
| Re-run all 540 Phase 1 episodes | `python reproduce.py --full` (~19 min) | yes |
| Check the documentation links | `python scripts/check_docs.py` | no |

**Contributing.** Branch from `main` (`feature/…`, `fix/…`, `docs/…`) and open a pull request. No force-pushes and no history rewriting. Results folders are append-only, and meeting tags are never moved. See [CONTRIBUTING](CONTRIBUTING.md).

---

## Repository map

```
benchworlds/   v3 world generator: four benchmark scenes, seeded            (Phase 2)
worlds/        Webots worlds: BENCH3_* (v3 preview) and DNS_L0* (Phase 1)
config/        benchmark_v3/ manifests (v3); scenarios/ the 12 Phase 1 scenarios
controllers/   dns_scene_director moves v3 carts and vans; diagnostics
dns/           the simulation package: scenario, backend, autopilot, sensing, generator
protos/        DnsQuadcopter.proto: airframe, rotors, LiDAR mount
baselines/     Ariana's A*/RRT prototype (notebook, report, slides)
docs/          benchmark/ (paper analysis, v3 worlds) · RESEARCH_PLAN.md · team guides
               · interfaces · decisions · verification · results · meetings · archive/
results/       v2_S6/ (540 episodes) · v1_L00/ · benchmark_tvt2025/ (the paper's numbers)
scripts/       runners, figure builders, re-analysis, docs and security checks
tests/         generator tests, v3 world tests, Webots clients
evidence/      claims → files → scripts; hashes; environment
assets/        figures, GIFs, renders
```

---

## Archive and history

- **The full Phase 1 README**, with the world specification, the 14 design decisions, verification, the reset cohorts, the v1 corrections, limitations, the figure gallery and references: [docs/archive/README_v2_phase1.md](docs/archive/README_v2_phase1.md).
- **Everything archived:** [docs/archive/](docs/archive/README.md). The frozen meeting build is tag [`meeting-2026-11-27-v3`](https://github.com/khh4lid/dns-webots-simulation/tree/meeting-2026-11-27-v3).
- **What changed and when:** [CHANGELOG.md](CHANGELOG.md).

---

## Cite · licence · acknowledgements

- **Citation metadata:** [CITATION.cff](CITATION.cff).
- **Licence:** *not yet decided*. The repository is **public** by the team's decision (28 Nov 2026). Until a licence file is added, default copyright applies.
- **Acknowledgements:** supervised at Taylor's University, Malaysia. The PPO policy, the raw-sensor processing and the traditional-planner prototype are my teammates' work.

**Key references** (each checked against a DOI or the publisher's page):
- Wang, H., Zhou, F. & Wu, Q. (2026). A robust and intelligent obstacle avoidance method for uncrewed aerial vehicles under the complex and dynamic environment. *IEEE Trans. Veh. Technol.* **75**(3), 4019–4031. [doi:10.1109/TVT.2025.3614493](https://doi.org/10.1109/TVT.2025.3614493)
- Michel, O. (2004). Webots: Professional Mobile Robot Simulation. *Int. J. Adv. Robot. Syst.* **1**(1), 39–42. [doi:10.5772/5618](https://doi.org/10.5772/5618)
- Schulman, J. et al. (2017). Proximal Policy Optimization Algorithms. [arXiv:1707.06347](https://arxiv.org/abs/1707.06347)
- Wilson, E. B. (1927). Probable inference, the law of succession, and statistical inference. *JASA* **22**(158), 209–212. [doi:10.1080/01621459.1927.10502953](https://doi.org/10.1080/01621459.1927.10502953)
- Newcombe, R. G. (1998). Interval estimation for the difference between independent proportions: comparison of eleven methods. *Statistics in Medicine* **17**, 873–890.
- Holm, S. (1979). A simple sequentially rejective multiple test procedure. *Scand. J. Statist.* **6**(2), 65–70. [JSTOR 4615733](https://www.jstor.org/stable/4615733)
- Henderson, P. et al. (2018). Deep Reinforcement Learning That Matters. *AAAI-18*. [arXiv:1709.06560](https://arxiv.org/abs/1709.06560)
- Cobbe, K. et al. (2019). Quantifying Generalization in Reinforcement Learning. *ICML*. [arXiv:1812.02341](https://arxiv.org/abs/1812.02341)

The full Phase 1 reference list is in the [archived README](docs/archive/README_v2_phase1.md#references).
