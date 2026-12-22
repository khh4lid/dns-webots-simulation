# Benchmark paper: Wang, Zhou & Wu, IEEE TVT (2026) — full analysis

The team's benchmark, chosen on the supervisor's direction on 28 Nov 2026.

> [!NOTE]
> **Reading status: read in full.** The author version (13 pages) was read on 28 Nov 2026. Page numbers below refer to that PDF. Everything is paraphrased; numbers come from the paper's tables and text. Where we computed something from their numbers, we say so and link the script.

**On this page:** [1 Citation](#1-citation) · [2 The paper in one paragraph](#2-the-paper-in-one-paragraph) · [3 Extraction sheet](#3-extraction-sheet) · [4 Their four worlds and ours](#4-their-four-worlds-and-our-versions) · [5 Protocol and results](#5-their-evaluation-protocol-and-results) · [6 Re-analysis](#6-re-analysis-what-their-own-numbers-support) · [7 Weaknesses and gaps](#7-weaknesses-and-gaps-confirmed) · [8 Hypotheses status](#8-our-earlier-hypotheses-status-after-reading) · [9 Fair comparison (D1)](#9-how-we-will-compare-fairly-decision-d1) · [10 What we must not claim](#10-what-we-must-not-claim)

---

## 1. Citation

H. Wang, F. Zhou and Q. Wu, "A Robust and Intelligent Obstacle Avoidance Method for Uncrewed Aerial Vehicles Under the Complex and Dynamic Environment," *IEEE Transactions on Vehicular Technology*, vol. 75, no. 3, pp. 4019–4031, Mar. 2026. DOI [10.1109/TVT.2025.3614493](https://doi.org/10.1109/TVT.2025.3614493) (IEEE Xplore 11180066). The author version is released under CC BY-NC-ND 4.0.

## 2. The paper in one paragraph

A quadrotor must reach a goal in cluttered indoor-like scenes while pedestrians move around it, using only a **forward RGB-D camera** with a limited field of view. The authors pretrain a Transformer **environment-perception network** that predicts what the drone would see next and estimates the distance to obstacles in the directions the camera cannot see. A **D3QN** policy then flies the drone with 8 discrete actions. Its reward adds an **intrinsic term** that pays the drone for turning towards directions where the perception network was surprised, so it actively looks into blind spots. In four Gazebo scenes with pedestrians, this reaches 85–91 % success, ahead of NavRL, Navdream, SAC, D3QN, a B-spline planner and two human testers (pp. 1, 9–12).

## 3. Extraction sheet

| Item | Benchmark | Page | Ours today (v2, verified in this repository) |
|---|---|---|---|
| Simulator, vehicle | Gazebo with ROS; Hector quadrotor, about 0.6 m across | 8 | Webots R2025a; rigid-body quadrotor, 0.18 m collision radius; 8 ms physics, 125 Hz inner loop |
| Flight height | 1.2 m | 8 | 1.0 m; LiDAR plane at 1.14 m |
| Sensor | one **forward RGB-D camera**, 90° × 60° field of view, image resized to 72 × 48 × 4 | 5, 8 | **360° 2D LiDAR**, 720 beams, 5 m range, 12 sectors |
| Privileged sensing in training | two extra depth cameras at ±60°, used only to supervise training | 8 | none |
| Other inputs | time, goal offset, heading (cos, sin), own velocity | 5 | goal (distance, bearing), own velocity; two frames, 52 numbers |
| Perception network | Transformer encoder (8 attention heads) over a sequence of 24 frames, VGG-style VAE; predicts next frame, side depths and a distribution over 108 direction sectors; 14.18 M parameters, 5 ms per inference | 5, 8 | none; fixed sector binning (`navigation.pack_scan`) |
| Perception pretraining | about 30 GB of random-action data; AdamW, learning rate 3e-4, batch 32, 1.6e4 epochs | 6 | — |
| Policy | D3QN, 91,725 parameters, 0.6 ms per inference | 7, 8 | PPO (Spencer), from-scratch NumPy |
| Actions | 8 discrete (forward speed, yaw rate) pairs; at most 1 m/s and 1 rad/s; new observation about every 0.2 s | 8 | 2 continuous velocities, 1.2 m/s per axis, every 0.2 s; fixed yaw |
| Reward | progress to goal; collision −4; goal +8; time −0.05 per step; plus intrinsic term weighted by α (best α = 0.1) | 7, 8, 9 | Spencer's training reward, to be documented (WP-PPO) |
| RL settings | learning rate 5e-4, γ 0.98, τ 0.01, batch 512, buffer 2.5e5, 7e4 iterations, 150 steps per episode | 8 | 3 PPO checkpoints (seeds 7, 19, 43); 90 steps per episode |
| Start and goal | two drones per episode; starts in two 2 × 1 m boxes, random heading; **goal fixed at (10, 0)** | 8 | fixed: (0.85, 0) → (9.15, 0) |
| Success | within **1 m** of the goal, no collision, within 150 steps | 8, 9 | within **0.4 m**, no collision, within 90 steps |
| Scenes | 4: Factory, Room, T, Park — the **same four** for training and testing | 8, 9 | 6 seeded layouts (L00–L05) with held-out tests |
| Moving obstacles | pedestrians, 2–4 per scene, 0.5–1.5 m/s per round, on **fixed paths that do not react** | 8, 12 | one scripted cart, 0.45 m/s |
| Test protocol | 8 scenes (4 dynamic, 4 static) × **300 episodes** per method; humans **50** | 9 | 540 episodes (480 distinct configurations) |
| Metrics | success rate, average reward, reward on success, time, speed; speed and turn angle near walls | 9, 10, 12 | outcome by type (static, cart, wall, timeout); path efficiency against A\*; minimum clearance; near misses |
| Statistics | point estimates only; **no intervals, no seeds, no significance tests** | 10 | Wilson 95 % intervals; distinct configurations counted once |
| Baselines | Navdream, NavRL (PPO), SAC, D3QN, B-spline planner, 2 human testers | 9 | direct, reactive; A\*/RRT being ported (Ariana) |
| Hardware | one RTX 3070 | 9 | CPU |
| Real flight | none (future work) | 13 | none |
| Code and data | no release stated | — | this repository; scenarios hashed; every claim traced |
| Stated limitations | collisions with pedestrians that come from behind or turn suddenly; pedestrians do not react; RGB-D alone is not enough for all-round avoidance; lighting | 12, 13 | see the README |

## 4. Their four worlds and our versions

Fig. 10 of the paper (p. 8) shows the four training scenes. We rebuilt each scene type for Webots and made it harder in the ways the paper's own limitations point to. Design and rules: **[WORLDS_V3.md](WORLDS_V3.md)**.

| Scene | In the paper (Fig. 10, p. 8) | Our v3 version (preview) |
|---|---|---|
| **Factory** | open steel racks with boxes; 3 pedestrians walking the aisles | 16 × 12 m; 2–3 rows of loaded racks with cross-aisles; pallet, box and drum stacks; tool cabinets; columns — **all placed by the seed**; 3 pedestrians (crossing, emerging from behind a rack, wandering) |
| **Room** | wooden-walled rooms joined by doors and windows; furniture; 2 pedestrians | 12 × 9 m office: 6 rooms and a corridor; **doors open or closed by the seed**; pass-through windows the drone can use and people cannot; tall furniture; 2 pedestrians walking room to room |
| **T** | open floor with tall cylinders and short wall panels; 4 randomly moving pedestrians (back-and-forth in the figure) | 16 × 12 m hall; 8–12 cylinders and 4–7 panels **placed by the seed**; 4 pedestrians (2 sweeping, 2 wandering) |
| **Park** | underground car park; parked pickups in painted bays, one askew; 3 pedestrians stepping out from behind them | 18 × 20 m car park; 12 bays **filled at random** with tall vans in random colours and directions, sometimes one askew; pillars; 3 pedestrians (2 step out from between vans) |
| **All four** | goal fixed at (10, 0); same scenes in training and testing | **new start and goal for every seed**; a `hard` tier adds a walker who comes **from behind** and a moving vehicle; static and dynamic versions share the layout, as in the paper |

## 5. Their evaluation protocol and results

**Protocol (p. 9).** Every method runs 300 test episodes in each of 8 scenes: the 4 dynamic scenes and their static versions without pedestrians. The human testers fly 50 episodes each and the better tester's result is kept. An episode succeeds when the drone ends within 1 m of the goal without a collision inside 150 steps.

**Results.** Success rate in the dynamic scenes (Table V, p. 10), with the 95 % Wilson interval **we computed** from 300 episodes (50 for humans):

| Method | Factory | Room | T | Park |
|---|---|---|---|---|
| **Ours (α = 0.1)** | **0.850** [0.805, 0.886] | **0.863** [0.820, 0.898] | **0.877** [0.835, 0.909] | **0.907** [0.868, 0.935] |
| Ours (α = 0.05) | 0.823 [0.776, 0.862] | 0.877 [0.835, 0.909] | 0.877 [0.835, 0.909] | 0.877 [0.835, 0.909] |
| Ours (α = 0, no intrinsic reward) | 0.683 [0.629, 0.733] | 0.813 [0.765, 0.853] | 0.793 [0.744, 0.835] | 0.840 [0.794, 0.877] |
| NavRL | 0.637 [0.581, 0.689] | 0.683 [0.629, 0.733] | 0.647 [0.591, 0.699] | 0.843 [0.798, 0.880] |
| Navdream | 0.457 [0.401, 0.513] | 0.437 [0.382, 0.493] | 0.683 [0.629, 0.733] | 0.850 [0.805, 0.886] |
| B-spline | 0.393 [0.340, 0.450] | 0.710 [0.656, 0.758] | 0.477 [0.421, 0.533] | 0.643 [0.588, 0.695] |
| Human (n = 50) | 0.70 [0.56, 0.81] | 0.66 [0.52, 0.78] | 0.74 [0.60, 0.84] | 0.76 [0.63, 0.86] |

In the static scenes (Table IV) NavRL, B-spline, the humans and their method all score 0.98–1.00. All rates with intervals: [`results/benchmark_tvt2025/reanalysis.csv`](../../results/benchmark_tvt2025/reanalysis.csv).

## 6. Re-analysis: what their own numbers support

We turned each published rate back into a count (rate × 300, or × 50 for humans) and tested the comparisons the paper draws in its text: 28 pairwise differences, with Newcombe 95 % intervals and a Holm correction across the 28. Script: [`scripts/benchmark_reanalysis.py`](../../scripts/benchmark_reanalysis.py); output: [`comparisons.csv`](../../results/benchmark_tvt2025/comparisons.csv).

| Finding | Evidence |
|---|---|
| **The main claim holds in three scenes.** Their method beats NavRL, Navdream and B-spline in Factory, Room and T, and the differences survive the correction. | e.g. Factory vs NavRL +0.213 [+0.144, +0.280] |
| **In Park the lead over NavRL and Navdream is marginal.** It is separated at 95 % (+0.063 and +0.057, lower bounds about +0.01) but does not survive the Holm correction. | Holm-adjusted p 0.19 and 0.27 |
| **"Better than humans" holds in Room and Park only.** In Factory and T the 50-episode human sample is too small after correction. | Holm p 0.12 (Factory), 0.13 (T) |
| **The chosen α = 0.1 is not distinguishable from α = 0.05** in any scene, nor from α = 0.2 after correction. The data fit a flat optimum between 0.05 and 0.2. | α 0.1 − α 0.05: +0.027, −0.013, 0.000, +0.030; none separated |
| **The intrinsic-reward gain (α = 0.1 vs α = 0) survives the correction in Factory only.** In Room it is not separated even before correction. This is the paper's central contribution. | Room +0.050 [−0.009, +0.109] |
| **The static scenes are saturated.** 17 of 28 static cells are at 0.98 or above, so they cannot rank the stronger methods. | Table IV |
| **Two printed rates cannot be a count out of 300** at three decimals: SAC in Park (0.654) and α = 0.5 in Room (0.766). Probably rounding slips; minor, but worth noting. | 196/300 = 0.653, 230/300 = 0.767 |

> [!IMPORTANT]
> These intervals assume independent episodes and treat the printed rates as exact. The paper reports neither seeds nor run-to-run variation, so the true uncertainty is **larger** than shown here, not smaller.

## 7. Weaknesses and gaps (confirmed)

Each gap is confirmed in the text (page given) and maps to one of our objectives in the [README](../../README.md#objectives). We state them as gaps in *their evaluation*, not as errors in their method.

### Sensing

| # | Gap | Page | Why it matters | Our answer |
|---|---|---|---|---|
| G1 | Forward camera only (90° × 60°). The authors themselves say RGB-D is not enough for all-round avoidance and name LiDAR as future work. | 8, 13 | Most of their machinery exists to guess what the camera cannot see. | **O1**: 360° LiDAR removes the field-of-view blind spot by design. |
| G2 | Collisions remain with pedestrians that **approach from behind** or turn suddenly. | 12 | Their method cannot see behind; nobody measures this case on its own. | **O3, covered.** From behind and from cover since v3.0: an *overtaking* walker and an *emerging* one in every `hard` world. Stopping and sudden turns since v3.2: a walker that pauses 1.5–4.0 s and one that turns 90°–180° inside a 0.2 s step, in the Office one walker doing both. Each case is reported on its own. See [the review](WEAK_POINTS_REVIEW.md). |
| G3 | Two extra side cameras supervise training only. | 8 | Training uses information the deployed drone lacks; any comparison must say so. | We use no privileged sensors at test time; a privileged critic in training is allowed only as a reported ablation (WP-PPO). |
| G4 | Occlusion is never separated from field of view. A pedestrian behind a rack is invisible to **any** line-of-sight sensor, including LiDAR. | 8, 11 | The honest question for LiDAR is occlusion, not field of view. | **O3**: *emerging* walkers start hidden behind static bodies (checked by ray cast); the manifest records which agents start hidden. |

### Task design

| # | Gap | Page | Why it matters | Our answer |
|---|---|---|---|---|
| G5 | **Goal fixed at (10, 0)**; starts drawn from two small boxes. | 8 | The policy can memorise one route per scene; success may not transfer to other goals. | **O2**: a new start and goal for every seed, with distance, clearance and A\* rules. |
| G6 | **Static obstacles fixed** in each scene. | 8 | Same as above: the layout can be learned. | **O2**: layouts drawn per seed (racks, stacks, doors, bays, cylinders, panels). |
| G7 | **Training and testing use the same four scenes.** | 9 | The reported success is a training-distribution score; generalisation is untested. | **O4**: held-out seeds and layouts never seen in training, as in our v2 ladder and mirror test. |
| G8 | Success needs only **1 m** to the goal, about 1.7 drone widths. | 8 | A loose goal hides imprecise final approaches. | **O5**: report both our 0.4 m and their 1 m criterion from the same runs. |
| G9 | Two drones per episode during training; whether they can see or hit each other is not stated. | 8 | An unexplained interaction source. | One drone per episode. |

### Moving obstacles

| # | Gap | Page | Why it matters | Our answer |
|---|---|---|---|---|
| G10 | Pedestrians follow **fixed paths and never react**. | 12 | Real people react; fixed paths can also be memorised. | **O3, partly covered.** Paths, speeds, phases and looks are drawn per seed, and since v3.2 the speed changes along a walk and walkers pause. They still **do not react to the drone**, which the benchmark shares and which stays a stated limitation. |
| G11 | Only pedestrians move; nothing large moves. | 8 | Large moving occluders (carts, vehicles) are common in factories and car parks. | `hard` tier adds a loaded cart or a moving van. |

### Statistics and metrics

| # | Gap | Page | Why it matters | Our answer |
|---|---|---|---|---|
| G12 | **No intervals, seeds or tests.** Our re-analysis shows the α choice and the Park lead are not statistically supported. | 10 | Q1 reviewers expect uncertainty. | **O5**: Wilson intervals, ≥ 5 training seeds, paired tests with correction. |
| G13 | Reward-based metrics (Re, SusRe) depend on each method's own reward; for B-spline they cannot be computed. | 9 | They do not compare methods. | **O5**: method-independent metrics only. |
| G14 | No collision breakdown, clearance or near-miss metric. | 9 | "Success" hides how close the calls were. | **O5**: outcome by type, minimum clearance, near misses < 0.30 m, path efficiency against A\*. |
| G15 | Static scenes are saturated (17 of 28 cells ≥ 0.98). | 10 | They cannot separate the strong methods. | Harder static layouts; the straight line is blocked in most seeds. |
| G16 | Humans: 2 testers, keyboard, best of the two kept, 50 episodes. | 9 | Small and best-of-two biased. | We do not use a human baseline; if added, all testers are reported. |

### Reproducibility and realism

| # | Gap | Page | Why it matters | Our answer |
|---|---|---|---|---|
| G17 | No code, scene or data release is stated, including the 30 GB pretraining set. | 6 | The results cannot be reproduced. | **O6**: public repository, hashed scenarios, seeded generator, every claim traced. |
| G18 | Scenes are not checked for solvability. | — | Failures cannot be told apart from impossible tasks. | Every v3 world passes an A\* check; v2 also confirms passability with a flown reference (L04 excluded for that reason). |
| G19 | Simulation only. | 13 | **A limit we share.** | We state it and claim nothing about real flight. |

## 8. Our earlier hypotheses: status after reading

| | Hypothesis (before reading) | Status | Evidence |
|---|---|---|---|
| H1 | Vision input with a limited field of view, sensitive to light | **Confirmed** | forward RGB-D 90° × 60° (p. 8); lighting named as a limitation (p. 13) |
| H2 | Fixed or narrow start and goal | **Confirmed** | goal fixed at (10, 0); starts in two small boxes (p. 8) |
| H3 | Simple pedestrian motion | **Confirmed** | fixed, non-reactive paths; 0.5–1.5 m/s (pp. 8, 12) |
| H4 | Simplified vehicle dynamics | **Rejected** | Gazebo with the Hector quadrotor model (p. 8) |
| H5 | Generic, not sensor-specific, uncertainty | **Changed** | they model *perception* uncertainty (unseen directions), not sensor noise; no noise robustness test |
| H6 | Thin statistics | **Confirmed** | 300 episodes but no intervals, seeds or tests (pp. 9–10); see §6 |
| H7 | Test scenes resemble training scenes | **Confirmed, stronger** | they are the same scenes (p. 9) |
| H8 | No solvability checks | **Confirmed** (not mentioned) | — |
| H9 | Code and scenes not released | **Confirmed** (not mentioned) | — |
| H10 | Costly perception network | **Partly** | 14.18 M parameters but 5 ms per inference on an RTX 3070 (p. 8) |
| H11 | No real flight | **Confirmed, shared** | future work (p. 13) |

## 9. How we will compare fairly (decision D1)

**Recommendation for D1: protocol-matched comparison.** The supervisor makes the final call at gate D1.

**Why:**
- Their method needs an RGB-D camera, a 30 GB pretraining set and a 14 M-parameter network; we have none of these, and a LiDAR-adapted re-implementation would no longer be their method.
- Their scene types, counts, speeds and metrics are fully described, so the protocol can be matched closely.
- Their published numbers can then sit beside ours as context, clearly labelled.

**What "protocol-matched" means for us:**
- the same four scene types, each with a static and a dynamic version (our `static` and `dynamic` tiers), plus our `hard` tier;
- 2–4 pedestrians as in the paper, at 0.5–1.5 m/s;
- **300 episodes** per method and scene: 30 test seeds × 10 start/goal pairs, so every episode has its own start and goal, and every seed its own layout;
- a **150-step** horizon at 0.2 s per step;
- success reported at **both** 1 m (theirs) and 0.4 m (ours);
- their time and speed metrics, including **speed within 1 m of static obstacles** (their Fig. 13), plus our clearance, near-miss and path-efficiency metrics;
- every rate with a 95 % interval, and corrected tests for every comparison we claim.

**What we will not do:** rank our numbers against theirs as if both came from one simulator. Their rates are quoted as *context*.

## 10. What we must not claim

- **"Better than the benchmark"** — only if both methods ran in the same environment under the same protocol. They will not, so we do not make this claim.
- **"LiDAR solves the from-behind failure"** — that is a hypothesis until the `hard`-tier overtaking results are in.
- **"First"** — not without a literature review.
- **Real-world performance** — simulation only, like the benchmark.
