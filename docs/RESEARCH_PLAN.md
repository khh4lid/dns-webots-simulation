# Research plan: LiDAR-only UAV navigation among moving obstacles, benchmark phase

**From:** 28 Nov 2026. **Updated:** 5 Dec 2026.
**Benchmark:** H. Wang, F. Zhou and Q. Wu, "A Robust and Intelligent Obstacle Avoidance Method for Uncrewed Aerial Vehicles Under the Complex and Dynamic Environment", *IEEE Transactions on Vehicular Technology* 75(3), 4019–4031, 2026, [doi:10.1109/TVT.2025.3614493](https://doi.org/10.1109/TVT.2025.3614493). Our analysis: [BENCHMARK_TVT2025](benchmark/BENCHMARK_TVT2025.md).
**Direction:** the supervisor. **Target:** a journal paper in a Q1 venue.

| Work package | Owner |
|---|---|
| WP-ENV (worlds), WP-EVAL (harness) | Khaled |
| WP-PPO (policy) | Spencer |
| WP-SENS (LiDAR processing) | Tao Wan |
| WP-BASE (A\* and RRT baselines) | Ariana |
| WP-BENCH (benchmark review) | Raina, with Khaled |

This plan builds on what is already verified in this repository. Each objective and each work package has a *done when*. The four v3 worlds pass their Webots checks; no controller has been evaluated on them so far.

<img src="../assets/diagrams/team.png" width="100%" alt="Who does what: Khaled builds the worlds and runs the evaluation; Spencer trains the PPO policy; Tao Wan processes the LiDAR; Ariana builds the A* and RRT baselines; Raina reviews the worlds and the protocol against the benchmark; the supervisor sets the direction.">

---

## 1. Research question

> Can a PPO policy that sees only a 360° 2D LiDAR fly a quadrotor in Webots to a **new goal every episode**, among **changing obstacles** and **moving people and vehicles**, including those that appear **from behind cover or from behind the drone**? Can it do so more reliably than classical planners, under the **benchmark's own protocol**, with **intervals**?

### Objectives

**Where they come from:**
- the supervisor's direction for this phase: the benchmark paper, LiDAR input, Webots, dynamic obstacles, a dynamic start and goal, an improved PPO, and a Q1 journal;
- the gaps we confirmed in the benchmark ([G1–G19](benchmark/BENCHMARK_TVT2025.md#7-weaknesses-and-gaps-confirmed));
- Ariana's planning study, whose next step is the same planners in Webots with moving obstacles;
- what Phase 1 taught us: verify the world, count distinct configurations, report intervals.

| # | Objective | Closes | Done when | Owner |
|---|---|---|---|---|
| **O1** | **LiDAR only.** Navigate with the 360° LiDAR, the goal vector and the drone's own velocity. No camera, no map, no privileged sensor at test time. | G1, G3 | every result in the paper uses only these inputs | Tao Wan, Spencer |
| **O2** | **Dynamic tasks.** A new start and goal every episode, and a new obstacle layout every seed, in four worlds matched to the benchmark's scenes. | G5, G6 | PPO trained on one set of seeds and tested on a disjoint set, in all four v3 worlds | Khaled; Raina reviews the worlds against the benchmark |
| **O3** | **Hard moving obstacles.** Walkers who step out from behind cover, walkers who come from behind the drone, walkers who stop or turn suddenly, and moving vehicles. The benchmark reports that collisions still occur when people approach from behind or turn suddenly. | G2, G4, G10, G11 | success and collision rates reported separately for each of these cases | Khaled, Spencer |
| **O4** | **A better PPO that generalises.** It must beat the Phase 1 PPO and the A\*/RRT baselines on worlds it never trained on. | G7, G15 | ≥ 5 training seeds per variant; the gain over each baseline separated at 95 % after Holm correction; one ablation per change | Spencer, Ariana |
| **O5** | **A benchmark-grade evaluation.** Use the benchmark's protocol, add the uncertainty it omits, and use metrics that do not depend on any method's reward. | G8, G12–G16 | 300 episodes per method and scene; 150-step horizon; success at 1 m *and* 0.4 m; collision type, clearance, near misses, path efficiency, time, speed near obstacles; Wilson intervals; Holm-corrected tests | Khaled (harness), Raina (protocol check), everyone |
| **O6** | **Robust to LiDAR errors.** Range noise, missing beams and a tilting mount. | sensor realism | success against at least 4 levels of each error, with intervals | Tao Wan |
| **O7** | **Verified and reproducible.** Every world solvable, every number traceable, everything public. | G17, G18 | every world passes the A\* check and the Webots checks W1–W8; every published number has a row in a claims register ([Phase 1](../evidence/CLAIMS_EVIDENCE.csv), [Phase 2](../evidence/CLAIMS_EVIDENCE_PHASE2.csv)) | Khaled |

### Hypotheses (each tested by an experiment in §5)

| | Hypothesis | Experiment |
|---|---|---|
| **H-a** | A temporal LiDAR encoding (stacked frames or a recurrent layer) raises success among moving obstacles compared with a single frame. | E5 |
| **H-b** | Randomising LiDAR noise and dropout in training raises robustness without lowering nominal success. | E3 |
| **H-c** | Training on many seeds (a new layout every seed, a new start and goal every episode) carries over to held-out seeds. | E1, E2 |
| **H-d** | Compared with replanning A\* and RRT, PPO has fewer collisions in dynamic scenes, while the planners give shorter paths in static scenes. | E1 |
| **H-e** | All-round sensing is what prevents the benchmark's reported failure: masking our LiDAR to the benchmark camera's 90° forward field raises collisions with walkers from behind, and the full 360° scan removes most of them. | E7 |

---

## 2. Pipeline

```mermaid
flowchart LR
  G["benchworlds (v3)<br/>layout + start/goal + walkers<br/>seeded, hashed manifest"] --> W["Webots world<br/>8 ms physics · 125 Hz autopilot"]
  W -->|"raw scan<br/>720 beams, 360°, 5 m"| P["LiDAR processing<br/>(Tao Wan)"]
  P -->|"observation"| A{"Controller"}
  A -->|"PPO (Spencer)"| C["command vx, vy<br/>every 0.2 s"]
  A -->|"A* / RRT + tracker (Ariana)"| C
  C --> W
  W --> L["Per-episode logs<br/>trajectory · events · LiDAR"]
  L --> E["Evaluation harness<br/>benchmark protocol + 95 % intervals"]
  E --> R["Tables and figures<br/>for the paper"]
  S["Fast training surrogate<br/>kinematic + analytic ray caster"] -.->|"train PPO"| A
  S -.->|"equivalence check (gate D3)"| W
```

**Two loops.**

- **Evaluation** always runs in Webots, which is the high-fidelity world.
- **Training** can run in a fast surrogate, because PPO needs far more episodes than Webots can produce quickly. The candidates are:
  - Spencer's existing training environment;
  - a kinematic copy built on `dns.sensing.cast_rays`, the analytic ray caster already validated against the Webots LiDAR. It can read the v3 manifests directly: every collider and every agent path is in them.

  Whichever passes gate D3 is used.

---

## 3. Interfaces (contracts)

| Contract | Version | Owner | Content |
|---|---|---|---|
| Scenario | v3.2 | Khaled | **The v3 manifest, now read by the harness** (`config/benchmark_v3/*.json`, schema `dns-bench-world-v3.2`). It holds the arena, start and goal, static colliders with heights, decor, agents on closed paths with their speeds and pauses, the protocol, and the checks. `dns.scenario.from_manifest` builds a `Scenario` from it, with every mover's position taken from the manifest's own motion model, so the generator, the Webots checks and the harness cannot drift apart. |
| Sensor | v3 | Tao Wan | Input: the raw 720-beam scan, timestamp and attitude. Output 1, kept for compatibility: the 12-sector (range, valid) pairs that `pack_scan` produces now. Output 2: an extended representation (for example 36 or 72 minimum-range bins, motion cues, per-bin validity or uncertainty). |
| Policy | v3 | Spencer | Observation layout and normalisation; action = 2 floats in [−1, 1] × 1.2 m/s, every 0.2 s (unchanged). The goal scaling must cover start–goal distances up to 17 m. |
| Evaluation record | v1 | Khaled | `dns-eval-record-v1`, written by the harness, one per episode. [The fields are below](#the-evaluation-record). |

### The evaluation record

`dns-eval-record-v1`, one JSON object per episode, written by
[`scripts/run_harness_v3.py`](../scripts/run_harness_v3.py). Every field is
there so a number can be traced back to the exact world and the exact code that
produced it.

| Field | What it holds |
|---|---|
| `schema` | `dns-eval-record-v1` |
| `world`, `tier`, `seed`, `pair` | which world, which version of it, which layout, which start/goal pair |
| `manifest_sha256` | the manifest's own hash, so the world cannot have changed |
| `controller`, `controller_kind`, `controller_source`, `controller_sha256` | which method, and the hash of the file it came from |
| `controller_note` | how it is made deterministic |
| `sensor_processing`, `sensor_processing_sha256` | the pinned processing, or `null` for today's sensing |
| `horizon_steps`, `command_period_s` | the protocol this episode ran under |
| `outcome` | `goal`, `collision` or `timeout` |
| `success_0p4_m`, `success_1p0_m` | success at our tolerance and at the benchmark's |
| `collision_partner` | the body hit: its id, kind, behaviour, and whether it moves |
| `min_clearance_m` | the closest the drone came to any surface, movers included |
| `path_length_m`, `time_to_goal_s`, `steps` | how far, how long, how many commands |
| `near_miss_steps` | steps spent inside the 0.35 m band |
| `start_xy`, `goal_xy`, `final_xy`, `final_goal_distance_m` | where it began, aimed and ended |
| `episode_started_at_s` | the simulation clock at the first step; it must be 0, because every mover's position is a function of time from 0 |

**Next, not built here:** path efficiency against the A\* length, speed within
1 m of a static obstacle (the benchmark's Fig. 13), smoothness, and inference
time per step. They join the record when the 300-episode runs are made, which
needs gate D2 first.

**Rule:** a contract changes only by pull request, with a version bump, a contract test, and the agreement of everyone it affects.

---

## 4. Work packages

### WP-ENV: dynamic worlds (Khaled)

**Done:**
- The four benchmark-matched worlds, Open Hall (the benchmark's T), Factory, Office (Room) and Car Park (Park), in `static`, `dynamic` and `hard` tiers. Each seed brings a new layout with 10 start/goal pairs. They include walkers who step out from cover, walkers from behind, carts and a van, and since v3.2 walkers who stop for 1.5–4.0 s and walkers who turn 90°–180° inside one 0.2 s step. Rush hour holds 9, 8, 5 and 8 moving things. Generated by [`benchworlds/`](../benchworlds/README.md) and checked by 48 tests; design in [WORLDS_V3](benchmark/WORLDS_V3.md).
- All four pass the Webots checks W1–W8 ([summary](../results/bench_v3/validation_v3.2/SUMMARY.md)); W3, the LiDAR scan against the manifest, is shared with WP-SENS.
- The world rules hold over 81 benchmark seeds and 500 training seeds per world ([sweep](../results/bench_v3/sweep_v3.2/)). Every benchmark seed is solvable with the movers in place.
- Seed lists frozen in [`seeds.json`](../config/benchmark_v3/seeds.json): training 1000–1999, validation 2000–2049, test 3000–3029.

**Next:**

1. ~~**Join the manifests to the harness.**~~ **Done:** `dns.scenario.from_manifest` loads a v3 manifest beside the v2 scenarios, with every mover's position taken from the manifest's own motion model, and the harness restarts simulation time at each episode reset ([contract test](../tests/test_harness_v3.py), 8 checks).
2. **Pass the strict reset gate (D2).** The deterministic reset misses it on 1 of 5 targets (see the [archived Phase 1 README](archive/README_v2_phase1.md#reset-reproducibility-two-cohorts-kept-apart)). Training data meant for publication waits for this.
3. **Training surrogate** (with Spencer). Build the kinematic environment from the manifests and run the equivalence test for gate D3.
4. **Supermarket and Street** (designed in `benchworlds/designs.py`, not registered): they join the set when they pass the same checks.

**Done when:** all four worlds pass W1–W8; the harness runs v3 manifests; contract tests pass.

### WP-SENS: LiDAR processing (Tao Wan)

**Delivered and integrated:** version **1.0.0**, 9 December 2026, in
[`lidar_processing/`](../lidar_processing/README.md), unmodified and pinned by
`SHA256SUMS`. It is opt-in through `dns.sensing.lidar_scan(processing=...)`, which
defaults to `None`, so every Phase 1 number still reproduces. On the 60 archived runs it
changes exactly 1 frame of 2,624; on the 20 v3.2 raw-scan
recordings, 35 frames and 82 sectors of
1,676 frames, costing 2 of
1,497 walker sightings. The safety count is
47, of which 20 are frames
where the drone really was inside 0.18 m and the collision flag was not passed (D-39)
([measurements](../results/lidar_processing/v1.0.0/)).

1. **Plug in at the existing swap point.** ~~This is `dns/sensing.lidar_scan`~~ **Done:** the
   hook is `dns.sensing.lidar_scan(processing="lidar_processing-1.0.0")` and output 1 keeps
   the 12-sector encoding, so the current PPO still runs.
2. **Extended representation (output 2).** Finer bins, and motion cues from consecutive scans such as frame differences or clustered moving returns, with per-bin validity.
3. **Uncertainty model** for training and for robustness tests:
   - Gaussian range noise;
   - beam dropout;
   - fewer usable returns at range;
   - a body-fixed mount that tilts with the drone, instead of today's ideal gimbal.
4. **Validation against ground truth.** Use the 60 v2 runs with `lidar.npz` and `scripts/analyse_lidar_cart.py`, then check W3 on the v3 worlds: vans, rack faces, walkers, closed doors. Report sector error, whether walkers are detected, and latency.
5. **The forward-only mask for E7.** Keep only the front 90° of the scan, the field of view of the benchmark's camera.

**Done when:** sensor v3 passes its contract test, matches today's sectors on the logged runs (output 1), and comes with a documented noise model and its parameters. The first two hold for 1.0.0 ([`tests/test_lidar_processing.py`](../tests/test_lidar_processing.py), 14 checks); the noise model is still to come.

### WP-PPO: an improved policy (Spencer)

1. **Document the current baseline** in this repository: reward terms, network size, training budget, seeds.
2. **Observation.** Use the sensor v3 extended representation. Keep the relative goal (distance, bearing) and own velocity. Add temporal context by frame stacking (k = 3–4) or a recurrent layer (H-a).
3. **Training.**
   - Many seeds of the four v3 worlds: a new layout every seed, a new start and goal every episode.
   - A curriculum: `static`, then `dynamic`, then `hard`.
   - Domain randomisation of the LiDAR noise model (H-b).
4. **Candidate improvements**, each kept only if an ablation shows it helps:
   - a critic that sees privileged ground truth, such as true agent states, during training only;
   - a reward term on clearance (the 0.30 m near-miss band);
   - a LiDAR-based safety shield that vetoes unsafe commands, reported both with and without;
   - an uncertainty or exploration bonus in the spirit of the benchmark's intrinsic reward, adapted to LiDAR. Report it as an ablation; it is not their method.
5. **Seeds.** Train at least 5 seeds for every variant.

**Done when:** the variants are trained on the frozen training seeds, checkpoints are hashed, and each variant is evaluated in Webots by the harness on the test seeds, never by its own training scripts.

### WP-BASE: traditional baselines in Webots (Ariana)

1. **Port the planners** from the [2D prototype](../baselines/traditional/README.md) to the scenario geometry:
   - A\* (8-connected) and RRT with 10 % goal bias;
   - a 0.05 m grid, inflated by 0.18 m plus a margin;
   - optionally RRT\* and one reactive planner (APF or DWA).
   - Geometry comes from the v2 scenarios (`config/scenarios/`) and the v3 manifests (`config/benchmark_v3/`). The manifests already list every static collider.
2. **Two information settings:**
   - an oracle static map (upper bound);
   - LiDAR-only replanning every 0.2 s (the same information as PPO).
3. **Fly the plans** with the existing reference tracker under the same command interface and speed limit as PPO.

**Done when:** both planners run on every v3 world and tier through the evaluation harness, with the same episode counts as PPO.

### WP-BENCH: benchmark review (Raina, with Khaled)

1. **The worlds against the benchmark's scenes.** For each of the four worlds, compare the scene type, obstacle types and sizes, the number, speed and paths of the pedestrians, and the start and goal placement with the paper (pp. 8–9 and 12) and with [WORLDS_V3](benchmark/WORLDS_V3.md). Mark every difference as *matches*, *differs on purpose* (with the reason) or *to fix*.
2. **The protocol against the paper.** Check the harness settings: 300 episodes per method and scene, the 150-step horizon, success at 1 m (theirs) and 0.4 m (ours), and the metrics below (WP-EVAL).
3. **The comparison table for the paper:** their setting, ours, and why each difference keeps the comparison fair. The starting point is [§9 of the analysis](benchmark/BENCHMARK_TVT2025.md#9-how-we-will-compare-fairly-decision-d1).

**Done when:** every row of the comparison is marked, every *to fix* is fixed or explained, and the supervisor has reviewed the table.

### WP-EVAL: one harness, one standard (Khaled, used by all)

**Built and running** ([`scripts/run_harness_v3.py`](../scripts/run_harness_v3.py)):
one command runs a named controller over a world, a tier and a seed split, and
writes one `dns-eval-record-v1` per episode. The Phase 1 controllers are called
unmodified, the test split refuses to run without `--yes-test`, and a world
that is not committed is generated on demand. A
[smoke test](../results/harness_v3/smoke/SUMMARY.md) runs every method on every
world; it is a smoke test, not a result.

**Still to do:** the strict reset gate D2, the training surrogate with Spencer
(gate D3), and the 300-episode protocol runs themselves.

- **One harness** runs every controller: PPO variants and baselines.
- **The benchmark's protocol** (decision D1):
  - 4 scenes × `static`/`dynamic`, plus our `hard` tier;
  - **300 episodes** per method and scene, spread over the test seeds;
  - a **150-step** horizon;
  - success at **1 m** (theirs) and **0.4 m** (ours).
- **Metrics:**
  - outcome: goal, collision (static, walker, vehicle, wall) or timeout;
  - path efficiency (A\* length ÷ flown length);
  - minimum clearance;
  - near misses (clearance < 0.30 m);
  - time to goal;
  - speed, and **speed within 1 m of static obstacles** (the benchmark's Fig. 13);
  - smoothness (mean |Δ command|);
  - inference time per step.
- **Statistics:**
  - Wilson 95 % intervals for rates;
  - bootstrap intervals for continuous metrics;
  - Newcombe intervals and Holm-corrected tests for every comparison we claim;
  - no ranking without separated intervals.
- **Provenance:** every published number gets a row in `evidence/CLAIMS_EVIDENCE.csv`.

---

## 5. Experiment matrix

| | Question | Factors | Size |
|---|---|---|---|
| **E1** Main comparison | Which controller is safest and most efficient? | Controllers: PPO v2 (today), PPO v3 variants, A\*, RRT (10 % goal bias), optional APF/DWA. Worlds: Factory, Room, T, Park × `static`, `dynamic`, `hard`. | 300 episodes per controller and world-tier (the benchmark's count); 5 seeds per PPO variant |
| **E2** Generalisation | Do policies transfer to unseen seeds and layouts? | Held-out seeds of each world; the v2 ladder (L00–L05, incl. the mirror) as an out-of-family test | as E1 |
| **E3** Sensing robustness | How does success degrade with LiDAR uncertainty? | Range noise σ; dropout rate; body-fixed tilt on or off | ≥ 4 levels per factor |
| **E4** Dynamic difficulty | Where does avoidance break? | Walker speed 0.5–2.0 m/s (the benchmark uses 0.5–1.5); walker count 0–6 (the benchmark uses 2–4); behaviour type | Sweep |
| **E5** Ablations | Which PPO changes matter? | Temporal encoding; privileged critic; curriculum; safety shield; clearance reward; exploration bonus | One change at a time |
| **E6** Simulation fidelity | Is training in the surrogate valid? | Surrogate vs Webots, same policies and worlds | Outcome agreement and sector error |
| **E7** Field of view | Does 360° sensing prevent the benchmark's from-behind failure? | Full scan vs the front 90° only (the benchmark camera's field); outcomes split by walker behaviour (`overtaking`, `emerging`, others) | `hard` tier, all four worlds |

---

## 6. Decision gates

| Gate | When | Passes if | Status |
|---|---|---|---|
| **D1** | after the benchmark is read | the supervisor chooses the comparison mode | open; our recommendation is **protocol-matched** ([reasons](benchmark/BENCHMARK_TVT2025.md#9-how-we-will-compare-fairly-decision-d1)) |
| **D2** | before training data is used for publication | the deterministic reset meets the strict order-independence gate on every target | open (1 of 5 targets fails) |
| **D3** | before large-scale surrogate training | the surrogate agrees with Webots on logged runs: sector error ≤ 0.05 m, comparable to the 0.048 m LiDAR-vs-ray-caster agreement, and outcome agreement ≥ 90 % on a fixed test set | open |
| **D4** | before the L04 result is used | the supervisor decides: keep L04 excluded, or run a longer-horizon diagnostic | open |
| **W1–W8** | before any result uses the v3 worlds | the worlds behave in Webots as their manifests say ([checklist](benchmark/WORLDS_V3.md#first-run-in-webots-checklist)); W7 flies start/goal pairs with the A\* follower (3 per world) | **passed in all four worlds** ([summary](../results/bench_v3/validation_v3.2/SUMMARY.md)); W6 is the media record, W8 the drone's detailed look |

---

## 7. Timeline (weeks from 28 Nov 2026, the start of the benchmark phase)

| Week | Khaled (ENV, EVAL) | Tao Wan (SENS) | Spencer (PPO) | Ariana (BASE) | Raina (BENCH) |
|---|---|---|---|---|---|
| 0 | ✔ benchmark read, gaps listed; ✔ v3 worlds generated, passing W1–W8 in Webots; ✔ seed lists frozen; ✔ v3.2 movers (stops and sudden turns) | | | | |
| 1–2 | Harness reads v3 manifests; reset gate D2; gate D1 (the supervisor) | Agree sensor v3; output 1 and the noise model; forward-only mask | Document the current PPO; agree policy v3; surrogate with Khaled (gate D3) | Plan the port; A\* and RRT on v2 and v3 geometry | Review the four worlds against the benchmark's scenes |
| 3–5 | Harness v3 with the benchmark protocol | Output 2 (extended) | PPO v3 variants, 5 seeds each | LiDAR replanning; tracker runs | Check the harness protocol against the paper |
| 6–7 | Run E1, E2, E4, E7 | Robustness sweeps (E3) | Ablations (E5) | Baseline runs (E1) | Comparison table with the results |
| 8–10 | Paper: environment, evaluation | Paper: sensing | Paper: learning | Paper: baselines | Paper: comparison with the benchmark |

---

## 8. Paper outline

- **Working title:** LiDAR-only PPO navigation for quadrotors among moving people and vehicles with randomised goals: a verified Webots benchmark.
- **Candidate contributions.** We claim only those the experiments support.
  1. An open, verified Webots benchmark with the TVT 2026 benchmark's four scene types. It draws a new layout every seed and a new start and goal every episode, and includes occlusion and from-behind cases.
  2. An improved PPO for 360° LiDAR input, with temporal encoding and uncertainty-aware training (E5 shows which parts matter).
  3. A comparison with traditional planners under identical sensing, and under the benchmark's protocol, with intervals, corrected tests and held-out seeds (E1, E2).
  4. Evidence on *why* all-round sensing matters (E7), and robustness to LiDAR uncertainty and to simulation fidelity (E3, E6).
- **Not claimed:** real-world flight performance. No claim of "first" before a literature review, and no claim of beating the benchmark, because the two methods will not run under one simulator and sensor.
- **Venues to consider:** IEEE TVT (the benchmark's journal), IEEE RA-L, IEEE T-ITS, *Drones*. Check each venue's current quartile before submission.

---

## 9. Risks

| Risk | Mitigation |
|---|---|
| The v3 worlds misbehave in Webots (W1–W8) | they are generated, so a fix is one change in `benchworlds/` and a rerun; the tests catch regressions |
| Vehicles or walkers look different to the LiDAR than to the manifest (W3) | measure per asset class; drop or re-model any asset that fails; vans were chosen because a sedan's bonnet is below the scan plane |
| Webots is too slow for PPO training | train in the surrogate (gate D3); use Webots for evaluation |
| Reset residual state contaminates training | gate D2 before any publication data |
| Overfitting to the training seeds | disjoint test seeds and the v2 ladder, frozen before training |
| Non-reactive walkers make the task unrealistic | same as the benchmark (its p. 12); state it; reactive walkers are future work |
| Teammate code leaves no trace in this repository | interfaces and SHA-256 fingerprints recorded, as for the current checkpoints |
