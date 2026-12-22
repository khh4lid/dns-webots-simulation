# Changelog

All notable changes to the simulation environment.

## [3.2] — 2026-12-23 — benchmark worlds v3.2, LiDAR processing 1.0.0, one harness

The benchmark phase has an environment, a teammate's sensor processing and a
way to run a navigation method on both. No navigation result: the 300-episode
protocol runs have not been made, and nothing on these worlds should be quoted
as one until they are.

**Worlds (PR [#11](https://github.com/khh4lid/dns-webots-simulation/pull/11)).**
The four benchmark-matched worlds now hold walkers who stop for 1.5–4.0 s and
walkers who turn 90°–180° inside a single 0.2 s step — the failure case the
benchmark paper reports and the gap Raina's review left open. Rush hour holds
9, 8, 5 and 8 moving things, up from 6, 5, 4 and 5. Every v3.1 mover, both
lower tiers and all ten start/goal pairs are unchanged. All four worlds pass
the Webots checks W1–W8, and the rules hold over 324 benchmark worlds and 2,000
training worlds.

**LiDAR processing (PR [#12](https://github.com/khh4lid/dns-webots-simulation/pull/12)).**
Tao Wan's v1.0.0, added exactly as delivered, pinned by SHA-256 and opt-in. Her
validation reproduces here: 1 frame changed of
2,624 in the archive, and her analytic truth for the 0.0536 m reading
to four decimal places. On the v3.2 recordings it changes
35 frames of 1,676 and costs
2 of
1,497 walker sightings; the safety count is
47, and every frame of it is listed.

**Harness (PR [#13](https://github.com/khh4lid/dns-webots-simulation/pull/13)).**
One command runs any navigation method over a world, a tier and a seed split,
writing one `dns-eval-record-v1` per episode that is traceable to the
manifest's hash, the controller's file hash and the processing it ran with. The
test split is held back behind an explicit flag. A smoke test runs every method
on every world: 16 records, 4 reaching the goal,
0 failed sessions. Each teammate has a start page
saying what is ready, how to start, and what to send back.

**Throughout.** Phase 1 is untouched and still reproduces: `freeze.py --verify`
reports 319 recorded and 0 changed, and `reproduce.py --fast` is 14/14. Three
guards that had been quietly broken before this phase now run: `freeze.py`
itself, `dns/generator.py`, and the byte-identical regeneration step that a
checkout was rewriting. Decisions D-20 to D-41 are recorded in
[WORLDS_V3](docs/benchmark/WORLDS_V3.md#design-decisions-v32).

## [Unreleased] — 2026-12-23 — the harness runs any method on the v3.2 worlds

The thing Spencer and Ariana were waiting for: one command that runs a
navigation method on these worlds and writes a record you can trace.

### Added
- **`scripts/run_harness_v3.py`**: one controller, one world and tier, over a seed split, writing one evaluation record per episode. The Phase 1 controllers are called unmodified — Spencer's checkpoints through his own `predict`, his `gap_rule` and `goal_direct` — plus the A* follower, which is this repository's test tool and says so in every record. A world that is not committed is generated on demand into `worlds/`, which `.gitignore` already covers. **The test split refuses to run without `--yes-test`.**
- **`dns.scenario.from_manifest`**: a v3 manifest becomes a `Scenario` carrying every static collider and every mover, so it answers its own clearance and collision questions. A mover's position comes from the manifest's own motion model, through `benchworlds.validate.mover_xy`, so the generator, the Webots checks and the harness cannot drift apart (D-40). The v2 path is untouched, and the two loaders refuse each other's files.
- **The evaluation record, `dns-eval-record-v1`** ([contract](docs/RESEARCH_PLAN.md#the-evaluation-record)): world, tier, seed, pair and the manifest's hash; the controller and the hash of its file; the sensor processing and its hash; the outcome; success at 0.4 m and at 1 m; the collision partner with its kind and behaviour; minimum clearance, path length, time to goal, steps and near misses; and the simulation clock at the first step, which must be 0.
- **`tests/test_harness_v3.py`** (8 checks, no Webots): every mover matches `benchworlds.model` to 1e-6 m over the whole check window and for all three motions; the footprints agree with the Webots checker's own; a position depends on simulation time alone, so a reset must restart it; the v2 path still loads; an unknown pair is refused; the record carries every field; the test split is held back.
- **A smoke test** ([summary](results/harness_v3/smoke/SUMMARY.md)): one episode per world — hard tier, seed 1, pair 0 — for `astar`, `direct`, `ppo_seed7`, `reactive`, with the LiDAR processing on. 16 records, 4 reaching the goal, in 5 minutes. **It is a smoke test, not a result.**
- **A start page for every teammate** (`docs/team/FOR_*.md`), all five with the same five headings: what is ready, how to start, the next task quoted from the research plan, what to send back, and where to ask.

### Changed
- **The harness steps the backend itself** and builds the observation with Spencer's own `observation()`, instead of going through his `Navigation` wrapper, whose `HORIZON` ends an episode at 90 steps. The benchmark protocol these worlds declare is 150, and this is what lets it apply without editing a line of his code (D-41).
- **The collision flag reaches the LiDAR processing** (D-39). The v3.2 measurement could not pass it, which is why 20 frames in that measurement had a true near reading silenced.
- **`scripts/check_docs.py`** also recognises an explicit `<a id="...">` anchor, which GitHub honours. A page whose headings are fixed by a house style still has to be reachable from a link written before that style existed.
- **The README** gains a section on running a method, and marks the harness row done. The research plan carries the record contract, and WP-ENV's first next-task and WP-EVAL are now done.

## [Unreleased] — 2026-12-23 — LiDAR processing v1.0.0 (Tao Wan), added and checked

Her package as delivered, pinned, opt-in, and measured on our own recordings.
Nothing of hers was edited, and nothing changes unless a run asks for it.

### Added
- **[`lidar_processing/`](lidar_processing/README.md)**: Tao Wan's LiDAR processing v1.0.0 of 9 December 2026, the twenty files exactly as she delivered them, with `SHA256SUMS` over every one. It marks a reading that cannot be real — a valid sector inside the airframe's own 0.18 m radius, or one that drops 0.6 m or more into that band in a single 0.2 s step — as `(0.0, False)`, and never substitutes an invented distance.
- **`dns/lidar_processing.py`**, our adapter: it refuses to run unless the version is 1.0.0 and every delivered file still matches `SHA256SUMS`, and it keeps the previous frame an episode at a time, dropping it on reset.
- **The switch**: `dns.sensing.lidar_scan(processing="lidar_processing-1.0.0")`. The default stays `None`, so Phase 1 and `reproduce.py` are bit-for-bit unchanged.
- **`tests/test_lidar_processing.py`** (14 checks, no Webots): the pin is enforced, exactly the one archived frame changes, `None` reproduces today's output, every returned frame is legal, her decoder reads both scan formats, and a reset drops the history.
- **`scripts/check_lidar_processing.py`** and [`results/lidar_processing/v1.0.0/`](results/lidar_processing/v1.0.0/): her validation re-run here, and the first measurement of her processing on the v3.2 worlds.

### Measured
- **Her numbers reproduce.** On the 60 archived Phase 1 runs: 60 runs, 2,624 frames, **exactly 1 frame changed**, the one she reported. Her way of measuring that sector's analytic truth reproduces to four decimals, 3.9303 m against her 3.9303 m. Latency is 7.646 µs mean and 9.4 µs p95 here against her 4.206 and 6.300 µs: a different CPU, not a different result.
- **On the v3.2 worlds**, over 1,676 recorded frames: 35 frames and 82 sectors changed, and 2 of 1,497 walker sightings lost.
- **The safety count is 47, not zero.** 20 of those are frames where the drone really was inside 0.18 m of something and the collision flag was not passed (D-39); the other 27 are false near readings whose sector still held a real surface between 0.2 m and 2 m, which is the coverage her own limitations section names. Every frame is listed.

### Changed
- **The security scan** classifies a teammate's delivered package as it already classifies a generated log: a path written on the author's own machine is reported, with its file named, at low severity and with that reason, because the file may not be edited. Secret detection is unchanged. The user-name pattern was widened in the same commit: it required a letter after the Users directory, so a Windows account whose name is only digits slipped past it (D-40). The literal is not written here, because writing it would trip the rule.
- **The architecture diagram's step 4** reads "LiDAR processing 1.0.0 (opt-in)".
- **`CONTRIBUTING.md`** states how a teammate's code enters: unmodified, pinned, credited and opt-in, with every bridge in our adapter rather than in their files.
- **The research plan's WP-SENS** records 1.0.0 as delivered and integrated, with its numbers; output 2, the noise model and the forward-only mask stay open.
- **The README** gains a LiDAR-processing section and marks that row done.

## [Unreleased] — 2026-12-22 — v3.2: walkers who stop and turn suddenly, raw scan logs

Answers the benchmark's gap G2 and part of G10, the two the
[weak-point review](docs/benchmark/WEAK_POINTS_REVIEW.md) left open. Frozen
Phase 1 files are untouched. **Every v3.1 mover, both lower tiers and all ten
start/goal pairs are unchanged:** the new movers are drawn from a fourth random
stream, after the pairs, so nothing earlier in the sequence moves. The eight
lower-tier manifests differ from v3.1 in three lines only — `schema`,
`spec_version` and the `sha256` that covers them.

### Added
- **Three new walkers, in the `hard` tier only.** `stop_and_go` pauses once or twice for 1.5–4.0 s on a 3–5 anchor circuit with a speed of its own on each leg; `sudden_turn` changes heading by 90°–180° inside one 0.2 s step; `stop_and_turn`, in the Office alone, pauses and then leaves on a heading 90°–180° from the one it arrived on. A `bay_vehicle` van reverses out of an empty bay and drives back in. A `stroller` fills an optional slot when the mover planned for it will not fit.
- **The `schedule` motion** (`benchworlds/model.py`): a closed loop with a speed per segment and a dwell at each waypoint, an exact function of time like `loop` and `shuttle`, so the generator, the controllers, the Webots checks and the harness each compute the same path without talking to one another.
- **Rules R1–R9** for the new movers (speeds, pause length, where a pause or turn may be, walker spacing, the keep-outs of all ten pairs, route coverage, the counts, and byte-identical regeneration), in [WORLDS_V3](docs/benchmark/WORLDS_V3.md#the-rules-as-they-now-stand) with decisions D-20 to D-37.
- **`controllers/dns_scene_director/`** now drives the scheduled walkers as well as the carts and vans: it sets the pose and the thirteen limb fields, importing the schedule and the walking gait from `controllers/dns_pedestrian/` so there is one copy of each (D-35).
- **`controllers/dns_pedestrian/`**, derived from Webots' Apache-2.0 `pedestrian` controller, with the gait tables hoisted out so the scene director can use them.
- **Raw LiDAR logs** (`results/bench_v3/raw_scans_v3.2/`, 20 files): every ray of every scan as `float32` metres with `inf` kept for no-return, the drone's pose and yaw, and the twelve sectors, next to the ray-cast truth. Written by `tests/raw_scan.py` via `--raw-scans` on the validator and the follower.
- **A seed sweep** (`scripts/sweep_v32.py`, [results](results/bench_v3/sweep_v3.2/)): the rules checked over all 81 benchmark seeds per world (324 worlds, all passing) and 500 training seeds per world.
- **`docs/benchmark/WEAK_POINTS_REVIEW.md`**: Raina's review of the worlds against the benchmark's weak points, with an **After v3.2** column added once the worlds were rebuilt.
- **New media**: a close-up GIF of a stop and a sudden turn in each world, and nine obstacle tiles, one per kind of thing the drone has to get past ([gallery](docs/worlds/GALLERY_V3_PREVIEW.md)).

### Changed
- **Rush hour is busier:** 9 moving things in the Open Hall, 8 in the Factory, 5 in the Office and 8 in the Car Park, up from 6, 5, 4 and 5.
- **Webots checks W1–W8 re-run on all twelve worlds** ([summary](results/bench_v3/validation_v3.2/SUMMARY.md)). W2 now also checks that a paused walker is still. W3's agreement with the ray cast is unchanged in kind: 0.0060–0.0239 m per world, people excluded as before.
- **`scripts/media/capture_preview.py` runs on Windows**, finding Webots through `dns.launcher`. Frames come from a `Camera` node through `saveImage`, which is the only path that renders on this machine.
- **Documents:** the benchmark table marks G2 covered and G10 partly covered and gives the Car Park as 18 × 20 m; the research plan, `docs/README.md` and `benchworlds/README.md` carry the v3.2 counts, the 48 world tests and W8.
- `scripts/run_w8.py` and `scripts/report_w3_classes.py` take `--out` and `--validation`, so a new run cannot overwrite an older record.

### Fixed
- **`scripts/freeze.py`** pointed at `10_EVIDENCE`, a directory removed in `0c30a49`, so the frozen-path guard could not run. It now reads `evidence/` and reports 319 recorded, 0 changed.
- **`dns/generator.py`** wrote all twelve scenarios and then raised `NameError` on an undefined `DATA`. The regenerated report is byte-identical.
- **`config/scenarios/generator_config.yaml`** is marked `-text`, so the checkout stops rewriting the one hashed input `reproduce.py --fast` reads. The committed bytes never changed; only the working copy did.
- **W3's per-class report** compared the exempt class against a pose label, so nothing was ever excluded and the Car Park's hard tier read 0.0582 m. Comparing the class gives 0.0239 m, and the figure is now reported next to the raw mean rather than in place of it.
- **`scripts/make_support_docs.py` deleted text written by hand.** It wrote `CHANGELOG.md` and the folder READMEs from its own constants, so every `reproduce.py --fast` quietly removed the changelog entries after 2.0 and the hand-written sections of `docs/README.md` and `worlds/README.md`. It now replaces only the three paragraphs it owns and the 2.0 entry, and leaves the rest where its author put it (D-38).

## [Unreleased] — 2026-12-05 — README rebuilt around diagrams; team named; Phase 1 archived

### Added
- **Four diagrams** in `assets/diagrams/`: how the system works (`architecture.png`), the objectives (`objectives.png`), the benchmark next to our study (`benchmark.png`) and who does what (`team.png`). Built from HTML by `scripts/make_diagrams.py`.
- **`docs/archive/PHASE1.md`**: the Phase 1 results, mirror test and verification, moved out of the README with their wording unchanged.
- **WP-BENCH** in the research plan: Raina reviews the worlds and the evaluation protocol against the benchmark paper, with Khaled.
- **From `feature/six-worlds-v3` (PR #10):** ordered mover seating, walking groups, cage circuits and an offset from-behind walker for the Supermarket and Street designs, which stay unregistered; the W3 table's origin column corrected. The four benchmark worlds are byte-identical (33/33 world tests).

### Changed
- **README rebuilt**, image-first: the objectives, the system, the benchmark comparison and the team are diagrams; the paper's DOI is at the top; the plan, the decision gates and the O1–O7 table moved to `docs/RESEARCH_PLAN.md`; Phase 1 is an archive card.
- **The team is named throughout:** Tao Wan (LiDAR processing) and Raina (benchmark review). Name placeholders are gone from the generated team guides (`scripts/make_team_docs.py`), the baselines README and `CITATION.cff`.
- **Research plan:** objectives O1–O7 with their "done when" tests; WP-ENV status (the four worlds pass W1–W5 and W7, seed lists frozen); gates restated with their pass criteria; the timeline counts weeks from 28 Nov 2026 and has Raina's column; teammates' week-0 tasks moved into weeks 1–2.
- **Consistency:** one wording everywhere for what changes: a new layout every seed and a new start and goal every episode (a seed fixes one layout with 10 start/goal pairs). `WORLDS_V3.md` now states the Webots status, the Car Park's 18 × 20 m, the route rule (at most 18 m, 0.40 m clear of static bodies) and check W7.
- `scripts/consistency_sweep.py` checks the Phase 1 wording in `docs/archive/PHASE1.md`.

### Removed
- `evidence/TASK_PROMPT_v2.md`, an internal working note that no claim cites, with its rows in `evidence/FILE_MAP.md` and `scripts/migrate_v2.py`. No other file in `evidence/` changed.
- An editorial note at the top of `docs/paper/simulation_environment_section.md`, and one footer line in `scripts/make_deliverable_report.py`.

## [Unreleased] — 2026-11-30 — v3.1 worlds run in Webots and pass every check so far; screenshots and GIFs

Frozen Phase 1 files are untouched: `config/scenarios/`, the `DNS_*` worlds, `results/v1_*`, `results/v2_S6/` and `evidence/`. One existing file changed on purpose: `protos/DnsQuadcopter.proto` gained the field `detailedVisual` (default `FALSE`, so Phase 1 worlds look and behave exactly as before).

### Added
- **Webots validation of the four worlds** (`results/bench_v3/validation/`): W1 loads (node count), W2 movers follow their model, W3 LiDAR against the exact ray cast (every object type within 0.05 m; people reported as a bias), W4 real-time factor, W5 reset and W7 flown start → goal pass in all four.
- **Supermarket and Street** are designed and drawn (`benchworlds/designs.py`, `IN_PROGRESS`) but not yet registered: their mover placement is unfinished, so nothing can select them and no check claims they pass.
- **Ten start/goal pairs per seed** and frozen seed splits (`config/benchmark_v3/seeds.json`: training 1000–1999, validation 2000–2049, test 3000–3029). Start and goal pads can be moved per pair.
- **A detailed 3D look for the drone** (`detailedVisual TRUE` in the v3 worlds), visual only: scans and trajectories identical to the plain drone (`results/bench_v3/drone/w8.json`).
- **First Webots media of the four worlds** (`assets/worlds_v3/`, `docs/worlds/GALLERY_V3_PREVIEW.md`): overview, 3D map, top view, drone close-up, the three versions, and GIFs of the flight, the movers, the changing start/goal pairs and a chase view. In these media the drone is moved along the A* reference route by the capture rig (`controllers/dns_capture_rig/`, `scripts/media/capture_preview.py`): a preview, not a navigation run.
- `docs/WEBOTS.md`: Webots setup, including that the first open of a world needs internet.

### Changed
- **Webots assets are named by absolute R2025a URLs** (`raw.githubusercontent.com/cyberbotics/webots/R2025a/...`); `webots://` names were silently dropped on an install without local PROTO files. Asset fields are verified against the R2025a tag.
- **Shapes that match the LiDAR:** pallet stacks, doors, fridges and the loaded cart are drawn as our own solids; vans park nose-in, and the shuttling van keeps one heading. This is what brought every W3 class inside 0.05 m.
- **Line endings:** 137 Phase 1 files committed with CRLF are marked `-text` by exact path in `.gitattributes`, so git stops reporting them as modified. Their bytes are unchanged.
- **v3.1 world rules:** every planned route is at most 18 m and stays at least 0.40 m from every static obstacle; vans move as `shuttle` vehicles (drive, stop, reverse); people and carts walk loops with rounded corners; collision footprints are the measured Webots shapes; the Car Park is 18 × 20 m with a 6 m aisle. Every layout and pair 0 changed from the v3 preview, which was never used for training.
- README: the four worlds are shown from Webots at the top; the Phase 1 GIF moved to its own section.

## [Unreleased] — 2026-11-28 — Phase 2 (benchmark): paper analysed, v3 worlds, objectives, README rewritten

No existing simulation code, scenario, world or result changed: `dns/`, `protos/`, `config/scenarios/`, the `DNS_*` worlds and `results/v2_S6/` are untouched. Everything below is either added, or documentation.

### Added
- **The benchmark, read in full** (`docs/benchmark/BENCHMARK_TVT2025.md`): Wang, Zhou & Wu, *IEEE TVT* 2026. It holds:
  - a page-referenced extraction sheet;
  - their four worlds next to ours;
  - their protocol and results;
  - a re-analysis of their published success rates;
  - 19 confirmed gaps;
  - the status of our earlier hypotheses;
  - decision D1, where we recommend a protocol-matched comparison.
- **Re-analysis of the benchmark's numbers** (`scripts/benchmark_reanalysis.py` → `results/benchmark_tvt2025/`). It attaches Wilson intervals and tests 28 comparisons with Newcombe intervals and a Holm correction. Findings:
  - the Park lead over NavRL and Navdream does not survive the correction;
  - α = 0.1 is indistinguishable from α = 0.05;
  - the intrinsic-reward gain survives the correction in Factory only;
  - 17 of 28 static cells are saturated;
  - two printed rates are not reproducible as counts.
- **Benchmark worlds v3, preview** (`benchworlds/`, `worlds/BENCH3_*.wbt`, `config/benchmark_v3/`, `controllers/dns_scene_director/`):
  - Webots versions of the benchmark's Factory, Room, T and Park, in `static`, `dynamic` and `hard` tiers;
  - every seed draws a new layout, start, goal and set of walkers;
  - walkers emerge from cover or come from behind; carts and vans move;
  - all Webots assets and fields were checked against the R2025a source;
  - the *band rule* keeps every world fair to a single-plane LiDAR.

  Twelve worlds (seed 1) are committed with manifests and top-down maps (`assets/figures/benchmark_v3/`). They have **not yet been opened in Webots**; see the first-run checklist W1–W6 in `docs/benchmark/WORLDS_V3.md`.
- **`tests/test_benchworlds.py`.** 16 checks, all passing, no Webots needed:
  - band rule;
  - start and goal rules;
  - agent separation, checked with the v2 geometry;
  - determinism across processes;
  - committed files match the generator;
  - `.wbt` structure and EXTERNPROTO declarations;
  - pedestrian trajectories parsed the way Webots' controller parses them;
  - scene-director kinematics;
  - the asset table against the Webots source, when `WEBOTS_SRC` is set.
- **`evidence/CLAIMS_EVIDENCE_PHASE2.csv`** via `scripts/make_claims_phase2.py`: the Phase 2 claims, read from the data files.
- **`docs/archive/`**: the full Phase 1 README, links re-rooted, and the 27 Nov GitHub notes, moved from the repository root with `git mv`.
- **`docs/RESEARCH_PLAN.md`** (first version, earlier on 28 Nov): pipeline, contracts, work packages, experiments, gates, timeline, paper outline.
- **`baselines/traditional/`**: Ariana's A\*/RRT prototype (notebook, report, slides), unmodified, with a README.

### Changed
- **README rewritten for Phase 2.** It is shorter and team-first:
  - numbered objectives O1–O7, each tied to a confirmed gap, with a measurable *done when* and an owner;
  - the benchmark comparison and its main gaps;
  - the four v3 worlds;
  - the team and work packages, the plan and the gates;
  - a compact Phase 1 summary that keeps the qualified reproducibility and Wilson wording;
  - quick start, repository map and archive.
  The repository is now described as **public**, by the team's decision.
- **`docs/RESEARCH_PLAN.md`** updated after reading the paper:
  - the v3 manifest is the draft scenario contract;
  - the benchmark protocol is adopted (300 episodes, 150 steps, 1 m and 0.4 m success, speed near obstacles, Holm);
  - new hypothesis H-e and experiment E7, a forward-only LiDAR mask that tests the benchmark's from-behind failure;
  - the W1–W6 gate; updated timeline and risks.
- **`scripts/check_docs.py`** now also checks `docs/benchmark/`, `docs/archive/`, `benchworlds/README.md` and `baselines/traditional/README.md`.
- **Link fixes only:** `evidence/RELEASE_STATE.md` (one link follows the archived GitHub notes); `docs/README.md`, `worlds/README.md` and `baselines/traditional/README.md` point to the new material.

## [Unreleased] — 2026-11-27 — documentation sync with the final meeting deck

Documentation only. No code, scenario, world, result or evidence file changed.

### Changed
- **README** aligned with the final deck (`docs/meetings/2026-11-27/DNS_SimEnv_FINAL_2026-11-27.pdf`) and with the evidence files:
  - new *Status, stable version and next steps* section;
  - new *Reset reproducibility: two cohorts kept apart* section;
  - a *Where things are* table and contributing notes in the quick start;
  - a link to the final deck.
- **Reset documents** (`RESET_DETERMINISM.md`, `RESET_MODE_COMPARISON.md`) carry a status note:
  - the deterministic reset is an opt-in mode already contained in `main`, not the default;
  - it misses the strict 1e-5 m order-independence gate on 1 of 5 targets (worst 2.139e-04 m);
  - its cohort is reported separately and never mixed with the published one.
- **`docs/FIGURES.md`** points at repository paths instead of the one-off meeting-package folders.

### Fixed — statements the evidence does not support
- **Release links.** The README linked the clips to a `v2.0` release and called the PPTX a release asset, but no GitHub release has been published. The links now point at the committed GIFs.
- **Reset start pose.** "Reset repeatability 2.8 µm" was the start-pose check (`docs/VALIDATION_EVIDENCE.md`, check 17), not episode repeatability. It is now labelled as such.
- **Isolated-episode drift.** The drift range was given as 2.3–287 mm; `results/reset_study/reset_study.csv` gives 1.6–287 mm.
- **Unqualified "0 m".** The "0 m" reproduction is now qualified everywhere as "when the session is replayed in order".
- **Mirror result.** It is stated as no sign of left–right memorisation in this test, explicitly not proof of its absence.
- **L04.** Only the fast-profile tracker attempt is backed by `results/layout_gate/L04.json`, and the README says so beside the final deck's summary. The exclusion is not a claim that L04 is impassable.
- **Obstacle detectability.** "Nothing is invisible to the sensor" is replaced by the single-plane, 5 m range and line-of-sight limits.
- **LiDAR angular offset.** The implementation uses 180.0° (`results/calibration.json`); the warehouse calibration fits 180.5°. The docs had quoted one or the other as *the* offset.
- **Problems found by checking.** Six problems found (five fixed, one open: the reset), not "five defects".
- **"Orders of magnitude".** "The cart-phase variation dominates the coupling by orders of magnitude" is replaced by the measured comparison.

## [2.0] — 2026-11-25 — S6 generalisation and transparency release

### Added
- **Seeded scenario generator** (`dns/generator.py`): one YAML config plus a
  seed produces a byte-identical scenario JSON, hashed, from which the Webots
  world is written. Byte-identity is tested across separate processes.
- **Six-layout distribution-shift ladder** L00–L05, each validated,
  A*-feasible and frozen before any controller ran. En-route corridor widths
  2.08 / 1.87 / 2.08 / 1.31 / 0.85 / 0.68 m.
- **S6 generalisation experiment**: 540 episodes = 480 distinct
  configurations — 5 controllers × 6 layouts × (Mode B 3 runs + Mode C 15 cart
  phases). The protocol was committed before anything ran.
- **Feasibility and difficulty tooling** (`dns/feasibility.py`): exact
  clearance field, A*, widest-path bottleneck corridor width, IoU
  dissimilarity, cart-interaction descriptors.
- **World ↔ scenario verification** (`dns/worldcheck.py`): refuses to produce
  results when the loaded world's node poses, time step, observation interval
  or LiDAR configuration disagree with the scenario.
- **Blocking layout gate**: 26 contract tests, the world check and a flown A*
  reference traversal, per layout.
- **LiDAR–cart consistency** against an independent analytic ray caster sampled
  at the same 720 bearings: cart-sector MAE 0.0193 m over 650 comparisons.
- 26 generator and validator unit tests; real Webots captures, four GIFs, the
  demonstration video, and 14 architecture decision records.

### Changed
- Repository reorganised into `results/v1_L00` and `results/v2_S6`,
  `config/scenarios`, `docs/` sub-folders and `assets/` sub-folders. Moves used
  `git mv`, so file history follows the files.
- `tools/` merged into `scripts/`.
- `scripts/build_deliverable.py` no longer bakes in a machine-specific Webots
  path; it probes the usual install locations.

### Fixed — corrections to v1 (full list in `docs/verification/V1_CORRECTIONS.md`)
- **C1** The reactive explanation compared the 1.45 m repulsion radius against
  the crate's *centre* distance (1.54 m); the controller reacts to the
  *surface*, 1.0582 m away. Restated with the measured mechanism.
- **C2** "Cart vs model 0.00e+00 m" is true by construction; reclassified as an
  implementation-consistency check and replaced with real dynamic evidence.
- **C3** v1's Mode B "3/3" is 1/1 per controller — the episode seed is accepted
  but never used.
- **C4** Per-seed results are pooled with Wilson intervals and never ranked.
- **C8** v1 shipped a `protocol.json` describing a different run than its own
  `results.csv`.

### Verified
- v1's L00 protocol reproduces **10/10 cells with a maximum per-episode
  path difference of 0 m when the session is replayed in order**. A single
  episode re-run in isolation drifts up to 0.287 m -- see
  `docs/verification/RESET_DETERMINISM.md`.
- Maximum obstacle t = 0 pose error across all six layouts: ≤ 4.0e-06 m.
- 3 of 540 episodes exceeded 0.50 rad airframe tilt.

### Known limitations
- **L04 is excluded** from the generalisation conclusion pending a decision: no
  controller and no reference-tracker setting reaches the goal within the
  90-step horizon, so its 0/90 is not attributable.
- Physical contact response with the cart is not modelled.
- The LiDAR gimbal is ideal, which is a best case rather than a real sensor.
- One unexplained sensor reading: 0.0536 m against 0.62 m ground-truth clearance.

## [1.0] — 2026-11-24 — first research milestone
- One obstacle layout, 90 episodes (Mode B static / Mode C dynamic), five
  controllers; the v1 verification report; the Webots environment, drone PROTO,
  cascaded autopilot, LiDAR sector pipeline and the teammate handoffs.
- Tagged `v1.0` and recoverable in full.
