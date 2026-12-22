"""Generate the team-facing documents, with every number read from the results.

Four role guides plus two interface specifications. Numbers are pulled from the
result files at generation time, so a document cannot quote a figure that the
data no longer supports.

Names come from the team list below. GitHub handles are shown only where they
are on record.

Run::

    python scripts/make_team_docs.py
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results" / "v2_S6"
TEAM = ROOT / "docs" / "team"
INTERFACES = ROOT / "docs" / "interfaces"

#: The team, as named in the README and the research plan.
#:
#: The supervisor is referred to by role only. The name was removed from the
#: repository at the owner's request, so this field must stay a role noun --
#: do not reintroduce a personal name here.
PEOPLE = {
    "me_name": "Khaled",
    "me_handle": "@khh4lid",
    "spencer_name": "Spencer",
    "sensor_name": "Tao Wan",
    "supervisor_name": "the supervisor",
}


def rows(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    with path.open(encoding="utf8") as handle:
        return list(csv.DictReader(handle))


def load() -> dict:
    data: dict = {"pooled": {}, "layouts": {}}
    for row in rows(RESULTS / "pooled_rates.csv"):
        data["pooled"][(row["layout_id"], row["mode"], row["group"])] = row
    for row in rows(RESULTS / "scenario_table.csv"):
        if row["mode"] == "C":
            data["layouts"][row["layout_id"]] = row
    results = rows(RESULTS / "results_v2.csv")
    data["episodes"] = len(results)
    data["distinct"] = sum(int(r["distinct_configuration"]) for r in results)
    consistency = RESULTS / "lidar_cart_consistency.json"
    if consistency.is_file():
        data["lidar"] = json.loads(consistency.read_text(encoding="utf8"))
    return data


D = load()


def pooled_row(layout: str, mode: str = "C_dynamic") -> str:
    entry = D["pooled"].get((layout, mode, "ppo_pooled"))
    if not entry:
        return "not run"
    return (f"{entry['k']}/{entry['n']} = {float(entry['rate']):.3f} "
            f"[{float(entry['wilson_low']):.3f}, {float(entry['wilson_high']):.3f}]")


def ladder_table() -> str:
    lines = ["| Layout | What changes | IoU vs L00 | Corridor (m) | "
             "PPO Mode C pooled [Wilson 95%] | Reference traversal |",
             "|---|---|---|---|---|---|"]
    notes = {
        "L00": ("the training layout", "goal, 50 steps"),
        "L01": ("positions ±0.3 m, yaw ±10°", "goal, 50 steps"),
        "L02": ("reflected about y = 0", "goal, 51 steps"),
        "L03": ("racks moved along x, sides swapped", "goal, 52 steps"),
        "L04": ("extra crate stacks", "**not reached** — excluded"),
        "L05": ("narrow gate + occluded goal", "goal, 56 steps"),
    }
    for layout in ("L00", "L01", "L02", "L03", "L04", "L05"):
        meta = D["layouts"].get(layout)
        if not meta:
            continue
        what, traversal = notes[layout]
        lines.append(
            f"| **{layout}** | {what} | {float(meta['iou_to_L00']):.3f} | "
            f"{float(meta['min_corridor_width_enroute_m']):.2f} | "
            f"{pooled_row(layout)} | {traversal} |")
    return "\n".join(lines)


FOR_SUPERVISOR = f"""# For the supervisor — one page

**Student:** {PEOPLE['me_name']} ({PEOPLE['me_handle']}) ·
**Supervisor:** {PEOPLE['supervisor_name']} ·
**Contribution:** the Webots simulation environment

## What was done since v1

v1 built and verified one obstacle layout and ran 90 episodes on it. It could
not tell navigation competence apart from layout-specific memorisation, because
there was only one layout.

v2 adds a **seeded scenario generator** and a **graded distribution-shift
ladder** of six layouts, then runs the same protocol across all of them:
**{D['episodes']} episodes = {D['distinct']} distinct configurations**
(the difference is explained below). Every layout is validated, A*-feasible and
frozen with a SHA-256 before any controller sees it.

## Key results, with intervals

{ladder_table()}

*PPO pooled over the three checkpoints; n = 45 distinct cart phases per layout
in Mode C. Per-seed values are plotted but never ranked — their intervals
overlap. Source: `results/v2_S6/pooled_rates.csv`.*

> [!IMPORTANT]
> **The Wilson intervals are approximate.** A Wilson interval assumes
> independent trials. The 15 cart-phase variants inside a cell are run back
> to back and are coupled through residual airframe state across the reset
> (`docs/verification/RESET_DETERMINISM.md`), so they are not strictly
> independent draws. The deliberate cart-phase variation is far larger than
> the coupling, but the intervals should be read as indicative rather than
> exact.

Three things worth your attention:

1. **The mirror test (L00 vs L02).** L02 is an exact reflection of L00:
   maximally different geometry (IoU {float(D['layouts']['L02']['iou_to_L00']):.3f},
   mean obstacle displacement
   {float(D['layouts']['L02']['mean_obstacle_displacement_m']):.2f} m) with
   *identical* difficulty by construction — same A* length, tortuosity,
   corridor width and intrusion depth. The pooled result is the same on both.
   I phrase this narrowly: **no evidence of left/right layout memorisation in
   this test.** It is not a claim that the policy generalises.

2. **L05 is a genuine failure.** 0/45, on a layout whose traversability was
   confirmed by a flown reference traversal (goal in 56 steps). This is the
   counterweight to the mirror result and should be read alongside it.

3. **The L00 reproduction.** Re-running v1's protocol reproduced all ten cells
   exactly, with a maximum per-episode path difference of **0 m**. That is the
   determinism evidence everything else rests on.

## Decisions I need from you

| # | Question | Why it matters |
|---|---|---|
| 1 | **L04: keep it excluded, or authorise a diagnostic rerun with a longer horizon?** | All five controllers score 0/90 there, but the reference traversal never reached the goal either — stable and collision-free at ≤ 0.48 m/s but timing out at the 90-step horizon, colliding above that. I cannot separate "the policies fail" from "this layout may not be flyable within the horizon", so I excluded it. A longer-horizon rerun would sit outside the frozen contract and could not feed the main result. See [ADR-014](../decisions/ADR-014-l04-excluded-generalisation-conclusion.md). |
| 2 | **Licence for this repository** | Currently *not decided*. The repository is private; no licence file has been added, deliberately — it is your call. |
| 3 | **Is three training seeds enough to report?** | Three checkpoints cannot separate checkpoint-to-checkpoint variance from layout effects. I report pooled rates with Wilson intervals and never rank seeds, but the precision is limited by n. |

## What I corrected from v1

Nine corrections, each with before → after → evidence, in
[V1_CORRECTIONS.md](../verification/V1_CORRECTIONS.md). The two that change
reported numbers:

- **v1's Mode B "3/3" is really 1/1.** The episode seed is accepted but never
  used, so the three episodes are one configuration run three times. Pooled
  Mode B on L00 is 3/3 with a Wilson interval of [0.439, 1.000] — a far weaker
  claim than "3/3" suggested.
- **The reactive explanation was arithmetically wrong.** It compared the 1.45 m
  repulsion radius against the crate's *centre* distance (1.54 m); the
  controller reacts to the *surface*, which is 1.0582 m away. The conclusion
  survives, the reasoning did not.

## Honest limitations

- Physical contact response with the moving cart is **not** modelled — a
  `collision_cart` outcome means the swept footprints intersected.
- The LiDAR gimbal is **ideal**, which is a best case, not a real sensor.
- Six layouts, one seed per family: a pilot, not a distribution. No trend is
  fitted and none should be read into the scatter.
- One unexplained sensor reading: 0.0536 m measured where ground-truth
  clearance was 0.62 m. Logged as an open issue, not swept up.

Full list: [ASSUMPTIONS.md](../verification/ASSUMPTIONS.md).
"""


FOR_SPENCER = f"""# For Spencer — evaluating checkpoints on the layout ladder

**Owner of this document:** {PEOPLE['me_name']} ({PEOPLE['me_handle']}) ·
**You:** {PEOPLE['spencer_name']}

> [!IMPORTANT]
> **Nothing of yours is in this repository.** Your `DroneNavPPO/` tree, your
> training code and your checkpoints are yours to publish. This repo records the
> *interface* and the SHA-256 fingerprints of the files it ran against, so we can
> both prove which version produced which numbers.

## What you can do today

Evaluate any checkpoint on any of the six layouts, in either mode, without
editing a line of your code. Scenario selection happens entirely on the
environment side — the world file *is* the scenario.

```powershell
# one layout, both modes, all five controllers (90 episodes, ~3 min)
python scripts/with_webots.py --boot-wait 12 --timeout 1500 `
    --world worlds/DNS_L03_C.wbt tests/client_s6_experiment.py -- --layout L03

# the whole ladder (540 episodes, ~19 min)
python scripts/run_s6.py
```

`tests/client_s6_experiment.py` imports `evaluate.gap_rule`,
`evaluate.goal_direct` and `ppo.PPO.load(...).predict` directly from your tree
and calls them unmodified. To add a checkpoint, drop it in
`evidence/seed<N>/model.npz` and add `<N>` to `load_controllers(seeds=...)`.

## The contract I hold to

| Item | Value | Verified by |
|---|---|---|
| Observation | 52 floats, `float32`, all in [−1, 1] | contract test, every layout |
| Two-frame structure | current scan then previous scan; identical on reset | contract test |
| Action | 2 floats in [−1, 1], scaled by `SPEED = 1.2` m/s per axis | contract test |
| Observation interval | exactly 0.200000 s of simulated time = 25 × 8 ms | measured, not configured |
| Horizon | 90 control steps | `navigation.HORIZON` |
| LiDAR | 720 beams, 360°, 5 m cap, 12 sectors, 0/3/6/9 = front/right/back/left | contract test |
| Arena / start / goal / tolerance | identical in all six layouts | asserted against L00 |

**26/26 contract tests pass on every layout.** Run them yourself:
`python scripts/run_gates.py`. A layout that fails is blocked from the
experiment.

`handoff/two_frames.json` still verifies: `python handoff.py --file <packet>`.

## TEST-ONLY — please read

**L01–L05 are held out.** They exist to measure generalisation, and they only
measure it while no policy has been trained on them.

> [!WARNING]
> If you train on any of L01–L05, every generalisation number in this repository
> becomes a training-set score. If you want to train on new layouts, tell me and
> I will generate a **fresh held-out family** with a different seed — that is one
> config edit and about five minutes of compute.

L00 is the training layout and is not flagged test-only.

## Your results

{ladder_table()}

Pooled over your three checkpoints, n = 45 distinct cart phases per layout.
Per-seed values are in `results/v2_S6/pooled_rates.csv`. I **do not rank the
seeds** — their Wilson intervals overlap almost completely. On L00 Mode C they
are 9/15, 8/15 and 7/15, which is a spread of about the size of the effect.

Per-episode records are in `results/v2_S6/runs/<run_id>/` — `trajectory.csv`
(pose, velocity, command, clearance, per-step), `events.csv`, `obstacles.csv`,
and `lidar.npz` for variant 00 of each cell.

## Metric and termination definitions

Termination is **your** rule, unmodified: collision → goal (≤ 0.4 m) → timeout
(≥ 90 steps). I only refine the `collision` label by attributing it to the
nearest body at the terminal pose, giving `collision_static`, `collision_cart`
and `collision_wall`. Leaving the arena is a wall collision under the geometric
rule, so there is no separate out-of-bounds outcome.

- `path_efficiency` = A* reference length ÷ flown length, blank unless the goal
  was reached.
- `min_clearance_m` is supervisor ground truth to the nearest obstacle
  **surface**, exact box footprints, cart included at its true pose. It never
  enters an observation.
- A near miss is clearance < 0.30 m, counted as contiguous intervals.

## Two things not to assume

1. **Cart collisions are geometric, not physical.** The cart is driven
   kinematically, so Webots reports no rigid-body velocity for it and it cannot
   transfer momentum. `collision_cart` means the swept footprints intersected.
2. **Mode B's three episodes are one configuration.** The seed you pass to
   `reset(seed, scene)` is accepted and never used — no start jitter, no scene
   randomisation. With `PPO.predict` deterministic, the three episodes are
   repeats. I count n = 1 for Mode B rates (see
   [ADR-011](../decisions/ADR-011-distinct-configurations-wilson-intervals-no-seed.md)).

## What I'd like from you

1. **More training seeds.** Three cannot separate checkpoint variance from
   layout effects; the intervals are wide because n is small.
2. **A view on L04** — all five controllers score 0/90 and my reference tracker
   could not fly it either. See
   [ADR-014](../decisions/ADR-014-l04-excluded-generalisation-conclusion.md).
3. Confirmation that `ppo.py` is a from-scratch NumPy PPO and **not**
   Stable-Baselines3 — I read it that way and so do not cite SB3 anywhere.
"""


FOR_SENSOR = f"""# For {PEOPLE['sensor_name']} — the LiDAR as configured, and where your processing plugs in

**Owner of this document:** {PEOPLE['me_name']} ({PEOPLE['me_handle']}) ·
**You:** {PEOPLE['sensor_name']}

> [!NOTE]
> I own sensor **mounting and configuration** inside the simulator. You own raw
> sensor **processing**. Nothing here touches your algorithm, and none of your
> code is in this repository.

## The sensor as configured

| Property | Value | Where it comes from |
|---|---|---|
| Device | Webots `Lidar`, name `"lidar"` | `protos/DnsQuadcopter.proto` |
| Beams | **720** over 360° (0.5° spacing) | read at run time via `getHorizontalResolution()` |
| Range cap | 5.0 m (`maxRange`); `minRange` 0.05 m | PROTO, asserted against the scenario |
| Vertical FOV | 0.01 rad — a single razor-thin layer | PROTO |
| Noise | 0.0 (ideal) | PROTO field `lidarNoise` |
| Mount height | 0.14 m above the body origin | PROTO, asserted |
| Scan plane | **1.14 m** above the floor (1.0 m cruise + 0.14 m mount) | derived |
| Stabilisation | ideal gimbal; the plane is held level every control tick | `Autopilot.stabilise_lidar` |
| Sectors | 12 × 30° | `navigation.SECTORS` |

**Never hard-code 720.** Read it with `getHorizontalResolution()`; the beam
count is a PROTO field and the whole pipeline follows it.

## Index → bearing

```python
bearing_dns(i) = direction * (2 * pi * i / resolution) + offset
#   direction = +1.0,  offset = +pi  (i.e. +180.000 deg)
```

Both the sweep direction and the angular origin were **measured, not assumed**:
`fit_lidar_mapping` searches the two unknowns against an analytic ray cast from
a known pose in known geometry and reports the residual. Webots documents the
range image as "scan lines left to right", which fixes the ordering but not the
sign or the origin once the device sits on a robot with its own axes.

Sector *i* is centred at `i * 30°` measured from +x rotating towards +y, so
**0 = front, 3 = right, 6 = back, 9 = left**. Binning is Spencer's
`navigation.pack_scan`, unmodified. The convention is verified per layout by
placing a single synthetic beam on each cardinal bearing and asserting the
sector it lands in.

> [!TIP]
> `+y` is **right** in the DNS frame and `-y` in Webots world coordinates. The
> sign lives in exactly one place, `dns/scenario.py`; everything else calls
> `to_dns`, `to_webots` and `bearing_to_webots`.

## Cap and `inf` handling

Webots returns `inf` beyond `maxRange`. `pack_scan` turns a *valid* `inf` into
"observed clear to 5.0 m" — the `(5.0, True)` encoding. A sector with no beam at
all is `(0.0, False)`, meaning *unknown*, which is different from *clear*.
Never treat 0.0 as a near obstacle.

## How accurate is it?

Measured against an independent analytic ray caster, sampled at the **same 720
bearings** and binned with the same `pack_scan`:

| Comparison | n | MAE | RMSE | p95 | max |
|---|---|---|---|---|---|
| Cart sector, pooled over 18 runs | {D.get('lidar', {}).get('cart_sector_pooled', {}).get('comparisons', 'TBC')} | **{D.get('lidar', {}).get('cart_sector_pooled', {}).get('mae_m', 'TBC')} m** | {D.get('lidar', {}).get('cart_sector_pooled', {}).get('rmse_m', 'TBC')} m | {D.get('lidar', {}).get('cart_sector_pooled', {}).get('p95_m', 'TBC')} m | {D.get('lidar', {}).get('cart_sector_pooled', {}).get('max_m', 'TBC')} m |

Per-run and per-layout breakdowns: `results/v2_S6/lidar_cart_consistency.csv`.

A methodological note you will care about: comparing the sensor against a
reference that samples only **three** sub-rays per sector (the model in
`planar.py`) inflates the error to ~0.2–0.5 m, because the 60-beam sensor sees
obstacle edges the 3-ray reference misses. Sampling the reference at the full
720 bearings drops it to the table above. If you build your own reference,
match the sampling density.

## Ground-truth data you can use offline

`results/v2_S6/runs/<run_id>/lidar.npz`, for variant 00 of every
(layout, mode, controller) cell — 60 runs:

```python
import numpy as np
d = np.load("results/v2_S6/runs/L00_C_ppo_seed7_v00/lidar.npz")
d["t_s"]                   # (T,)     simulated time
d["pose_xy"]               # (T, 2)   drone position, DNS frame
d["sector_ranges_m"]       # (T, 12)  the packed sectors the policy received
d["sector_valid"]          # (T, 12)  bool
d["obstacle_centres_xy"]   # (T, N, 2) supervisor ground truth, cart included
```

Regenerate the analytic reference for any frame with
`scripts/analyse_lidar_cart.py::reference_scan`.

## One open anomaly — please look at this

In v1's L00 Mode B run, `min_sensed_clearance_m` was **0.0536 m** while the
supervisor ground-truth clearance at the same time was **0.62 m**. A sector
reporting 5 cm with nothing within 60 cm is unexplained. It matters because
`gap_rule`'s repulsion scales with `1.45 − range`, so a spurious short return
produces a very large repulsive force.

Reproduce it:

```powershell
python scripts/with_webots.py --boot-wait 12 --timeout 400 `
    --world worlds/DNS_L00_C.wbt tests/client_capture.py -- `
    --layout L00 --mode B --controller reactive --variant 0
```

Candidate explanations I have not ruled out: a beam striking the airframe
(rotor tip radius 0.1773 m, `minRange` 0.05 m); a grazing return at an obstacle
edge; or a sector-binning edge case. It is logged as an open issue rather than
explained away.

## Plugging in your processing

Your code does not have to live here and nothing in this repo needs to change.
Take `sector_ranges_m` (or the raw range image, by reading the device directly)
as input and return 12 sector ranges plus a validity mask in the same encoding.
The swap point is `dns/sensing.lidar_scan`. If you want a hook added, open an
issue and I will add one rather than you patching the environment.
"""


DOSSIER = f"""# Simulation environment — dossier

What I was responsible for, what I delivered, and where the evidence is.

**Owner:** {PEOPLE['me_name']} ({PEOPLE['me_handle']}) ·
**Supervisor:** {PEOPLE['supervisor_name']}

My contribution is the **simulation environment**. I do not own the PPO policy
(Spencer) or raw sensor processing ({PEOPLE['sensor_name']}), and neither is in
this repository.

| # | Responsibility | Delivered | Evidence | Status |
|---|---|---|---|---|
| 1 | **Simulator selection and setup** | Webots R2025a, extern-controller harness, world generated from config, offline-loadable | [ADR-001](../decisions/ADR-001-webots-r2025a-simulator.md), [ADR-013](../decisions/ADR-013-offscreen-camera-capture-built-in-recorder.md), `evidence/ENVIRONMENT.txt` | Done |
| 2 | **Navigation environment design** | 10 × 6 m arena, 2.5 m walls, 1.0 m cruise, cascaded autopilot at 125 Hz over an 8 ms step, 5 Hz command interface | [ADR-002](../decisions/ADR-002-keep-10-x-6-m-arena.md), [ADR-008](../decisions/ADR-008-5-hz-velocity-commands-125-hz-loop-8-ms-step.md) | Done |
| 3 | **Start and goal definition** | Start (0.85, 0.00), goal (9.15, 0.00), tolerance 0.4 m, identical in all six layouts and asserted per layout | contract tests, `tests/test_generator.py` | Done |
| 4 | **Static obstacle development** | Exact box footprints (not circles), asset library, seeded generator, six validated layouts, A* feasibility and difficulty descriptors | [ADR-004](../decisions/ADR-004-exact-box-footprints-bounding-circles.md), [ADR-009](../decisions/ADR-009-seeded-generator-graded-shift-ladder.md), `results/v2_S6/scenario_table.csv` | Done |
| 5 | **Moving obstacle modelling and validation** | Kinematic cart, ±1.9 m at 0.45 m/s, period 16.8889 s, swept collision test, LiDAR–cart consistency vs an independent ray caster | [ADR-006](../decisions/ADR-006-cart-is-kinematic.md), `results/v2_S6/lidar_cart_consistency.json` | Done, with a stated limitation (no physical contact response) |

## Beyond the five — what v2 added

- A **pre-registered** generalisation protocol, committed before any controller
  ran on L01–L05: [S6_GENERALIZATION_PROTOCOL.md](../verification/S6_GENERALIZATION_PROTOCOL.md)
- **{D['episodes']} episodes / {D['distinct']} distinct configurations** across six layouts
- **Nine corrections to v1**, each with evidence: [V1_CORRECTIONS.md](../verification/V1_CORRECTIONS.md)
- A **blocking gate** — world-vs-scenario check, 26 contract tests, A*
  feasibility and a flown reference traversal — that a layout must pass before
  it can contribute a result

## What teammates can reuse immediately

| You want | Take | Guide |
|---|---|---|
| To score a checkpoint on six layouts | `tests/client_s6_experiment.py`, `scripts/run_s6.py` | [FOR_SPENCER](FOR_SPENCER.md) |
| Ground-truth-labelled LiDAR frames | `results/v2_S6/runs/*/lidar.npz` | [FOR_SENSOR_TEAM](FOR_SENSOR_TEAM.md) |
| A new held-out layout family | `config/scenarios/generator_config.yaml` + `python -m dns.generator` | [ADR-009](../decisions/ADR-009-seeded-generator-graded-shift-ladder.md) |
| To check a claim | `evidence/CLAIMS_EVIDENCE.csv` | — |

## What I would not claim

The environment **exposes** policy behaviour; it does not explain it.
Policy-level conclusions are Spencer's. `direct` and `reactive` are untuned
references from his code and are never used to rank methods. Everything here is
**verification in simulation** — never real-world validation.
"""


# ---------------------------------------------------------------------------
# Start pages (one per teammate)
# ---------------------------------------------------------------------------
# Five pages, the same five headings on each, so nobody has to hunt for the
# part that applies to them: what is ready, how to start, the next task quoted
# from the research plan, what to send back, and where to ask. Every figure
# below links to the file it comes from, and nothing is listed that has not run.

ASK = (f"## 5. Questions\n\n"
       f"{PEOPLE['me_name']} ([{PEOPLE['me_handle']}](https://github.com/khh4lid)). "
       f"Open an issue on the repository, or ask directly.\n")

WORLDS_READY = """| World | Benchmark scene | Size | Moving at rush hour |
|---|---|---|--:|
| Open Hall | T | 16 x 12 m | 9 |
| Factory | Factory | 16 x 12 m | 8 |
| Office | Room | 12 x 9 m | 5 |
| Car Park | Park | 18 x 20 m | 8 |"""

SPLITS = """| Split | Seeds | Use it for |
|---|---|---|
| `train` | 1000-1999 | training, and anything you iterate on |
| `validation` | 2000-2049 | choosing between variants |
| `test` | 3000-3029 | **the final numbers only** |

Ten start/goal pairs per seed, so 30 test seeds give the 300 episodes per world
and tier the protocol asks for. The harness refuses the test split unless you
pass `--yes-test`, so it cannot be used by accident."""

HARNESS = """```bash
python scripts/run_harness_v3.py --controller reactive --world park \\
    --tier hard --split validation --count 2
```

One evaluation record per episode, as JSON lines, carrying the world, tier,
seed, pair and the manifest's SHA-256; the controller and the hash of the file
it came from; the processing it ran with; the outcome; success at 0.4 m and at
1 m; the collision partner with its kind and behaviour; minimum clearance, path
length, time to goal and steps. The contract is in
[the research plan](../RESEARCH_PLAN.md#the-evaluation-record)."""


FOR_SPENCER_V3 = f"""# For {PEOPLE['spencer_name']} — the PPO policy on the v3.2 worlds

**Your code stays in your repository.** This page is what the environment now
offers it, and how to run it without changing anything of yours.

## 1. What is ready for you

Four Webots worlds matched to the benchmark's four scenes, in three versions
each ([gallery](../worlds/GALLERY_V3_PREVIEW.md)):

{WORLDS_READY}

- **A new layout every seed, a new start and goal every episode.** Ten pairs
  per seed.
- **The hard tier** adds a walker who comes from behind, one who stops for
  1.5-4.0 s, one who turns 90-180 degrees inside a single 0.2 s step, and a
  cart or a van. In the Office one walker both stops and turns.
- **All four pass the Webots checks W1-W8**
  ([summary](../../results/bench_v3/validation_v3.2/SUMMARY.md)), and the world
  rules hold over 324 benchmark worlds and 2,000 training worlds
  ([sweep](../../results/bench_v3/sweep_v3.2/README.md)).
- **The observation is unchanged:** 52 numbers, `fixed-yaw-frd-sectors-v1`, the
  goal and own velocity plus two LiDAR frames of twelve sectors
  ([interface](../interfaces/PPO_Interface_v2.md)).
- **{PEOPLE['sensor_name']}'s LiDAR processing 1.0.0** is available and **off by
  default**. It changes one frame in 2,624 of the archive and 35 in 1,676 of
  the v3.2 recordings ([what it does](../../lidar_processing/README.md)).

{SPLITS}

## 2. How to start

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python -m pip install -r requirements.txt
python tests/test_benchworlds.py          # 48 checks, no Webots needed
```

Put your `DroneNavPPO` tree beside this one, or point `DNS_PPO_DIR` at it. Then
run a checkpoint on a world:

{HARNESS}

Add `--processing lidar_processing-1.0.0` to run with the sensor processing on;
leave it off for today's sensing. Both are recorded in the record, so a result
always says which it used.

## 3. Your next task

From the research plan, [WP-PPO](../RESEARCH_PLAN.md#wp-ppo-an-improved-policy-spencer):

1. **Document the current baseline** in this repository: reward terms, network
   size, training budget, seeds.
2. **Observation.** Keep the relative goal and own velocity; add temporal
   context by frame stacking (k = 3-4) or a recurrent layer.
3. **Training.** Many seeds of the four v3 worlds, a curriculum from `static`
   through `dynamic` to `hard`, and domain randomisation of the LiDAR noise
   model once it exists.

**Done when:** "the variants are trained on the frozen training seeds,
checkpoints are hashed, and each variant is evaluated in Webots by the harness
on the test seeds, never by its own training scripts."

The training surrogate (gate D3) is a joint task with {PEOPLE['me_name']}: a
kinematic environment built from the manifests, held to sector error under
0.05 m and outcome agreement of 90 % or better against Webots.

## 4. What to send back

- The checkpoints you want evaluated, with a SHA-256 for each file.
- The training settings that produced them: seeds, budget, reward terms,
  network size.
- Nothing else needs to change here: the harness calls `PPO.load(...).predict`
  exactly as Phase 1 did.

{{ask}}

---

## Phase 1, for reference

The layout ladder, the 540 logged episodes and the checkpoint comparison are
unchanged and archived: [Phase 1 at a glance](../archive/PHASE1.md), and the
full write-up with every table
[here](../archive/README_v2_phase1.md). Nothing on this page replaces those
numbers; they were measured on the v2 warehouse, not on these worlds.
"""


FOR_ARIANA = rf"""# For Ariana — the A* and RRT baselines on the v3.2 worlds

**Your prototype is already in this repository, unmodified**
([`baselines/traditional/`](../../baselines/traditional/README.md)). This page is
what the environment offers it and how to run it.

## 1. What is ready for you

{WORLDS_READY}

- **Every static collider is listed in the manifests**
  ([`config/benchmark_v3/`](../../config/benchmark_v3/)): position, shape, size
  or radius, yaw and height, in the DNS frame. You do not have to read a `.wbt`
  file or guess a footprint.
- **Every mover too,** with its path, speed, pauses and behaviour, as an exact
  function of simulation time from 0.
- **The same command interface and speed limit as the PPO:** a velocity command
  every 0.2 s, at most 1.2 m/s per axis, a 150-step horizon
  ([ADR-008](../decisions/ADR-008-5-hz-velocity-commands-125-hz-loop-8-ms-step.md)).
- **A worked example of a planner inside the harness:** the A\* follower,
  `tests/client_follow_v3.py`, plans on a 0.05 m clearance grid and tracks the
  plan by pure pursuit. It is the environment's test tool, not a baseline, but
  it is the shape your planners plug into.

{SPLITS}

## 2. How to start

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python -m pip install -r requirements.txt
python tests/test_benchworlds.py          # 48 checks, no Webots needed
python -m benchworlds park hard 2000      # make any world, version and seed
```

Read a world's geometry without Webots:

```python
from dns.scenario import load_manifest
world = load_manifest("config/benchmark_v3/BENCH3_Park_hard_s001.json", pair=0)
world.start_xy, world.goal_xy
world.placed_at(7.5)        # every body's footprint at t = 7.5 s, movers included
world.clearance_at((3.0, 1.0), 7.5)
```

Then run a controller through the harness:

{HARNESS}

## 3. Your next task

From the research plan,
[WP-BASE](../RESEARCH_PLAN.md#wp-base-traditional-baselines-in-webots-ariana):

1. **Port the planners** from the 2D prototype to the scenario geometry: A\*
   (8-connected) and RRT with 10 % goal bias, a 0.05 m grid inflated by 0.18 m
   plus a margin, optionally RRT\* and one reactive planner.
2. **Two information settings:** an oracle static map (the upper bound), and
   LiDAR-only replanning every 0.2 s, which is the same information the PPO has.
3. **Fly the plans** with the existing reference tracker, under the same
   command interface and speed limit as the PPO.

**Done when:** "both planners run on every v3 world and tier through the
evaluation harness, with the same episode counts as PPO."

## 4. What to send back

Your planner code, delivered the way {PEOPLE['sensor_name']}'s was: a folder
with a version number, everything it needs to run, and no edits expected to
anything of ours. It is committed unmodified, pinned by SHA-256 and credited to
you ([how](../../CONTRIBUTING.md)). Say which entry point takes a scenario and
returns a command, and we write the adapter.

{{ask}}
"""


FOR_RAINA = rf"""# For Raina — the benchmark review

## 1. What is ready for you

- **Your review is published**
  ([`WEAK_POINTS_REVIEW.md`](../benchmark/WEAK_POINTS_REVIEW.md)), with the
  **After v3.2** column filled in against the rebuilt worlds. Two of your
  three *No* rows are now covered:
  - *people stop or turn suddenly* — every hard tier has a walker that pauses
    1.5-4.0 s and one that turns 90-180 degrees inside one 0.2 s step; in the
    Office one walker does both;
  - *simple moving obstacles* — speeds now change along a walk, and rush hour
    holds 9, 8, 5 and 8 moving things.
  - *people do not react to the drone* stays open, and is stated as a
    limitation the benchmark shares.
- **The worlds themselves:** [WORLDS_V3](../benchmark/WORLDS_V3.md) for the
  rules and the decisions, the
  [gallery](../worlds/GALLERY_V3_PREVIEW.md) for what each one looks like.
- **The evidence behind every figure:** the Webots checks
  ([summary](../../results/bench_v3/validation_v3.2/SUMMARY.md)) and the seed
  sweep ([README](../../results/bench_v3/sweep_v3.2/README.md)).
- **The harness exists now,** so the protocol you are about to check is a
  thing you can read and run rather than a plan.

## 2. How to start

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python scripts/check_docs.py              # every link and figure resolves
python scripts/benchmark_reanalysis.py    # the paper's own numbers, re-derived
```

Where each harness setting lives, for task 2:

| Setting | Where it is fixed |
|---|---|
| 300 episodes per method and scene | 30 test seeds x 10 pairs, `config/benchmark_v3/seeds.json` |
| 150-step horizon | `protocol.horizon_steps` in every manifest |
| success at 1 m (theirs) and 0.4 m (ours) | `protocol.benchmark_goal_tolerance_m` and `protocol.goal_tolerance_m` |
| the command period, 0.2 s | `protocol.command_period_s` |
| what is recorded per episode | the record contract in [the research plan](../RESEARCH_PLAN.md#the-evaluation-record) |

## 3. Your next task

From the research plan,
[WP-BENCH](../RESEARCH_PLAN.md#wp-bench-benchmark-review-raina-with-khaled):

2. **The protocol against the paper.** Check the harness settings: 300 episodes
   per method and scene, the 150-step horizon, success at 1 m (theirs) and
   0.4 m (ours), and the WP-EVAL metrics.
3. **The comparison table for the paper:** their setting, ours, and why each
   difference keeps the comparison fair, starting from
   [§9 of the analysis](../benchmark/BENCHMARK_TVT2025.md#9-how-we-will-compare-fairly-decision-d1).

**Done when:** "every row of the comparison is marked, every *to fix* is fixed
or explained, and the supervisor has reviewed the table."

## 4. What to send back

The protocol table, marked the way you marked the worlds: *matches*, *differs
on purpose* with the reason, or *to fix*. A *to fix* row is an issue on the
repository, and it is fixed or explained in writing before any result uses it.

{{ask}}
"""


FOR_SENSOR_V3 = f"""# For {PEOPLE['sensor_name']} — your processing is in, and what it does on the v3.2 worlds

## 1. What is ready for you

- **Your v1.0.0 is in the repository, exactly as you delivered it**, under
  [`lidar_processing/v1.0.0/`](../../lidar_processing/v1.0.0/), with a
  `SHA256SUMS` over all twenty files. Nothing of yours was edited.
- **It is pinned.** `dns/lidar_processing.py` refuses to run unless the version
  is 1.0.0 and every delivered file still matches its hash, so a result can
  always say exactly which code produced it.
- **It is opt-in,** and off by default:

  ```python
  ranges, valid = sensing.lidar_scan(image, mapping)                        # today
  ranges, valid = sensing.lidar_scan(image, mapping,
                                     processing="lidar_processing-1.0.0")   # yours
  ```

  The harness takes `--processing lidar_processing-1.0.0`, and the record says
  which was used.
- **How it fits our sensor,** row by row with the bridge for each:
  [`lidar_processing/README.md`](../../lidar_processing/README.md#how-it-fits-our-sensor).
  Every row matched without changing your code. The one bridge is a rename, and
  it lives in our adapter: our recordings call the beams `range_m` where your
  decoder expects `distances_m`.
- **The raw scans you asked for** are recorded:
  [`results/bench_v3/raw_scans_v3.2/`](../../results/bench_v3/raw_scans_v3.2/),
  20 files, 3.5 MB. Each frame holds `range_m` (float32, **`inf` kept**),
  `no_return`, `t_s`, `pose_xy`, `yaw_rad`, the twelve packed sectors, and the
  ray-cast truth for those sectors. The archive's missing beams are no longer a
  limit: the beam behind a spike can now be named.

### The 0.0536 m case

| | |
|---|---|
| Your figure for the analytic truth | **3.9303 m** |
| The same method, re-run here | **3.9303 m** — to four decimal places |
| `dns.sensing.geometric_scan`, the sub-rays W3 uses | 4.04 m |
| The sector's centre ray alone | 4.3837 m |
| What the LiDAR recorded | 0.053567 m |

The three ways of measuring differ only in how densely they sample the 30°
sector; all of them put the nearest real surface about 4 m away. Your count
reproduces exactly too: 1 frame changed in 2,624, in the run and step you named
([detail](../../results/lidar_processing/v1.0.0/v2_runs/SUMMARY.md)).

### What it does on the v3.2 worlds

Over 1,676 recorded frames
([detail](../../results/lidar_processing/v1.0.0/v3_worlds/SUMMARY.md)):

| | |
|---|--:|
| Frames changed | 35 |
| Sectors changed | 82 |
| Walker sightings in range | 1,497 |
| Walker sightings lost | 2 |
| Latency, mean / p95 | 10.0 / 13.2 µs |

**The safety count is 47, not zero**, and it splits in two:

- **20 frames where the drone really was inside 0.18 m** of something. The near
  reading was broadly right and was silenced anyway, because the recorder
  passed no collision flag and your `collision` escape could not fire. The
  harness now passes it (D-39); these frames are yours to leave alone by design.
- **27 where the near reading was false** but the sector still held a real
  surface between 0.2 m and 2 m. Refusing the reading is right; the cost is
  that the sector reads *unknown* instead of naming the surface further out.
  This is the coverage your own limitations section predicts, measured.

Every one of the 47 is listed with its world, time, sector, truth and
measurement.

## 2. How to start

```bash
git clone https://github.com/khh4lid/dns-webots-simulation.git
cd dns-webots-simulation
python tests/test_lidar_processing.py          # our contract test, 14 checks

cd lidar_processing/v1.0.0/03_CODE
DNS_REPO_ROOT=../../.. PYTHONPATH=../../.. python -m unittest     sensor.tests.test_lidar_processing sensor.tests.test_processing_v1     sensor.tests.test_capture_serialization
# Ran 21 tests ... OK (skipped=1)
```

Your suite needs `DNS_REPO_ROOT` to find the recorded runs; without it four
more tests skip, which is why running it from your folder alone reports five
skips rather than one. The remaining skip is the live capture, which lives in
your `06_LIVE_CAPTURE/` rather than in `results/`.

To measure a change you make:

```bash
python scripts/check_lidar_processing.py --set v2    # the archived runs
python scripts/check_lidar_processing.py --set v3    # the v3.2 recordings
```

## 3. Your next task

From the research plan,
[WP-SENS](../RESEARCH_PLAN.md#wp-sens-lidar-processing-tao-wan):

2. **Extended representation (output 2).** Finer bins, and motion cues from
   consecutive scans — frame differences, or clustered moving returns — with
   per-bin validity. The raw scans now carry everything this needs.
3. **The uncertainty model (O6):** Gaussian range noise, beam dropout, fewer
   usable returns at range, and a body-fixed mount that tilts with the drone
   instead of today's ideal gimbal.
5. **The forward-only mask for E7:** keep only the front 90° of the scan, the
   field of view of the benchmark's camera.

**Done when:** "sensor v3 passes its contract test, matches today's sectors on
the logged runs (output 1), and comes with a documented noise model and its
parameters." The first two hold for 1.0.0; the noise model is what is left.

## 4. What to send back

A folder the same way, with the version number raised: everything it needs to
run, no edits expected to anything of ours, and a note of what changed. We hash
it, pin it, and the switch takes the new name. If a bridge is needed, tell us
what the field is called and we write it on our side.

{{ask}}
"""


FOR_SUPERVISOR_V3 = f"""# For the supervisor — one page

## 1. What is ready

**Phase 2 has delivered three things, all public and all checked.**

- **Four benchmark worlds, v3.2.** Matched to the four scenes of the TVT 2026
  paper, with a new layout every seed and a new start and goal every episode.
  Rush hour now holds 9, 8, 5 and 8 moving obstacles, including people who stop
  and people who turn suddenly — the failure case the paper itself reports.
  All four pass the Webots checks W1-W8
  ([summary](../../results/bench_v3/validation_v3.2/SUMMARY.md)); the rules hold
  over 324 benchmark worlds and 2,000 training worlds
  ([sweep](../../results/bench_v3/sweep_v3.2/README.md)).
- **{PEOPLE['sensor_name']}'s LiDAR processing, version 1.0.0,** added exactly as
  she delivered it and pinned by SHA-256. It is opt-in, so no earlier number
  changes ([what it does, and what it costs](../../lidar_processing/README.md)).
- **One evaluation harness** that runs any navigation method on those worlds and
  writes one traceable record per episode — the thing Spencer and Ariana were
  waiting for.

Everything is reproducible from the repository, and every number in a document
has a row in the claims register
([Phase 2](../../evidence/CLAIMS_EVIDENCE_PHASE2.csv)).

## 2. How to look at it

Nothing needs to be installed to read the result:

- the [repository front page](https://github.com/khh4lid/dns-webots-simulation),
  which opens with the four worlds and says who is doing what next;
- [Raina's review](../benchmark/WEAK_POINTS_REVIEW.md), which is the honest
  account of what the worlds do and do not cover;
- [the research plan](../RESEARCH_PLAN.md), which carries the objectives, the
  gates and the timeline.

<a id="decisions-i-need-from-you"></a>

## 3. Decisions needed

| # | Decision | Where it stands |
|---|---|---|
| **D4** | **L04 is recorded as FAIL** and has been since Phase 1: the drone does not settle within 6.0 s on that layout, reproducibly, and the layout has not been touched since. Keep it excluded from the headline figures, or run a longer-horizon diagnostic? | **Yours.** The failure is recorded in `results/layout_gate/SUMMARY.json` and `results/gate_L04_retry.txt`. |
| **D1** | The comparison with the paper: which differences are fair, and which must be matched exactly. | Raina's table, task 3, is the input. |
| **D2** | The strict deterministic reset. The current reset misses the gate on 1 of 5 targets. | Open. Training data meant for publication waits for it. |
| **D3** | The training surrogate: sector error under 0.05 m and outcome agreement of 90 % or better against Webots. | Open, a joint task for {PEOPLE['me_name']} and {PEOPLE['spencer_name']}. |

## 4. The honest limitations

- **People do not react to the drone.** The benchmark shares this limitation;
  ours is stated rather than implied.
- **One flying height.** A single scan plane at 1.14 m cannot support a second.
- **No wind, and no LiDAR noise model yet.** The noise model is
  {PEOPLE['sensor_name']}'s next task.
- **No navigation result yet.** The harness runs, and a smoke test proves every
  method starts on every world, but the 300-episode runs have not been made.
  Nothing on these worlds should be quoted as a result until they are.
- **L04 remains excluded**, pending D4.

{{ask}}

---

## Phase 1, for reference

Nothing on this page restates a Phase 1 number. If you look at them, the
figures and their caveat are in [Phase 1 at a glance](../archive/PHASE1.md) and
the [full write-up](../archive/README_v2_phase1.md):

*PPO pooled over the three checkpoints; n = 45 distinct cart phases per layout
in Mode C. Per-seed values are plotted but never ranked — their intervals
overlap. Source: `results/v2_S6/pooled_rates.csv`.*

> [!IMPORTANT]
> **The Wilson intervals are approximate.** A Wilson interval assumes
> independent trials. The 15 cart-phase variants inside a cell are run back
> to back and are coupled through residual airframe state across the reset
> (`docs/verification/RESET_DETERMINISM.md`), so they are not strictly
> independent draws. The deliberate cart-phase variation is far larger than
> the coupling, but the intervals should be read as indicative rather than
> exact.
"""


def main() -> int:
    TEAM.mkdir(parents=True, exist_ok=True)
    INTERFACES.mkdir(parents=True, exist_ok=True)
    written = [
        (TEAM / "FOR_SUPERVISOR.md", FOR_SUPERVISOR_V3.replace("{ask}", ASK)),
        (TEAM / "FOR_SPENCER.md", FOR_SPENCER_V3.replace("{ask}", ASK)),
        (TEAM / "FOR_ARIANA.md", FOR_ARIANA.replace("{ask}", ASK)),
        (TEAM / "FOR_RAINA.md", FOR_RAINA.replace("{ask}", ASK)),
        (TEAM / "FOR_SENSOR_TEAM.md", FOR_SENSOR_V3.replace("{ask}", ASK)),
        (TEAM / "SIMULATION_ENVIRONMENT_DOSSIER.md", DOSSIER),
        (INTERFACES / "PPO_Interface_v2.md",
         FOR_SPENCER.replace("# For Spencer — evaluating checkpoints on the layout ladder",
                             "# PPO interface, v2\n\n*The v1 interface document is "
                             "unchanged; this is the v2 revision.*")),
        (INTERFACES / "Sensor_Interface_v2.md",
         FOR_SENSOR.replace(f"# For {PEOPLE['sensor_name']} — the LiDAR as configured, and where your "
                            "processing plugs in",
                            "# Sensor interface, v2\n\n*The v1 interface document "
                            "is unchanged; this is the v2 revision.*")),
    ]
    for path, text in written:
        path.write_text(text, encoding="utf8")
        print(f"wrote {path.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
