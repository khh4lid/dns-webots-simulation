# For the supervisor — one page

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
- **Tao Wan's LiDAR processing, version 1.0.0,** added exactly as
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
| **D3** | The training surrogate: sector error under 0.05 m and outcome agreement of 90 % or better against Webots. | Open, a joint task for Khaled and Spencer. |

## 4. The honest limitations

- **People do not react to the drone.** The benchmark shares this limitation;
  ours is stated rather than implied.
- **One flying height.** A single scan plane at 1.14 m cannot support a second.
- **No wind, and no LiDAR noise model yet.** The noise model is
  Tao Wan's next task.
- **No navigation result yet.** The harness runs, and a smoke test proves every
  method starts on every world, but the 300-episode runs have not been made.
  Nothing on these worlds should be quoted as a result until they are.
- **L04 remains excluded**, pending D4.

## 5. Questions

Khaled ([@khh4lid](https://github.com/khh4lid)). Open an issue on the repository, or ask directly.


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
