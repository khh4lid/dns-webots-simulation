# `docs/` — All documentation

**What is in here.** `team/` role guides, `interfaces/` frozen contracts, `decisions/` ADRs, `verification/` reports and corrections, `results/` tables, `meetings/`, `reports/`.

**Benchmark phase (from 28 Nov 2026).**

| Document | What it holds |
|---|---|
| [`RESEARCH_PLAN.md`](RESEARCH_PLAN.md) | objectives O1–O7, pipeline, contracts, work packages, experiments E1–E7, gates, timeline |
| [`benchmark/BENCHMARK_TVT2025.md`](benchmark/BENCHMARK_TVT2025.md) | the benchmark read in full: extraction sheet, its four worlds, results, our re-analysis, 19 confirmed gaps |
| [`benchmark/WORLDS_V3.md`](benchmark/WORLDS_V3.md) | the four benchmark-matched Webots worlds: rules R1–R9, the v3.2 movers, decisions D-20 onward, assets, and the Webots checks W1–W8 |
| [`benchmark/WEAK_POINTS_REVIEW.md`](benchmark/WEAK_POINTS_REVIEW.md) | Raina's review of the worlds against the benchmark's weak points (5 Dec 2026), with what v3.2 changed |
| [`worlds/GALLERY_V3_PREVIEW.md`](worlds/GALLERY_V3_PREVIEW.md) | every Webots screenshot and GIF of the four worlds, the stop/turn clips and the obstacle tiles |
| [`archive/`](archive/README.md) | Phase 1 at a glance ([`PHASE1.md`](archive/PHASE1.md)), the full Phase 1 README and other superseded notes |

The README's diagrams are in [`../assets/diagrams/`](../assets/diagrams/) and are rebuilt by `python scripts/make_diagrams.py`.

**How it is produced.** Partly generated (`scripts/make_adrs.py`, `scripts/make_team_docs.py`) so the numbers quoted inside track the data files.

[Back to the repository README](../README.md)
