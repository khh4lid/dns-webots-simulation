# v3.2 mover sweep

Every file here is one run of `scripts/sweep_v32.py`, which generates a
(world, seed) pair and measures the v3.2 mover rules on it: the hard-tier count,
what each slot was planned as and what took it, R7a, R7b, R7c and the time. One
JSON line per job, appended as each finishes.

Results are append-only. A re-run goes into its own file and the summary says
which files it was built from.

| File | What it is |
|---|---|
| `benchmark.jsonl` | Seed 1, the 30 test seeds and the 50 validation seeds, in all four worlds: 324 jobs. These are the seeds results are reported on, so the sweep holds them to the strict rule — a required slot that fell back, a slot left empty, or a count below 9 / 8 / 5 / 8 fails the run. |
| `benchmark_summary.json` | Per world: the fixed count, the behaviours seated, which planned movers fell back and how often, R7a, R7b, the longest route under R7c, and the median time. |
| `training_before_d33_d34.jsonl` | The 500 training seeds (every second seed, 1000–1998), 2000 jobs, run before decisions D-33 and D-34. Nine jobs errored: seven Office seeds could not seat a `stop_and_turn`, and two Car Park seeds were reported as having an unroutable pair. Kept because a run is never deleted. |
| `training_fixed_9.jsonl` | Those nine seeds re-run in all four worlds, 36 jobs, after D-33 and D-34. All pass. |
| `training_reproduce_10.jsonl` | Ten seeds that already passed, re-run after D-33 and D-34 as a check that nothing else moved. All 40 jobs match the first run on every field both recorded. |
| `training_summary.json` | The training set as it stands under the current code: the first run, with the nine re-run seeds replacing their earlier rows. Its `provenance` field names the files it was merged from. |

Rebuild a summary without generating anything again:

```
python scripts/sweep_v32.py --set training \
    --merge training_before_d33_d34.jsonl training_fixed_9.jsonl \
    --out training_summary.json
```

Later files win for the same (world, seed).

## What the sweep shows

- **Benchmark seeds:** 324 of 324 pass under the strict rule. Every required
  walker is the one that was planned, no slot is empty, R7a never exceeds
  4.0 s, R7b is clean, and no route under R7c reaches 18 m.
- **Training seeds:** 2000 of 2000 pass at the fixed counts. The Office falls
  back in a required slot on 7 of 500 seeds (1.4%) — two keep the stop as a
  `stop_and_go`, five take a stroller — and no slot anywhere is left empty.
- **Planned vehicles do not always fit.** Over the 81 benchmark seeds the Open
  Hall's second cart seats in 35, the Factory's in 6, and the Car Park's van
  leaving a bay in 1. The rest of those slots go to a walker.

Timings are from this machine, twelve logical cores: the benchmark set takes
about 990 s on eleven workers and the training set about 6540 s on nine. Do not
run a sweep while Webots is running — it would distort W4's real-time factor.
