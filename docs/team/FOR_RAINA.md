# For Raina — the benchmark review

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

## 5. Questions

Khaled ([@khh4lid](https://github.com/khh4lid)). Open an issue on the repository, or ask directly.

