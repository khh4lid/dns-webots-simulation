# `results/benchmark_tvt2025/` — the benchmark's published numbers, re-analysed

**What is in here.** The success rates the TVT 2026 benchmark prints in its Tables IV and V (p. 10), and our re-analysis of them. **These are not our experiments.**

| File | Content |
|---|---|
| `published_success_rates.csv` | every success rate as printed, with its table and the episode count the paper states (300; 50 for humans) |
| `reanalysis.csv` | each rate turned back into a count, with a Wilson 95 % interval, and a flag when no count out of n prints as that rate |
| `comparisons.csv` | the 28 comparisons the paper draws in its text: difference, Newcombe 95 % interval, z-test p-value and Holm-adjusted p-value |

**How it is produced.** `python scripts/benchmark_reanalysis.py` (deterministic, no inputs other than the numbers typed into the script).

**How to read it.** The intervals assume independent episodes and exact printed rates. The paper reports no seeds or run-to-run spread, so the real uncertainty is larger. Findings: [benchmark analysis §6](../../docs/benchmark/BENCHMARK_TVT2025.md#6-re-analysis-what-their-own-numbers-support).

[Back to the repository README](../../README.md)
