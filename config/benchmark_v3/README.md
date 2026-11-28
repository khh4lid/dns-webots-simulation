# `config/benchmark_v3/` — manifests of the v3 benchmark worlds (preview)

**What is in here.** One JSON manifest per world file in `worlds/BENCH3_*.wbt`: the arena, the start and goal, every static collider, every decor item, every moving agent's path and speed, the protocol (150 steps, 0.4 m and 1 m goal radii) and the checks the generator ran. The manifest's SHA-256 is stamped into its world file.

**Frame.** DNS frame (+x forward, +y right), like `config/scenarios/`. Webots uses y = −y_dns.

**How it is produced.** `python -m benchworlds --all` (seed 1 of every world and tier). **Do not hand-edit**: `tests/test_benchworlds.py` fails if a file differs from what the generator writes.

**Status.** Preview: generated and statically checked, not yet opened in Webots. Design and rules: [WORLDS_V3](../../docs/benchmark/WORLDS_V3.md).

[Back to the repository README](../../README.md)
