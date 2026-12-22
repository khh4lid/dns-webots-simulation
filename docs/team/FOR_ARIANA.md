# For Ariana — the A* and RRT baselines on the v3.2 worlds

**Your prototype is already in this repository, unmodified**
([`baselines/traditional/`](../../baselines/traditional/README.md)). This page is
what the environment offers it and how to run it.

## 1. What is ready for you

| World | Benchmark scene | Size | Moving at rush hour |
|---|---|---|--:|
| Open Hall | T | 16 x 12 m | 9 |
| Factory | Factory | 16 x 12 m | 8 |
| Office | Room | 12 x 9 m | 5 |
| Car Park | Park | 18 x 20 m | 8 |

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

| Split | Seeds | Use it for |
|---|---|---|
| `train` | 1000-1999 | training, and anything you iterate on |
| `validation` | 2000-2049 | choosing between variants |
| `test` | 3000-3029 | **the final numbers only** |

Ten start/goal pairs per seed, so 30 test seeds give the 300 episodes per world
and tier the protocol asks for. The harness refuses the test split unless you
pass `--yes-test`, so it cannot be used by accident.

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

```bash
python scripts/run_harness_v3.py --controller reactive --world park \
    --tier hard --split validation --count 2
```

One evaluation record per episode, as JSON lines, carrying the world, tier,
seed, pair and the manifest's SHA-256; the controller and the hash of the file
it came from; the processing it ran with; the outcome; success at 0.4 m and at
1 m; the collision partner with its kind and behaviour; minimum clearance, path
length, time to goal and steps. The contract is in
[the research plan](../RESEARCH_PLAN.md#the-evaluation-record).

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

Your planner code, delivered the way Tao Wan's was: a folder
with a version number, everything it needs to run, and no edits expected to
anything of ours. It is committed unmodified, pinned by SHA-256 and credited to
you ([how](../../CONTRIBUTING.md)). Say which entry point takes a scenario and
returns a command, and we write the adapter.

## 5. Questions

Khaled ([@khh4lid](https://github.com/khh4lid)). Open an issue on the repository, or ask directly.

