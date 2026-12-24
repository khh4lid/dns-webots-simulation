# For Spencer — the PPO policy on the v3.2 worlds

**Your code stays in your repository.** This page is what the environment now
offers it, and how to run it without changing anything of yours.

### PPO update · Spencer

I've trained the PPO variants and run local checks with Khaled's Webots
worlds and Tao Wan's LiDAR processing. The next step is to check the policy
adapter and episode resets with Khaled before running the shared evaluation.

The policy code stays in the external PPO package. The
[checkpoint handoff](#4-what-to-send-back) covers the model files, hashes
and training settings.

## 1. What is ready for you

Four Webots worlds matched to the benchmark's four scenes, in three versions
each ([gallery](../worlds/GALLERY_V3_PREVIEW.md)):

| World | Benchmark scene | Size | Moving at rush hour |
|---|---|---|--:|
| Open Hall | T | 16 x 12 m | 9 |
| Factory | Factory | 16 x 12 m | 8 |
| Office | Room | 12 x 9 m | 5 |
| Car Park | Park | 18 x 20 m | 8 |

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
- **Tao Wan's LiDAR processing 1.0.0** is available and **off by
  default**. It changes one frame in 2,624 of the archive and 35 in 1,676 of
  the v3.2 recordings ([what it does](../../lidar_processing/README.md)).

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
```

Put your `DroneNavPPO` tree beside this one, or point `DNS_PPO_DIR` at it. Then
run a checkpoint on a world:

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

The training surrogate (gate D3) is a joint task with Khaled: a
kinematic environment built from the manifests, held to sector error under
0.05 m and outcome agreement of 90 % or better against Webots.

## 4. What to send back

- The checkpoints you want evaluated, with a SHA-256 for each file.
- The training settings that produced them: seeds, budget, reward terms,
  network size.
- Nothing else needs to change here: the harness calls `PPO.load(...).predict`
  exactly as Phase 1 did.

## 5. Questions

Khaled ([@khh4lid](https://github.com/khh4lid)). Open an issue on the repository, or ask directly.


---

## Phase 1, for reference

The layout ladder, the 540 logged episodes and the checkpoint comparison are
unchanged and archived: [Phase 1 at a glance](../archive/PHASE1.md), and the
full write-up with every table
[here](../archive/README_v2_phase1.md). Nothing on this page replaces those
numbers; they were measured on the v2 warehouse, not on these worlds.
