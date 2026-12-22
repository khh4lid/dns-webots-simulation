# `benchworlds/` — generator for the v3 benchmark worlds

Builds Webots versions of the four scenes of the TVT 2026 benchmark (Factory, Room, T, Park). Every seed gives a new layout, a new start and goal, and new moving agents.

| File | What it does |
|---|---|
| `designs.py` | the four worlds: what can be in each and how the seed varies it. **Start here to change a world.** |
| `model.py` | colliders, decor, moving agents, the three motions (`loop`, `shuttle`, `schedule`), and the **band rule** that keeps a world fair for a single-plane LiDAR |
| `build.py` | places start, goal and agents; checks every rule; writes the manifest and the world |
| `wbt.py` | writes the `.wbt`; refuses any PROTO field not declared by Webots R2025a |
| `assets.py` | the Webots assets used, verified against the R2025a source |
| `maps.py` | top-down maps in `assets/figures/benchmark_v3/` |

```bash
python -m benchworlds --all              # seed 1, every world and tier -> worlds/ and config/benchmark_v3/
python -m benchworlds park hard 7        # one world, one tier, one seed
python -m benchworlds --all --maps       # also redraw the maps
python tests/test_benchworlds.py         # 48 checks, a few minutes, no Webots needed
python scripts/sweep_v32.py --set benchmark   # the rules over 81 benchmark seeds
```

## How a mover moves

Three motions, all exact functions of time, so the generator, the controllers,
the Webots checks and the evaluation harness each compute the same path without
talking to one another.

| Motion | Used by | What it does |
|---|---|---|
| `loop` | the v3.1 walkers, pushed carts | one constant speed round a closed polyline |
| `shuttle` | vans | out and back along a line on a fixed heading, with a pause at each end |
| `schedule` | `stop_and_go`, `sudden_turn`, `stop_and_turn` | a closed loop with **a speed on each segment and a pause on arriving at each waypoint**. The heading holds through a pause and switches when it ends, which is the turn (D-20) |

## The behaviours

`crossing`, `emerging`, `wandering`, `sweep`, `visiting` and `overtaking` are
the v3.1 walkers. v3.2 adds, in the `hard` tier only:

| Behaviour | What it does |
|---|---|
| `stop_and_go` | a 3–5 anchor circuit, a speed per leg, stopping once or twice for 1.5–4.0 s |
| `sudden_turn` | a heading change of 90°–180° inside one 0.2 s step, at a point the drone reaches |
| `stop_and_turn` | pauses, then leaves on a heading 90°–180° from the one it arrived on. The Office only |
| `bay_vehicle` | a van reversing out of an empty bay and driving back in |
| `stroller` | a wandering walker drawn the v3.2 way, used when an optional slot's planned mover will not fit |

## Who drives which mover

| Mover | Driven by |
|---|---|
| v3.1 walkers and `stroller` | Webots' own `pedestrian` controller |
| Carts and vans | `controllers/dns_scene_director/` |
| **Scheduled walkers** | the same scene director, which sets the pose and the thirteen limb fields and imports the schedule and the gait from `controllers/dns_pedestrian/` (D-35) |

Every copy of a motion is pinned to `model.py` by a test.

**Status: v3.2.** All four worlds pass the Webots checks W1–W8 ([summary](../results/bench_v3/validation_v3.2/SUMMARY.md)), and the rules hold over 81 benchmark seeds and 500 training seeds ([sweep](../results/bench_v3/sweep_v3.2/)).

[Back to the repository README](../README.md)
