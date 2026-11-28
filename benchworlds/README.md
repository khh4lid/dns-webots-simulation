# `benchworlds/` — generator for the v3 benchmark worlds

Builds Webots versions of the four scenes of the TVT 2026 benchmark (Factory, Room, T, Park). Every seed gives a new layout, a new start and goal, and new moving agents.

| File | What it does |
|---|---|
| `designs.py` | the four worlds: what can be in each and how the seed varies it. **Start here to change a world.** |
| `model.py` | colliders, decor, moving agents, and the **band rule** that keeps a world fair for a single-plane LiDAR |
| `build.py` | places start, goal and agents; checks every rule; writes the manifest and the world |
| `wbt.py` | writes the `.wbt`; refuses any PROTO field not declared by Webots R2025a |
| `assets.py` | the Webots assets used, verified against the R2025a source |
| `maps.py` | top-down maps in `assets/figures/benchmark_v3/` |

```bash
python -m benchworlds --all              # seed 1, every world and tier -> worlds/ and config/benchmark_v3/
python -m benchworlds park hard 7        # one world, one tier, one seed
python -m benchworlds --all --maps       # also redraw the maps
python tests/test_benchworlds.py         # 16 checks, about 1 minute, no Webots needed
```

The moving vans and carts are driven by `controllers/dns_scene_director/`; pedestrians by Webots' own `pedestrian` controller. Both follow the same path rule as `model.loop_position`, and a test checks they agree.

**Status: preview.** Not yet opened in Webots. The checklist for the first run is in [WORLDS_V3](../docs/benchmark/WORLDS_V3.md#first-run-in-webots-checklist).

[Back to the repository README](../README.md)
