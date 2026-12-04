# Benchmark worlds v3: Factory, Room, T and Park

In the README these are the **Factory**, the **Office** (Room), the **Open Hall** (T) and the **Car Park** (Park).

Four Webots worlds modelled on the four scenes of the [TVT 2026 benchmark](BENCHMARK_TVT2025.md) (its Fig. 10, p. 8). They keep each scene's character and pedestrian count. They then add what the benchmark's own limitations call for: a new start, goal and layout for every seed; walkers who step out from behind obstacles or come from behind the drone; and a moving vehicle.

> [!IMPORTANT]
> **Status (5 Dec 2026).** The generator, its rules and the twelve committed worlds pass 33 automated checks ([`tests/test_benchworlds.py`](../../tests/test_benchworlds.py)): geometry, timing, file structure, and every Webots asset and field against the R2025a source. **All four worlds pass the Webots checks W1–W5 and W7** ([validation summary](../../results/bench_v3/validation/SUMMARY.md)). Screenshots and GIFs of every world: [gallery](../worlds/GALLERY_V3_PREVIEW.md).

![Top-down maps of the four v3 worlds for seed 1 in the hard tier: Factory with racks and stacks, Room with six rooms and a corridor, T with cylinders and wall panels, Park with vans in bays; each shows start, goal, reference route and walker paths](../../assets/figures/benchmark_v3/BENCH3_overview_s001_hard.png)

<sub>SCHEMATIC, drawn from the manifests, not a Webots render · `python -m benchworlds --all --maps`</sub>

---

## In one minute

| | |
|---|---|
| **Worlds** | Factory 16 × 12 m · Room 12 × 9 m · T 16 × 12 m · Park 18 × 20 m |
| **Tiers** | `static` (no one moves) · `dynamic` (the benchmark's pedestrian count) · `hard` (plus a walker from behind and a moving cart or van). A seed's three tiers share one layout, start and goal, as the benchmark pairs its static and dynamic scenes. |
| **Every seed changes** | the obstacle layout · the start and goal · each walker's path, speed, phase and clothes |
| **Files** | worlds: `worlds/BENCH3_<World>_<tier>_s001.wbt` · manifests: `config/benchmark_v3/` · generator: [`benchworlds/`](../../benchworlds/README.md) |
| **Open one** | Webots R2025a → `worlds/BENCH3_Park_hard_s001.wbt`. The drone waits for the Python client, as in every DNS world; the people and vehicles move on their own. |
| **Make another** | `python -m benchworlds park hard 7` |

## What we kept from the benchmark, and what we added

| | Kept from the paper | Added |
|---|---|---|
| **Factory** | steel racks with boxes; 3 pedestrians in the aisles | rack rows, rack lengths, cross-aisles, pallet/box/drum stacks and columns all set by the seed; a walker who starts hidden behind a rack |
| **Room** | rooms joined by doors and windows; furniture; 2 pedestrians | each door open or closed by the seed, so the route changes; pass-through windows the drone can use and people cannot |
| **T** | tall cylinders and short wall panels; 4 pedestrians, 2 on back-and-forth paths | every cylinder and panel placed by the seed, at least 0.9 m apart |
| **Park** | parked vehicles in painted bays, one askew; 3 pedestrians stepping out from behind them | bay occupancy, vehicle colour and direction set by the seed; pillars; a van that drives up and down the lane |
| **All** | pedestrian speeds 0.5–1.5 m/s; 150-step episodes; static and dynamic versions | start and goal drawn per seed; a walker who comes from behind the drone; success measured at 0.4 m and 1 m |

---

## The rules every world obeys

### 1. The band rule: nothing the LiDAR cannot see may touch the drone

The LiDAR is one plane at 1.14 m. An object the drone can hit but the plane never crosses is a hazard the policy cannot know about. v2 already refuses such obstacles (`Scenario._check_obstacle_visibility`). Realistic scenes also have low and high objects, so v3 adds a floor and a ceiling:

| Height range of the object | Allowed as | Why |
|---|---|---|
| top above **1.24 m** | a **collider** (in the collision test and the ray-cast reference) | crosses the scan plane with the 0.10 m altitude allowance, as in v2 |
| top at or below **0.70 m** | **floor decor** (pallets, crates, rugs, coffee tables, wheel stops) | the airframe's lowest point at the 0.45 rad tilt limit is 0.89 m; minus the 0.10 m allowance, 0.79 m; 0.70 m keeps 0.09 m in hand |
| bottom at or above **2.0 m** | **overhead decor** (door lintels) | well above the drone and the scan plane |
| anything else | **forbidden** | a desk (0.74 m), a sofa (0.8 m), a car bonnet (about 0.96 m), stairs |

Every world is checked against this rule when it is generated, and again by the tests.

### 2. Start and goal

- At least **0.60 m** from every collider and every piece of floor clutter.
- A straight-line distance inside each world's range: Factory and T 8–15 m, Room 5–11 m, Park 9–17 m.
- An A\* route that stays at least **0.40 m** from every static body, measured from its centreline, and is **no longer than 18 m**, so it fits the 30 s horizon at 0.6 m/s, half the drone's per-axis cap. The longest route in the committed worlds is 15.08 m.
- In the Room, start and goal are in **different rooms**.
- The same start and goal in all three tiers of a seed.
- The drone keeps a fixed heading, as in v2, so no start heading is drawn.

### 3. Moving agents

- Each agent walks or drives a **closed path at a constant speed**. Its position is an exact function of simulation time. This is the rule of Webots' own `pedestrian` controller, and our scene director uses the same rule for vehicles.
- Speeds: pedestrians **0.5–1.5 m/s** (the benchmark's range); the walker from behind 1.3–1.8 m/s, faster than the drone's 1.2 m/s per axis; carts 0.5–1.0 m/s; vans 0.8–1.4 m/s.
- During the first 40 s (the 30 s episode plus a margin), every agent:
  - stays at least 0.68 m from the start;
  - stays at least 0.38 m from the goal;
  - never overlaps a static body, floor clutter, or another agent.
- Pedestrians do not react to the drone. This is a limit the benchmark shares (p. 12).

### 4. Determinism and provenance

- One seed gives the same bytes on every run and in every process. This is tested, as for the v2 generator (ADR-009).
- Each world file carries the SHA-256 of its manifest.
- A test fails if a committed world or manifest differs from what the generator writes.

---

## The four worlds

### Factory

![Three seeds of the Factory world showing different rack rows, storage stacks, starts, goals and walker paths](../../assets/figures/benchmark_v3/BENCH3_Factory_seeds.png)

- **Fixed:** 16 × 12 m hall; corrugated-metal walls; concrete floor.
- **Set by the seed:**
  - 2 or 3 rows of steel pallet racks, each 1 m deep and 2.6 m tall, in pieces 2.7–6.3 m long with 1.8–2.6 m cross-aisles;
  - up to 4 pallet stacks (1.4–1.8 m), 3 cardboard box stacks (1.8 m), 3 stacks of two oil drums (1.76 m) and 2 tool cabinets against the walls;
  - 2 columns in the aisles;
  - pallets and crates on the floor below the drone, and yellow aisle lines.

  A freestanding item is kept only if it is at least 0.9 m from everything else, so a passage always remains.
- **Racks are honest to the LiDAR.** The level that crosses 1.14 m carries a continuous row of goods flush with both faces. The scan therefore sees the rack's footprint, not the gaps between its uprights.
- **Moving:** `dynamic` has 3 walkers (crossing, emerging from behind a rack, wandering). `hard` adds the walker from behind and a platform cart loaded to 1.46 m that runs along an aisle.

### Room

![Three seeds of the Room world showing six rooms and a corridor, closed doors, windows, furniture, starts, goals and walker paths](../../assets/figures/benchmark_v3/BENCH3_Room_seeds.png)

- **Fixed:** 12 × 9 m office; 6 rooms, 3 on each side of a 2 m corridor; wooden partitions (as in the paper's figure); parquet floor.
- **Set by the seed:**
  - door positions;
  - each of the 10 doors open or closed (at most 4 closed; start and goal always stay connected);
  - up to 4 pass-through windows (sill 0.6 m, lintel 2.0 m) that the drone can fly through and people cannot;
  - up to 3 tall pieces of furniture per room (fridge, wardrobe, bookcase, filing cabinet), against the walls and clear of doors;
  - rugs and coffee tables below the drone.
- **Moving:** `dynamic` has 2 walkers going from room to room through open doors. `hard` adds the walker from behind and a third, faster walker. A trolley cannot avoid non-reactive walkers in a 2 m corridor, so the Room has no vehicle.
- **No stairs,** unlike the paper's Room: steps between 0.7 and 1.24 m would break the band rule.

### T

![Three seeds of the T world showing different cylinder and panel layouts, starts, goals and walker paths](../../assets/figures/benchmark_v3/BENCH3_T_seeds.png)

- **Fixed:** 16 × 12 m hall with cement tiles.
- **Set by the seed:** up to 12 red cylinders (at least 8 attempted; radius 0.25–0.45 m, 2.2–3.0 m tall) and up to 7 white wall panels (at least 4 attempted; 1.2–3.0 m long, 1.6–2.2 m tall). Each is kept only if it is at least 0.9 m from everything else.
- **Moving:** `dynamic` has 4 walkers: 2 sweep back and forth, as in the paper's figure, and 2 wander. `hard` adds the walker from behind and a cart.

### Park

![Three seeds of the Park world showing vans in different bays, pillars, starts, goals and walker paths, and a van moving along the lane](../../assets/figures/benchmark_v3/BENCH3_Park_seeds.png)

- **Fixed:** 18 × 18 m car park; asphalt floor; concrete walls; a 4 m lane; 12 painted bays (3 × 7 m); 4 pillars.
- **Set by the seed:**
  - Each bay is filled with probability 0.55–0.85 (drawn per seed) by a delivery van: Webots' Mercedes Sprinter, 6.6 × 2.0 × 2.69 m.
  - Each van has a random colour and faces in or out.
  - Sometimes one van is parked askew, like the pickup in the paper's figure.
  - Wheel stops and buckets lie on the floor below the drone.
- **Moving:** `dynamic` has 3 walkers: 2 step out from between vans, hidden from the start, and 1 crosses. `hard` adds the walker from behind and a van that drives forwards and reverses along the lane.
- **Why vans and not cars.** A sedan's bonnet is about 0.96 m high. That is below the 1.14 m scan plane but inside the drone's band, so the drone could hit a car it cannot see. A tall, boxy van is solid at 1.14 m all round. This choice comes from our single-plane LiDAR, and it is worth one sentence in the paper. Checklist item W3 confirms it in Webots.

---

## Walker and vehicle behaviours

| Behaviour | What it does | What it tests |
|---|---|---|
| `crossing` | walks back and forth across the drone's reference route | timing a crossing |
| `emerging` | starts hidden behind a static body (no line of sight from the start) and steps across the route | **occlusion**, which no line-of-sight sensor escapes (gap G4) |
| `wandering` | random-waypoint loop routed round obstacles, one waypoint near the route | unpredictable crossings |
| `sweep` | back and forth along one axis, as in the paper's T scene | parity with the benchmark |
| `visiting` | walks from one room to another through open doors and back | doorways and corridors |
| `overtaking` | starts behind the drone, routed round obstacles to a point ahead on the route, at 1.3–1.8 m/s | **the benchmark's own failure case** (p. 12, gap G2) |
| `lane` (cart, van) | drives forwards and reverses along an aisle, corridor or lane, with a fixed heading | a large moving occluder |

## Webots assets

All are Webots R2025a assets, **referenced and never copied**. Each name and every field we set was checked against the Webots source at tag `R2025a`, commit `c6793d8` ([`benchworlds/assets.py`](../../benchworlds/assets.py)). Re-check it with `python scripts/fetch_webots_protos.py` then `python -m benchworlds --verify-assets-tag`.

### How the asset URLs resolve, and why the first open needs internet

A Webots **installation** does not have to contain the PROTO sources, and the R2025a Windows install contains none: every asset folder holds only a `webots.yaml`, and `projects/**/*.proto` is empty. Webots resolves a `webots://` path against `WEBOTS_HOME`, finds nothing, and **drops the node without logging anything**.

That was measured here, not assumed. `BENCH3_Factory_static_s001.wbt` declares 44 root nodes; with `webots://` paths Webots built **15** — no floor, no walls, no background — while `results/webots.log` stayed empty. The LiDAR returned a hit on 162 of 720 beams because there was no arena boundary to see.

The worlds therefore name every Webots asset by absolute URL, exactly as Webots' own R2025a worlds do:

```
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/apartment_structure/protos/Wall.proto"
```

With that one change the same world builds **44 of 44** nodes and the LiDAR returns a hit on **612** of 720 beams. Pinning the tag also pins the asset version, so a world is reproducible.

Consequences to know:

- **The first open of a world needs internet.** Webots downloads the assets and caches them under `%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets`; later opens are offline. The first cold open here took over 240 s, so warm the cache with `python scripts/warm_webots_cache.py` before measuring anything (see W4).
- **`webots://` is still available** as a generator option, `python -m benchworlds --url-form webots`, for a full Webots *source* checkout. It is off by default.
- **W1 counts nodes.** "0 errors and 0 warnings" cannot detect this failure, so W1 compares the nodes Webots built against the nodes the `.wbt` declares ([`benchworlds/census.py`](../../benchworlds/census.py)).
- The Phase 1 (v2) worlds are **not** affected: they reference only the project's own `../protos/DnsQuadcopter.proto`, so they always did load offline.

| Used for | Webots PROTO |
|---|---|
| floors, walls, doors | `Floor`, `Wall`, `Door` + `DoorLever` |
| textures | `RoughConcrete`, `CorrugatedMetal`, `Parquetry`, `VarnishedPine`, `Roughcast`, `CementTiles`, `Asphalt`, `Plaster`, `PaintedWood`, `GalvanizedMetal`, `Cardboard` |
| storage | `WoodenPalletStack`, `WoodenPallet`, `CardboardBox`, `OilBarrel`, `PlasticCrate`, `SolidBox` |
| furniture | `Fridge`, `Table` (low), `Carpet` |
| people | `Pedestrian`, walked by Webots' `pedestrian` controller |
| vehicles | `MercedesBenzSprinterSimple` (no physics), `PlatformCart` (physics off) |
| sky and light | `TexturedBackground`, `TexturedBackgroundLight` |

The steel racks are built from basic shapes, because Webots R2025a has no pallet-rack object.

## How the worlds join the pipeline

| Who | What changes |
|---|---|
| **Khaled (WP-ENV)** | Read the manifest into the evaluation harness, like the v2 scenario JSON. Two things are needed first: a closed-path motion type in `dns/scenario.py`, and an episode reset that restarts simulation time at 0, because agent positions are defined from time 0. |
| **Spencer (WP-PPO)** | The observation is unchanged. Check that the goal-distance scaling covers start–goal distances up to 17 m and routes up to 18 m. Train on many seeds; test on seeds never used in training. |
| **Tao Wan (WP-SENS)** | Run checklist item W3: the real scan against the manifest's ray cast. Bring the noise model. |
| **Ariana (WP-BASE)** | Plan A\* and RRT on the manifest's static colliders (the oracle map), then with LiDAR-only replanning. |

---

## First-run in Webots checklist

Run with Webots R2025a by `scripts/validate_worlds_v3.py`. Each item passes or fails; the results are in the [validation summary](../../results/bench_v3/validation/SUMMARY.md).

| # | Check | Pass if |
|---|---|---|
| **W1** | Open each of the 12 worlds | no console errors: no missing PROTO and no unknown field |
| **W2** | Run each `dynamic` and `hard` world for 40 s | walkers follow their paths; the scene director prints `moving N bodies`; carts and vans move; nothing passes through anything |
| **W3** | Scan from 8 poses per world and compare with the ray cast from the manifest (`dns.sensing.cast_rays`) | mean per-beam error ≤ 0.05 m, as in v2 (0.048 m). Check vans, rack faces, walkers and closed doors. Window sills must be invisible at 1.14 m. |
| **W4** | Measure the real-time factor with all agents moving | report it; ≥ 1× on the team laptop |
| **W5** | Reset the simulation | every agent restarts from its t = 0 pose |
| **W6** | Capture one image per world | replaces the schematic maps in the README and the deck |
| **W7** | Fly start/goal pairs of the `static` tier with the A\* follower (`tests/client_follow_v3.py`; 3 pairs per world by default) | every flown pair reaches its goal |

## Known limits

- Pedestrians do not react to the drone; neither do the benchmark's (p. 12).
- Walkers and vehicles are kinematic, so a hit is a geometric overlap, as for the v2 cart (ADR-006).
- The car park has no ceiling, which keeps the overhead view open.
- No glass anywhere: Webots' LiDAR may not see glass, so windows are open.
- One seed per world and tier is committed; the generator makes any seed in 1–20 s.
