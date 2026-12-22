# Benchmark worlds v3: Factory, Room, T and Park

In the README these are the **Factory**, the **Office** (Room), the **Open Hall** (T) and the **Car Park** (Park).

Four Webots worlds modelled on the four scenes of the [TVT 2026 benchmark](BENCHMARK_TVT2025.md) (its Fig. 10, p. 8). They keep each scene's character and pedestrian count. They then add what the benchmark's own limitations call for: a new start, goal and layout for every seed; walkers who step out from behind obstacles or come from behind the drone; and a moving vehicle.

> [!IMPORTANT]
> **Status: v3.2 (15 Dec 2026).** The generator, its rules and the twelve committed worlds pass 48 automated checks ([`tests/test_benchworlds.py`](../../tests/test_benchworlds.py)): geometry, timing, file structure, and every Webots asset and field against the R2025a source. **All four worlds pass W1–W8** ([validation summary](../../results/bench_v3/validation_v3.2/SUMMARY.md)). The rules hold over 81 benchmark seeds and 500 training seeds ([sweep](../../results/bench_v3/sweep_v3.2/)). Screenshots and GIFs of every world: [gallery](../worlds/GALLERY_V3_PREVIEW.md). The v3.1 record stays at [`validation/`](../../results/bench_v3/validation/SUMMARY.md).

![Top-down maps of the four v3 worlds for seed 1 in the hard tier: Factory with racks and stacks, Room with six rooms and a corridor, T with cylinders and wall panels, Park with vans in bays; each shows start, goal, reference route and walker paths](../../assets/figures/benchmark_v3/BENCH3_overview_s001_hard.png)

<sub>SCHEMATIC, drawn from the manifests, not a Webots render · `python -m benchworlds --all --maps`</sub>

---

## In one minute

| | |
|---|---|
| **Worlds** | Factory 16 × 12 m · Room 12 × 9 m · T 16 × 12 m · Park 18 × 20 m |
| **Tiers** | `static` (no one moves) · `dynamic` (the benchmark's pedestrian count) · `hard` (rush hour: **9 / 8 / 5 / 8** movers in Open Hall, Factory, Office and Car Park). A seed's three tiers share one layout, start and goal, as the benchmark pairs its static and dynamic scenes. |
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
- An A\* route that stays at least **0.40 m** from every static body, measured from its centreline, and is **no longer than 18 m**, so it fits the 30 s horizon at 0.6 m/s, half the drone's per-axis cap. The longest route in the committed worlds is 16.31 m, the Car Park's pair 0; the longest over the 81 benchmark seeds is 17.93 m.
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
| `stop_and_go` | walks a 3–5 anchor circuit with a speed per leg, and stops once or twice for 1.5–4.0 s | **a pedestrian who halts in front of the drone** (gap G2) |
| `sudden_turn` | changes heading by 90°–180° inside one 0.2 s step, at a point the drone reaches | **a pedestrian who turns on the spot** (gap G2) |
| `stop_and_turn` | pauses, then leaves on a heading 90°–180° from the one it arrived on. The Office only | both hazards in one body, where the floor is too tight for two walkers (D-30) |
| `bay_vehicle` (van) | reverses out of an empty bay towards the aisle, waits, and drives back in | a vehicle manoeuvring across a route |
| `stroller` | a wandering walker drawn the v3.2 way, used when an optional slot's planned mover will not fit | another moving body in rush hour |


## The v3.2 movers: who stops, who turns, and who drives them

Raina's [review](WEAK_POINTS_REVIEW.md) found that every v3.1 walker moved at one
steady speed, so the benchmark's gap G2 — a pedestrian who stops or turns
suddenly in front of the drone — was not covered. v3.2 covers it, in the `hard`
tier only. The `static` and `dynamic` tiers are byte-identical to v3.1 apart
from the version and hash fields.

### The counts

| World | With people | Rush hour | Planned on top of v3.1 |
|---|---|---|---|
| Open Hall | 4 | **9** | `stop_and_go`, `sudden_turn`, a second cart |
| Factory | 3 | **8** | `stop_and_go`, `sudden_turn`, a second loaded cart |
| Office | 2 | **5** | one `stop_and_turn`, and no third slot |
| Car Park | 3 | **8** | `stop_and_go`, `sudden_turn`, a van leaving a bay |

The count per world is fixed: every benchmark seed carries exactly that many.
The *type* in an optional slot is not fixed — see the fallback chains below.

### The `schedule` motion

A closed loop with a speed on each segment and a pause on arriving at each
waypoint. `dwell_s[0]` is the pause on returning to waypoint 0, so the cycle
closes. Position and heading are exact functions of time, with no integrator and
no state, which is what lets the generator, the scene director, the W2 checker
and the evaluation harness each compute the same walk without talking to one
another. The heading holds through a pause and switches when the pause ends; a
large angle there is the turn.

### Stream 4: placed after the pairs

`generate()` draws from four independent streams. Streams 0 to 3 build the
layout, pair 0, the v3.1 movers and pairs 1 to 9, exactly as in v3.1. The v3.2
movers come from a fourth, `default_rng([index, seed, 4, attempt])`, drawn only
**after** all ten pairs exist.

That order is forced in both directions. `sample_pairs` chooses the ten pairs
from a mover-gap grid built out of the movers already placed, so a new mover
added earlier would shift the pairs; and R3 cannot be checked at all until the
routes exist. The pass may reject or redraw a new mover; it never redraws a
layout, changes a pair, or touches an existing one. A test proves it: with the
pass switched on, every v3.1 mover, both lower tiers, the ten pairs and the
static layout come back bit-identical.

### Fallback chains, and `v32_slots`

Each slot tries its planned mover first. A second cart needs a free lane and the
bay van needs a free bay, and no seed guarantees either. A required walker falls
back to another walker that keeps part of the hazard — a seed that cannot hold a
`stop_and_turn` keeps the stop if it can hold a `stop_and_go` — and if nothing
seats, the slot stays empty.

Every hard-tier manifest records what each slot was planned as and what took it,
as `v32_slots`, so a thinner rush hour can never be read as a full one. The
generator never raises and never silently places fewer movers; the guarantee
that a benchmark seed seats exactly what was planned lives in
[`scripts/sweep_v32.py`](../../scripts/sweep_v32.py), which fails any benchmark
seed whose required slot fell back or stayed empty.

### Who drives which mover

| Mover | Driven by |
|---|---|
| v3.1 walkers (`crossing`, `emerging`, `wandering`, `sweep`, `visiting`, `overtaking`) and `stroller` | Webots' own `pedestrian` controller, at one constant speed |
| Carts and vans (`lane`, `road_vehicle`, `bay_vehicle`) | [`controllers/dns_scene_director`](../../controllers/dns_scene_director/) |
| Scheduled walkers (`stop_and_go`, `sudden_turn`, `stop_and_turn`) | the same scene director, which sets the pose and the thirteen limb fields and imports both the schedule and Cyberbotics' gait from [`controllers/dns_pedestrian`](../../controllers/dns_pedestrian/) (D-35) |

### The rules, as they now stand

These are the rules after D-21 to D-36. Every one is a test, run over seed 1 in
all four worlds and over the seed sets in the
[sweep](../../results/bench_v3/sweep_v3.2/).

| # | Rule |
|---|---|
| R1 | Every walker's segment speeds stay in [0.5, 1.5] m/s, the benchmark's range. A `stop_and_go` walker also holds one segment at or below 0.7 m/s and one at or above 1.2 m/s. The `overtaking` walker keeps its own 1.3 to 1.8 m/s. |
| R2 | A pause lasts 1.5 to 4.0 s, at most two per cycle. **Timing only** since D-31: where a walker may pause is settled by R3, R6 and R7, which measure the same things exactly and over the whole window. |
| R3 | Every pause point and every turn point lies **0.70 to 1.50 m** from the route centrelines of at least 3 of the seed's 10 pairs. 0.70 m is the walker's 0.30 m body plus the D-15 route clearance, so a paused walker stands beside a route and never on it. |
| R4 | A sudden turn is a heading change of 90 to 180 degrees at a point that meets R3, measured on the routed path that will actually be walked. |
| R5 | Any two walkers stay at least 0.65 m apart, centre to centre, over `check_times()`, the window every existing mover is already held to. Only pairs that include a new walker are checked. |
| R6 | Every new mover respects the start and goal keep-outs of **all ten** pairs, measured against the walk's own path rather than against sampled positions. |
| R7a | Over the 30 s horizon, with route points every 0.2 m and time every 0.1 s, the **longest unbroken** coverage of any route point by the v3.2 movers together is at most 4.0 s, with footprints inflated by the 0.40 m route clearance. |
| R7b | The v3.2 movers never lengthen a blockage the v3.1 movers already made of the same route point. |
| R7c | With the floor a mover never leaves treated as an obstacle, every pair still has a 0.40 m-clear route. A route that measures short is planned again half a cell wider, at 0.425 m, and accepted only if it then measures at least 0.40 m. Pairs the frozen v3.1 movers already block are recorded as `r7c_v31_blocked_pairs`, not treated as failures. |
| R8 | The hard-tier count matches the table above, for every seed. |
| R9 | The same seed gives a byte-identical manifest and `.wbt`. |

**Why R7 is measured without breaks.** The drone passes any one route point
once. Adding up a walker who crosses at t = 2 s and crosses back a lap later
reports 2.8 s of blockage when nothing was ever delayed. Neither reading is a
property these worlds have with the v3.1 movers alone: the committed v3.1 hard
tier already reaches 12.9 s, 15.6 s, 9.5 s and 30.1 s in total, and 4.3 s,
3.4 s, 4.1 s and 30.1 s unbroken, in the Open Hall, Factory, Office and Car
Park. The Car Park's figure is the whole horizon because its v3.1 van travels
5.4 m with a 6.6 m body, so a 1.2 m by 2.0 m patch of aisle never clears. Those
movers are frozen, so R7a holds the new movers to 4.0 s and R7b forbids making
any existing blockage longer.

## Design decisions (v3.2)

| # | Decision |
|---|---|
| D-20 | The `schedule` motion: a closed loop with a speed per segment and a pause per waypoint, as exact functions of time. |
| D-21 | A `sudden_turn` keeps a sharp corner, so the heading change lands inside one 0.2 s step. In the four benchmark worlds walker loops were never rounded anyway, since D-17's arcs apply to carts and to the unregistered worlds, so what is new is that the angle is forced into the 90 to 180 degree band at a point the drone reaches. |
| D-22 | The stream-4 pass, placed after the ten pairs exist, and R6 widened from pair 0 to all ten. |
| D-23 | `stop_and_go`: 3 to 5 anchors, a speed per leg, one slow segment and one brisk. |
| D-24 | A pause is 1.5 to 4.0 s, at most two per cycle. |
| D-25 | R3's band, 0.70 to 1.50 m from at least 3 of the ten routes. |
| D-26 | The Car Park's bay van. An empty bay keeps its wheel stop, which leaves 6.47 m behind it for a 6.6 m Sprinter, so a van that drives parks about 0.23 m into the aisle. |
| D-27 | R5: 0.65 m between walkers, over `check_times()`. |
| D-28 | R7 measured as the longest unbroken coverage, in three parts, with the thresholds unchanged. |
| D-29 | An optional slot falls back through a stroller and then another scheduled walker. |
| D-30 | The Office carries one `stop_and_turn` walker and no third slot, at five movers. At 108 m² with four v3.1 walkers it is at walker capacity. |
| D-31 | R2 keeps its timing and loses its location rules, which duplicated R3, R6 and R7 and between them left as few as zero legal cells on some seeds. |
| D-32 | `positions()` evaluates a whole time array at once, bit-identically; `would_accept` checks cheapest-first; `Space.segment_clearance` is cached. |
| D-33 | R7c's second planning attempt at 0.425 m, and R7c as a no-worsening rule. |
| D-34 | Every slot has a fallback chain, the generator never raises, and `v32_slots` records what each slot got. |
| D-35 | The scene director drives the scheduled walkers on every platform. On Windows they did not move under their own controller; the cause was not established, and on Linux the same world runs them correctly. |
| D-36 | W3's aggregate gates on `non_exempt_mean_m`, the beam-weighted mean over the classes it gates. It had filtered a pose label against a class name, so nothing was excluded. |
| D-37 | A close-up camera sets its height from its distance and a pitch in the 30 to 45 degree band, rather than from a fixed list. A fixed height collapses the angle as the subject grows: 3.5 m at 16 m looks down 12 degrees, which puts the subject on the horizon over a frame of bare floor. The Office also gets two steeper angles, because its 2.5 m room walls hide the floor from any shallow view. |
| D-38 | A generated document keeps the paragraphs written by hand. `scripts/make_support_docs.py` rewrote `CHANGELOG.md` and the folder READMEs from its own constants, so every `reproduce.py --fast` deleted the changelog entries after 2.0 and the hand-written sections of `docs/README.md` and `worlds/README.md`. It now replaces only the paragraphs it owns. |
| D-39 | The harness passes the collision flag to the LiDAR processing. Her `correct_sectors` leaves a frame alone when a contact is flagged, because a real contact explains a near return. Our raw-scan recorder passed no flag, so the 20 frames in which a kinematic walker was inside the drone's 0.18 m radius had their sector silenced. The measurement stands as it ran; the harness carries the flag. |
| D-40 | The security scan classifies a teammate's delivered package the way it already classifies a generated log. A path written on its author's own machine cannot be removed from a file we are required to commit unmodified, so it is reported, with its file named, at low severity and with that reason attached. Secret detection is unchanged, and the user-name pattern was widened at the same time: it required a letter after the Users directory, so a Windows account named only with digits slipped past it. |
| D-41 | The harness steps the backend itself and builds the observation with Spencer's own `observation()`, rather than going through his `Navigation` wrapper. The wrapper ends an episode at its `HORIZON` of 90 steps, and the benchmark protocol these worlds declare is 150; this is what lets the protocol's horizon apply without editing a line of his code. |

## The checks

| Check | What it proves | v3.2 |
|---|---|---|
| W1 | every node in the `.wbt` was really built | pass, all 12 |
| W2 | every mover follows the manifest's model, people walk, and **a paused walker is still** within 0.1 s of its pause | pass, all 12 |
| W3 | the 720-beam scan agrees with `cast_rays`, by class. Gates on **`non_exempt_mean_m`**: 0.0060 to 0.0239 m | pass, all 12 |
| W4 | the real-time factor with every mover running | pass, 3.3 to 4.8 times real time in the hard tiers |
| W5 | a reset puts the movers and the drone back at t = 0 | pass, all 12 |
| W6 | the media record | pass, all 4 |
| W7 | the A* follower reaches the goal, static tier, 3 pairs | pass, all 4 |
| W8 | the drone's look is visual only. **One check on the drone, run in two static worlds, not a per-world check** | pass |

W2 also reports a heading column. **It is not a gate.** It reaches 102 to 180
degrees, and 180 degrees appears for v3.1 movers too, including `cart_1`,
`van_1` and any back-and-forth walker, because a path that doubles back reverses
the heading. A sudden turn is one cause of a large value, not the only one.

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

- **A fixed flying height.** The LiDAR is a single plane at 1.14 m and the drone holds 1.0 m, so a second height cannot be supported and is not claimed.
- **Walkers do not react to the drone**; neither do the benchmark's (p. 12).
- Walkers and vehicles are kinematic, so a hit is a geometric overlap, as for the v2 cart (ADR-006).
- The car park has no ceiling, which keeps the overhead view open.
- No glass anywhere: Webots' LiDAR may not see glass, so windows are open.
- One seed per world and tier is committed; the generator makes any seed in 1–20 s.
- **No wind.**
- **In the Office, the turn follows a pause.** Its one walker stops and then turns (D-30). A turn at walking speed appears in the other three worlds.
- **The planned vehicles do not always fit.** Over the 81 benchmark seeds the Open Hall's second cart seats in 35, the Factory's in 6, and the Car Park's van leaving a bay in 1. Neither is a regular feature of the benchmark.
- **Training-seed fallbacks.** Over 500 training seeds the Office falls back in a required slot on 7 of them: 2 keep the stop as a `stop_and_go` and 5 take a stroller. No slot anywhere is left empty, and the other three worlds fall back in none.
- **No pair is blocked by a v3.1 mover** on any benchmark or training seed.
- **W3's aggregate was wrong until v3.2.** From v3.1 on 30 Nov it filtered a pose label against a class name, so people's beams sat in a mean the message called "static". The per-class verdicts were always right, and the v3.1 folder stays as it was recorded (D-36).
