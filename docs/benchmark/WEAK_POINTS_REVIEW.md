# Review of the worlds against the benchmark's weak points

**Raina (WP-BENCH), 5 December 2026.** She checked the maps and the moving
obstacles against the weak points named in the benchmark paper and the gaps from
the literature review. Her method was the repository's own documents: she did
not run the simulation.

The **After v3.2** column is Khaled's, added once the worlds were rebuilt and
re-checked in Webots. Every figure in it links to the file it comes from.

| Weak point | Covered? | What the worlds do, or what is missing | After v3.2 |
|---|---|---|---|
| **Weak points named in the benchmark paper** | | | |
| People coming from behind | Yes | A walker starts behind the drone and walks faster than it (hard tier) | Unchanged. Still one `overtaking` walker per hard tier |
| People hiding behind objects | Yes | Some walkers start hidden behind shelves or vans | Unchanged. `emerging` walkers still start out of sight of the start |
| People stop or turn suddenly | **No** | Everyone moves at one steady speed | **Yes.** Every hard tier has a walker that stops and one that turns 90°–180° inside one 0.2 s step. In the Office one walker does both: it pauses, then turns ([D-30](WORLDS_V3.md#design-decisions-v32)) |
| Front camera only | Yes | 360° LiDAR instead | Unchanged |
| Same rooms, fixed goal | Yes | New layout, start and goal every seed; test seeds kept apart from training | Unchanged. Ten start/goal pairs per seed, bit-identical to v3.1 |
| Only people move | Yes | Carts and vans also move (hard tier). The Office has no vehicle | Unchanged. The Office still has no vehicle: its corridors are 2 m wide |
| People do not react to the drone | **No** | Same limit as the benchmark. Khaled already states it | **Still a limitation.** Stated in [WORLDS_V3.md](WORLDS_V3.md#known-limits) |
| **Gaps from the literature review** | | | |
| Simple worlds | Partly | 4 varied worlds, but the drone flies at one fixed height | **Still a limitation.** A single-plane LiDAR at 1.14 m cannot support a second height |
| Simple moving obstacles | Partly | Some walkers wander, but speed never changes | **Speeds now change per segment, and walkers pause.** Each segment of a scheduled walk has its own speed in [0.5, 1.5] m/s, with at least one segment at or below 0.7 m/s and one at or above 1.2 m/s, and pauses of 1.5–4.0 s |
| Many moving obstacles | Partly | About 3 to 5 moving things at once | **5–9 at once in rush hour:** Open Hall 9, Factory 8, Office 5, Car Park 8 ([manifests](../../config/benchmark_v3/)) |
| Weak sensing | Partly | LiDAR noise is in the plan but not built yet | **Still open.** The noise model stays Tao Wan's objective O6 |
| Wind | **No** | Not included | **Still a limitation.** Not included |

## What the rush hour actually holds

Seed 1, from the committed manifests. The third slot is not a guarantee: it
takes the mover planned for it where one fits, and a walker otherwise.

| World | With people | Rush hour | What the third slot got at seed 1 |
|---|---|---|---|
| Open Hall | 4 | **9** | a walker (`ped_8`); the planned second cart did not fit |
| Factory | 3 | **8** | a walker |
| Office | 2 | **5** | no third slot |
| Car Park | 3 | **8** | a walker |

At seed 1 all three worlds that have a third slot got a walker. Over the 81
benchmark seeds the planned vehicle seats in 35 of 81 in the Open Hall, 6 of 81
in the Factory, and 1 of 81 in the Car Park
([`benchmark_summary.json`](../../results/bench_v3/sweep_v3.2/benchmark_summary.json)).
A second cart and a van leaving a bay are therefore not regular features of the
benchmark, and the documents do not present them as such.

## What was agreed

In the same conversation, Raina and Khaled agreed:

- **The maps stay as they are.** The sizes are right, and four worlds are
  enough: they match the benchmark's four scenes, and the layout changes every
  seed.
- **The Supermarket and the Street stay unregistered.** They are an option only
  if the supervisor or a reviewer asks for more scenes.
- **The Car Park is indoor.** It models the benchmark's underground car park. It
  only looks open because no roof is drawn, which is what lets the overhead
  views see in; a ceiling would not cross the scan plane at 1.14 m, so the scans
  are unaffected.
- **Build now:** people who stop or turn suddenly, and more moving things at
  once. The benchmark names collisions with pedestrians who turn suddenly as a
  failure case (p. 12, gap G2 in
  [BENCHMARK_TVT2025.md](BENCHMARK_TVT2025.md)).
- **Write down as limitations:** different flying heights, and people who react
  to the drone. The benchmark shares the second one.
- **Later:** wind, and the LiDAR noise model.

## Evidence

| Claim | File |
|---|---|
| The counts, the behaviours and every mover's path | [`config/benchmark_v3/`](../../config/benchmark_v3/) |
| Webots checks W1–W8 | [`validation_v3.2/SUMMARY.md`](../../results/bench_v3/validation_v3.2/SUMMARY.md) |
| The rules over 81 benchmark seeds and 500 training seeds | [`sweep_v3.2/`](../../results/bench_v3/sweep_v3.2/) |
| What a stop and a turn look like | the `stopturn.gif` in each world's folder under [`assets/worlds_v3/`](../../assets/worlds_v3/) |
