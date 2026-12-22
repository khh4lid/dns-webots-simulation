# The v3.2 worlds in Webots: full gallery

Every picture and GIF on this page is a **real Webots R2025a capture** of the committed worlds (seed 1), made by an invisible camera rig ([`controllers/dns_capture_rig`](../../controllers/dns_capture_rig/dns_capture_rig.py), [`scripts/media/capture_preview.py`](../../scripts/media/capture_preview.py)). Labels, the START/GOAL tags, the dotted A* route and the drone's ring and trail are drawn afterwards.

> [!IMPORTANT]
> **In these media the drone is moved along the A\* reference route by the capture script.** It is a preview of each world, **not a navigation run** and not a result. Real flights (the A\* follower test tool and the PPO) come with the media step of the six-world build. The stop-and-turn clips are the exception: there the camera watches a walker and the drone is not in the shot.

**Three versions of every world** share one layout and the same 10 start/goal pairs: **empty** (`static`), **with people** (`dynamic`, the benchmark's crowd) and **rush hour** (`hard`).

**Worlds:** [Open Hall](#1--open-hall) · [Factory](#2--factory) · [Office](#3--office) · [Car Park](#4--car-park)

---

## 1 · Open Hall

**Benchmark scene:** T · **Size:** 16 × 12 m · **World files:** `worlds/BENCH3_T_{static,dynamic,hard}_s001.wbt`

- **Inside:** exhibition hall: round columns, wall panels, a box cart.
- **Moves:** 4 people → rush hour makes **9**: a walker from behind, one that stops and goes, one that turns on the spot, and a cart.

| The drone flies start → goal (2× speed) | Moving obstacles (real time) |
|---|---|
| <img src="../../assets/worlds_v3/1_open_hall/flight.gif" width="100%" alt="Open Hall: the drone, circled, moves from START to GOAL among walking people"> | <img src="../../assets/worlds_v3/1_open_hall/movers.gif" width="100%" alt="Open Hall: people and vehicles moving"> |

| 3D map | Top view: start/goal pair 0 and its A* route |
|---|---|
| <img src="../../assets/worlds_v3/1_open_hall/map3d.jpg" width="100%" alt="Open Hall 3D map with START and GOAL tags"> | <img src="../../assets/worlds_v3/1_open_hall/topdown.jpg" width="100%" alt="Open Hall top view with the planned route"> |

| Overview | The drone at the start |
|---|---|
| <img src="../../assets/worlds_v3/1_open_hall/overview.jpg" width="100%" alt="Open Hall overview"> | <img src="../../assets/worlds_v3/1_open_hall/closeup.jpg" width="100%" alt="Open Hall: close-up of the drone at the start"> |

| A new start and goal every episode (10 pairs per seed) | Chase view (2× speed) |
|---|---|
| <img src="../../assets/worlds_v3/1_open_hall/points.gif" width="100%" alt="Open Hall: the ten start/goal pairs of seed 1, one after another"> | <img src="../../assets/worlds_v3/1_open_hall/hero.gif" width="100%" alt="Open Hall: camera following the drone"> |

**A stop and a sudden turn, close up** (real time) — `ped_6` stops for 2.53 s, then `ped_7` turns 147&deg;:

<img src="../../assets/worlds_v3/1_open_hall/stopturn.gif" width="70%" alt="Open Hall: a walker stops, and a walker turns on the spot">

**Empty · with people · rush hour** (same camera, same moment):

<img src="../../assets/worlds_v3/1_open_hall/tiers.jpg" width="100%" alt="Open Hall in its three versions">

<sub>Provenance and file hashes: [`media.json`](../../assets/worlds_v3/1_open_hall/media.json)</sub>

---

## 2 · Factory

**Benchmark scene:** Factory · **Size:** 16 × 12 m · **World files:** `worlds/BENCH3_Factory_{static,dynamic,hard}_s001.wbt`

- **Inside:** storeroom: loaded racks, pallet and carton stacks, oil drums, columns.
- **Moves:** 3 people → rush hour makes **8**: a walker from behind, one that stops and goes, one that turns on the spot, and a loaded cart.

| The drone flies start → goal (2× speed) | Moving obstacles (real time) |
|---|---|
| <img src="../../assets/worlds_v3/2_factory/flight.gif" width="100%" alt="Factory: the drone, circled, moves from START to GOAL among walking people"> | <img src="../../assets/worlds_v3/2_factory/movers.gif" width="100%" alt="Factory: people and vehicles moving"> |

| 3D map | Top view: start/goal pair 0 and its A* route |
|---|---|
| <img src="../../assets/worlds_v3/2_factory/map3d.jpg" width="100%" alt="Factory 3D map with START and GOAL tags"> | <img src="../../assets/worlds_v3/2_factory/topdown.jpg" width="100%" alt="Factory top view with the planned route"> |

| Overview | The drone at the start |
|---|---|
| <img src="../../assets/worlds_v3/2_factory/overview.jpg" width="100%" alt="Factory overview"> | <img src="../../assets/worlds_v3/2_factory/closeup.jpg" width="100%" alt="Factory: close-up of the drone at the start"> |

| A new start and goal every episode (10 pairs per seed) | Chase view (2× speed) |
|---|---|
| <img src="../../assets/worlds_v3/2_factory/points.gif" width="100%" alt="Factory: the ten start/goal pairs of seed 1, one after another"> | <img src="../../assets/worlds_v3/2_factory/hero.gif" width="100%" alt="Factory: camera following the drone"> |

**A stop and a sudden turn, close up** (real time) — `ped_5` stops for 3.98 s, then `ped_6` turns 175&deg;:

<img src="../../assets/worlds_v3/2_factory/stopturn.gif" width="70%" alt="Factory: a walker stops, and a walker turns on the spot">

**Empty · with people · rush hour** (same camera, same moment):

<img src="../../assets/worlds_v3/2_factory/tiers.jpg" width="100%" alt="Factory in its three versions">

<sub>Provenance and file hashes: [`media.json`](../../assets/worlds_v3/2_factory/media.json)</sub>

---

## 3 · Office

**Benchmark scene:** Room · **Size:** 12 × 9 m · **World files:** `worlds/BENCH3_Room_{static,dynamic,hard}_s001.wbt`

- **Inside:** six rooms off a corridor: doors (some closed), fridges, cabinets, rugs.
- **Moves:** 2 people → rush hour makes **5**: a walker from behind and one that stops and *then* turns. No vehicle: the corridors are 2 m wide.

| The drone flies start → goal (2× speed) | Moving obstacles (real time) |
|---|---|
| <img src="../../assets/worlds_v3/3_office/flight.gif" width="100%" alt="Office: the drone, circled, moves from START to GOAL among walking people"> | <img src="../../assets/worlds_v3/3_office/movers.gif" width="100%" alt="Office: people and vehicles moving"> |

| 3D map | Top view: start/goal pair 0 and its A* route |
|---|---|
| <img src="../../assets/worlds_v3/3_office/map3d.jpg" width="100%" alt="Office 3D map with START and GOAL tags"> | <img src="../../assets/worlds_v3/3_office/topdown.jpg" width="100%" alt="Office top view with the planned route"> |

| Overview | The drone at the start |
|---|---|
| <img src="../../assets/worlds_v3/3_office/overview.jpg" width="100%" alt="Office overview"> | <img src="../../assets/worlds_v3/3_office/closeup.jpg" width="100%" alt="Office: close-up of the drone at the start"> |

| A new start and goal every episode (10 pairs per seed) | Chase view (2× speed) |
|---|---|
| <img src="../../assets/worlds_v3/3_office/points.gif" width="100%" alt="Office: the ten start/goal pairs of seed 1, one after another"> | <img src="../../assets/worlds_v3/3_office/hero.gif" width="100%" alt="Office: camera following the drone"> |

**A stop and a sudden turn, close up** (real time) — `ped_5` stops for 3.23 s, then leaves 174&deg; from the way it came:

<img src="../../assets/worlds_v3/3_office/stopturn.gif" width="70%" alt="Office: a walker stops, and a walker turns on the spot">

**Empty · with people · rush hour** (same camera, same moment):

<img src="../../assets/worlds_v3/3_office/tiers.jpg" width="100%" alt="Office in its three versions">

<sub>Provenance and file hashes: [`media.json`](../../assets/worlds_v3/3_office/media.json)</sub>

---

## 4 · Car Park

**Benchmark scene:** Park · **Size:** 18 × 20 m · **World files:** `worlds/BENCH3_Park_{static,dynamic,hard}_s001.wbt`

- **Inside:** covered van park: Mercedes Sprinter vans in bays, pillars, crates.
- **Moves:** 3 people → rush hour makes **8**: a walker from behind, one that stops and goes, one that turns on the spot, and a van that drives, stops and reverses.

| The drone flies start → goal (2× speed) | Moving obstacles (real time) |
|---|---|
| <img src="../../assets/worlds_v3/4_car_park/flight.gif" width="100%" alt="Car Park: the drone, circled, moves from START to GOAL among walking people"> | <img src="../../assets/worlds_v3/4_car_park/movers.gif" width="100%" alt="Car Park: people and vehicles moving"> |

| 3D map | Top view: start/goal pair 0 and its A* route |
|---|---|
| <img src="../../assets/worlds_v3/4_car_park/map3d.jpg" width="100%" alt="Car Park 3D map with START and GOAL tags"> | <img src="../../assets/worlds_v3/4_car_park/topdown.jpg" width="100%" alt="Car Park top view with the planned route"> |

| Overview | The drone at the start |
|---|---|
| <img src="../../assets/worlds_v3/4_car_park/overview.jpg" width="100%" alt="Car Park overview"> | <img src="../../assets/worlds_v3/4_car_park/closeup.jpg" width="100%" alt="Car Park: close-up of the drone at the start"> |

| A new start and goal every episode (10 pairs per seed) | Chase view (2× speed) |
|---|---|
| <img src="../../assets/worlds_v3/4_car_park/points.gif" width="100%" alt="Car Park: the ten start/goal pairs of seed 1, one after another"> | <img src="../../assets/worlds_v3/4_car_park/hero.gif" width="100%" alt="Car Park: camera following the drone"> |

**A stop and a sudden turn, close up** (real time) — `ped_5` stops for 2.09 s, then `ped_6` turns 164&deg;:

<img src="../../assets/worlds_v3/4_car_park/stopturn.gif" width="70%" alt="Car Park: a walker stops, and a walker turns on the spot">

**Empty · with people · rush hour** (same camera, same moment):

<img src="../../assets/worlds_v3/4_car_park/tiers.jpg" width="100%" alt="Car Park in its three versions">

<sub>Provenance and file hashes: [`media.json`](../../assets/worlds_v3/4_car_park/media.json)</sub>

---

## What the drone has to get past

Nine close-ups of the things in the four worlds. Same rig, same worlds, seed 1.
Each world's `media.json` lists the tiles it contributed, with their hashes.

| | | |
|---|---|---|
| <img src="../../assets/worlds_v3/obstacles/columns_and_panels.jpg" width="100%" alt="Round columns and a wall panel in the Open Hall"><br><sub>Columns and wall panels, Open Hall</sub> | <img src="../../assets/worlds_v3/obstacles/pushed_carts.jpg" width="100%" alt="A pushed cart in the Open Hall"><br><sub>A pushed cart, Open Hall</sub> | <img src="../../assets/worlds_v3/obstacles/racks.jpg" width="100%" alt="Racks loaded with boxes in the Factory"><br><sub>Racks with boxes, Factory</sub> |
| <img src="../../assets/worlds_v3/obstacles/stacks.jpg" width="100%" alt="Pallet and carton stacks in the Factory"><br><sub>Pallet and carton stacks, Factory</sub> | <img src="../../assets/worlds_v3/obstacles/people_walking.jpg" width="100%" alt="People walking in the Factory"><br><sub>People walking, Factory</sub> | <img src="../../assets/worlds_v3/obstacles/rooms_doors_furniture.jpg" width="100%" alt="Rooms, doors and furniture in the Office"><br><sub>Rooms, doors and furniture, Office</sub> |
| <img src="../../assets/worlds_v3/obstacles/parked_vans.jpg" width="100%" alt="Vans parked in their bays in the Car Park"><br><sub>Parked vans, Car Park</sub> | <img src="../../assets/worlds_v3/obstacles/pillars.jpg" width="100%" alt="Pillars in the Car Park"><br><sub>Pillars, Car Park</sub> | <img src="../../assets/worlds_v3/obstacles/van_driving.jpg" width="100%" alt="A van driving out of its bay in the Car Park"><br><sub>The van that drives, Car Park</sub> |

---

## Make these media again

With Webots R2025a, about 4 minutes per world. On Windows the script finds
Webots itself; on Linux set `WEBOTS_HOME` and it runs under `xvfb-run`:

```bash
python scripts/media/capture_preview.py                  # everything on this page
python scripts/media/capture_preview.py --worlds park    # one world
python scripts/media/capture_preview.py --skip-capture    # redraw from frames already taken
```

The script writes git-ignored capture copies `worlds/CAPTURE3_*.wbt` (the drone's controller switched off, the camera rig added), runs Webots offscreen, and writes the files above with their provenance. Nothing is grabbed from the Webots window: every frame comes from a `Camera` node through `saveImage`, which is the only path that renders on the machine these were made on.
