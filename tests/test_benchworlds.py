"""Tests for the v3 benchmark worlds (``benchworlds/``). No Webots needed.

Plain asserts, no pytest dependency, same style as ``tests/test_generator.py``.
Run::

    python tests/test_benchworlds.py

Every test says what would break if it failed. The geometric checks use
``dns.scenario.PlacedObstacle`` -- the geometry the v2 results were scored
with -- rather than the generator's own helpers, so the generator is not
grading itself.
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import re
import subprocess
import sys
import types
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import assets, build, model, wbt                 # noqa: E402
from benchworlds.census import census                             # noqa: E402
from benchworlds.designs import DESIGNS, TIERS                    # noqa: E402
from dns.scenario import Scenario                                 # noqa: E402

PASSED: list[str] = []
FAILED: list[tuple[str, str]] = []
SKIPPED: list[str] = []


def test(name):
    def wrap(function):
        try:
            outcome = function()
        except AssertionError as error:
            FAILED.append((name, str(error)))
            print(f"FAIL  {name}\n        {error}")
        except Exception as error:                               # noqa: BLE001
            FAILED.append((name, f"{type(error).__name__}: {error}"))
            print(f"ERROR {name}\n        {type(error).__name__}: {error}")
        else:
            if outcome == "skip":
                SKIPPED.append(name)
                print(f"skip  {name}")
            else:
                PASSED.append(name)
                print(f"pass  {name}")
        return function
    return wrap


print("generating seed 1 of every world ...")
WORLDS = {key: build.generate(key, 1) for key in DESIGNS}
FACTS = {key: build.audit(world) for key, world in WORLDS.items()}
PAPER_PEDESTRIANS = {"factory": 3, "room": 2, "t": 4, "park": 3}   # TVT 2026, p. 8
#: The fixed hard-tier count per world (R8). The Office carries one combined
#: stop_and_turn walker and no optional slot (D-30).
HARD_COUNTS = {"t": 9, "factory": 8, "room": 5, "park": 8}


def load_director():
    """Import the scene-director controller as a module, by path."""
    path = (PROJECT_ROOT / "controllers" / "dns_scene_director"
            / "dns_scene_director.py")
    stub = types.ModuleType("controller")
    stub.Supervisor = object
    sys.modules.setdefault("controller", stub)
    spec = importlib.util.spec_from_file_location("dns_scene_director_under_test", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def wbt_path(world, tier) -> Path:
    return PROJECT_ROOT / "worlds" / f"{build.stem(world, tier)}.wbt"


def manifest_path(world, tier) -> Path:
    return PROJECT_ROOT / "config" / "benchmark_v3" / f"{build.stem(world, tier)}.json"


def agent_outline(agent, t):
    """Points on an agent's outline at time t (a ring for a pedestrian)."""
    centre = agent.position(t)
    if agent.shape == "cylinder":
        ring = np.array([[math.cos(a), math.sin(a)] for a in np.linspace(0, 2 * math.pi, 24,
                                                                         endpoint=False)])
        return centre + agent.radius * ring
    return centre + build.box_outline(agent.size_xy, agent.yaw)


# ---------------------------------------------------------------------------
@test("asset table: every PROTO is a webots:// path named after itself")
def _():
    # Breaks: a world that names a PROTO Webots cannot find, so it fails to load.
    for name, info in assets.PROTOS.items():
        assert info.url.startswith("webots://projects/"), info.url
        assert info.url.endswith(f"/{name}.proto"), (name, info.url)
        assert info.fields, name


@test("asset table matches the Webots R2025a source")
def _():
    # Breaks: a field name Webots does not declare, so the world loads with errors.
    # An installed Webots carries no PROTO files, so the tag checkout made by
    # scripts/fetch_webots_protos.py is the default source here (D-3).
    root = os.environ.get("WEBOTS_SRC") or assets.tag_source_dir()
    if not Path(root).is_dir():
        return "skip"
    problems = assets.verify_against_source(root)
    assert not problems, problems


@test("every world names its PROTOs by absolute R2025a URL, not webots:// (D-1)")
def _():
    # Breaks: the exact failure that made the first 12 worlds load without walls
    # or floor. An installed Webots has no PROTO files, so webots:// resolves to
    # nothing and Webots drops the node *without logging anything*.
    assert assets.DEFAULT_URL_FORM == "raw", assets.DEFAULT_URL_FORM
    for key, world in WORLDS.items():
        for tier in TIERS:
            urls = census(wbt_path(world, tier)).externprotos
            assert urls, (key, tier)
            for url in urls:
                if url.startswith(".."):
                    continue                      # the project's own airframe
                assert url.startswith(assets.RAW_BASE), (key, tier, url)
                name = url.rsplit("/", 1)[-1].removesuffix(".proto")
                assert name in assets.PROTOS, (key, tier, url)
                assert assets.PROTOS[name].url.removeprefix("webots://") == \
                    url.removeprefix(assets.RAW_BASE), (key, tier, url)


@test("both URL forms are expressible, and only the raw form is absolute")
def _():
    # Breaks: the webots:// escape hatch for a full source checkout, which the
    # ground rule "reference PROTOs, never copy them" is written against.
    path = assets.PROTOS["Wall"].url
    assert assets.resolve_url(path, "webots") == path
    raw = assets.resolve_url(path, "raw")
    assert raw == assets.RAW_BASE + path.removeprefix("webots://")
    assert raw.startswith("https://raw.githubusercontent.com/cyberbotics/webots/R2025a/")
    # A URL that is already absolute is never rewritten twice.
    assert assets.resolve_url(raw, "raw") == raw
    try:
        assets.resolve_url(path, "nonsense")
    except ValueError:
        pass
    else:
        raise AssertionError("an unknown url form must be rejected")


@test("the node census reads back exactly what the writer wrote")
def _():
    # Breaks: W1's node counting (D-4), which is the only thing that catches a
    # silently dropped PROTO. If the census miscounts, W1 passes while a world
    # is missing its walls.
    for key, world in WORLDS.items():
        for tier in TIERS:
            text = wbt_path(world, tier).read_text(encoding="utf8")
            counted = census(text)
            # Count the root nodes independently: a line at column 0 opening a node.
            expected = len(re.findall(r"^(?:DEF\s+\S+\s+)?[A-Z]\w*\s*\{", text, re.M))
            assert counted.total == expected, (key, tier, counted.total, expected)
            assert "DNS_DRONE" in counted.defs, (key, tier, counted.defs)
            # Every agent is reachable by DEF, so W1/W2 can find it in Webots.
            manifest = json.loads(manifest_path(world, tier).read_text(encoding="utf8"))
            for agent in manifest["agents"]:
                assert f"AGENT_{agent['id'].upper()}" in counted.defs, (key, tier, agent["id"])
            assert "floor" in counted.names, (key, tier)


@test("every seed carries ten start/goal pairs, and pair 0 is the original one")
def _():
    # Breaks: the dynamic-points promise. A fixed goal is the benchmark's main
    # limitation (its goal is always (10, 0)), so this is the headline claim.
    for key, world in WORLDS.items():
        assert len(world.episodes) == build.PAIRS_PER_SEED, (key, len(world.episodes))
        ids = [e.id for e in world.episodes]
        assert ids == list(range(build.PAIRS_PER_SEED)), (key, ids)
        first = world.episodes[0]
        assert np.allclose(first.start, world.start), key
        assert np.allclose(first.goal, world.goal), key


@test("every pair is clear, in range, A*-feasible and in the right zones")
def _():
    # Breaks: an episode the drone cannot fly, or one that starts on top of a
    # body, or -- in the Office -- one that starts and ends in the same room.
    for key, world in WORLDS.items():
        design, space = world.design, world.space
        walk = build.Space(design, world.colliders + world.blockers)
        for episode in world.episodes:
            tag = (key, episode.id)
            for point in (episode.start, episode.goal):
                assert float(walk.clearance(point)[0]) >= \
                    build.START_GOAL_CLEARANCE_M - 1e-9, (tag, "too close to a body")
                assert design.inside(point, 0.0), (tag, "outside the arena")
            distance = math.dist(episode.start, episode.goal)
            assert design.min_start_goal_m - 1e-9 <= distance <= design.max_start_goal_m + 1e-9, \
                (tag, distance)
            assert design.zones_ok(episode.start, episode.goal), (tag, episode.zones)
            route = space.route(episode.start, episode.goal, build.PLAN_RADIUS_M)
            assert route is not None, (tag, "no A* route for the 0.22 m disc")
            assert build.path_length(route) <= build.MAX_ROUTE_M + 1e-6, (tag, "route too long")
            # D-14: the published reference route fits the 30 s episode.
            length = build.path_length(episode.route)
            assert length <= build.MAX_ROUTE_M + 1e-6, (tag, "reference route too long")
            assert length / build.EPISODE_SECONDS <= 1.2, (tag, "needs more than 1.2 m/s")
            # D-15: measured from the centreline, re-derived here rather than
            # trusting the number the generator stored.
            assert world.fine is not None, tag
            measured = world.fine.route_clearance(episode.route)
            assert measured >= build.ROUTE_CLEARANCE_M - 1e-6,                 (tag, "route clearance", round(measured, 3))


@test("no mover ever blocks any pair's start or goal, over the whole window")
def _():
    # Breaks: the guarantee that every one of the ten pairs stays flyable in
    # the dynamic and hard tiers, not just the pair the movers were drawn for.
    for key, world in WORLDS.items():
        times = model.check_times()
        for agent in world.agents:
            track = build.positions(agent, times)
            for episode in world.episodes:
                start_gap = build.surface_gap_series(agent, track, episode.start).min()
                goal_gap = build.surface_gap_series(agent, track, episode.goal).min()
                assert start_gap >= build.START_AGENT_GAP_M - 1e-6, \
                    (key, episode.id, agent.id, "start", round(float(start_gap), 4))
                assert goal_gap >= build.GOAL_AGENT_GAP_M - 1e-6, \
                    (key, episode.id, agent.id, "goal", round(float(goal_gap), 4))


@test("pairs are spread over the map, not clustered on one spot")
def _():
    # Breaks: ten "different" episodes that are really the same journey, which
    # would make the dynamic-points claim hollow.
    for key, world in WORLDS.items():
        starts = [e.start for e in world.episodes]
        goals = [e.goal for e in world.episodes]
        for points, label in ((starts, "starts"), (goals, "goals")):
            closest = min(math.dist(a, b) for i, a in enumerate(points)
                          for b in points[i + 1:])
            assert closest >= 0.6 - 1e-9, (key, label, round(closest, 3))


@test("the manifest records all ten pairs under schema v3.2")
def _():
    # Breaks: Spencer's runner and Ariana's planners, which read the episodes
    # from the manifest rather than re-running the generator.
    import benchworlds
    assert benchworlds.SCHEMA == "dns-bench-world-v3.2", benchworlds.SCHEMA
    for key, world in WORLDS.items():
        for tier in TIERS:
            body = json.loads(manifest_path(world, tier).read_text(encoding="utf8"))
            assert body["schema"] == "dns-bench-world-v3.2", key
            assert body["pairs_per_seed"] == build.PAIRS_PER_SEED, key
            episodes = body["episodes"]
            assert len(episodes) == build.PAIRS_PER_SEED, (key, tier)
            assert episodes[0]["start_xy"] == body["start_xy"], (key, tier)
            assert episodes[0]["goal_xy"] == body["goal_xy"], (key, tier)
            for episode in episodes:
                assert episode["route_waypoints"], (key, tier, episode["id"])
                assert episode["astar_length_m"] <= build.MAX_ROUTE_M + 1e-6, \
                    (key, tier, episode["id"])


@test("the pads carry DEF names so the runner can move them per pair")
def _():
    # Breaks: running pairs 1-9 in Webots, where the pads have to follow the
    # episode instead of staying at pair 0.
    for key, world in WORLDS.items():
        for tier in TIERS:
            defs = census(wbt_path(world, tier)).defs
            assert "START_PAD" in defs, (key, tier)
            assert "GOAL_PAD" in defs, (key, tier)


@test("the frozen seed lists are the agreed splits, and the hash matches")
def _():
    # Breaks: the held-out guarantee. If a test seed leaks into training, every
    # generalisation number in the paper is wrong.
    body = json.loads((PROJECT_ROOT / "config" / "benchmark_v3"
                       / "seeds.json").read_text(encoding="utf8"))
    assert body["sha256"] == build.seed_lists()["sha256"], \
        "seeds.json is stale: run python -m benchworlds --write-seeds"
    assert body["pairs_per_seed"] == build.PAIRS_PER_SEED
    for key in DESIGNS:
        splits = body["worlds"][key]
        assert splits["train"] == list(range(1000, 2000)), key
        assert splits["validation"] == list(range(2000, 2050)), key
        assert splits["test"] == list(range(3000, 3030)), key
        assert not set(splits["test"]) & set(splits["train"]), key
        assert not set(splits["validation"]) & set(splits["train"]), key
        assert build.seeds(key, "test") == splits["test"], key
    # 30 test seeds x 10 pairs = the benchmark's 300 episodes per world and tier.
    assert len(body["worlds"]["t"]["test"]) * body["pairs_per_seed"] == 300


@test("git tracks only the s001 showcase worlds")
def _():
    # Breaks: the repository size. 1080 train seeds x 6 worlds x 3 tiers is
    # about 100 000 generated files.
    out = subprocess.run(["git", "check-ignore", "-v",
                          "worlds/BENCH3_Factory_hard_s017.wbt",
                          "config/benchmark_v3/BENCH3_Factory_hard_s017.json"],
                         cwd=PROJECT_ROOT, capture_output=True, text=True)
    assert out.returncode == 0, "non-s001 worlds are not ignored"
    assert out.stdout.count("\n") >= 2, out.stdout
    kept = subprocess.run(["git", "check-ignore",
                           "worlds/BENCH3_Factory_hard_s001.wbt",
                           "config/benchmark_v3/BENCH3_Factory_hard_s001.json",
                           "config/benchmark_v3/seeds.json"],
                          cwd=PROJECT_ROOT, capture_output=True, text=True)
    assert kept.returncode == 1, f"s001 or seeds.json is ignored: {kept.stdout}"


@test("the shuttle profile is continuous and respects its speed and acceleration")
def _():
    # Breaks: D-17. A vehicle that jumps, overspeeds or never returns would
    # make the hard tier unfair and the manifest's path model a lie.
    a, b = (1.0, -2.0), (13.0, -2.0)
    v_max, a_max, dwell, phase = 2.5, 1.0, 3.0, 0.0
    span = math.dist(a, b)
    period = model.shuttle_period(span, v_max, a_max, dwell)
    dt = 0.01
    times = np.arange(0.0, 2.0 * period, dt)
    track = np.array([model.shuttle_position(a, b, v_max, a_max, dwell, phase, t)
                      for t in times])
    steps = np.linalg.norm(np.diff(track, axis=0), axis=1)
    speed = steps / dt
    assert speed.max() <= v_max + 1e-6, speed.max()
    # Sustained acceleration over a 0.1 s window. A per-sample difference
    # spikes at the two corners of the trapezoid, where the profile is
    # non-differentiable by construction, so it measures the corner rather
    # than the acceleration the vehicle actually holds.
    window = max(1, int(round(0.1 / dt)))
    held = np.abs(speed[window:] - speed[:-window]) / (window * dt)
    assert held.max() <= a_max + 0.05, held.max()
    # Continuity: no teleport anywhere, including across the dwell.
    assert steps.max() <= v_max * dt + 1e-6, steps.max()
    # It ends where it started, and reaches both ends.
    assert math.dist(track[0], a) < 1e-9
    for t in (0.0, period, 2.0 * period):
        assert math.dist(model.shuttle_position(a, b, v_max, a_max, dwell, phase, t),
                         a) < 1e-6, t
    reach = max(math.dist(p, a) for p in track)
    assert abs(reach - span) < 1e-3, reach
    # Symmetry: the return leg mirrors the outbound one. The cycle runs
    # leg, dwell, leg, dwell, so the mirror of an outbound time t is
    # 2*leg + dwell - t -- period - t lands one dwell later.
    leg = period / 2.0 - dwell
    for u in (0.1, 0.3, 0.45, 0.9):
        t_out = u * leg
        t_back = 2.0 * leg + dwell - t_out
        out = model.shuttle_position(a, b, v_max, a_max, dwell, phase, t_out)
        back = model.shuttle_position(a, b, v_max, a_max, dwell, phase, t_back)
        assert abs(math.dist(out, a) - math.dist(back, a)) < 1e-6, (u, out, back)


@test("rounded corners keep the loop closed, smooth and inside the original")
def _():
    # Breaks: D-17's requirement that people and carts stop pivoting on the
    # spot. A corner cut too deep would also move the path into a wall.
    square = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)]
    rounded = model.round_corners(square, 0.5)
    assert len(rounded) > len(square)
    legs = [math.dist(p, q) for p, q in zip(rounded, rounded[1:] + rounded[:1])]
    assert max(legs) <= 4.0 + 1e-6
    # Every arc point stays within the original polygon's bounding box.
    xs = [p[0] for p in rounded]
    ys = [p[1] for p in rounded]
    assert min(xs) >= -1e-9 and max(xs) <= 4.0 + 1e-9
    assert min(ys) >= -1e-9 and max(ys) <= 3.0 + 1e-9
    # Turning is gradual: no interior angle flips by more than 90 degrees.
    for i in range(len(rounded)):
        p = np.asarray(rounded[i - 1]); q = np.asarray(rounded[i])
        r = np.asarray(rounded[(i + 1) % len(rounded)])
        into, away = q - p, r - q
        if min(np.linalg.norm(into), np.linalg.norm(away)) < 1e-9:
            continue
        into = into / np.linalg.norm(into)
        away = away / np.linalg.norm(away)
        assert float(np.dot(into, away)) > -0.01, i


@test("the scene director reproduces the model's shuttle to 1e-6 m")
def _():
    # Breaks: the simulator and the manifest disagreeing about where a vehicle
    # is. The director is a separate file with its own copy of the maths, so
    # this is the test that keeps them one implementation in practice.
    director = load_director()
    for key, world in WORLDS.items():
        for agent in world.agents:
            if agent.motion != "shuttle":
                continue
            entry = wbt.director_motion(agent)
            for t in np.linspace(0.0, 90.0, 200):
                want = agent.position(float(t))                 # DNS frame
                got = director.shuttle_position(
                    entry["a_xy"], entry["b_xy"], entry["v_max_mps"],
                    entry["a_max_mps2"], entry["dwell_s"], entry["phase_s"], float(t))
                # The director works in Webots coordinates: y is negated.
                assert abs(got[0] - want[0]) < 1e-6, (key, agent.id, t)
                assert abs(-got[1] - want[1]) < 1e-6, (key, agent.id, t)


@test("every collider is at least 0.10 m across at the scan plane (D-16)")
def _():
    # Breaks: the thin-object rule. A 0.05 m pole subtends less than one beam
    # at 5 m, so the drone can hit what it was never shown.
    for key, world in WORLDS.items():
        for c in world.colliders:
            narrowest = (2.0 * c.radius if c.shape == "cylinder" else min(c.size_xy))
            assert narrowest >= build.MIN_COLLIDER_WIDTH_M - 1e-9, \
                (key, c.id, round(narrowest, 3))


@test("the Car Park is 18 x 20 m with a 6 m driving aisle")
def _():
    # Breaks: the geometry the UK 90-degree-bay guidance gives for vans.
    park = DESIGNS["park"]
    assert park.size == (18.0, 20.0), park.size
    assert abs(2.0 * park.LANE - 6.0) < 1e-9, park.LANE
    assert park.BAY_W == 3.0 and park.BAY_D == 7.0


@test("v3 worlds ask for the detailed drone; Phase 1 worlds never mention it")
def _():
    # Breaks: the promise that the drone's new look is opt-in. The field's
    # default is FALSE so every frozen Phase 1 world keeps the visual it was
    # measured with; only the v3 worlds turn it on (D-13).
    assert "detailedVisual" in assets.LOCAL_PROTOS["DnsQuadcopter"].fields
    for key, world in WORLDS.items():
        for tier in TIERS:
            text = wbt_path(world, tier).read_text(encoding="utf8")
            assert "detailedVisual TRUE" in text, (key, tier)
    frozen = sorted((PROJECT_ROOT / "worlds").glob("DNS_*.wbt"))
    frozen += [PROJECT_ROOT / "worlds" / "dns_arena.wbt"]
    for path in frozen:
        if path.is_file():
            assert "detailedVisual" not in path.read_text(encoding="utf8"), path.name
    # The generator can still write the plain drone, which is what W8 compares.
    plain = wbt.world_text(WORLDS["t"], "static",
                           json.loads(manifest_path(WORLDS["t"], "static")
                                      .read_text(encoding="utf8")),
                           detailed_visual=False)
    assert "detailedVisual FALSE" in plain


@test("band rule thresholds agree with the v2 scenario and the airframe")
def _():
    # Breaks: v3 worlds that the v2 validator would call unfair, or decor that
    # can touch a tilted drone.
    sc = Scenario.load(PROJECT_ROOT / "config" / "scenarios" / "L00_C.json")
    assert abs(sc.cruise_altitude_m - model.CRUISE_ALTITUDE_M) < 1e-12
    assert abs(sc.lidar_height_m - model.LIDAR_MOUNT_M) < 1e-12
    assert abs(sc.collision_radius_m - model.DRONE_RADIUS_M) < 1e-12
    assert abs(model.COLLIDER_MIN_TOP_M - (sc.cruise_altitude_m + sc.lidar_height_m
                                           + Scenario.ALTITUDE_MARGIN_M)) < 1e-12
    assert abs(model.MAX_TILT_RAD - Scenario.MAX_TILT_RAD) < 1e-12
    assert abs(model.LOWEST_AIRFRAME_M - 0.8899) < 5e-4, model.LOWEST_AIRFRAME_M
    assert model.DECOR_MAX_TOP_M <= model.LOWEST_AIRFRAME_M - model.ALTITUDE_MARGIN_M


@test("band rule rejects what a single-plane LiDAR cannot see")
def _():
    # Breaks: tables, sofas or car bonnets slipping into a world as decor.
    assert model.band_violation(0.74) is not None          # a desk or table
    assert model.band_violation(0.96) is not None          # a sedan's bonnet
    assert model.band_violation(0.45) is None              # coffee table
    assert model.band_violation(2.5, 2.0) is None          # a lintel over a door


@test("every world passes its own audit")
def _():
    # Breaks: overlapping bodies, an unreachable goal, decor in the drone's band.
    for key, facts in FACTS.items():
        assert not facts["problems"], (key, facts["problems"])
        assert facts["astar_length_m"] is not None, key


@test("colliders cross the scan plane and decor stays out of the drone's band")
def _():
    # Breaks: a body the drone can hit but the LiDAR never sees.
    for key, world in WORLDS.items():
        for c in world.colliders:
            assert c.top > model.SCAN_PLANE_M + model.ALTITUDE_MARGIN_M - 1e-9, (key, c.id, c.top)
        for d in world.decor:
            assert d.top <= model.DECOR_MAX_TOP_M or d.bottom >= model.OVERHEAD_MIN_BOTTOM_M, \
                (key, d.id, d.bottom, d.top)


@test("start and goal: clear, far enough apart, in the right zones")
def _():
    # Breaks: spawning inside clutter, trivially short tasks, or a Room task
    # that never leaves one room.
    for key, world in WORLDS.items():
        d = world.design
        for point in (world.start, world.goal):
            gaps = [c.placed().surface_distance(point[None, :])[0]
                    for c in world.colliders + world.blockers]
            assert min(gaps) >= build.START_GOAL_CLEARANCE_M - 1e-6, (key, point, min(gaps))
            assert d.inside(point, build.START_GOAL_CLEARANCE_M - 1e-6), (key, point)
        dist = math.dist(world.start, world.goal)
        assert d.min_start_goal_m <= dist <= d.max_start_goal_m, (key, dist)
        assert d.zones_ok(world.start, world.goal), key
        assert FACTS[key]["astar_length_m"] <= build.MAX_ROUTE_M + 1.0, key


@test("tiers are nested and carry the benchmark's pedestrian counts")
def _():
    # Breaks: a static/dynamic pair that differs in more than what moves, which
    # is the comparison the benchmark's Tables IV and V make.
    for key, world in WORLDS.items():
        static, dynamic, hard = (world.agents_for(t) for t in TIERS)
        assert static == [], key
        assert len(dynamic) == PAPER_PEDESTRIANS[key], (key, len(dynamic))
        assert all(a.kind == "pedestrian" for a in dynamic), key
        assert hard[:len(dynamic)] == dynamic, key
        # v3.1's two extras plus v3.2's fixed slots (R8, D-30).
        assert len(hard) == HARD_COUNTS[key], (key, len(hard))
        assert len(hard) == (len(dynamic) + len(world.design.extras)
                             + len(world.design.extras_v32)), key
        assert any(a.behaviour == "overtaking" for a in hard[len(dynamic):]), key
        speeds = [a.speed for a in dynamic]
        assert all(0.5 <= s <= 1.5 for s in speeds), (key, speeds)   # benchmark range, p. 8


@test("agents never touch static bodies, the start, the goal or each other")
def _():
    # Breaks: a pedestrian walking through a rack, a van parked on the goal,
    # or two walkers passing through each other during the episode.
    times = model.check_times()
    for key, world in WORLDS.items():
        statics = [c.placed() for c in world.colliders]
        clutter = [c.placed() for c in world.blockers]
        agents = world.agents_for("hard")
        for a in agents:
            for t in times[::3]:
                ring = agent_outline(a, t)
                floor = statics + (clutter if a.kind == "pedestrian" else [])
                worst = min(float(p.surface_distance(ring).min()) for p in floor)
                assert worst > 0.0, (key, a.id, t, worst)
                assert a.placed(t).surface_distance(world.start[None, :])[0] \
                    >= build.START_AGENT_GAP_M - 1e-6, (key, a.id, t, "start")
                assert a.placed(t).surface_distance(world.goal[None, :])[0] \
                    >= build.GOAL_AGENT_GAP_M - 1e-6, (key, a.id, t, "goal")
        for i, a in enumerate(agents):
            for b in agents[i + 1:]:
                for t in times[::2]:
                    gap = min(float(b.placed(t).surface_distance(agent_outline(a, t)).min()),
                              float(a.placed(t).surface_distance(agent_outline(b, t)).min()))
                    assert gap > 0.0, (key, a.id, b.id, t)


@test("the overtaking walker starts behind the drone")
def _():
    # Breaks: the 'from behind' test case the benchmark reports failing (p. 12)
    # silently turning into an ordinary crossing.
    for key, world in WORLDS.items():
        walker = next(a for a in world.agents if a.behaviour == "overtaking")
        ahead, _ = build.polyline_point(world.route, 1.0 / build.path_length(world.route))
        heading = np.asarray(ahead) - world.start
        heading /= np.linalg.norm(heading)
        assert (np.asarray(walker.waypoints[0]) - world.start) @ heading < 0.0, key
        assert walker.speed > 1.2, (key, walker.speed)


@test("same seed gives the same world; new seeds give new layouts and tasks")
def _():
    # Breaks: reproducibility (ADR-009), or the 'dynamic start/goal, variable
    # obstacles' promise.
    again = build.generate("factory", 1)
    one = build.manifest(again, "hard", build.audit(again))
    ref = build.manifest(WORLDS["factory"], "hard", FACTS["factory"])
    assert one["sha256"] == ref["sha256"]
    code = ("import sys; sys.path.insert(0, '.'); from benchworlds import build as b; "
            "w = b.generate('factory', 1); print(b.manifest(w, 'hard', b.audit(w))['sha256'])")
    other = subprocess.run([sys.executable, "-c", code], cwd=PROJECT_ROOT, capture_output=True,
                           text=True, timeout=600, check=True).stdout.strip()
    assert other == ref["sha256"], (other, ref["sha256"])
    for key in DESIGNS:
        worlds = [WORLDS[key]] + [build.generate(key, s) for s in (2, 3)]
        pairs = {(tuple(np.round(w.start, 2)), tuple(np.round(w.goal, 2))) for w in worlds}
        layouts = {json.dumps(sorted((c.id, tuple(np.round(c.xy, 2))) for c in w.colliders))
                   for w in worlds}
        assert len(pairs) == 3 and len(layouts) == 3, key


@test("committed preview files are exactly what the generator writes")
def _():
    # Breaks: a hand-edited world, or a stale file after the generator changed.
    for key, world in WORLDS.items():
        for tier in TIERS:
            m = build.manifest(world, tier, FACTS[key])
            committed = json.loads(manifest_path(world, tier).read_text(encoding="utf8"))
            assert committed == m, (key, tier, "manifest differs: run python -m benchworlds --all")
            text = wbt.world_text(world, tier, m)
            assert wbt_path(world, tier).read_text(encoding="utf8") == text, (key, tier)


def proto_names(text: str) -> set[str]:
    body = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    return set(re.findall(r"\b([A-Z][A-Za-z0-9]*)\s*\{", body))


@test(".wbt files are well formed and declare every PROTO they use")
def _():
    # Breaks: Webots refusing to parse the file, or a missing EXTERNPROTO.
    for key, world in WORLDS.items():
        for tier in TIERS:
            text = wbt_path(world, tier).read_text(encoding="utf8")
            assert text.startswith("#VRML_SIM R2025a utf8\n"), key
            body = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
            body = "\n".join(line for line in body.splitlines() if not line.startswith("#"))
            assert body.count("{") == body.count("}"), (key, tier, "braces")
            assert body.count("[") == body.count("]"), (key, tier, "brackets")
            declared = {Path(u).stem for u in re.findall(r'^EXTERNPROTO "([^"]+)"', text, re.M)}
            used = proto_names(text) - set(assets.BASE_NODES)
            assert used <= declared, (key, tier, sorted(used - declared))
            assert declared <= used, (key, tier, sorted(declared - used))
            defs = re.findall(r"\bDEF (\w+)", body)
            assert len(defs) == len(set(defs)), (key, tier, "duplicate DEF")
            for use in re.findall(r"\bUSE (\w+)", body):
                assert use in defs, (key, tier, use)
            assert not re.search(r"\b(nan|inf)\b", body, re.I), (key, tier)
            assert 'controller "<extern>"' in text and "DEF DNS_DRONE DnsQuadcopter" in text


@test("pedestrian paths are exactly what Webots' pedestrian controller will walk")
def _():
    # Breaks: the analytic model (metrics, ray-cast reference) disagreeing with
    # the bodies Webots actually moves.
    for key, world in WORLDS.items():
        text = wbt_path(world, "hard").read_text(encoding="utf8")
        args = re.findall(r'"--trajectory=([^"]+)"\s*"--speed=([^"]+)"', text)
        # A `schedule` walker is driven by controllers/dns_pedestrian instead,
        # and carries --schedule; it is checked just below.
        walkers = [a for a in world.agents_for("hard")
                   if a.kind == "pedestrian" and a.motion != "schedule"]
        assert len(args) == len(walkers), key
        for (trajectory, speed), agent in zip(args, walkers):
            # Parsed the way projects/humans/pedestrian/controllers/pedestrian.py does.
            points = [(float(p.split()[0]), float(p.split()[1])) for p in trajectory.split(",")]
            expected = [(x, -y) for x, y in agent.waypoints]
            assert len(points) == len(expected) >= 2, key
            assert max(math.dist(p, q) for p, q in zip(points, expected)) < 1e-4, (key, agent.id)
            assert abs(float(speed) - agent.speed) < 1e-4, (key, agent.id)


@test("the scene director carries every scheduled walker, with no controller")
def _():
    # Breaks: a schedule walker left on Webots' own pedestrian controller,
    # which takes one speed and no pauses, or on a controller name Webots
    # cannot resolve for a PROTO loaded from a raw URL, which leaves it
    # standing still (D-35). Either way it is not where the collision test and
    # the ray caster think it is.
    for key, world in WORLDS.items():
        text = wbt_path(world, "hard").read_text(encoding="utf8")
        scheduled = [a for a in world.agents_for("hard") if a.motion == "schedule"]
        assert text.count('controller ""') == len(scheduled), key
        assert "dns_pedestrian" not in text, key
        found = re.search(r'customData "((?:\\.|[^"\\])*)"', text)
        assert found is not None, key
        spec = json.loads(found.group(1).encode().decode("unicode_escape"))
        plans = [e["motion"] for e in spec["agents"]
                 if e["motion"].get("type") == "schedule"]
        assert len(plans) == len(scheduled), (key, len(plans), len(scheduled))
        for plan, agent in zip(plans, scheduled):
            expected = [(x, -y) for x, y in agent.waypoints]
            assert len(plan["waypoints"]) == len(expected), (key, agent.id)
            assert max(math.dist(p, q) for p, q in zip(plan["waypoints"], expected)) < 1e-4, \
                (key, agent.id)
            assert len(plan["speeds_mps"]) == len(agent.speeds), (key, agent.id)
            assert max(abs(a - b) for a, b in zip(plan["speeds_mps"], agent.speeds)) < 1e-6, \
                (key, agent.id)
            assert max(abs(a - b) for a, b in zip(plan["dwell_s"], agent.dwells)) < 1e-6, \
                (key, agent.id)
            assert abs(plan["phase_s"] - agent.phase) < 1e-6, (key, agent.id)


@test("the scene director moves vehicles on the manifest's paths")
def _():
    # Breaks: a cart or van in Webots that is not where the collision test thinks.
    stub = types.ModuleType("controller")
    stub.Supervisor = object
    sys.modules.setdefault("controller", stub)
    spec = importlib.util.spec_from_file_location(
        "dns_scene_director",
        PROJECT_ROOT / "controllers" / "dns_scene_director" / "dns_scene_director.py")
    director = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(director)
    rng = np.random.default_rng(0)
    for _ in range(200):
        pts = [tuple(p) for p in rng.uniform(-5, 5, (int(rng.integers(2, 6)), 2))]
        speed, t = float(rng.uniform(0.3, 2.0)), float(rng.uniform(0, 120))
        assert director.loop_position(pts, speed, t) == model.loop_position(pts, speed, t)
    for key, world in WORLDS.items():
        text = wbt_path(world, "hard").read_text(encoding="utf8")
        found = re.search(r'customData "((?:\\.|[^"\\])*)"', text)
        # The director also carries the scheduled walkers now (D-35); those are
        # checked by the test above. Here only the vehicles are compared, and
        # they keep their place at the head of the list.
        vehicles = [a for a in world.agents_for("hard")
                    if a.kind != "pedestrian" and a.motion != "schedule"]
        driven = [a for a in world.agents_for("hard")
                  if a.kind != "pedestrian" or a.motion == "schedule"]
        if not driven:
            assert found is None, key
            continue
        payload = json.loads(found.group(1).encode().decode("unicode_escape"))
        assert len(payload["agents"]) == len(driven), key
        for entry, agent in zip(payload["agents"], vehicles):
            expected = [(x, -y) for x, y in agent.waypoints]
            assert max(math.dist(p, q) for p, q in zip(entry["waypoints"], expected)) < 1e-4
            assert abs(entry["yaw"] + agent.yaw) < 1e-5 and abs(entry["speed"] - agent.speed) < 1e-4
            # The offset the director applies must be the one the model records,
            # not a constant: only a body drawn from a Webots vehicle PROTO is
            # off-centre, and the moving van is now one of our own Solids.
            assert entry["offset"] == agent.origin_offset, (key, agent.id)
            # Only a body drawn from a Webots vehicle PROTO is off-centre.
            if agent.kind in ("bus", "cage", "scooter", "cart"):
                assert agent.origin_offset == 0.0, (key, agent.id)
            if agent.kind == "van":
                assert agent.origin_offset == wbt.VAN_BODY_OFFSET, (key, agent.id)


@test("vectorised clearance equals dns.scenario's per-obstacle geometry")
def _():
    # Breaks: the generator's feasibility checks drifting from the geometry the
    # results are scored with.
    for key, world in WORLDS.items():
        pts = np.random.default_rng(1).uniform(world.design.low, world.design.high, (3000, 2))
        d = world.design
        ref = np.minimum.reduce([pts[:, 0] - d.low[0], d.high[0] - pts[:, 0],
                                 pts[:, 1] - d.low[1], d.high[1] - pts[:, 1]])
        for c in world.colliders:
            ref = np.minimum(ref, c.placed().surface_distance(pts))
        assert float(np.abs(world.space.clearance(pts) - ref).max()) < 1e-12, key


# ---------------------------------------------------------------------------
# the schedule motion (C1, D-20)
# ---------------------------------------------------------------------------
#: A four-corner circuit with a slow segment, a fast segment and two pauses.
_SCHED_WPS = [(0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (1.0, 2.5)]
_SCHED_SPEEDS = [0.6, 1.4, 0.9, 1.25]
_SCHED_DWELL = [2.0, 0.0, 3.5, 0.0]


@test("a schedule with no pauses and one speed is exactly a constant-speed loop")
def _():
    # Breaks: the new motion drifting from loop_position, which would make every
    # existing walker's path depend on which code path drew it.
    speeds = [1.1] * len(_SCHED_WPS)
    zero = [0.0] * len(_SCHED_WPS)
    worst = max(math.dist(model.schedule_position(_SCHED_WPS, speeds, zero, 0.0, t),
                          model.loop_position(_SCHED_WPS, 1.1, t))
                for t in np.arange(0.0, 40.0, 0.01))
    assert worst <= 1e-9, worst


@test("a scheduled walker's position is continuous in time")
def _():
    # Breaks: a walker teleporting at a waypoint or at the end of a pause, which
    # the LiDAR would see as an obstacle appearing from nowhere.
    period = model.schedule_period(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL)
    step = 1e-4
    ceiling = max(_SCHED_SPEEDS) * step + 1e-9
    for k in range(int(2.0 * period / step)):
        t = k * step
        gap = math.dist(model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, t),
                        model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, t + step))
        assert gap <= ceiling, (t, gap)


@test("the schedule period is every segment plus every pause, and the motion repeats")
def _():
    # Breaks: period_s in the manifest disagreeing with the motion, so W2 would
    # compare the checker against the wrong phase of the cycle.
    period = model.schedule_period(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL)
    expected = sum(_SCHED_DWELL) + sum(
        math.dist(_SCHED_WPS[i], _SCHED_WPS[(i + 1) % len(_SCHED_WPS)]) / _SCHED_SPEEDS[i]
        for i in range(len(_SCHED_WPS)))
    assert abs(period - expected) <= 1e-12, (period, expected)
    worst = max(math.dist(model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, t),
                          model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, t + period))
                for t in np.arange(0.0, 20.0, 0.01))
    assert worst <= 1e-12, worst


@test("a pause holds the waypoint and the incoming heading, then turns")
def _():
    # Breaks: the sudden turn. If the heading changed during the pause, or the
    # walker crept, there would be no stop and no turn for the drone to meet.
    leave = math.dist(_SCHED_WPS[0], _SCHED_WPS[1]) / _SCHED_SPEEDS[0]
    arrive = leave + math.dist(_SCHED_WPS[1], _SCHED_WPS[2]) / _SCHED_SPEEDS[1]
    incoming = math.atan2(_SCHED_WPS[2][1] - _SCHED_WPS[1][1],
                          _SCHED_WPS[2][0] - _SCHED_WPS[1][0])
    outgoing = math.atan2(_SCHED_WPS[3][1] - _SCHED_WPS[2][1],
                          _SCHED_WPS[3][0] - _SCHED_WPS[2][0])
    for offset in (0.01, 1.0, 3.49):
        x, y, heading, paused = model.schedule_state(
            _SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, arrive + offset)
        assert paused, offset
        assert math.dist((x, y), _SCHED_WPS[2]) <= 1e-12, offset
        assert abs(heading - incoming) <= 1e-12, offset
    _x, _y, heading, paused = model.schedule_state(
        _SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, arrive + _SCHED_DWELL[2] + 1e-6)
    assert not paused
    assert abs(heading - outgoing) <= 1e-9, (heading, outgoing)
    # A zero pause is no pause: the walker must not stand at waypoint 1.
    assert not model.schedule_state(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL,
                                    0.0, leave + 1e-9)[3]


def load_pedestrian():
    """Import the scheduled-pedestrian controller as a module, by path."""
    path = (PROJECT_ROOT / "controllers" / "dns_pedestrian" / "dns_pedestrian.py")
    stub = types.ModuleType("controller")
    stub.Supervisor = object
    sys.modules.setdefault("controller", stub)
    spec = importlib.util.spec_from_file_location("dns_pedestrian_under_test", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@test("the pedestrian controller's schedule matches the model's to 1e-6 m")
def _():
    # Breaks: the walker in Webots standing somewhere other than where the
    # collision test, the ray caster and W2 all think it is. The controller
    # cannot import the generator, so the function is copied; this is what
    # keeps the two copies honest.
    walker = load_pedestrian()
    period = model.schedule_period(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL)
    assert abs(walker.schedule_period(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL)
               - period) <= 1e-12
    worst = 0.0
    worst_heading = 0.0
    for t in np.arange(0.0, 2.0 * period, 0.01):
        mx, my, mh, mp = model.schedule_state(_SCHED_WPS, _SCHED_SPEEDS,
                                              _SCHED_DWELL, 0.7, float(t))
        cx, cy, ch, cp = walker.schedule_state(_SCHED_WPS, _SCHED_SPEEDS,
                                               _SCHED_DWELL, 0.7, float(t))
        worst = max(worst, math.dist((mx, my), (cx, cy)))
        worst_heading = max(worst_heading, abs(mh - ch))
        assert mp == cp, t
    assert worst <= 1e-6, worst
    assert worst_heading <= 1e-9, worst_heading


@test("the controller's gait is driven by distance, so a pause stops the legs")
def _():
    # Breaks: a paused walker sliding or skating -- the gait advancing while the
    # body is still, or a slow segment walked with a fast stride.
    walker = load_pedestrian()
    args = (_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0)
    # distance never decreases, and matches the path length actually covered
    previous = -1.0
    for t in np.arange(0.0, 30.0, 0.05):
        here = walker.schedule_distance(*args, float(t))
        assert here >= previous - 1e-12, t
        previous = here
    # during the 3.5 s pause at waypoint 2 the distance is constant
    leave = math.dist(_SCHED_WPS[0], _SCHED_WPS[1]) / _SCHED_SPEEDS[0]
    arrive = leave + math.dist(_SCHED_WPS[1], _SCHED_WPS[2]) / _SCHED_SPEEDS[1]
    held = {round(walker.schedule_distance(*args, arrive + d), 9)
            for d in (0.05, 1.0, 2.0, 3.4)}
    assert len(held) == 1, held
    # and over one period it advances by exactly the perimeter
    perimeter = model.loop_lengths(_SCHED_WPS)[1]
    period = model.schedule_period(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL)
    grew = (walker.schedule_distance(*args, period + 1.3)
            - walker.schedule_distance(*args, 1.3))
    assert abs(grew - perimeter) <= 1e-9, (grew, perimeter)


@test("phase_s shifts a schedule in time and nothing else")
def _():
    # Breaks: two scheduled walkers seeded with different phases no longer being
    # the same walk, so a seed's movers could not be reasoned about one at a time.
    worst = max(math.dist(model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 1.7, t),
                          model.schedule_position(_SCHED_WPS, _SCHED_SPEEDS, _SCHED_DWELL, 0.0, t + 1.7))
                for t in np.arange(0.0, 20.0, 0.02))
    assert worst <= 1e-12, worst


# ---------------------------------------------------------------------------
# the v3.2 stream-4 mover pass (D-22), exercised with the switch forced on
# ---------------------------------------------------------------------------
#: Worlds built with the stream-4 pass on, cached: generating one costs
#: seconds to minutes, and five tests read the same ones.
V32_WORLDS: dict = {}   # keyed by (pass_on, key, seed)
#: All four worlds: the Car Park is the only one with an R7c patch and the
#: Office the only one with `stop_and_turn`, so leaving either out would leave
#: a rule untested. Affordable now that the tracks are vectorised (D-32).
V32_KEYS = ("t", "factory", "room", "park")


def _generate_with(key: str, seed: int, pass_on: bool):
    cache = V32_WORLDS.setdefault(pass_on, {})
    if (key, seed) not in cache:
        was = build.V32_MOVERS
        build.V32_MOVERS = pass_on
        try:
            cache[(key, seed)] = build.generate(key, seed)
        finally:
            build.V32_MOVERS = was
    return cache[(key, seed)]


def with_v32(key: str, seed: int = 1):
    """Generate ``key`` with the stream-4 pass on, whatever the default is."""
    return _generate_with(key, seed, True)


def without_v32(key: str, seed: int = 1):
    """Generate ``key`` with the stream-4 pass off: the v3.1 mover set.

    The pass is on by default since the spec became 3.2, so the identity test
    needs this to have anything to compare against.
    """
    return _generate_with(key, seed, False)


@test("a raw scan record keeps inf, the 12 sectors and the ray-cast truth")
def _():
    # Breaks: Step 7, and with it the only record that could name the beam
    # behind a spike. The archived lidar.npz files hold packed sectors only,
    # which is why the 0.0536 m reading cannot be traced; and the capture
    # client's inf -> 0.0 defect is exactly what writing a no-return as a
    # distance looks like.
    from tests.raw_scan import RESOLUTION, RawScanLog

    key = "t"
    world = WORLDS[key]
    manifest = json.loads(manifest_path(world, "hard").read_text(encoding="utf8"))
    log = RawScanLog(manifest, "test")
    # A scan with real returns, a no-return beam and a beam at exactly the
    # range limit, taken at pair 0's start.
    origin = tuple(manifest["start_xy"])
    image = list(build.np.full(RESOLUTION, 3.5))
    image[7] = float("inf")
    image[11] = 5.0
    log.add(image, 1.4, origin, yaw=0.0, tag="probe")
    frame = log.frames[0]
    assert frame["range_m"].dtype == np.float32
    assert not np.isfinite(frame["range_m"][7]), "inf was not kept"
    assert frame["no_return"][7] and frame["no_return"].sum() == 1
    assert frame["sector_range_m"].size == 12 and frame["sector_valid"].dtype == bool
    assert frame["truth_range_m"].size == 12 and frame["truth_valid"].dtype == bool
    assert (frame["sector_range_m"] >= 0.0).all()
    assert (frame["sector_range_m"] <= model.LIDAR_RANGE_M + 1e-9).all()
    assert abs(frame["t_s"] - 1.4) < 1e-12
    # The written file round-trips, and carries the manifest it was taken from.
    out = PROJECT_ROOT / "results" / "bench_v3" / "_raw_scan_probe.npz"
    try:
        info = log.write(out)
        assert info["frames"] == 1 and info["no_return_beams"] == 1
        with np.load(out, allow_pickle=False) as data:
            assert not np.isfinite(data["range_m"][0, 7])
            assert bool(data["no_return"][0, 7])
            assert str(data["manifest_sha256"]) == manifest["sha256"]
            assert int(data["resolution"]) == RESOLUTION
    finally:
        out.unlink(missing_ok=True)


@test("the vectorised mover track is bit-identical to Agent.position")
def _():
    # Breaks: everything downstream. positions() is what every gap, clearance
    # and coverage check reads, and model.py's scalar form is what the scene
    # director, the W2 checker and the controller all compute. They must not
    # merely agree to a tolerance -- the manifests are compared byte for byte.
    windows = (model.check_times(),
               np.arange(0.0, build.COVER_HORIZON_S + 1e-9, build.COVER_DT_S))
    for key in V32_KEYS:
        for agent in with_v32(key, 1).agents:
            for times in windows:
                fast = build.positions(agent, times)
                slow = np.array([agent.position(t) for t in times])
                assert np.array_equal(fast, slow), (key, agent.id, agent.motion)
    # Degenerate schedules the worlds do not happen to contain: a duplicate
    # waypoint makes a zero-length leg, and a zero speed makes a leg take no
    # time at all. Both divide by zero if the fast path is written carelessly.
    rng = np.random.default_rng(7)
    for trial in range(40):
        n = int(rng.integers(3, 6))
        wps = [(float(rng.uniform(-5, 5)), float(rng.uniform(-5, 5))) for _ in range(n)]
        if trial % 3 == 0:
            wps[1] = wps[0]
        speeds = [float(rng.uniform(0.5, 1.5)) for _ in range(n)]
        if trial % 4 == 0:
            speeds[int(rng.integers(n))] = 0.0
        dwells = [0.0] * n
        dwells[int(rng.integers(n))] = float(rng.uniform(0.0, 4.0))
        agent = model.Agent("probe", "pedestrian", "stop_and_go", wps,
                            max(speeds) or 1.0, radius=build.PEDESTRIAN_RADIUS_M,
                            motion="schedule", speeds=speeds, dwells=dwells,
                            phase=float(rng.uniform(0.0, 20.0)))
        for times in windows:
            fast = build.positions(agent, times)
            slow = np.array([agent.position(t) for t in times])
            assert np.array_equal(fast, slow), ("degenerate", trial)


@test("the v3.2 pass leaves every v3.1 mover, tier and pair bit-identical")
def _():
    # Breaks: C6. The whole point of drawing the new movers from their own
    # stream, after the pairs, is that nothing already committed moves. If this
    # fails, the v3.1 worlds are not reproducible from the v3.2 generator.
    for key in V32_KEYS:
        before, after = without_v32(key, 1), with_v32(key, 1)
        assert after.n_v31 == len(before.agents), key
        assert [a.id for a in after.v31_agents] == [a.id for a in before.agents], key
        for old, new in zip(before.agents, after.v31_agents):
            assert build.canonical(old.record()) == build.canonical(new.record()), \
                (key, old.id)
        for tier in ("static", "dynamic"):
            assert ([a.id for a in before.agents_for(tier)]
                    == [a.id for a in after.agents_for(tier)]), (key, tier)
            assert all(build.canonical(x.record()) == build.canonical(y.record())
                       for x, y in zip(before.agents_for(tier), after.agents_for(tier))), \
                (key, tier)
        assert len(before.episodes) == len(after.episodes) == 10, key
        for old, new in zip(before.episodes, after.episodes):
            assert np.allclose(old.start, new.start) and np.allclose(old.goal, new.goal), key
            assert len(old.route) == len(new.route) and np.allclose(old.route, new.route), key
        # and the static layout itself
        assert all(build.canonical(x.record()) == build.canonical(y.record())
                   for x, y in zip(before.colliders, after.colliders)), key


@test("every v3.2 walker obeys R1, R2 and R4")
def _():
    # Breaks: a walker whose speed leaves the benchmark's range, which pauses
    # too long or too often, or a sudden_turn with no sudden turn in it.
    lo, hi = build.WALK_SPEED_RANGE
    seen = set()
    for key in V32_KEYS:
        world = with_v32(key, 1)
        for agent in world.v32_agents:
            if agent.kind != "pedestrian":
                continue
            seen.add(agent.behaviour)
            # R1 covers every v3.2 walker. A stroller taking an optional slot
            # (D-29) is a plain constant-speed loop, so only its own speed
            # applies; the rest of R1/R2/R4 is about a schedule.
            assert lo - 1e-9 <= agent.speed <= hi + 1e-9, (key, agent.id, agent.speed)
            if agent.motion != "schedule":
                assert agent.behaviour == "wandering", (key, agent.id, agent.behaviour)
                continue
            assert len(agent.speeds) == len(agent.waypoints) == len(agent.dwells)
            assert all(lo - 1e-9 <= v <= hi + 1e-9 for v in agent.speeds), \
                (key, agent.id, agent.speeds)
            holds = [d for d in agent.dwells if d > 0.0]
            assert len(holds) <= build.MAX_PAUSES, (key, agent.id, holds)
            for d in holds:
                assert build.DWELL_RANGE[0] - 1e-9 <= d <= build.DWELL_RANGE[1] + 1e-9, \
                    (key, agent.id, d)
            # The anchors are readable back as runs of equal segment speed.
            runs = sum(1 for i, v in enumerate(agent.speeds)
                       if v != agent.speeds[i - 1])
            assert 3 <= runs <= 5, (key, agent.id, runs)
            low, high = build.TURN_RANGE_RAD
            if agent.behaviour in ("stop_and_go", "stop_and_turn"):
                assert holds, (key, agent.id)          # it must actually stop
            if agent.behaviour == "stop_and_turn":
                # D-30: exactly one pause, and that pause is also the turn.
                assert len(holds) == 1, (key, agent.id, holds)
                k = agent.dwells.index(holds[0])
                turn = build.turn_angle(agent.waypoints, k)
                assert low - 1e-9 <= turn <= high + 1e-9, (key, agent.id, turn)
            if agent.behaviour in ("sudden_turn", "stop_and_turn"):
                angles = [build.turn_angle(agent.waypoints, k)
                          for k in range(len(agent.waypoints))]
                assert any(low - 1e-9 <= a <= high + 1e-9 for a in angles), \
                    (key, agent.id, max(angles))
    assert {"stop_and_go", "sudden_turn", "stop_and_turn"} <= seen, seen


@test("every v3.2 pause stands beside a route, never on one")
def _():
    # Breaks: R3 and the D-25 band. A walker standing on a centreline is not a
    # hazard, it is a wall. R2 is timing only since D-31: where a walker may
    # pause is settled by this band, by R6 and by R7, each tested separately.
    for key in V32_KEYS:
        world = with_v32(key, 1)
        walk = build.Space(world.design, world.colliders + world.blockers)
        for agent in world.v32_agents:
            if agent.motion != "schedule":
                continue
            for k, hold in enumerate(agent.dwells):
                if hold <= 0.0:
                    continue
                here = agent.waypoints[k]
                assert float(walk.clearance(here)[0]) \
                    >= build.PEDESTRIAN_RADIUS_M, (key, agent.id, k)
                met = 0
                for e in world.episodes:
                    gap = build.distance_to_polyline(here, e.route)
                    assert gap >= build.WALK_ROUTE_GAP_M - 1e-6, (key, agent.id, gap)
                    if build.MEET_RANGE_M[0] <= gap <= build.MEET_RANGE_M[1]:
                        met += 1
                assert met >= build.MEET_MIN_PAIRS, (key, agent.id, met)


@test("the v3.2 movers leave free passage on every pair's route")
def _():
    # Breaks: R7. A new mover that parks across a route takes the episode away
    # from the drone entirely.
    for key in V32_KEYS:
        world = with_v32(key, 1)
        if not world.v32_agents:
            continue
        worst = build.worst_coverage(world.episodes, world.v32_agents)
        assert worst <= build.COVER_MAX_S, (key, worst)


@test("a v3.2 walker keeps R5 and R6 against everything already in the world")
def _():
    # Breaks: a new walker inside an old one, or standing on a start or goal.
    for key in V32_KEYS:
        world = with_v32(key, 1)
        new = [a for a in world.v32_agents if a.kind == "pedestrian"]
        if not new:
            continue
        times = build.check_times()
        tracks = {a.id: build.positions(a, times) for a in world.agents}
        for agent in new:
            for other in world.agents:
                if other.id == agent.id or other.kind != "pedestrian":
                    continue
                gap = float(np.linalg.norm(tracks[agent.id] - tracks[other.id],
                                           axis=1).min())
                assert gap >= build.WALKER_GAP_M - 1e-9, (key, agent.id, other.id, gap)
            closed = agent.waypoints + agent.waypoints[:1]
            for e in world.episodes:
                starts = np.asarray([e.start], float)
                goals = np.asarray([e.goal], float)
                assert float(build.polyline_distances(starts, closed).min()) \
                    >= build.START_AGENT_GAP_M + agent.radius - 1e-6, (key, agent.id)
                assert float(build.polyline_distances(goals, closed).min()) \
                    >= build.GOAL_AGENT_GAP_M + agent.radius - 1e-6, (key, agent.id)


if __name__ == "__main__":
    print(f"\n{len(PASSED)} passed, {len(FAILED)} failed, {len(SKIPPED)} skipped")
    sys.exit(1 if FAILED else 0)
