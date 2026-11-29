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


@test("the manifest records all ten pairs under schema v3.1")
def _():
    # Breaks: Spencer's runner and Ariana's planners, which read the episodes
    # from the manifest rather than re-running the generator.
    import benchworlds
    assert benchworlds.SCHEMA == "dns-bench-world-v3.1", benchworlds.SCHEMA
    for key, world in WORLDS.items():
        for tier in TIERS:
            body = json.loads(manifest_path(world, tier).read_text(encoding="utf8"))
            assert body["schema"] == "dns-bench-world-v3.1", key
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
        assert hard[:len(dynamic)] == dynamic and len(hard) == len(dynamic) + 2, key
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
        walkers = [a for a in world.agents_for("hard") if a.kind == "pedestrian"]
        assert len(args) == len(walkers), key
        for (trajectory, speed), agent in zip(args, walkers):
            # Parsed the way projects/humans/pedestrian/controllers/pedestrian.py does.
            points = [(float(p.split()[0]), float(p.split()[1])) for p in trajectory.split(",")]
            expected = [(x, -y) for x, y in agent.waypoints]
            assert len(points) == len(expected) >= 2, key
            assert max(math.dist(p, q) for p, q in zip(points, expected)) < 1e-4, (key, agent.id)
            assert abs(float(speed) - agent.speed) < 1e-4, (key, agent.id)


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
        vehicles = [a for a in world.agents_for("hard") if a.kind != "pedestrian"]
        if not vehicles:
            assert found is None, key
            continue
        payload = json.loads(found.group(1).encode().decode("unicode_escape"))
        assert len(payload["agents"]) == len(vehicles), key
        for entry, agent in zip(payload["agents"], vehicles):
            expected = [(x, -y) for x, y in agent.waypoints]
            assert max(math.dist(p, q) for p, q in zip(entry["waypoints"], expected)) < 1e-4
            assert abs(entry["yaw"] + agent.yaw) < 1e-5 and abs(entry["speed"] - agent.speed) < 1e-4
            assert entry["offset"] == (wbt.VAN_BODY_OFFSET if agent.kind == "van" else 0.0)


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


if __name__ == "__main__":
    print(f"\n{len(PASSED)} passed, {len(FAILED)} failed, {len(SKIPPED)} skipped")
    sys.exit(1 if FAILED else 0)
