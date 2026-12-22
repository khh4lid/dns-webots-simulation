"""Run one navigation method over one v3.2 world, inside Webots.

Started by ``scripts/run_harness_v3.py`` through ``scripts/with_webots.py``;
it is not run by hand. One session covers every start/goal pair asked for, and
writes one evaluation record per episode.

The controllers are the Phase 1 ones, called unmodified: Spencer's checkpoints
through ``ppo.PPO.load(...).predict``, his ``gap_rule`` and ``goal_direct``
from ``evaluate.py``. ``astar`` is this repository's own A* follower, a test
tool rather than a navigation method, and every record it writes says so.

Two scenarios are built from the manifest, for two different jobs:

* ``benchworlds.validate.scenario_for`` is the **flight interface** handed to
  ``WebotsBackend``: the airframe, its autopilot and the LiDAR, with no
  geometry, because the backend looks obstacles up as v2 ``DNS_OBSTACLE_*``
  nodes which a v3 world does not have;
* ``dns.scenario.from_manifest`` is the **world model** used for clearance,
  collisions and the collision partner. Its movers read the manifest's own
  motion through ``benchworlds.validate.mover_xy``, so there is one definition
  of where everything is at time ``t``.
"""
from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import validate as V                              # noqa: E402
from dns import scenario as S                                      # noqa: E402

RECORD_SCHEMA = "dns-eval-record-v1"
#: A contact is judged against the real bodies, movers included, exactly as the
#: A* follower judges it: the drone's own radius against the nearest surface.
DRONE_RADIUS_M = 0.18
NEAR_MISS_M = 0.35


def sha256_file(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_controller(name: str):
    """One controller, with the fingerprint of the file it came from."""
    if name == "astar":
        from tests import client_follow_v3                          # noqa: PLC0415
        return {"policy": None, "kind": "environment test tool",
                "source": "tests/client_follow_v3.py",
                "sha256": sha256_file(PROJECT_ROOT / "tests" / "client_follow_v3.py"),
                "note": "the A* follower is a test tool, not a navigation method",
                "module": client_follow_v3}
    from dns.spencer_link import find_ppo_dir                       # noqa: PLC0415
    ppo_dir = find_ppo_dir()
    if name.startswith("ppo_seed"):
        from ppo import PPO                                         # noqa: PLC0415
        path = ppo_dir / "evidence" / f"seed{name.removeprefix('ppo_seed')}" / "model.npz"
        if not path.is_file():
            raise SystemExit(f"missing checkpoint {path}")
        return {"policy": PPO.load(path).predict, "kind": "ppo_checkpoint",
                "source": str(path), "sha256": sha256_file(path),
                "note": "tanh(actor(obs)); no sampling, no RNG"}
    from evaluate import gap_rule, goal_direct                      # noqa: PLC0415
    policy = {"reactive": gap_rule, "direct": goal_direct}.get(name)
    if policy is None:
        raise SystemExit(f"unknown controller {name!r}")
    return {"policy": policy, "kind": "untuned_reference",
            "source": f"evaluate.{policy.__name__}",
            "sha256": sha256_file(ppo_dir / "evaluate.py"),
            "note": "deterministic function of the observation"}


def with_processing(frame, processor, collision: bool):
    """``frame`` with its twelve sectors passed through the sensor processing."""
    ranges, valid, _rejected = processor(frame.ranges, frame.valid, collision)
    return dataclasses.replace(frame, ranges=ranges, valid=valid)


def bodies_at(world: S.Scenario, t: float):
    """Every static and moving body's footprint at time ``t``."""
    return world.placed_at(t)


def partner_of(world: S.Scenario, index: int) -> dict:
    """What was hit: its id, what kind of thing it is, and its behaviour."""
    obstacle = world.obstacles[index]
    agent = obstacle.agent
    return {"id": obstacle.id,
            "kind": obstacle.label,
            "behaviour": (agent or {}).get("behaviour"),
            "moving": agent is not None}


def run_episode(backend, world: S.Scenario, manifest: dict, controller: dict,
                processor, pair: int) -> dict:
    """One episode. Returns the evaluation record's measured half.

    The backend is stepped directly rather than through Spencer's
    ``Navigation`` wrapper, and the observation is built by **his own**
    ``observation()`` and checked by **his own** ``validate()``. The wrapper
    ends an episode at its ``HORIZON`` of 90 steps, while the benchmark
    protocol these worlds declare is 150; driving the backend ourselves is what
    lets the protocol's horizon be the one that applies, without editing a line
    of his code (D-41).
    """
    from navigation import SPEED, observation, validate              # noqa: PLC0415

    goal = np.asarray(world.goal_xy, dtype=float)
    horizon = int(manifest["protocol"]["horizon_steps"])
    dt = float(manifest["protocol"]["command_period_s"])

    frame = backend.reset(0, manifest["tier"])
    validate(frame)
    if processor is not None:
        processor.reset()
        frame = with_processing(frame, processor, False)
    previous = frame
    obs = observation(frame, previous)
    start_time = float(frame.time_s)

    position = np.asarray(frame.xy, dtype=float)
    flown = 0.0
    nearest = math.inf
    near_miss_steps = 0
    touched = None
    outcome = "timeout"
    steps = 0

    for steps in range(1, horizon + 1):
        t = backend.episode_time
        gaps = [float(b.surface_distance(position[None, :])[0]) for b in bodies_at(world, t)]
        clear = min(gaps) if gaps else math.inf
        nearest = min(nearest, clear)
        if clear < NEAR_MISS_M:
            near_miss_steps += 1
        contact = clear < DRONE_RADIUS_M
        if contact and touched is None:
            touched = partner_of(world, int(np.argmin(gaps)))

        action = np.clip(np.asarray(controller["policy"](obs), dtype=float), -1.0, 1.0)
        new_frame = backend.advance(action * SPEED, dt)
        validate(new_frame)
        # D-39: a real contact explains a near return, so the processing is
        # told about it rather than silencing a reading that was true.
        if processor is not None:
            new_frame = with_processing(new_frame, processor, contact)
        previous, frame = frame, new_frame
        obs = observation(frame, previous)

        moved = np.asarray(frame.xy, dtype=float)
        flown += float(np.linalg.norm(moved - position))
        position = moved

        remaining = float(np.linalg.norm(goal - position))
        if remaining <= world.goal_tolerance_m:
            outcome = "goal"
            break
        if touched is not None:
            outcome = "collision"
            break

    remaining = float(np.linalg.norm(goal - position))
    benchmark_tolerance = float(manifest["protocol"]["benchmark_goal_tolerance_m"])
    return {
        "pair": pair,
        "outcome": outcome,
        "success_0p4_m": bool(remaining <= world.goal_tolerance_m),
        f"success_{str(benchmark_tolerance).replace('.', 'p')}_m":
            bool(remaining <= benchmark_tolerance),
        "collision_partner": touched,
        "min_clearance_m": round(float(nearest), 4),
        "path_length_m": round(flown, 4),
        "time_to_goal_s": round(steps * dt, 2) if outcome == "goal" else None,
        "steps": steps,
        "near_miss_steps": near_miss_steps,
        "start_xy": [round(float(v), 4) for v in world.start_xy],
        "goal_xy": [round(float(v), 4) for v in world.goal_xy],
        "final_xy": [round(float(v), 4) for v in position],
        "final_goal_distance_m": round(remaining, 4),
        "episode_started_at_s": round(start_time, 6),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--controller", required=True)
    ap.add_argument("--pairs", default="0", help="e.g. 0, 0-9, or 0,3,7")
    ap.add_argument("--processing", default=None)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    manifest = json.loads(args.manifest.read_text(encoding="utf8"))
    pairs: list[int] = []
    for piece in str(args.pairs).split(","):
        if "-" in piece:
            first, last = (int(v) for v in piece.split("-"))
            pairs.extend(range(first, last + 1))
        else:
            pairs.append(int(piece))

    controller = load_controller(args.controller)
    processing = None
    processor = None
    if args.processing:
        from dns import lidar_processing as lp                      # noqa: PLC0415
        processor = lp.processor(args.processing)
        processing = processor.pin

    from dns.backend import WebotsBackend                           # noqa: PLC0415
    backend = WebotsBackend(V.scenario_for(manifest))
    records = []

    if args.controller == "astar":
        from tests.client_follow_v3 import clearance_grid_of, fly   # noqa: PLC0415
        grid = clearance_grid_of(manifest)

    for pair in pairs:
        world = S.from_manifest(manifest, pair)
        backend.scenario = V.scenario_for(manifest, world.start_xy, world.goal_xy)
        if args.controller == "astar":
            flown = fly(backend, manifest, grid, world.start_xy, world.goal_xy, pair=pair)
            measured = {
                "pair": pair, "outcome": flown["outcome"],
                "success_0p4_m": flown["outcome"] == "goal",
                "success_1p0_m": flown["final_goal_distance_m"] <= 1.0,
                "collision_partner": ({"id": None, "kind": flown["collision_partner"],
                                       "behaviour": None, "moving": None}
                                      if flown.get("collided") else None),
                "min_clearance_m": flown.get("min_clearance_m"),
                "path_length_m": flown.get("plan_length_m"),
                "time_to_goal_s": flown.get("duration_s") if flown["outcome"] == "goal" else None,
                "steps": flown.get("steps"), "near_miss_steps": None,
                "start_xy": [round(float(v), 4) for v in world.start_xy],
                "goal_xy": [round(float(v), 4) for v in world.goal_xy],
                "final_xy": None,
                "final_goal_distance_m": flown.get("final_goal_distance_m"),
                "episode_started_at_s": 0.0,
            }
        else:
            measured = run_episode(backend, world, manifest, controller, processor, pair)
        record = {
            "schema": RECORD_SCHEMA,
            "world": manifest["world"], "tier": manifest["tier"],
            "seed": manifest["seed"], "manifest_sha256": manifest["sha256"],
            "controller": args.controller,
            "controller_kind": controller["kind"],
            "controller_source": controller["source"],
            "controller_sha256": controller["sha256"],
            "controller_note": controller["note"],
            "sensor_processing": (processing or {}).get("name"),
            "sensor_processing_sha256": (processing or {}).get("sha256sums"),
            "horizon_steps": int(manifest["protocol"]["horizon_steps"]),
            "command_period_s": float(manifest["protocol"]["command_period_s"]),
            **measured,
        }
        records.append(record)
        print(f"HARNESS {args.controller} {manifest['world']}/{manifest['tier']} "
              f"pair {pair}: {record['outcome']} "
              f"(clearance {record['min_clearance_m']} m)", flush=True)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("a", encoding="utf8") as handle:
        for record in records:
            handle.write(json.dumps(record, sort_keys=True) + "\n")
    print(f"HARNESS wrote {len(records)} record(s) to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
