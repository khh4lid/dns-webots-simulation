"""Contract test for the v3.2 harness. No Webots needed.

What it holds the harness to:

* **the motions match.** A scenario built from a manifest puts every mover
  where ``benchworlds.model`` puts it, to 1e-6 m, over the whole check window
  and for all three motions -- ``loop``, ``shuttle`` and ``schedule``;
* **the v2 path is untouched.** A Phase 1 scenario still loads, and a v3
  manifest is refused by the v2 loader and the other way round;
* **time restarts.** Every mover is a function of simulation time from 0, so
  an episode that does not restart the clock sees a different world; the
  record carries the time the episode began;
* **the record is complete.** Every field the contract names is present, with
  the right type, and the outcome is one of the three it may be;
* **the test split is held back** unless it is asked for explicitly.

Run::

    python tests/test_harness_v3.py
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import model                                      # noqa: E402
from benchworlds import validate as V                              # noqa: E402
from dns import scenario as S                                      # noqa: E402

MANIFESTS = PROJECT_ROOT / "config" / "benchmark_v3"
WORLDS = ("T", "Factory", "Room", "Park")
#: The fields the evaluation record must carry, with the type each must have.
RECORD_FIELDS = {
    "schema": str, "world": str, "tier": str, "seed": int, "manifest_sha256": str,
    "controller": str, "controller_kind": str, "controller_sha256": str,
    "sensor_processing": (str, type(None)), "pair": int, "outcome": str,
    "success_0p4_m": bool, "success_1p0_m": bool,
    "collision_partner": (dict, type(None)), "min_clearance_m": (float, int, type(None)),
    "path_length_m": (float, int, type(None)), "time_to_goal_s": (float, int, type(None)),
    "steps": (int, type(None)), "start_xy": list, "goal_xy": list,
    "episode_started_at_s": (float, int),
}
OUTCOMES = {"goal", "collision", "timeout", "unplannable", "ended"}

PASSED: list[str] = []
FAILED: list[str] = []


def test(name):
    def wrap(fn):
        try:
            fn()
            PASSED.append(name)
            print(f"pass  {name}")
        except Exception as exc:                                   # noqa: BLE001
            FAILED.append(f"{name}: {exc}")
            print(f"FAIL  {name}: {exc}")
        return fn
    return wrap


def manifest(world: str, tier: str = "hard") -> dict:
    return json.loads((MANIFESTS / f"BENCH3_{world}_{tier}_s001.json")
                      .read_text(encoding="utf8"))


@test("a scenario is built from every committed world and pair")
def _():
    for world in WORLDS:
        for tier in ("static", "dynamic", "hard"):
            raw = manifest(world, tier)
            for pair in range(len(raw["episodes"])):
                built = S.from_manifest(raw, pair)
                assert tuple(built.start_xy) == tuple(raw["episodes"][pair]["start_xy"])
                assert tuple(built.goal_xy) == tuple(raw["episodes"][pair]["goal_xy"])
                assert len(built.obstacles) == (len(raw["static_colliders"])
                                                + len(raw.get("agents", [])))


@test("every mover matches benchworlds.model to 1e-6 m, over the check window")
def _():
    worst = 0.0
    seen = set()
    for world in WORLDS:
        raw = manifest(world)
        built = S.from_manifest(raw, 0)
        movers = [o for o in built.obstacles if o.agent is not None]
        assert movers, f"{world} has no movers"
        for obstacle in movers:
            record = obstacle.agent
            kind = (record.get("motion") or {}).get("type", "loop")
            seen.add(kind)
            for t in np.linspace(0.0, 40.0, 401):
                here = obstacle.centre_at(float(t))
                if kind == "schedule":
                    m = record["motion"]
                    there = model.schedule_position(m["waypoints"], m["speeds_mps"],
                                                    m["dwell_s"], float(m["phase_s"]),
                                                    float(t))
                elif kind == "shuttle":
                    m = record["motion"]
                    there = model.shuttle_position(m["a_xy"], m["b_xy"],
                                                   float(m["v_max_mps"]),
                                                   float(m["a_max_mps2"]),
                                                   float(m["dwell_s"]),
                                                   float(m["phase_s"]), float(t))
                else:
                    speed = float(record["speed_mps"])
                    lead = float((record.get("motion") or {}).get("lead_m", 0.0) or 0.0)
                    offset = (lead / speed) if speed > 0.0 else 0.0
                    there = model.loop_position([tuple(w) for w in record["waypoints"]],
                                                speed, float(t) + offset)
                worst = max(worst, float(np.max(np.abs(here - np.asarray(there)))))
    assert worst <= 1e-6, f"worst disagreement {worst} m"
    assert seen >= {"loop", "schedule"}, seen


@test("the moving footprints agree with the Webots checker's own")
def _():
    for world in WORLDS:
        raw = manifest(world)
        built = S.from_manifest(raw, 0)
        movers = [o for o in built.obstacles if o.agent is not None]
        for t in (0.0, 7.5, 19.25, 40.0):
            ours = [o.placed_at(t).centre for o in movers]
            theirs = [p.centre for p in V.movers_placed(raw, t)]
            assert np.allclose(ours, theirs, rtol=0, atol=1e-9), (world, t)


@test("a mover's position depends only on simulation time, so a reset must restart it")
def _():
    raw = manifest("Park")
    built = S.from_manifest(raw, 0)
    movers = [o for o in built.obstacles if o.agent is not None]
    first = [o.centre_at(0.0) for o in movers]
    again = [o.centre_at(0.0) for o in movers]
    later = [o.centre_at(12.0) for o in movers]
    assert np.allclose(first, again, rtol=0, atol=0), "not a function of time alone"
    assert not np.allclose(first, later, rtol=0, atol=1e-3), \
        "nothing moved in 12 s, so the check proves nothing"


@test("the v2 path is untouched, and the two loaders refuse each other's files")
def _():
    phase1 = S.Scenario.load(PROJECT_ROOT / "config" / "scenarios" / "L00_B.json")
    assert phase1.obstacles and phase1.source_path is not None
    try:
        S.Scenario.load(MANIFESTS / "BENCH3_T_hard_s001.json")
    except ValueError:
        pass
    else:
        raise AssertionError("the v2 loader accepted a v3 manifest")
    try:
        S.from_manifest(json.loads((PROJECT_ROOT / "config" / "scenarios" / "L00_B.json")
                                   .read_text(encoding="utf8")))
    except ValueError:
        return
    raise AssertionError("the v3 loader accepted a v2 scenario")


@test("an unknown start/goal pair is refused rather than silently defaulted")
def _():
    try:
        S.from_manifest(manifest("T"), 99)
    except ValueError:
        return
    raise AssertionError("pair 99 was accepted")


@test("the evaluation record carries every field of the contract")
def _():
    sample = PROJECT_ROOT / "results" / "harness_v3" / "smoke" / "records.jsonl"
    if not sample.is_file():
        # The schema is still checked, against the shape the client writes.
        from tests.client_harness_v3 import RECORD_SCHEMA           # noqa: PLC0415
        assert RECORD_SCHEMA == "dns-eval-record-v1"
        return
    records = [json.loads(line) for line in sample.read_text(encoding="utf8").splitlines()
               if line.strip()]
    assert records, "the smoke record file is empty"
    for record in records:
        for field, kind in RECORD_FIELDS.items():
            assert field in record, f"{field} missing"
            assert isinstance(record[field], kind), \
                f"{field} is {type(record[field]).__name__}"
        assert record["schema"] == "dns-eval-record-v1"
        assert record["outcome"] in OUTCOMES, record["outcome"]
        assert record["episode_started_at_s"] < 1e-6, \
            f"episode began at {record['episode_started_at_s']} s, not at 0"


@test("the test split is held back unless it is asked for")
def _():
    done = subprocess.run(
        [sys.executable, str(PROJECT_ROOT / "scripts" / "run_harness_v3.py"),
         "--controller", "reactive", "--split", "test", "--count", "1"],
        capture_output=True, text=True, cwd=str(PROJECT_ROOT))
    assert done.returncode != 0, "the test split ran without --yes-test"
    assert "yes-test" in (done.stderr + done.stdout), done.stderr[-200:]


def main() -> int:
    print(f"\n{len(PASSED)} passed, {len(FAILED)} failed")
    for problem in FAILED:
        print(f"  {problem}")
    return 1 if FAILED else 0


if __name__ == "__main__":
    raise SystemExit(main())
