"""Run a navigation method on the v3.2 benchmark worlds.

One command, one controller, over a world, a tier and a seed split, writing one
evaluation record per episode to ``results/harness_v3/``. Each (world, tier,
seed) is one Webots session, as Phase 1's ``scripts/run_s6.py`` does.

    python scripts/run_harness_v3.py --controller reactive --world park \\
        --tier hard --split validation --seeds 2000 2001

    python scripts/run_harness_v3.py --smoke

**The test split is held back.** ``--split test`` refuses to run without
``--yes-test``, which is the rule the policy and sensor guides state.

A world that is not committed is generated on demand into ``worlds/``, which
``.gitignore`` already covers, so nothing generated here is ever committed.

The controllers are the Phase 1 ones, unmodified: ``ppo_seed7``, ``ppo_seed19``,
``ppo_seed43``, ``reactive`` (``evaluate.gap_rule``) and ``direct``
(``evaluate.goal_direct``). ``astar`` is this repository's A* follower, a test
tool rather than a navigation method.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
MANIFESTS = PROJECT_ROOT / "config" / "benchmark_v3"
WORLDS = PROJECT_ROOT / "worlds"
OUT = PROJECT_ROOT / "results" / "harness_v3"
SEEDS = MANIFESTS / "seeds.json"
SCENES = {"t": "T", "factory": "Factory", "room": "Room", "park": "Park"}
CONTROLLERS = ("ppo_seed7", "ppo_seed19", "ppo_seed43", "reactive", "direct", "astar")
#: One episode per world for each controller, enough to prove the path runs.
SMOKE = ("reactive", "direct", "ppo_seed7", "astar")


def manifest_path(world: str, tier: str, seed: int) -> Path:
    return MANIFESTS / f"BENCH3_{SCENES[world]}_{tier}_s{seed:03d}.json"


def world_path(world: str, tier: str, seed: int) -> Path:
    return WORLDS / f"BENCH3_{SCENES[world]}_{tier}_s{seed:03d}.wbt"


def ensure_world(world: str, tier: str, seed: int) -> Path:
    """Generate the world and its manifest if this seed is not committed."""
    target = world_path(world, tier, seed)
    if target.is_file() and manifest_path(world, tier, seed).is_file():
        return target
    print(f"generating {target.name}", flush=True)
    done = subprocess.run([sys.executable, "-m", "benchworlds", world, tier, str(seed)],
                          cwd=str(PROJECT_ROOT))
    if done.returncode != 0 or not target.is_file():
        raise SystemExit(f"could not generate {target.name}")
    return target


def seeds_for(split: str, count: int | None) -> list[int]:
    ranges = json.loads(SEEDS.read_text(encoding="utf8"))["ranges"][split]
    every = list(range(int(ranges["first"]), int(ranges["last"]) + 1))
    return every[:count] if count else every


def run_one(world: str, tier: str, seed: int, controller: str, pairs: str,
            processing: str | None, out: Path, timeout: float) -> int:
    """One Webots session: this controller over this world, tier and seed."""
    manifest = manifest_path(world, tier, seed)
    ensure_world(world, tier, seed)
    command = [sys.executable, str(PROJECT_ROOT / "scripts" / "with_webots.py"),
               "--boot-wait", "12", "--timeout", str(int(timeout)),
               "--world", str(world_path(world, tier, seed).relative_to(PROJECT_ROOT)),
               str(PROJECT_ROOT / "tests" / "client_harness_v3.py"), "--",
               "--manifest", str(manifest), "--controller", controller,
               "--pairs", pairs, "--out", str(out)]
    if processing:
        command += ["--processing", processing]
    print(f"\n{'=' * 64}\n{controller} · {world}/{tier} seed {seed} · pairs {pairs}"
          f"\n{'=' * 64}", flush=True)
    return subprocess.run(command, cwd=str(PROJECT_ROOT)).returncode


def summarise(path: Path) -> dict:
    records = [json.loads(line) for line in path.read_text(encoding="utf8").splitlines()
               if line.strip()]
    per = {}
    for r in records:
        key = (r["controller"], r["world"], r["tier"])
        cell = per.setdefault(key, {"episodes": 0, "goal": 0, "collision": 0, "timeout": 0,
                                    "success_0p4": 0, "success_1p0": 0,
                                    "min_clearance_m": None})
        cell["episodes"] += 1
        cell[r["outcome"]] = cell.get(r["outcome"], 0) + 1
        cell["success_0p4"] += int(bool(r.get("success_0p4_m")))
        cell["success_1p0"] += int(bool(r.get("success_1p0_m")))
        clear = r.get("min_clearance_m")
        if clear is not None:
            worst = cell["min_clearance_m"]
            cell["min_clearance_m"] = clear if worst is None else min(worst, clear)
    return {"records": len(records),
            "cells": [{"controller": k[0], "world": k[1], "tier": k[2], **v}
                      for k, v in sorted(per.items())]}


def write_smoke_summary(out: Path, summary: dict, seconds: float) -> None:
    titles = {"t": "Open Hall", "factory": "Factory", "room": "Office", "park": "Car Park"}
    lines = [
        "# Harness smoke test on the v3.2 worlds",
        "",
        "**A smoke test, not a result.** One episode per world — the hard tier, seed 1,",
        "start/goal pair 0 — for each Phase 1 controller and the A* follower, with",
        "Tao Wan's LiDAR processing 1.0.0 switched on. It says the harness runs every",
        "method on every world and writes a record; it says nothing about how well any",
        "of them navigates. The 300-episode protocol runs are a separate task.",
        "",
        "```",
        "python scripts/run_harness_v3.py --smoke",
        "```",
        "",
        "| Controller | World | Outcome | Success 0.4 m | Success 1 m | Min clearance | Steps |",
        "|---|---|---|:-:|:-:|--:|--:|",
    ]
    records = [json.loads(line) for line in
               (out / "records.jsonl").read_text(encoding="utf8").splitlines() if line.strip()]
    for r in sorted(records, key=lambda r: (r["controller"], r["world"])):
        lines.append(
            f"| `{r['controller']}` | {titles[r['world']]} | {r['outcome']} | "
            f"{'yes' if r.get('success_0p4_m') else 'no'} | "
            f"{'yes' if r.get('success_1p0_m') else 'no'} | "
            f"{r.get('min_clearance_m')} m | {r.get('steps')} |")
    goals = sum(1 for r in records if r["outcome"] == "goal")
    lines += [
        "",
        f"{summary['records']} records, {goals} of them reaching the goal, in "
        f"{seconds / 60:.1f} minutes, with {summary.get('failed_sessions', 0)} failed session(s).",
        "Every record carries the manifest's SHA-256, the controller's file hash and the",
        "processing it ran with, so a row can always be traced back to the exact world and",
        "code that produced it.",
        "",
        "**Two things these rows do not mean.** The Phase 1 PPO checkpoint was trained on a",
        "10 x 6 m warehouse with one moving cart; these are worlds it has never seen, and",
        "`reactive` and `direct` are untuned references rather than methods. And the A*",
        "follower is the environment's own test tool: it does **not** stop on contact, so its",
        "outcome is whether it reached the goal and its 0.0 m clearances are walkers passing",
        "through it. For every other controller the harness ends the episode at a contact, so",
        "an `astar` row is not comparable with the rows above it.",
        "",
    ]
    (out / "SUMMARY.md").write_text("\n".join(lines), encoding="utf8")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--controller", choices=CONTROLLERS)
    ap.add_argument("--world", choices=tuple(SCENES), nargs="*")
    ap.add_argument("--tier", choices=("static", "dynamic", "hard"), default="hard")
    ap.add_argument("--split", choices=("train", "validation", "test"), default="validation")
    ap.add_argument("--seeds", type=int, nargs="*", help="explicit seeds, overriding --split")
    ap.add_argument("--count", type=int, default=None, help="how many seeds of the split")
    ap.add_argument("--pairs", default="0-9")
    ap.add_argument("--processing", default=None,
                    help="e.g. lidar_processing-1.0.0; omitted means today's sensing")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--timeout", type=float, default=1800)
    ap.add_argument("--yes-test", action="store_true",
                    help="required before the test split may be run")
    ap.add_argument("--smoke", action="store_true",
                    help="one episode per world for each controller, into "
                         "results/harness_v3/smoke/")
    args = ap.parse_args(argv)

    if args.smoke:
        out = OUT / "smoke"
        out.mkdir(parents=True, exist_ok=True)
        target = out / "records.jsonl"
        if target.exists():
            target.unlink()          # the smoke test is a fresh statement each time
        started = time.time()
        failed = 0
        for world in SCENES:
            for controller in SMOKE:
                failed += bool(run_one(world, "hard", 1, controller, "0",
                                       "lidar_processing-1.0.0", target, args.timeout))
        summary = summarise(target)
        summary["failed_sessions"] = failed
        summary["seconds"] = round(time.time() - started, 1)
        (out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n",
                                          encoding="utf8")
        write_smoke_summary(out, summary, summary["seconds"])
        print(f"\nsmoke: {summary['records']} records, {failed} failed session(s) "
              f"-> {out}")
        return 1 if failed else 0

    if not args.controller:
        ap.error("--controller is required unless --smoke is given")
    if args.split == "test" and not args.yes_test:
        ap.error("the test split is held back: pass --yes-test to use it")

    worlds = args.world or list(SCENES)
    seeds = args.seeds or seeds_for(args.split, args.count)
    out = args.out or (OUT / f"{args.controller}_{args.tier}_{args.split}.jsonl")
    out.parent.mkdir(parents=True, exist_ok=True)
    failed = 0
    for world in worlds:
        for seed in seeds:
            failed += bool(run_one(world, args.tier, seed, args.controller, args.pairs,
                                   args.processing, out, args.timeout))
    summary = summarise(out)
    out.with_suffix(".summary.json").write_text(
        json.dumps({**summary, "failed_sessions": failed}, indent=1) + "\n", encoding="utf8")
    print(f"\n{summary['records']} records -> {out}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
