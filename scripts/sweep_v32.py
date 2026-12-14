"""Generate every (world, seed) of a seed set and check the v3.2 mover rules.

One process per core, one (world, seed) per task, appending JSON lines as they
finish so a long run can be watched and resumed. Each line carries the movers by
behaviour, R7a, R7b, the R7c detours and the time, or the error that stopped it.

Run::

    python scripts/sweep_v32.py --set benchmark
    python scripts/sweep_v32.py --set training --workers 8
    python scripts/sweep_v32.py --set benchmark --summarise-only

The *benchmark* set is seed 1, the 30 test seeds and the 50 validation seeds:
every one of them must pass, because they are the seeds results are reported on.
The *training* set is every second seed from 1000 to 1998.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

OUT_DIR = PROJECT_ROOT / "results" / "bench_v3" / "sweep_v3.2"
WORLDS = ("t", "factory", "room", "park")
#: The fixed hard-tier count per world (R8, D-30).
COUNTS = {"t": 9, "factory": 8, "room": 5, "park": 8}


def seed_set(name: str) -> list[int]:
    from benchworlds import build

    if name == "benchmark":
        return [1] + build.seeds("t", "test") + build.seeds("t", "validation")
    if name == "training":
        return list(range(1000, 1999, 2))
    raise SystemExit(f"unknown seed set {name!r}")


def one(task: tuple[str, int]) -> dict:
    """Generate one world and measure its v3.2 rules. Never raises."""
    key, seed = task
    from benchworlds import build

    build.V32_MOVERS = True
    began = time.time()
    row: dict = {"world": key, "seed": seed}
    try:
        world = build.generate(key, seed)
    except Exception as error:                                   # noqa: BLE001
        row.update(ok=False, error=f"{type(error).__name__}: {error}",
                   seconds=round(time.time() - began, 2))
        return row
    new = world.v32_agents
    routed = [r for r in world.detours if r[2] is not None]
    slots = world.v32_slots
    row.update(
        ok=True,
        movers=len(world.agents),
        expected=COUNTS[key],
        v31=world.n_v31,
        behaviours=sorted(a.behaviour for a in new),
        kinds=sorted(a.kind for a in new),
        r7a=round(build.worst_coverage(world.episodes, new), 2),
        r7b=bool(build.no_worsening(world.episodes, world.v31_agents, new)),
        r7c_longest_route_m=(round(max(r[2] for r in routed), 2) if routed else None),
        r7c_over_18m=sum(1 for r in world.detours if r[3]),
        r7c_v31_blocked_pairs=list(world.r7c_v31_blocked_pairs),
        slots=[{"planned": s["planned"], "seated": s["seated"]} for s in slots],
        fallbacks=[s["planned"] for s in slots
                   if s["seated"] is not None and s["seated"] != s["planned"]],
        empty_slots=[s["planned"] for s in slots if s["seated"] is None],
        seconds=round(time.time() - began, 2),
    )
    row["count_ok"] = row["movers"] == row["expected"]
    # The benchmark guarantee (D-34): a seed results are reported on must seat
    # exactly what was planned, in every slot.
    row["required_ok"] = not any(
        s["seated"] is None
        or (s["seated"] != s["planned"]
            and s["planned"].split("/")[0] in build.V32_REQUIRED)
        for s in slots)
    return row


def longest_route(row: dict) -> float:
    value = row.get("r7c_longest_route_m", row.get("r7c_max_detour_m"))
    return value or 0.0


def summarise(rows: list[dict], strict: bool) -> dict:
    """What the sweep proves, as numbers the documents can cite.

    ``strict`` adds the benchmark guarantee: a seed results are reported on must
    seat exactly what was planned in every slot (D-34).
    """
    out: dict = {"jobs": len(rows), "strict": strict, "failed": [], "per_world": {}}
    for key in WORLDS:
        mine = [r for r in rows if r["world"] == key]
        good = [r for r in mine if r.get("ok") and r.get("count_ok")]
        behaviours: dict = {}
        fallbacks: dict = {}
        empties: dict = {}
        for r in good:
            for b in r["behaviours"]:
                behaviours[b] = behaviours.get(b, 0) + 1
            for p in r.get("fallbacks", []):
                fallbacks[p] = fallbacks.get(p, 0) + 1
            for p in r.get("empty_slots", []):
                empties[p] = empties.get(p, 0) + 1
        required = [p for p in fallbacks
                    if p.split("/")[0] in ("stop_and_go", "sudden_turn", "stop_and_turn")]
        out["per_world"][key] = {
            "seeds": len(mine),
            "passed": len(good),
            "fixed_count": COUNTS[key],
            "behaviour_counts": dict(sorted(behaviours.items())),
            "fallbacks": dict(sorted(fallbacks.items())),
            "required_slot_fallback_seeds": sum(fallbacks[p] for p in required),
            "empty_slots": dict(sorted(empties.items())),
            "empty_slot_seeds": sum(1 for r in good if r.get("empty_slots")),
            "v31_blocked_pair_seeds": sum(1 for r in good
                                          if r.get("r7c_v31_blocked_pairs")),
            "r7a_max_s": max((r["r7a"] for r in good), default=None),
            "r7b_all_clean": all(r["r7b"] for r in good),
            "r7c_over_18m": sum(r["r7c_over_18m"] for r in good),
            # r7c_max_detour_m was this field's name before the ruling pointed
            # out that a world with no patch has no detour; merged runs can
            # carry either.
            "r7c_longest_route_m": max((longest_route(r) for r in good), default=None),
            "seconds_median": (sorted(r["seconds"] for r in good)[len(good) // 2]
                               if good else None),
        }
    def bad(r: dict) -> bool:
        if not r.get("ok") or not r.get("count_ok"):
            return True
        return strict and not r.get("required_ok", True)
    out["failed"] = [{k: r[k] for k in ("world", "seed", "error", "slots")
                      if k in r} for r in rows if bad(r)]
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--set", default="benchmark", choices=("benchmark", "training"))
    parser.add_argument("--workers", type=int,
                        default=max(1, (os.cpu_count() or 2) - 1),
                        help="leave one core free if Webots runs alongside")
    parser.add_argument("--worlds", nargs="*", default=list(WORLDS))
    parser.add_argument("--summarise-only", action="store_true")
    parser.add_argument("--seeds", nargs="*", type=int,
                        help="only these seeds, written to <set>_rerun.jsonl")
    parser.add_argument("--merge", nargs="+", metavar="JSONL",
                        help="summarise these run files instead of running. Later "
                             "files replace earlier ones for the same (world, seed), "
                             "so a re-run supersedes the run it fixed.")
    parser.add_argument("--out", help="write the summary here instead of the default")
    args = parser.parse_args(argv)

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    lines_path = OUT_DIR / f"{args.set}.jsonl"
    summary_path = OUT_DIR / f"{args.set}_summary.json"

    provenance = None
    if args.merge:
        # One row per (world, seed), later files winning, so a summary can be
        # rebuilt from a long run plus the re-runs that superseded part of it
        # without generating anything again.
        merged: dict = {}
        used: list[str] = []
        for name in args.merge:
            path = Path(name) if Path(name).is_absolute() else (OUT_DIR / name)
            count = 0
            for line in path.read_text(encoding="utf8").splitlines():
                if not line.strip():
                    continue
                row = json.loads(line)
                merged[(row["world"], row["seed"])] = row
                count += 1
            used.append(f"{path.name}: {count} job(s)")
        rows = list(merged.values())
        provenance = {"built_from": used, "jobs_after_merge": len(rows),
                      "rule": "later file wins for the same (world, seed)"}
        print(f"merged {len(rows)} job(s) from {len(args.merge)} file(s)")
    elif args.summarise_only:
        rows = [json.loads(line) for line in
                lines_path.read_text(encoding="utf8").splitlines() if line.strip()]
    else:
        chosen = args.seeds or seed_set(args.set)
        if args.seeds:
            lines_path = OUT_DIR / f"{args.set}_rerun.jsonl"
            summary_path = OUT_DIR / f"{args.set}_rerun_summary.json"
        tasks = [(key, seed) for seed in chosen for key in args.worlds]
        print(f"{len(tasks)} jobs over {args.workers} workers -> {lines_path}")
        rows = []
        began = time.time()
        with lines_path.open("w", encoding="utf8") as handle:
            with mp.Pool(args.workers) as pool:
                for row in pool.imap_unordered(one, tasks, chunksize=1):
                    rows.append(row)
                    handle.write(json.dumps(row, sort_keys=True) + "\n")
                    handle.flush()
                    good = (row.get("ok") and row.get("count_ok")
                            and (args.set != "benchmark" or row.get("required_ok", True)))
                    flag = "ok " if good else "FAIL"
                    print(f"  [{len(rows):>4}/{len(tasks)}] {flag} {row['world']:<8} "
                          f"{row['seed']:<5} {row.get('movers', '-')}/"
                          f"{row.get('expected', '-')}  {row['seconds']:>6.1f}s"
                          + ("  " + row["error"] if "error" in row else ""))
        print(f"\nwall clock {time.time() - began:.0f} s")

    summary = summarise(rows, strict=(args.set == "benchmark"))
    if provenance:
        summary["provenance"] = provenance
    if args.out:
        summary_path = Path(args.out) if Path(args.out).is_absolute() else (OUT_DIR / args.out)
    summary_path.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n",
                            encoding="utf8")
    print(json.dumps(summary["per_world"], indent=2, sort_keys=True))
    if summary["failed"]:
        print(f"\n{len(summary['failed'])} job(s) failed:")
        for row in summary["failed"][:20]:
            print(f"  {row}")
        return 1
    print(f"\nall {summary['jobs']} jobs passed at the fixed counts")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
