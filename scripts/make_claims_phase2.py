"""Build evidence/CLAIMS_EVIDENCE_PHASE2.csv: every Phase 2 number, traced.

Same columns and the same rule as ``scripts/make_claims.py`` for Phase 1:
values are read from the data files, never retyped. Phase 2 so far makes two
kinds of claim:

* about the benchmark paper's own numbers (``results/benchmark_tvt2025/``,
  written by ``scripts/benchmark_reanalysis.py``);
* about the v3 benchmark worlds (``config/benchmark_v3/`` manifests and the
  verified asset table in ``benchworlds/assets.py``);
* about v3.2: the Webots checks in ``results/bench_v3/validation_v3.2/`` and the
  seed sweep in ``results/bench_v3/sweep_v3.2/``.

Run::

    python scripts/benchmark_reanalysis.py
    python scripts/make_claims_phase2.py
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from benchworlds.assets import PROTOS, WEBOTS_COMMIT                # noqa: E402

COLUMNS = ["claim_id", "claim", "value", "unit", "n", "data_file", "script",
           "figure", "run_ids", "appears_in"]
REANALYSIS = "results/benchmark_tvt2025/reanalysis.csv"
COMPARISONS = "results/benchmark_tvt2025/comparisons.csv"
SCRIPT = "scripts/benchmark_reanalysis.py"
WHERE = "README,docs/benchmark/BENCHMARK_TVT2025.md"


def read(relative: str) -> list[dict]:
    with (ROOT / relative).open(encoding="utf8") as handle:
        return list(csv.DictReader(handle))


def main() -> int:
    rates = read(REANALYSIS)
    comps = read(COMPARISONS)
    rows = []

    def add(cid, claim, value, unit, n, data, script, where=WHERE):
        rows.append({"claim_id": cid, "claim": claim, "value": value, "unit": unit, "n": n,
                     "data_file": data, "script": script, "figure": "", "run_ids": "",
                     "appears_in": where})

    ours = [float(r["published_rate"]) for r in rates
            if r["table"].startswith("V") and r["method"] == "Ours (a=0.1)"]
    add("B-1", "Benchmark: published dynamic-scene success of its method (alpha 0.1), range",
        f"{min(ours):.3f}-{max(ours):.3f}", "rate", "300 per scene", REANALYSIS, SCRIPT)
    static = [r for r in rates if r["table"].startswith("IV")]
    saturated = sum(float(r["published_rate"]) >= 0.98 for r in static)
    add("B-2", "Benchmark: static-scene cells at or above 0.98 success", f"{saturated}/{len(static)}",
        "cells", len(static), REANALYSIS, SCRIPT)
    odd = [r for r in rates if r["count_reproduces_rate"] == "False"]
    add("B-3", "Benchmark: printed rates that no count out of n reproduces", len(odd), "rates",
        len(rates), REANALYSIS, SCRIPT)

    def comp(a, b, scene):
        return next(c for c in comps if c["a"] == a and c["b"] == b and c["scene"] == scene)

    for cid, b in (("B-4", "NavRL"), ("B-5", "Navdream")):
        c = comp("Ours (a=0.1)", b, "Park")
        add(cid, f"Benchmark, Park: lead over {b}, Holm-adjusted p (28 comparisons)",
            c["p_holm"], "p", "300 vs 300", COMPARISONS, SCRIPT)
    sep = sum(comp("Ours (a=0.1)", "Ours (a=0.05)", s)["separated_at_95"] == "True"
              for s in ("Factory", "Room", "T", "Park"))
    add("B-6", "Benchmark: scenes where alpha 0.1 and alpha 0.05 are separated at 95 %", f"{sep}/4",
        "scenes", 4, COMPARISONS, SCRIPT)
    holds = [s for s in ("Factory", "Room", "T", "Park")
             if comp("Ours (a=0.1)", "Ours (a=0.0)", s)["significant_after_holm"] == "True"]
    add("B-7", "Benchmark: scenes where the intrinsic-reward gain (alpha 0.1 vs 0) survives Holm",
        f"{len(holds)}/4 ({', '.join(holds)})", "scenes", 4, COMPARISONS, SCRIPT)
    humans = [s for s in ("Factory", "Room", "T", "Park")
              if comp("Ours (a=0.1)", "Human", s)["significant_after_holm"] == "True"]
    add("B-8", "Benchmark: scenes where 'better than humans' survives Holm",
        f"{len(humans)}/4 ({', '.join(humans)})", "scenes", 4, COMPARISONS, SCRIPT)

    manifests = sorted((ROOT / "config" / "benchmark_v3").glob("BENCH3_*.json"))
    loaded = [json.loads(p.read_text(encoding="utf8")) for p in manifests]
    add("W-1", "v3 worlds committed (4 scenes x 3 tiers, seed 1)", len(loaded), "worlds",
        len(loaded), "config/benchmark_v3/", "benchworlds/build.py",
        "README,docs/benchmark/WORLDS_V3.md")
    add("W-2", "Webots PROTOs used by v3 worlds, verified against R2025a", len(PROTOS), "PROTOs",
        len(PROTOS), "benchworlds/assets.py", f"verified at commit {WEBOTS_COMMIT[:7]}",
        "docs/benchmark/WORLDS_V3.md")
    routes = [m["checks"]["astar_length_m"] for m in loaded if m["tier"] == "static"]
    add("W-3", "v3 worlds (seed 1): A* route length range", f"{min(routes):.2f}-{max(routes):.2f}",
        "m", len(routes), "config/benchmark_v3/", "benchworlds/build.py",
        "docs/benchmark/WORLDS_V3.md")
    blocked = sum(m["checks"]["straight_line_blocked"] for m in loaded if m["tier"] == "static")
    add("W-4", "v3 worlds (seed 1): straight start-goal line blocked", f"{blocked}/{len(routes)}",
        "worlds", len(routes), "config/benchmark_v3/", "benchworlds/build.py",
        "docs/benchmark/WORLDS_V3.md")

    # ---------------------------------------------------------- v3.2 movers
    WORLDS = ("t", "factory", "room", "park")
    TITLES = {"t": "Open Hall", "factory": "Factory", "room": "Office", "park": "Car Park"}
    GALLERY = "README,docs/worlds/GALLERY_V3_PREVIEW.md"
    REVIEW = "README,docs/benchmark/WEAK_POINTS_REVIEW.md"

    hard = {m["world"]: m for m in loaded if m["tier"] == "hard"}
    counts = [len(hard[w]["agents"]) for w in WORLDS]
    add("W-5", "v3.2 hard tier (seed 1): moving agents per world, "
        "Open Hall / Factory / Office / Car Park",
        " / ".join(str(c) for c in counts), "agents", 4, "config/benchmark_v3/",
        "benchworlds/build.py",
        "README,docs/benchmark/WORLDS_V3.md,docs/worlds/GALLERY_V3_PREVIEW.md,"
        "docs/benchmark/WEAK_POINTS_REVIEW.md,docs/RESEARCH_PLAN.md,CHANGELOG.md")

    VAL = "results/bench_v3/validation_v3.2"
    checks = {w: json.loads((ROOT / VAL / f"{w}.json").read_text(encoding="utf8"))
              for w in WORLDS}
    passing = sum(all(c["checks"].values()) for c in checks.values())
    names = sorted(next(iter(checks.values()))["checks"])
    add("W-6", f"v3.2 worlds: Webots checks {names[0]}-{names[-1]} passing "
        "(all three tiers per world)", f"{passing}/{len(WORLDS)}", "worlds", len(WORLDS),
        f"{VAL}/SUMMARY.md", "scripts/validate_worlds_v3.py",
        "README,docs/benchmark/WORLDS_V3.md,docs/RESEARCH_PLAN.md,benchworlds/README.md")

    def sessions(world: str, key: str) -> list:
        return [s[key] for s in checks[world]["sessions"] if key in s]

    w3_hard = {w: sessions(w, "W3")[-1]["non_exempt_mean_m"] for w in WORLDS}
    add("W-7", "v3.2 hard tier: W3 mean LiDAR error against the ray cast over the gated "
        "classes, " + " / ".join(TITLES[w] for w in WORLDS),
        " / ".join(f"{w3_hard[w]:.4f}" for w in WORLDS), "m", 4,
        f"{VAL}/w3_by_class.csv", "tests/client_validate_v3.py",
        "README,docs/benchmark/WORLDS_V3.md,CHANGELOG.md")

    classes = read(f"{VAL}/w3_by_class.csv")
    gated = [c for c in classes if c["verdict"] == "pass"]
    worst = max(gated, key=lambda c: float(c["mean_abs_m"]))
    add("W-8", f"v3.2: worst gated asset class for W3 ({worst['asset_class']})",
        f"{float(worst['mean_abs_m']):.4f}", "m", worst["beams"],
        f"{VAL}/w3_by_class.csv", "scripts/report_w3_classes.py",
        "README,docs/benchmark/WORLDS_V3.md")
    exempt = [c for c in classes if c["verdict"] != "pass"]
    add("W-9", "v3.2: W3 mean error for the exempt class "
        f"({exempt[0]['asset_class']}, a cylinder in the manifest against the Webots mesh)",
        f"{float(exempt[0]['mean_abs_m']):.4f}", "m", exempt[0]["beams"],
        f"{VAL}/w3_by_class.csv", "scripts/report_w3_classes.py",
        "docs/benchmark/WORLDS_V3.md")

    rtf = {w: min(s["real_time_factor"] for s in sessions(w, "W4")) for w in WORLDS}
    add("W-10", "v3.2: W4 real-time factor, slowest tier of each world",
        f"{min(rtf.values()):.2f}-{max(rtf.values()):.2f}", "x real time", 4,
        f"{VAL}/", "scripts/validate_worlds_v3.py", "README")

    flown = sum(f["pairs_reached"] for c in checks.values() for f in c["follower"])
    total = sum(f["pairs_flown"] for c in checks.values() for f in c["follower"])
    add("W-11", "v3.2: W7 start/goal pairs flown to the goal by the A* follower",
        f"{flown}/{total}", "pairs", total, f"{VAL}/", "tests/client_follow_v3.py", "README")

    SWEEP = "results/bench_v3/sweep_v3.2"
    bench = json.loads((ROOT / SWEEP / "benchmark_summary.json").read_text(encoding="utf8"))
    train = json.loads((ROOT / SWEEP / "training_summary.json").read_text(encoding="utf8"))
    add("W-12", "v3.2 mover rules on the benchmark seeds (seed 1, 50 validation, 30 test, "
        "four worlds), under the strict rule",
        f"{bench['jobs'] - len(bench['failed'])}/{bench['jobs']}", "worlds", bench["jobs"],
        f"{SWEEP}/benchmark.jsonl", "scripts/sweep_v32.py",
        "README,docs/benchmark/WORLDS_V3.md,docs/RESEARCH_PLAN.md,benchworlds/README.md")
    seats = {w: bench["per_world"][w]["behaviour_counts"].get(b, 0)
             for w, b in (("t", "lane"), ("factory", "lane"), ("park", "bay_vehicle"))}
    per = bench["per_world"]["t"]["seeds"]
    add("W-13", "v3.2: benchmark seeds where the planned vehicle fits the optional slot, "
        "Open Hall / Factory / Car Park",
        " / ".join(f"{seats[w]} of {per}" for w in ("t", "factory", "park")), "seeds", per,
        f"{SWEEP}/benchmark_summary.json", "scripts/sweep_v32.py", REVIEW)
    add("W-14", "v3.2 mover rules on the training seeds (500 per world, every second seed "
        "1000-1998)", f"{train['jobs'] - len(train['failed'])}/{train['jobs']}", "worlds",
        train["jobs"], f"{SWEEP}/training_summary.json", "scripts/sweep_v32.py",
        "README,docs/RESEARCH_PLAN.md,benchworlds/README.md")
    room = train["per_world"]["room"]
    add("W-15", "v3.2: training seeds where the Office could not seat the walker its required "
        "slot planned", f"{room['required_slot_fallback_seeds']} of {room['seeds']}", "seeds",
        room["seeds"], f"{SWEEP}/training_summary.json", "scripts/sweep_v32.py",
        "docs/benchmark/WORLDS_V3.md")
    longest = max(v["r7c_longest_route_m"] for v in bench["per_world"].values())
    add("W-16", "v3.2: longest planned route over the benchmark seeds (the 18 m rule holds)",
        f"{longest:.2f}", "m", bench["jobs"], f"{SWEEP}/benchmark_summary.json",
        "scripts/sweep_v32.py", "docs/benchmark/WORLDS_V3.md")

    # The stop and the turn each gallery clip shows, read back from the manifest
    # the clip was captured from.
    import math                                                      # noqa: PLC0415
    folders = {"t": "1_open_hall", "factory": "2_factory",
               "room": "3_office", "park": "4_car_park"}
    dwells, turns = {}, {}
    for world in WORLDS:
        media = json.loads((ROOT / "assets" / "worlds_v3" / folders[world] / "media.json")
                           .read_text(encoding="utf8"))
        manifest = hard[world]
        for event in media["stopturn"]:
            agent = next(a for a in manifest["agents"] if a["id"] == event["id"])
            points = agent["motion"]["waypoints"]
            here = min(range(len(points)),
                       key=lambda i: (points[i][0] - event["xy"][0]) ** 2
                       + (points[i][1] - event["xy"][1]) ** 2)
            if event["kind"] == "stop":
                dwells[world] = agent["motion"]["dwell_s"][here]
            else:
                before, at, after = points[here - 1], points[here], points[(here + 1)
                                                                          % len(points)]
                first = (at[0] - before[0], at[1] - before[1])
                second = (after[0] - at[0], after[1] - at[1])
                turns[world] = abs(math.degrees(math.atan2(
                    first[0] * second[1] - first[1] * second[0],
                    first[0] * second[0] + first[1] * second[1])))
    add("W-17", "v3.2 (seed 1): the pause each gallery clip shows, "
        + " / ".join(TITLES[w] for w in WORLDS),
        " / ".join(f"{dwells[w]:.2f}" for w in WORLDS), "s", 4, "config/benchmark_v3/",
        "scripts/media/capture_preview.py", GALLERY)
    add("W-18", "v3.2 (seed 1): the turn each gallery clip shows, "
        + " / ".join(TITLES[w] for w in WORLDS),
        " / ".join(f"{turns[w]:.0f}" for w in WORLDS), "degrees", 4, "config/benchmark_v3/",
        "scripts/media/capture_preview.py", GALLERY)

    tests = (ROOT / "tests" / "test_benchworlds.py").read_text(encoding="utf8")
    add("W-19", "v3 world generator tests", sum(line.startswith("@test(")
                                                for line in tests.splitlines()),
        "checks", "", "tests/test_benchworlds.py", "tests/test_benchworlds.py",
        "README,benchworlds/README.md,docs/RESEARCH_PLAN.md")

    scans = sorted((ROOT / "results" / "bench_v3" / "raw_scans_v3.2").glob("*.npz"))
    add("W-20", "v3.2: recorded raw-scan files (every beam of every scan, with the ray-cast "
        "truth)", f"{len(scans)} files, {sum(f.stat().st_size for f in scans) / 1e6:.1f} MB",
        "files", len(scans), "results/bench_v3/raw_scans_v3.2/", "tests/raw_scan.py",
        "CHANGELOG.md,docs/team/FOR_SENSOR_TEAM.md")

    # ------------------------------------------- Tao Wan's LiDAR processing
    LP = "results/lidar_processing/v1.0.0"
    LP_SCRIPT = "scripts/check_lidar_processing.py"
    LP_WHERE = "README,lidar_processing/README.md,CHANGELOG.md,docs/RESEARCH_PLAN.md"
    v2_check = ROOT / LP / "v2_runs" / "check.json"
    v3_check = ROOT / LP / "v3_worlds" / "summary.json"
    if v2_check.is_file() and v3_check.is_file():
        v2 = json.loads(v2_check.read_text(encoding="utf8"))
        v3 = json.loads(v3_check.read_text(encoding="utf8"))
        totals = v3["totals"]
        add("L-1", "LiDAR processing 1.0.0: frames changed in the 60 archived Phase 1 runs",
            f"{v2['corrected_frames']} of {v2['frames']}", "frames", v2["frames"],
            f"{LP}/v2_runs/check.json", LP_SCRIPT, LP_WHERE)
        truth = v2["anomaly_truth"]
        add("L-2", "LiDAR processing 1.0.0: the corrected reading, and the analytic truth for "
            "that sector by her method", f"{truth['recorded_m']} vs "
            f"{truth['her_method_60_bearings_m']} (she reported "
            f"{truth['her_reported_m']})", "m", 1, f"{LP}/v2_runs/check.json", LP_SCRIPT,
            LP_WHERE)
        add("L-3", "LiDAR processing 1.0.0: latency per frame on this machine, mean and p95",
            f"{v2['latency_us']['mean']}/{v2['latency_us']['p95']}", "microseconds",
            v2["frames"], f"{LP}/v2_runs/check.json", LP_SCRIPT, LP_WHERE)
        add("L-4", "LiDAR processing 1.0.0 on the v3.2 recordings: frames and sectors changed",
            f"{totals['frames_changed']} frames, {totals['sectors_changed']} sectors",
            "of " + str(totals["frames"]) + " frames", totals["frames"],
            f"{LP}/v3_worlds/summary.json", LP_SCRIPT, LP_WHERE)
        add("L-5", "LiDAR processing 1.0.0 on the v3.2 recordings: walker sightings lost",
            f"{totals['walkers_seen_before'] - totals['walkers_seen_after']} of "
            f"{totals['walkers_in_range']}", "sightings", totals["walkers_in_range"],
            f"{LP}/v3_worlds/summary.json", LP_SCRIPT, LP_WHERE)
        add("L-6", "LiDAR processing 1.0.0: sectors silenced while the truth had a surface "
            "within 2 m, and how many of those were a real contact",
            f"{totals['unknown_with_something_near']}, of which "
            f"{totals['unknown_while_truly_touching']} were a real contact", "sectors",
            totals["sectors_changed"], f"{LP}/v3_worlds/summary.json", LP_SCRIPT, LP_WHERE)
        add("L-7", "LiDAR processing: delivered files, pinned by SHA-256",
            v2["pin"]["files"], "files", v2["pin"]["files"], "lidar_processing/SHA256SUMS",
            "scripts/hash_lidar_processing.py",
            "lidar_processing/README.md,CONTRIBUTING.md")

    # ----------------------------------------------------- the v3.2 harness
    SMOKE = "results/harness_v3/smoke"
    smoke_file = ROOT / SMOKE / "records.jsonl"
    if smoke_file.is_file():
        episodes = [json.loads(line) for line in
                    smoke_file.read_text(encoding="utf8").splitlines() if line.strip()]
        summary = json.loads((ROOT / SMOKE / "summary.json").read_text(encoding="utf8"))
        ran = sorted({e["controller"] for e in episodes})
        scenes = sorted({e["world"] for e in episodes})
        where = "README,docs/RESEARCH_PLAN.md,CHANGELOG.md"
        add("H-1", "Harness smoke test: episodes written, one per method and world "
            f"({len(ran)} methods x {len(scenes)} worlds)", len(episodes), "episodes",
            len(episodes), f"{SMOKE}/records.jsonl", "scripts/run_harness_v3.py", where)
        add("H-2", "Harness smoke test: episodes that reached the goal",
            f"{sum(1 for e in episodes if e['outcome'] == 'goal')}/{len(episodes)}", "episodes",
            len(episodes), f"{SMOKE}/records.jsonl", "scripts/run_harness_v3.py", where)
        add("H-3", "Harness smoke test: sessions that failed to run",
            summary.get("failed_sessions", 0), "sessions", len(episodes),
            f"{SMOKE}/summary.json", "scripts/run_harness_v3.py", where)
        add("H-4", "Harness: the horizon every episode ran under, from the manifest's protocol",
            sorted({e["horizon_steps"] for e in episodes})[0], "steps", len(episodes),
            "config/benchmark_v3/", "scripts/run_harness_v3.py",
            "README,docs/RESEARCH_PLAN.md,docs/team/FOR_SPENCER.md,docs/team/FOR_ARIANA.md")

    target = ROOT / "evidence" / "CLAIMS_EVIDENCE_PHASE2.csv"
    with target.open("w", newline="", encoding="utf8") as handle:
        writer = csv.DictWriter(handle, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} claims -> {target.relative_to(ROOT)}")
    for r in rows:
        print(f"  {r['claim_id']:4s} {r['value']!s:>22}  {r['claim']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
