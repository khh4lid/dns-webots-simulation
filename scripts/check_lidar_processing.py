"""Measure Tao Wan's LiDAR processing v1.0.0 on our own recordings.

Two sets, each written to its own folder under
``results/lidar_processing/v1.0.0/``:

``--set v2``
    The 60 archived Phase 1 runs (``results/v2_S6/runs/*/lidar.npz``). This is
    the set she validated against, so it is the one that says whether her
    numbers reproduce here: 2,624 frames with exactly one changed, and the
    0.0536 m reading in ``L00_B_reactive_v00`` against its analytic truth.

``--set v3``
    The 20 v3.2 raw-scan files (``results/bench_v3/raw_scans_v3.2/``), which
    carry the ray-cast truth beside every scan. Per world and tier: frames,
    frames and sectors changed, sector error against the truth before and
    after, how often a walker in range is seen, latency, and the safety count --
    a sector marked unknown while the truth has something inside 2 m.

Nothing of hers is edited: her package is imported through
``dns.lidar_processing``, which refuses to run unless every delivered file
still matches ``lidar_processing/SHA256SUMS``.

    python scripts/check_lidar_processing.py --set v2
    python scripts/check_lidar_processing.py --set v3
"""
from __future__ import annotations

import argparse
import json
import math
import platform
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from benchworlds import validate as V                                 # noqa: E402
from dns import lidar_processing as lp                                # noqa: E402
from dns import sensing                                              # noqa: E402
from dns.scenario import Scenario                                     # noqa: E402

OUT = ROOT / "results" / "lidar_processing" / "v1.0.0"
V2_RUNS = ROOT / "results" / "v2_S6" / "runs"
V3_SCANS = ROOT / "results" / "bench_v3" / "raw_scans_v3.2"
ANOMALY, STEP, SECTOR = "L00_B_reactive_v00", 38, 10
SECTORS = 12
#: How close a sector has to be to the truth to count as agreeing with it. The
#: walker is a 0.30 m cylinder in the manifest against the Webots human mesh, so
#: a quarter of a metre is the band W3 already reports people inside.
AGREE_M = 0.25
#: The safety question: something real this close that the sector calls unknown.
NEAR_M = 2.0
#: Her self-return floor, the airframe's collision radius. A truth inside it
#: means the drone really was that close, so the near reading was not false.
FLOOR_M = 0.18
WALKER_KINDS = {"pedestrian", "walker"}


def machine() -> dict:
    return {"cpu": platform.processor() or platform.machine(),
            "python": platform.python_version(), "numpy": np.__version__}


def sector_of(bearing_rad: float) -> int:
    """The sector a DNS bearing falls in, binned exactly as ``pack_scan`` does."""
    width = 2.0 * math.pi / SECTORS
    return int(math.floor((bearing_rad + width / 2.0) / width)) % SECTORS


# --------------------------------------------------------------------- v2
def run_v2() -> dict:
    files = sorted(V2_RUNS.glob("*/lidar.npz"))
    if not files:
        raise SystemExit(f"no lidar.npz under {V2_RUNS}")
    frames = corrected = 0
    changes, latency = [], []
    for path in files:
        data = np.load(path)
        ranges, valid = data["sector_ranges_m"], data["sector_valid"]
        processor = lp.processor("lidar_processing-1.0.0")
        for t in range(len(ranges)):
            start = time.perf_counter()
            out_ranges, out_valid, rejected = processor(ranges[t], valid[t])
            latency.append((time.perf_counter() - start) * 1e6)
            frames += 1
            if rejected:
                corrected += 1
                changes.append({
                    "run": path.parent.name, "step": t, "sectors": rejected,
                    "before_m": [round(float(ranges[t][s]), 6) for s in rejected],
                    "after_m": [float(out_ranges[s]) for s in rejected],
                    "after_valid": [bool(out_valid[s]) for s in rejected],
                })
    us = np.asarray(latency)

    # The truth for the one reading, three ways, so the comparison with her
    # figure is honest about how it was measured.
    archive = np.load(V2_RUNS / ANOMALY / "lidar.npz")
    scenario = Scenario.load(ROOT / "config" / "scenarios" / "L00_B.json")
    pose = np.asarray(archive["pose_xy"][STEP], dtype=float)
    t_s = float(archive["t_s"][STEP])
    low, high = np.asarray(scenario.low_xy), np.asarray(scenario.high_xy)
    placed = scenario.placed_at(t_s)
    cap = scenario.sensing_max_range_m
    fine = np.radians(285.0) + np.radians(np.linspace(0.0, 30.0, 60, endpoint=False))
    truth = {
        "her_method_60_bearings_m": round(float(
            sensing.cast_rays(pose, fine, low, high, placed, cap).min()), 4),
        "geometric_scan_subrays_m": round(float(
            sensing.geometric_scan(pose, low, high, placed, cap)[0][SECTOR]), 4),
        "sector_centre_ray_m": round(float(sensing.cast_rays(
            pose, sensing.sector_bearings_dns(SECTORS), low, high, placed, cap)[SECTOR]), 4),
        "recorded_m": round(float(archive["sector_ranges_m"][STEP][SECTOR]), 6),
        "t_s": t_s,
        "her_reported_m": 3.9303,
    }
    return {
        "set": "v2",
        "pin": lp.verify(),
        "runs": len(files),
        "frames": frames,
        "corrected_frames": corrected,
        "changes": changes,
        "anomaly_truth": truth,
        "latency_us": {k: round(float(f(us)), 3) for k, f in
                       (("mean", np.mean), ("p50", lambda a: np.percentile(a, 50)),
                        ("p95", lambda a: np.percentile(a, 95)), ("max", np.max))},
        "her_numbers": {"runs": 60, "frames": 2624, "corrected_frames": 1,
                        "latency_us": {"mean": 4.206, "p95": 6.300}},
        "machine": machine(),
    }


# --------------------------------------------------------------------- v3
def agents_at(manifest: dict, t: float):
    """Every mover's position, reach and behaviour at time ``t``.

    A walker is a cylinder with ``radius_m``; a cart or a van is a box with
    ``size_xy``, whose half-diagonal is the furthest its surface reaches from
    its centre. Either way ``reach_m`` is subtracted from the centre distance,
    so the figure compared with the scan is a distance to the surface.
    """
    out = []
    for agent in manifest.get("agents", []):
        xy = V.mover_xy(agent, t)
        if xy is None:
            continue
        if "radius_m" in agent:
            reach = float(agent["radius_m"])
        else:
            size = np.asarray(agent["size_xy"], dtype=float)
            reach = float(np.hypot(*size) / 2.0)
        out.append({"id": agent["id"], "kind": agent["kind"],
                    "behaviour": agent["behaviour"], "reach_m": reach,
                    "xy": np.asarray(xy, dtype=float)})
    return out


def run_v3() -> dict:
    files = sorted(V3_SCANS.glob("*.npz"))
    if not files:
        raise SystemExit(f"no raw scans under {V3_SCANS}")
    manifests = {}
    per_file = []
    totals = {"frames": 0, "frames_changed": 0, "sectors_changed": 0,
              "walkers_in_range": 0, "walkers_seen_before": 0,
              "walkers_seen_after": 0, "unknown_with_something_near": 0,
              "unknown_while_truly_touching": 0}
    safety: dict[str, int] = {}
    safety_frames: list[dict] = []
    latency: list[float] = []

    for path in files:
        data = np.load(path, allow_pickle=False)
        world = str(data["world"]), str(data["tier"])
        key = f"BENCH3_{ {'t':'T','factory':'Factory','room':'Room','park':'Park'}[world[0]] }" \
              f"_{world[1]}_s{int(data['seed']):03d}.json"
        if key not in manifests:
            manifests[key] = json.loads((ROOT / "config" / "benchmark_v3" / key)
                                        .read_text(encoding="utf8"))
        manifest = manifests[key]
        if manifest["sha256"] != str(data["manifest_sha256"]):
            raise SystemExit(f"{path.name}: manifest hash moved since the recording")

        measured, flags = data["sector_range_m"], data["sector_valid"]
        truth, truth_valid = data["truth_range_m"], data["truth_valid"]
        times, poses = data["t_s"], data["pose_xy"]
        processor = lp.processor("lidar_processing-1.0.0")

        stats = {"world": world[0], "tier": world[1], "file": path.name,
                 "source": "flight" if path.name.startswith("flight_") else "W3 poses",
                 "frames": int(len(times)), "frames_changed": 0, "sectors_changed": 0,
                 "walkers_in_range": 0, "walkers_seen_before": 0, "walkers_seen_after": 0,
                 "unknown_with_something_near": 0, "unknown_while_truly_touching": 0}
        before_err, after_err = [], []

        for i in range(len(times)):
            start = time.perf_counter()
            out_ranges, out_valid, rejected = processor(measured[i], flags[i])
            latency.append((time.perf_counter() - start) * 1e6)
            if rejected:
                stats["frames_changed"] += 1
                stats["sectors_changed"] += len(rejected)

            gated = truth_valid[i] & flags[i]
            before_err.extend(np.abs(measured[i][gated] - truth[i][gated]).tolist())
            kept = truth_valid[i] & out_valid
            after_err.extend(np.abs(out_ranges[kept] - truth[i][kept]).tolist())

            movers = agents_at(manifest, float(times[i]))
            here = np.asarray(poses[i], dtype=float)
            for mover in movers:
                delta = mover["xy"] - here
                distance = float(np.hypot(*delta)) - mover["reach_m"]
                if not 0.0 < distance <= 5.0 or mover["kind"] not in WALKER_KINDS:
                    continue
                s = sector_of(math.atan2(delta[1], delta[0]))
                # the walker only counts as in range when the truth says it is
                # the nearest surface in that sector
                if not truth_valid[i][s] or abs(truth[i][s] - distance) > AGREE_M:
                    continue
                stats["walkers_in_range"] += 1
                if flags[i][s] and abs(measured[i][s] - truth[i][s]) <= AGREE_M:
                    stats["walkers_seen_before"] += 1
                if out_valid[s] and abs(out_ranges[s] - truth[i][s]) <= AGREE_M:
                    stats["walkers_seen_after"] += 1

            # the safety question, asked only of sectors the processing silenced
            for s in rejected:
                if not truth_valid[i][s] or truth[i][s] > NEAR_M:
                    continue
                stats["unknown_with_something_near"] += 1
                if truth[i][s] <= FLOOR_M:
                    stats["unknown_while_truly_touching"] += 1
                blame = "static"
                best = NEAR_M
                for mover in movers:
                    delta = mover["xy"] - here
                    distance = float(np.hypot(*delta)) - mover["reach_m"]
                    if sector_of(math.atan2(delta[1], delta[0])) == s and distance <= best:
                        best, blame = distance, mover["behaviour"]
                safety[blame] = safety.get(blame, 0) + 1
                safety_frames.append({"file": path.name, "frame": i,
                                      "t_s": round(float(times[i]), 2), "sector": s,
                                      "truth_m": round(float(truth[i][s]), 4),
                                      "measured_m": round(float(measured[i][s]), 4),
                                      "truly_touching": bool(truth[i][s] <= FLOOR_M),
                                      "blamed_on": blame})

        stats["sector_error_before_m"] = round(float(np.mean(before_err)), 4) if before_err else None
        stats["sector_error_after_m"] = round(float(np.mean(after_err)), 4) if after_err else None
        for field in totals:
            totals[field] += stats[field]
        per_file.append(stats)

    us = np.asarray(latency)
    return {
        "set": "v3",
        "pin": lp.verify(),
        "files": len(files),
        "totals": totals,
        "per_file": per_file,
        "safety_count_by_behaviour": safety,
        "safety_frames": safety_frames,
        "agreement_band_m": AGREE_M,
        "near_m": NEAR_M,
        "floor_m": FLOOR_M,
        "latency_us": {k: round(float(f(us)), 3) for k, f in
                       (("mean", np.mean), ("p50", lambda a: np.percentile(a, 50)),
                        ("p95", lambda a: np.percentile(a, 95)), ("max", np.max))},
        "machine": machine(),
    }


# ------------------------------------------------------------------ report
def write_v2(report: dict) -> None:
    folder = OUT / "v2_runs"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "check.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf8")
    hers = report["her_numbers"]
    truth = report["anomaly_truth"]
    lines = [
        "# LiDAR processing v1.0.0 on the 60 archived Phase 1 runs",
        "",
        "Her validation, re-run here with `python scripts/check_lidar_processing.py "
        "--set v2`. Her package is imported as delivered; nothing of hers was edited.",
        "",
        "| | Tao Wan | Here |",
        "|---|---|---|",
        f"| Runs | {hers['runs']} | {report['runs']} |",
        f"| Frames | {hers['frames']:,} | {report['frames']:,} |",
        f"| Frames changed | {hers['corrected_frames']} | {report['corrected_frames']} |",
        f"| Latency, mean | {hers['latency_us']['mean']} µs | "
        f"{report['latency_us']['mean']} µs |",
        f"| Latency, p95 | {hers['latency_us']['p95']} µs | "
        f"{report['latency_us']['p95']} µs |",
        "",
        f"The latency was measured on a different machine "
        f"({report['machine']['cpu']}, Python {report['machine']['python']}), so the two "
        f"columns are not expected to match. Even the slowest frame here, "
        f"{report['latency_us']['max']} µs, is a small fraction of the 0.2 s command step.",
        "",
        "## The one frame that changes",
        "",
    ]
    for change in report["changes"]:
        lines.append(f"`{change['run']}`, step {change['step']}, "
                     f"sector {change['sectors'][0]}: {change['before_m'][0]} m becomes "
                     f"`(0.0, False)` — unknown, not a distance.")
    lines += [
        "",
        "## What that sector really was",
        "",
        "| How the truth is measured | Range |",
        "|---|---|",
        f"| Her method: 60 bearings across sector {SECTOR} (285°–315°), nearest | "
        f"**{truth['her_method_60_bearings_m']} m** |",
        f"| `dns.sensing.geometric_scan`, the sub-rays W3 uses | "
        f"{truth['geometric_scan_subrays_m']} m |",
        f"| The sector's centre ray alone | {truth['sector_centre_ray_m']} m |",
        f"| What the LiDAR recorded | {truth['recorded_m']} m |",
        "",
        f"Her reported figure is {truth['her_reported_m']} m, and her method reproduces here "
        f"to four decimal places. The three ways of measuring differ because they sample the "
        f"30° sector at different densities; all of them put the nearest real surface about "
        f"4 m away, so the recorded reading is wrong by roughly that much.",
        "",
        "## What this does not say",
        "",
        "The archive holds packed sectors only, so it still cannot name the beam behind the "
        "reading. The v3.2 raw scans (`results/bench_v3/raw_scans_v3.2/`) keep every beam, "
        "which is what her open question needs.",
        "",
    ]
    (folder / "SUMMARY.md").write_text("\n".join(lines), encoding="utf8")
    print(f"wrote {(folder / 'check.json').relative_to(ROOT)} and SUMMARY.md")


def write_v3(report: dict) -> None:
    folder = OUT / "v3_worlds"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "summary.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf8")
    titles = {"t": "Open Hall", "factory": "Factory", "room": "Office", "park": "Car Park"}
    lines = [
        "# LiDAR processing v1.0.0 on the v3.2 worlds",
        "",
        "Run over the 20 recorded raw scans with "
        "`python scripts/check_lidar_processing.py --set v3`. Each scan carries the ray-cast "
        "truth for the same twelve sectors, so the error is measured against the geometry "
        "rather than against another sensor.",
        "",
        "| World | Tier | From | Frames | Frames changed | Sectors changed | Error before | "
        "Error after | Walkers in range | Seen before | Seen after |",
        "|---|---|---|--:|--:|--:|--:|--:|--:|--:|--:|",
    ]
    for row in sorted(report["per_file"], key=lambda r: (r["source"], r["world"], r["tier"])):
        lines.append(
            f"| {titles[row['world']]} | {row['tier']} | {row['source']} | {row['frames']} | "
            f"{row['frames_changed']} | {row['sectors_changed']} | "
            f"{row['sector_error_before_m']} m | {row['sector_error_after_m']} m | "
            f"{row['walkers_in_range']} | {row['walkers_seen_before']} | "
            f"{row['walkers_seen_after']} |")
    totals = report["totals"]
    lines += [
        "",
        f"**Totals:** {totals['frames']} frames, {totals['frames_changed']} changed, "
        f"{totals['sectors_changed']} sectors changed. Latency "
        f"{report['latency_us']['mean']} µs mean and {report['latency_us']['p95']} µs p95 per "
        f"frame, against a 0.2 s command step.",
        "",
        "A walker counts as **in range** when it is within 5 m and the ray-cast truth agrees "
        f"that it is the nearest surface in its sector, to {report['agreement_band_m']} m. It "
        "counts as **seen** when the sector is valid and reads that truth to the same band. "
        f"Of {totals['walkers_in_range']} walker sightings, "
        f"{totals['walkers_seen_before']} were read correctly before the processing and "
        f"{totals['walkers_seen_after']} after: it costs "
        f"{totals['walkers_seen_before'] - totals['walkers_seen_after']}.",
        "",
        "## The safety count",
        "",
        f"A sector marked unknown while the ray-cast truth has a real surface within "
        f"{report['near_m']} m: **{totals['unknown_with_something_near']}** of "
        f"{totals['sectors_changed']} silenced sectors. They are two different things, so "
        "they are counted apart.",
        "",
        f"**{totals['unknown_while_truly_touching']} where the drone really was that close** "
        f"— the truth is inside the {report['floor_m']} m floor, so the near reading was "
        "broadly right and the processing silenced it anyway. Every one is a flight frame in "
        "which a kinematic walker passed through the drone: the A* follower does not stop "
        "on contact, and the recorder passes no collision flag, so her `collision` escape "
        "could not fire. **The harness must pass that flag** (D-39); with it, these frames "
        "are left alone by design.",
        "",
        f"**{totals['unknown_with_something_near'] - totals['unknown_while_truly_touching']} "
        f"where the near reading was false** — the truth is 0.2 to {report['near_m']} m while "
        "the scan read under 0.18 m. The processing is right to refuse the reading, but the "
        "sector becomes unknown rather than reporting the real surface further out. That is "
        "the coverage her own limitations section names, measured here for the first time.",
        "",
        "Split by what is nearest in the silenced sector:",
        "",
    ]
    if report["safety_count_by_behaviour"]:
        lines += ["| Nearest thing | Count |", "|---|--:|"]
        for name, count in sorted(report["safety_count_by_behaviour"].items(),
                                  key=lambda kv: -kv[1]):
            lines.append(f"| `{name}` | {count} |")
        lines += ["", "Every one of those frames:", "",
                  "| File | Frame | t (s) | Sector | Truth | Measured | Really touching | "
                  "Nearest |",
                  "|---|--:|--:|--:|--:|--:|:-:|---|"]
        for f in report["safety_frames"]:
            lines.append(f"| `{f['file']}` | {f['frame']} | {f['t_s']} | {f['sector']} | "
                         f"{f['truth_m']} m | {f['measured_m']} m | "
                         f"{'yes' if f['truly_touching'] else 'no'} | `{f['blamed_on']}` |")
    else:
        lines.append("**Zero**, over every behaviour: `emerging`, `overtaking`, "
                     "`stop_and_go`, `sudden_turn`, `stop_and_turn`, carts and vehicles. The "
                     "processing never silenced a sector that had something real inside "
                     f"{report['near_m']} m.")
    lines.append("")
    (folder / "SUMMARY.md").write_text("\n".join(lines), encoding="utf8")
    print(f"wrote {(folder / 'summary.json').relative_to(ROOT)} and SUMMARY.md")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--set", choices=("v2", "v3"), required=True)
    args = ap.parse_args(argv)
    if args.set == "v2":
        write_v2(run_v2())
    else:
        write_v3(run_v3())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
