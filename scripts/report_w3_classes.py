"""Per-asset-class W3 table: how closely the real scan matches the reference.

W3 asks whether what the drone can hit is what the LiDAR sees. The answer is
not one number: it depends on the body. A wall we draw ourselves as a box is
exactly a box to both the sensor and the reference, while a Webots mesh (a
pedestrian, a van, a door with its frame) is only approximated by the
footprint the manifest records. This table separates the two so a failing
class can be fixed or moved out of reach, rather than hidden in an average.

It is also Tao's sensor-validation table (§16.3).

Usage::

    python scripts/report_w3_classes.py
    python scripts/report_w3_classes.py --limit 0.05
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

#: Set by main() from --validation, so v3.1's folder stays the record of v3.1.
VALIDATION = PROJECT_ROOT / "results" / "bench_v3" / "validation"
OUT_MD = VALIDATION / "W3_BY_CLASS.md"
OUT_CSV = VALIDATION / "w3_by_class.csv"

#: How each class is built, which is what decides whether W3 can pass.
#: People keep the 0.30 m cylinder and are exempt from the threshold; the bias
#: is reported instead (F1, and Khaled's ruling). A Webots Pedestrian measures
#: 0.30 m across the shoulders and 0.12 m front to back, so the cylinder is the
#: fair envelope and the difference is a known bias in the reference.
EXEMPT = {"pedestrian"}
#: A mesh class between the limit and this is recorded as a documented residual
#: rather than a failure; above it, the class is fixed or taken out of reach.
DOCUMENTED_M = 0.08

ORIGIN = {
    "wall": "box we draw", "rack": "box we draw", "pillar": "box we draw",
    "panel": "box we draw", "shelf": "box we draw", "floor": "box we draw",
    "door": "box we draw (leaf flush in frame, flat pull plate)",
    "furniture": "box we draw (fridge and cabinets)",
    "storage": "box we draw (pallet slabs) plus Webots carton and barrel meshes",
    "vehicle": "Webots MercedesBenzSprinterSimple mesh, parked",
    "van": "the same Sprinter mesh, moving (scene director)",
    "bus": "box we draw, moving (scene director)",
    "cage": "box we draw, moving (roll cage)",
    "scooter": "box we draw, moving (scooter and rider)",
    "cart": "box we draw, moving (deck, flush load, wheels below the band)",
    "pedestrian": "Webots Pedestrian mesh (a human, not a cylinder)",
}


def gather() -> dict[str, dict]:
    rows: dict[str, dict] = {}
    for path in sorted(VALIDATION.glob("*.json")):
        document = json.loads(path.read_text(encoding="utf8"))
        # The folder also holds flights.json, which is a list of recording
        # flights rather than a world's sessions.
        if not isinstance(document, dict):
            continue
        for session in document.get("sessions", []):
            w3 = session.get("W3")
            if not isinstance(w3, dict):
                continue
            for kind, stats in (w3.get("per_class") or {}).items():
                row = rows.setdefault(kind, {"beams": 0, "weighted": 0.0,
                                             "worst": 0.0, "worlds": set()})
                row["beams"] += stats["beams"]
                row["weighted"] += stats["mean_abs_m"] * stats["beams"]
                row["worst"] = max(row["worst"], stats["mean_abs_m"])
                row["worlds"].add(document["title"])
    for row in rows.values():
        row["mean"] = row["weighted"] / row["beams"] if row["beams"] else float("nan")
    return rows


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--limit", type=float, default=0.05)
    parser.add_argument("--validation", type=Path, default=None,
                        help="the validation folder to read; defaults to "
                             "results/bench_v3/validation")
    args = parser.parse_args(argv)
    global VALIDATION, OUT_MD, OUT_CSV
    if args.validation is not None:
        VALIDATION = (args.validation if args.validation.is_absolute()
                      else (PROJECT_ROOT / args.validation))
        OUT_MD = VALIDATION / "W3_BY_CLASS.md"
        OUT_CSV = VALIDATION / "w3_by_class.csv"

    rows = gather()
    if not rows:
        print(f"no W3 results under {VALIDATION}. Run scripts/validate_worlds_v3.py first.")
        return 1

    order = sorted(rows, key=lambda k: -rows[k]["mean"])
    lines = ["# W3 by asset class", "",
             f"Mean absolute per-beam error between the 720-beam Webots scan and "
             f"`dns.sensing.cast_rays` over the manifest geometry. Limit "
             f"{args.limit} m (v2 reached 0.048 m).", "",
             "| Asset class | mean (m) | worst world mean (m) | beams | verdict | how it is built |",
             "|---|---|---|---|---|---|"]
    csv = ["asset_class,mean_abs_m,worst_world_mean_m,beams,verdict,origin"]
    for kind in order:
        row = rows[kind]
        ok = row["mean"] <= args.limit
        if kind in EXEMPT:
            verdict = "exempt, bias reported"
        elif ok:
            verdict = "pass"
        elif row["mean"] <= DOCUMENTED_M:
            verdict = f"residual, documented (<= {DOCUMENTED_M} m)"
        else:
            verdict = "**over the limit**"
        origin = ORIGIN.get(kind, "unknown")
        lines.append(f"| `{kind}` | {row['mean']:.4f} | {row['worst']:.4f} | "
                     f"{row['beams']} | {verdict} | {origin} |")
        # The verdict can contain a comma ("exempt, bias reported"), so quote it.
        csv.append(f"{kind},{row['mean']:.4f},{row['worst']:.4f},{row['beams']},"
                   f"\"{verdict.strip('*')}\",\"{origin}\"")

    failing = [k for k in order if rows[k]["mean"] > DOCUMENTED_M and k not in EXEMPT]
    lines += ["", "## What this says", ""]
    if failing:
        lines.append("The reference ray-caster models each body as the box or cylinder "
                     "its manifest records, so a Webots mesh whose cross-section at "
                     "1.14 m is not that box cannot agree with it. That is why the "
                     "bodies which kept failing are now drawn by this generator "
                     "instead: pallet stacks, closed doors, fridges and the loaded "
                     "cart. What remains on a mesh either agrees already (the parked "
                     "Sprinter, cartons, barrels) or is reported as a bias (people).")
        lines.append("")
        lines.append(f"Over the limit: {', '.join('`' + k + '`' for k in failing)}.")
    else:
        lines.append("Every asset class is inside the limit.")

    OUT_MD.parent.mkdir(parents=True, exist_ok=True)
    OUT_MD.write_text("\n".join(lines) + "\n", encoding="utf8")
    OUT_CSV.write_text("\n".join(csv) + "\n", encoding="utf8")
    print("\n".join(lines))
    print(f"\nwrote {OUT_MD.relative_to(PROJECT_ROOT)} and "
          f"{OUT_CSV.relative_to(PROJECT_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
