"""Build evidence/CLAIMS_EVIDENCE_PHASE2.csv: every Phase 2 number, traced.

Same columns and the same rule as ``scripts/make_claims.py`` for Phase 1:
values are read from the data files, never retyped. Phase 2 so far makes two
kinds of claim:

* about the benchmark paper's own numbers (``results/benchmark_tvt2025/``,
  written by ``scripts/benchmark_reanalysis.py``);
* about the v3 benchmark worlds (``config/benchmark_v3/`` manifests and the
  verified asset table in ``benchworlds/assets.py``).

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
