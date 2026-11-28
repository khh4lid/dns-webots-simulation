"""Re-analyse the success rates published by the TVT 2026 benchmark.

H. Wang, F. Zhou and Q. Wu, IEEE Trans. Veh. Technol. 75(3), 4019-4031 (2026),
DOI 10.1109/TVT.2025.3614493. Tables IV (static scenes) and V (dynamic
scenes), p. 10 of the author version. Only the success-rate column (SusRate)
is used; the reward columns are not comparable across methods (p. 9).

The paper reports rates without intervals. Its protocol is 300 test episodes
per method and scene, and 50 for the human testers (p. 9). This script turns
each rate back into a count, attaches a Wilson 95 % interval, flags rates
that no count out of n reproduces at the printed precision, and tests the
paper's main comparisons with Newcombe's interval for a difference of two
proportions.

Run::

    python scripts/benchmark_reanalysis.py

Writes ``results/benchmark_tvt2025/published_success_rates.csv`` (the numbers
as printed, with their table) and ``results/benchmark_tvt2025/reanalysis.csv``.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "benchmark_tvt2025"
SCENES = ("Factory", "Room", "T", "Park")
Z = 1.959963984540054

#: SusRate as printed in Table IV (static) and Table V (dynamic).
STATIC = {
    "Navdream": (0.72, 0.663, 0.94, 1.0),
    "NavRL": (0.98, 1.0, 1.0, 1.0),
    "SAC": (0.317, 0.167, 0.393, 0.777),
    "D3QN": (0.253, 0.103, 0.297, 0.083),
    "B-spline": (0.987, 1.0, 1.0, 1.0),
    "Human": (1.0, 1.0, 1.0, 1.0),
    "Ours": (0.993, 1.0, 1.0, 1.0),
}
DYNAMIC = {
    "Navdream": (0.457, 0.437, 0.683, 0.85),
    "NavRL": (0.637, 0.683, 0.647, 0.843),
    "SAC": (0.297, 0.103, 0.317, 0.654),
    "D3QN": (0.203, 0.067, 0.177, 0.133),
    "B-spline": (0.393, 0.71, 0.477, 0.643),
    "Human": (0.700, 0.660, 0.740, 0.76),
    "Ours (a=0.5)": (0.723, 0.766, 0.793, 0.853),
    "Ours (a=0.2)": (0.76, 0.847, 0.807, 0.877),
    "Ours (a=0.1)": (0.85, 0.863, 0.877, 0.907),
    "Ours (a=0.05)": (0.823, 0.877, 0.877, 0.877),
    "Ours (a=0.0)": (0.683, 0.813, 0.793, 0.840),
}

#: The comparisons the paper's text draws from Table V.
COMPARISONS = [("Ours (a=0.1)", "NavRL"), ("Ours (a=0.1)", "Navdream"),
               ("Ours (a=0.1)", "Human"), ("Ours (a=0.1)", "B-spline"),
               ("Ours (a=0.1)", "Ours (a=0.05)"), ("Ours (a=0.1)", "Ours (a=0.2)"),
               ("Ours (a=0.1)", "Ours (a=0.0)")]


def n_for(method: str) -> int:
    return 50 if method == "Human" else 300


def wilson(k: int, n: int) -> tuple[float, float]:
    p = k / n
    centre = (p + Z * Z / (2 * n)) / (1 + Z * Z / n)
    half = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / (1 + Z * Z / n)
    return max(0.0, centre - half), min(1.0, centre + half)


def count(rate: float, n: int) -> tuple[int, bool]:
    """Nearest count, and whether k/n prints as the published rate."""
    k = round(rate * n)
    decimals = len(f"{rate}".split(".")[1]) if "." in f"{rate}" else 0
    return k, round(k / n, decimals) == round(rate, decimals)


def newcombe(k1, n1, k2, n2) -> tuple[float, float]:
    """Newcombe (1998) hybrid score interval for p1 - p2."""
    p1, p2 = k1 / n1, k2 / n2
    l1, u1 = wilson(k1, n1)
    l2, u2 = wilson(k2, n2)
    d = p1 - p2
    return (d - math.sqrt((p1 - l1) ** 2 + (u2 - p2) ** 2),
            d + math.sqrt((u1 - p1) ** 2 + (p2 - l2) ** 2))


def z_test(k1, n1, k2, n2) -> float:
    """Two-sided p-value of the pooled two-proportion z-test."""
    pooled = (k1 + k2) / (n1 + n2)
    se = math.sqrt(pooled * (1 - pooled) * (1 / n1 + 1 / n2))
    if se == 0:
        return 1.0
    z = abs(k1 / n1 - k2 / n2) / se
    return math.erfc(z / math.sqrt(2))


def holm(pvalues: list[float]) -> list[float]:
    """Holm-Bonferroni adjusted p-values, in the input order."""
    order = sorted(range(len(pvalues)), key=lambda i: pvalues[i])
    adjusted, running = [0.0] * len(pvalues), 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (len(pvalues) - rank) * pvalues[i]))
        adjusted[i] = running
    return adjusted


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for table, data in (("IV (static)", STATIC), ("V (dynamic)", DYNAMIC)):
        for method, rates in data.items():
            for scene, rate in zip(SCENES, rates):
                n = n_for(method)
                k, exact = count(rate, n)
                lo, hi = wilson(k, n)
                rows.append({"table": table, "method": method, "scene": scene,
                             "published_rate": rate, "n": n, "count": k,
                             "count_reproduces_rate": exact,
                             "wilson_low": round(lo, 3), "wilson_high": round(hi, 3)})
    with (OUT / "published_success_rates.csv").open("w", newline="", encoding="utf8") as fh:
        writer = csv.DictWriter(fh, fieldnames=["table", "method", "scene", "published_rate", "n"])
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r[k] for k in ("table", "method", "scene", "published_rate", "n")})

    comparisons = []
    dynamic = {(r["method"], r["scene"]): r for r in rows if r["table"] == "V (dynamic)"}
    for a, b in COMPARISONS:
        for scene in SCENES:
            ra, rb = dynamic[(a, scene)], dynamic[(b, scene)]
            lo, hi = newcombe(ra["count"], ra["n"], rb["count"], rb["n"])
            comparisons.append({"scene": scene, "a": a, "b": b,
                                "difference": round(ra["count"] / ra["n"] - rb["count"] / rb["n"], 3),
                                "ci_low": round(lo, 3), "ci_high": round(hi, 3),
                                "separated_at_95": lo > 0 or hi < 0,
                                "p_value": z_test(ra["count"], ra["n"], rb["count"], rb["n"])})
    for c, adj in zip(comparisons, holm([c["p_value"] for c in comparisons])):
        c["p_value"] = round(c["p_value"], 5)
        c["p_holm"] = round(adj, 5)
        c["significant_after_holm"] = adj < 0.05
    with (OUT / "reanalysis.csv").open("w", newline="", encoding="utf8") as fh:
        fields = ["table", "method", "scene", "published_rate", "n", "count",
                  "count_reproduces_rate", "wilson_low", "wilson_high"]
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    with (OUT / "comparisons.csv").open("w", newline="", encoding="utf8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(comparisons[0]))
        writer.writeheader()
        writer.writerows(comparisons)

    bad = [r for r in rows if not r["count_reproduces_rate"]]
    print(f"{len(rows)} published rates; {len(bad)} not reproducible as k/n:")
    for r in bad:
        print(f"  {r['table']} {r['method']} {r['scene']}: {r['published_rate']} (n = {r['n']})")
    saturated = [r for r in rows if r["table"] == "IV (static)" and r["published_rate"] >= 0.98]
    print(f"static cells at or above 0.98: {len(saturated)} of {len(STATIC) * 4}")
    print("\ndynamic-scene comparisons (Newcombe 95 % interval of the difference):")
    for c in comparisons:
        flag = "separated" if c["separated_at_95"] else "NOT separated"
        holm_flag = "holds after Holm" if c["significant_after_holm"] else "not after Holm"
        print(f"  {c['scene']:8s} {c['a']} - {c['b']}: {c['difference']:+.3f} "
              f"[{c['ci_low']:+.3f}, {c['ci_high']:+.3f}]  {flag}; p {c['p_value']:.4f}, "
              f"Holm {c['p_holm']:.4f} ({holm_flag})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
