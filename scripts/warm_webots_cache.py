"""Open each world once so Webots downloads and caches its assets (D-2).

The R2025a install carries no PROTO files, so a world names its assets by
absolute URL and the **first** open fetches them over the network. That first
open took over 240 s here, which would make any real-time-factor measurement
meaningless. This script pays that cost once, on purpose, and records it.

Webots caches the assets under
``%LOCALAPPDATA%\\Cyberbotics\\Webots\\cache\\assets``, so later opens are
offline and fast.

Usage::

    python scripts/warm_webots_cache.py                     # every BENCH3 world
    python scripts/warm_webots_cache.py --pattern "BENCH3_T_*"
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

PROBE = PROJECT_ROOT / "tests" / "client_cache_probe.py"
REPORT = PROJECT_ROOT / "results" / "bench_v3" / "cache_warmup.json"


def cache_dir() -> Path:
    base = os.environ.get("LOCALAPPDATA") or "~/.cache"
    return Path(base).expanduser() / "Cyberbotics" / "Webots" / "cache" / "assets"


def cache_state() -> tuple[int, float]:
    directory = cache_dir()
    if not directory.is_dir():
        return 0, 0.0
    files = list(directory.iterdir())
    return len(files), sum(f.stat().st_size for f in files) / 1e6


def warm(world: Path, timeout: float, boot_wait: float) -> dict:
    before_n, before_mb = cache_state()
    started = time.perf_counter()
    completed = subprocess.run(
        [sys.executable, str(PROJECT_ROOT / "scripts" / "with_webots.py"),
         "--world", str(world), "--timeout", str(timeout),
         "--boot-wait", str(boot_wait), str(PROBE)],
        cwd=str(PROJECT_ROOT), capture_output=True, text=True)
    elapsed = time.perf_counter() - started
    after_n, after_mb = cache_state()
    nodes = None
    for line in completed.stdout.splitlines():
        if line.startswith("PROBE nodes="):
            nodes = int(line.split("=", 1)[1])
    return {"world": world.name, "seconds": round(elapsed, 1),
            "exit_code": completed.returncode, "root_nodes": nodes,
            "cache_files_added": after_n - before_n,
            "cache_mb_added": round(after_mb - before_mb, 2),
            "cache_mb_total": round(after_mb, 2)}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pattern", default="BENCH3_*.wbt")
    parser.add_argument("--timeout", type=float, default=900.0)
    parser.add_argument("--boot-wait", type=float, default=20.0)
    args = parser.parse_args(argv)

    worlds = sorted((PROJECT_ROOT / "worlds").glob(args.pattern))
    if not worlds:
        print(f"no worlds match {args.pattern}")
        return 1
    print(f"[warm] {len(worlds)} worlds; cache starts at {cache_state()[0]} files, "
          f"{cache_state()[1]:.1f} MB")
    rows = []
    for world in worlds:
        row = warm(world, args.timeout, args.boot_wait)
        rows.append(row)
        print(f"[warm] {row['world']:<36} {row['seconds']:7.1f}s  "
              f"nodes={row['root_nodes']}  +{row['cache_files_added']} files "
              f"(+{row['cache_mb_added']} MB)", flush=True)

    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text(json.dumps({"worlds": rows}, indent=1) + "\n", encoding="utf8")
    cold = max((r["seconds"] for r in rows), default=0.0)
    print(f"[warm] slowest open {cold:.1f} s; cache now "
          f"{cache_state()[0]} files, {cache_state()[1]:.1f} MB")
    print(f"[warm] wrote {REPORT.relative_to(PROJECT_ROOT)}")
    return 0 if all(r["exit_code"] == 0 for r in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
