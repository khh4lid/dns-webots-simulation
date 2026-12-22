"""Run the Webots checks W1-W7 over the v3 worlds and write the result files.

One Webots session per (world, tier) runs W1-W5 (``tests/client_validate_v3.py``);
W7 flies the A* follower in the ``static`` tier (``tests/client_follow_v3.py``).
W6 is the media record, read from what scripts/media/capture_preview.py left in
assets/worlds_v3: it is "pending" until those files exist, never a silent pass.

The Webots log is read **after** Webots exits, because it is only complete
then, and merged into W1: a world passes W1 only when the log is clean *and*
every declared node was built (D-4).

Results
-------
``results/bench_v3/validation/<world>.json``   one file per world, every tier
``results/bench_v3/validation/raw/*.json``     the per-session detail
``results/bench_v3/validation/SUMMARY.md``     the table for WORLDS_V3.md

Usage::

    python scripts/validate_worlds_v3.py                      # all worlds, all tiers
    python scripts/validate_worlds_v3.py --worlds t --tiers static
    python scripts/validate_worlds_v3.py --skip-w7
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds.designs import DESIGNS, TIERS                 # noqa: E402

#: Set by main() from --out-dir, so v3.1's folder stays the record of v3.1.
OUT_DIR = PROJECT_ROOT / "results" / "bench_v3" / "validation"
RAW_DIR = OUT_DIR / "raw"
#: Where the 720-beam scans go when --raw-scan-dir is given (Step 7).
SCAN_DIR: Path | None = None
WEBOTS_LOG = PROJECT_ROOT / "results" / "webots.log"

#: Lines in the Webots log that mean a world did not load as written.
LOG_BAD = re.compile(
    r"(?i)\b(error|warning|unknown field|not found|unresolved|cannot|failed|"
    r"skipped|missing|undefined)\b")
#: Noise that is not about this world.
LOG_IGNORE = re.compile(
    r"(?i)(pending until loading is done|forced termination|"
    r"terminated by the user|libpng warning)")


def stem(key: str, tier: str, seed: int) -> str:
    return f"BENCH3_{DESIGNS[key].title}_{tier}_s{seed:03d}"


def read_log() -> dict:
    """Error and warning lines Webots produced for the world just closed."""
    if not WEBOTS_LOG.is_file():
        return {"lines": [], "clean": True, "note": "no log file"}
    text = WEBOTS_LOG.read_text(encoding="utf8", errors="ignore")
    bad = [line.strip() for line in text.splitlines()
           if line.strip() and LOG_BAD.search(line) and not LOG_IGNORE.search(line)]
    return {"lines": bad[:20], "count": len(bad), "clean": not bad}


def run_client(client: str, world: Path, timeout: float, boot_wait: float,
               *client_args: str) -> tuple[int, str]:
    if WEBOTS_LOG.is_file():
        WEBOTS_LOG.unlink()
    # The "--" matters: without it argparse in with_webots.py tries to claim
    # the client's own --manifest/--out flags as its options and exits 2.
    command = [sys.executable, str(PROJECT_ROOT / "scripts" / "with_webots.py"),
               "--world", str(world), "--timeout", str(timeout),
               "--boot-wait", str(boot_wait),
               str(PROJECT_ROOT / "tests" / client), "--", *client_args]
    completed = subprocess.run(command, cwd=str(PROJECT_ROOT),
                               capture_output=True, text=True)
    return completed.returncode, completed.stdout + completed.stderr


def validate_one(key: str, tier: str, seed: int, timeout: float,
                 boot_wait: float) -> dict:
    name = stem(key, tier, seed)
    world = PROJECT_ROOT / "worlds" / f"{name}.wbt"
    manifest = PROJECT_ROOT / "config" / "benchmark_v3" / f"{name}.json"
    raw = RAW_DIR / f"{name}.json"
    if not world.is_file():
        return {"name": name, "error": f"missing world file {world.name}"}

    extra: list[str] = []
    if SCAN_DIR is not None:
        extra = ["--raw-scans", str(SCAN_DIR / f"w3_{name}.npz")]

    started = time.perf_counter()
    code, output = run_client("client_validate_v3.py", world, timeout, boot_wait,
                              "--manifest", str(manifest), "--out", str(raw),
                              *extra)
    elapsed = time.perf_counter() - started
    log = read_log()

    result: dict = {"name": name, "world": key, "tier": tier, "seed": seed,
                    "session_s": round(elapsed, 1), "client_exit": code,
                    "webots_log": log}
    if raw.is_file():
        result.update(json.loads(raw.read_text(encoding="utf8")))
        # D-4: W1 needs the log as well as the node census.
        w1 = result.get("W1")
        if isinstance(w1, dict):
            if not log["clean"]:
                w1.setdefault("problems", []).append(
                    f"{log['count']} error/warning line(s) in results/webots.log")
            w1["log_clean"] = log["clean"]
            w1["pass"] = not w1.get("problems")
    else:
        result["error"] = "the client wrote no result file"
        result["output_tail"] = output[-1500:]
    return result


def follow_one(key: str, tier: str, seed: int, pairs: int, timeout: float,
               boot_wait: float, record: bool = False) -> dict:
    name = stem(key, tier, seed)
    world = PROJECT_ROOT / "worlds" / f"{name}.wbt"
    manifest = PROJECT_ROOT / "config" / "benchmark_v3" / f"{name}.json"
    raw = RAW_DIR / f"follow_{name}.json"
    if not world.is_file():
        return {"name": name, "error": f"missing world file {world.name}", "pass": False}
    extra: list[str] = []
    if record and SCAN_DIR is not None:
        extra = ["--raw-scans", str(SCAN_DIR / f"flight_{name}.npz")]
    code, output = run_client("client_follow_v3.py", world, timeout, boot_wait,
                              "--manifest", str(manifest), "--out", str(raw),
                              "--pairs", str(pairs), *extra)
    if raw.is_file():
        return json.loads(raw.read_text(encoding="utf8"))
    return {"name": name, "pass": False, "client_exit": code,
            "error": "the follower wrote no result file", "output_tail": output[-1500:]}


def verdict(sessions: list[dict], follows: list[dict]) -> dict:
    """Roll the per-tier sessions up into one W1-W7 verdict for a world."""
    def every(check: str) -> bool | None:
        states = [s[check].get("pass") for s in sessions if isinstance(s.get(check), dict)]
        return all(states) if states else None

    out = {check: every(check) for check in ("W1", "W2", "W3", "W4", "W5")}
    out["W6"] = None          # set by media_recorded() from the capture
    out["W7"] = (all(f.get("pass") for f in follows) if follows else None)
    return out


#: W6 is the media record: the files the capture step must have produced for a
#: world. Checked by name and by being non-empty, because a silently blank
#: frame is the failure mode that matters.
W6_FILES = ("overview.jpg", "map3d.jpg", "topdown.jpg", "closeup.jpg", "tiers.jpg",
            "card.gif", "flight.gif", "hero.gif", "movers.gif", "points.gif",
            "stopturn.gif", "media.json")


def media_recorded(key: str) -> bool | None:
    """True when every W6 file for ``key`` exists and carries bytes."""
    folders = {"t": "1_open_hall", "factory": "2_factory",
               "room": "3_office", "park": "4_car_park"}
    folder = PROJECT_ROOT / "assets" / "worlds_v3" / folders.get(key, "")
    if not folder.is_dir():
        return None
    missing = [f for f in W6_FILES
               if not (folder / f).is_file() or (folder / f).stat().st_size == 0]
    return not missing


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worlds", nargs="+", default=sorted(DESIGNS))
    parser.add_argument("--tiers", nargs="+", default=list(TIERS))
    parser.add_argument("--seeds", nargs="+", type=int, default=[1])
    parser.add_argument("--w7-seeds", nargs="+", type=int, default=None,
                        help="seeds for the flown check; defaults to --seeds")
    parser.add_argument("--w7-pairs", type=int, default=3)
    parser.add_argument("--skip-w7", action="store_true")
    parser.add_argument("--timeout", type=float, default=900.0)
    parser.add_argument("--boot-wait", type=float, default=12.0)
    parser.add_argument("--out-dir", type=Path, default=None,
                        help="where the results go; defaults to "
                             "results/bench_v3/validation")
    parser.add_argument("--raw-scan-dir", type=Path, default=None,
                        help="record the 720-beam scans here, at the W3 poses and "
                             "on the flights named by --flight-tiers (Step 7)")
    parser.add_argument("--flight-tiers", nargs="*", default=[],
                        help="extra tiers to fly with raw-scan recording on. These "
                             "are recordings for the sensor team, not W7, which "
                             "stays on the static tier")
    args = parser.parse_args(argv)

    global OUT_DIR, RAW_DIR, SCAN_DIR
    if args.out_dir is not None:
        OUT_DIR = args.out_dir if args.out_dir.is_absolute() else (PROJECT_ROOT / args.out_dir)
        RAW_DIR = OUT_DIR / "raw"
    if args.raw_scan_dir is not None:
        SCAN_DIR = (args.raw_scan_dir if args.raw_scan_dir.is_absolute()
                    else (PROJECT_ROOT / args.raw_scan_dir))
        SCAN_DIR.mkdir(parents=True, exist_ok=True)

    RAW_DIR.mkdir(parents=True, exist_ok=True)
    table = {}
    flights: list[dict] = []
    for key in args.worlds:
        sessions, follows = [], []
        for seed in args.seeds:
            for tier in args.tiers:
                print(f"[validate] {key}/{tier}/s{seed:03d} ...", flush=True)
                session = validate_one(key, tier, seed, args.timeout, args.boot_wait)
                sessions.append(session)
                for check in ("W1", "W2", "W3", "W4", "W5"):
                    block = session.get(check)
                    if isinstance(block, dict):
                        state = "pass" if block.get("pass") else "FAIL"
                        extra = ""
                        if check == "W1":
                            extra = (f" nodes {block.get('built_root_nodes')}"
                                     f"/{block.get('declared_root_nodes')}")
                        if check == "W3":
                            extra = f" mean {block.get('mean_abs_m')} m"
                        if check == "W4":
                            extra = f" rtf {block.get('real_time_factor')}x"
                        print(f"    {check}: {state}{extra}", flush=True)
                        for problem in block.get("problems", [])[:4]:
                            print(f"        - {problem}", flush=True)
                    elif check in session:
                        print(f"    {check}: missing", flush=True)
                if session.get("error"):
                    print(f"    ERROR: {session['error']}", flush=True)
        if not args.skip_w7:
            for seed in (args.w7_seeds or args.seeds):
                print(f"[validate] {key}/static/s{seed:03d} W7 follower ...", flush=True)
                follow = follow_one(key, "static", seed, args.w7_pairs,
                                    args.timeout, args.boot_wait)
                follows.append(follow)
                print(f"    W7: {'pass' if follow.get('pass') else 'FAIL'} "
                      f"({follow.get('pairs_reached')}/{follow.get('pairs_flown')} reached)",
                      flush=True)
        # Recording flights for the sensor team. Not W7: these fly the tiers
        # that have movers, and what matters is the scan record, not whether
        # the follower reaches the goal -- walkers are kinematic, so a contact
        # does not stop the flight.
        for tier in args.flight_tiers:
            for seed in args.seeds:
                print(f"[validate] {key}/{tier}/s{seed:03d} recording flight ...",
                      flush=True)
                flight = follow_one(key, tier, seed, args.w7_pairs,
                                    args.timeout, args.boot_wait, record=True)
                scans = flight.get("raw_scans") or {}
                print(f"    flight: {flight.get('pairs_reached')}/"
                      f"{flight.get('pairs_flown')} reached, "
                      f"{scans.get('frames', 0)} frame(s) recorded", flush=True)
                flights.append(
                    {"world": key, "tier": tier, "seed": seed,
                     "pairs_flown": flight.get("pairs_flown"),
                     "pairs_reached": flight.get("pairs_reached"),
                     "outcomes": [r.get("outcome") for r in flight.get("runs", [])],
                     "raw_scans": scans})
                if follow.get("error"):
                    print(f"        - {follow['error']}", flush=True)

        checks = verdict(sessions, follows)
        checks["W6"] = media_recorded(key)
        document = {"world": key, "title": DESIGNS[key].title, "checks": checks,
                    "sessions": sessions, "follower": follows}
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / f"{key}.json").write_text(
            json.dumps(document, indent=1, sort_keys=True) + "\n", encoding="utf8")
        table[key] = checks
        print(f"[validate] wrote {(OUT_DIR / f'{key}.json').relative_to(PROJECT_ROOT)}",
              flush=True)

    mark = {True: "pass", False: "FAIL", None: "--"}
    lines = ["# Webots validation of the v3 worlds", "",
             "`--` means not run yet. W6 is filled in by the media step.", "",
             "| World | W1 | W2 | W3 | W4 | W5 | W6 | W7 |", "|---|---|---|---|---|---|---|---|"]
    for key, checks in table.items():
        cells = " | ".join(mark[checks[f"W{i}"]] for i in range(1, 8))
        lines.append(f"| {DESIGNS[key].title} | {cells} |")
    # W8 is one check on the drone, run in two static worlds, so it has no
    # per-world column. It is reported once, from its own file.
    w8_path = OUT_DIR / "w8.json"
    if w8_path.is_file():
        w8 = json.loads(w8_path.read_text(encoding="utf8"))
        lines += ["", f"**W8 ({mark[bool(w8.get('pass'))]}):** the drone's look is "
                      f"visual only. One check on the drone, run in two static "
                      f"worlds, so it has no per-world column. "
                      f"[`w8.json`](w8.json)"]
    if flights:
        lines += ["", "## Recording flights (for the sensor team, not W7)", "",
                  "The A* follower flown on the tiers that have movers, with the "
                  "720-beam scan recorded at every control step. Walkers are "
                  "kinematic, so a contact does not stop a flight; what matters "
                  "here is the scan record, not whether the goal was reached.", "",
                  "| World | Tier | Pairs reached | Frames | MB |",
                  "|---|---|---|---|---|"]
        for flight in flights:
            scans = flight.get("raw_scans") or {}
            size = scans.get("bytes")
            megabytes = f"{size / 1e6:.2f}" if size else "--"
            lines.append(f"| {DESIGNS[flight['world']].title} | {flight['tier']} | "
                         f"{flight.get('pairs_reached')}/{flight.get('pairs_flown')} | "
                         f"{scans.get('frames', 0)} | {megabytes} |")
        (OUT_DIR / "flights.json").write_text(
            json.dumps(flights, indent=1, sort_keys=True) + "\n", encoding="utf8")
    (OUT_DIR / "SUMMARY.md").write_text("\n".join(lines) + "\n", encoding="utf8")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
