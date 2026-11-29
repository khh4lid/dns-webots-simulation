"""Fetch the Webots PROTO files at tag R2025a, for asset verification.

Why this exists
---------------
A Webots *installation* need not contain the PROTO sources, and the R2025a
Windows install contains none, so
``python -m benchworlds --verify-assets "$env:WEBOTS_HOME"`` can never pass
there. The PROTO interfaces still have to be checked against the real upstream
files, so this script makes a tiny sparse checkout of just
``projects/**/*.proto`` at the release tag and leaves it **outside** the
repository. 853 upstream files are never committed here.

Usage::

    python scripts/fetch_webots_protos.py            # clone or update
    python scripts/fetch_webots_protos.py --where    # print the path only
    python -m benchworlds --verify-assets-tag        # then verify

Set ``DNS_WEBOTS_SRC`` to put the checkout somewhere else.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds.assets import (  # noqa: E402
    SRC_ENV_VAR, WEBOTS_COMMIT, WEBOTS_RELEASE, tag_source_dir,
)

REPO = "https://github.com/cyberbotics/webots.git"
SPARSE_PATTERN = "/projects/**/*.proto"


def run(args: list[str], cwd: Path | None = None) -> subprocess.CompletedProcess:
    print("  $ " + " ".join(args), flush=True)
    return subprocess.run(args, cwd=None if cwd is None else str(cwd),
                          check=True, text=True)


def fetch(destination: Path) -> Path:
    """Clone or refresh the sparse checkout. Safe to re-run."""
    if (destination / ".git").is_dir():
        print(f"[fetch] refreshing {destination}")
        run(["git", "sparse-checkout", "set", SPARSE_PATTERN], cwd=destination)
        run(["git", "checkout"], cwd=destination)
    else:
        print(f"[fetch] cloning {REPO} at {WEBOTS_RELEASE} into {destination}")
        destination.parent.mkdir(parents=True, exist_ok=True)
        # blob:none keeps the download to the trees plus the .proto blobs the
        # sparse pattern actually needs; depth 1 skips the history.
        run(["git", "clone", "--filter=blob:none", "--no-checkout", "--depth", "1",
             "--branch", WEBOTS_RELEASE, REPO, str(destination)])
        run(["git", "sparse-checkout", "init", "--no-cone"], cwd=destination)
        run(["git", "sparse-checkout", "set", SPARSE_PATTERN], cwd=destination)
        run(["git", "checkout"], cwd=destination)
    return destination


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--where", action="store_true",
                        help="print the checkout path and exit")
    args = parser.parse_args(argv)

    destination = tag_source_dir()
    if args.where:
        print(destination)
        return 0

    fetch(destination)

    head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=str(destination),
                          capture_output=True, text=True).stdout.strip()
    count = sum(1 for _ in destination.rglob("*.proto"))
    print(f"\n[fetch] {count} PROTO files at {destination}")
    print(f"[fetch] HEAD        {head}")
    print(f"[fetch] table pins  {WEBOTS_COMMIT}")
    if head != WEBOTS_COMMIT:
        print(f"[fetch] WARNING: HEAD is not the commit benchworlds/assets.py pins. "
              f"Re-verify the table and update WEBOTS_COMMIT if {WEBOTS_RELEASE} moved.")
        return 1
    print(f"[fetch] ok -- matches the pinned commit. "
          f"Now run: python -m benchworlds --verify-assets-tag")
    print(f"[fetch] ({SRC_ENV_VAR} overrides this location.)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
