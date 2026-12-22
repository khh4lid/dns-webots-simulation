"""Rewrite ``lidar_processing/SHA256SUMS`` from the files under it.

Run this only when a new version of a teammate's package is delivered. It is
not a fix for a mismatch: if ``dns/lidar_processing.py`` reports that a file has
changed, the delivered files were edited, which is what the pin exists to catch.

    python scripts/hash_lidar_processing.py
"""
from __future__ import annotations

import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "lidar_processing"
HEADER = [
    "# SHA-256 of every file Tao Wan delivered, as delivered.",
    "# Checked by dns/lidar_processing.py before the processing may run.",
    "# Rebuild: python scripts/hash_lidar_processing.py",
    "",
]


def main() -> int:
    lines = list(HEADER)
    count = 0
    for path in sorted(PACKAGE.rglob("*")):
        if not path.is_file() or path.name == "SHA256SUMS":
            continue
        if "__pycache__" in path.parts or path.suffix in {".pyc", ".pyo"}:
            continue
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        lines.append(f"{digest}  {path.relative_to(PACKAGE).as_posix()}")
        count += 1
    (PACKAGE / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf8")
    print(f"{count} files hashed -> lidar_processing/SHA256SUMS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
