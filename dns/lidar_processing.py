"""The opt-in adapter for Tao Wan's LiDAR processing v1.0.0.

Her package lives under ``lidar_processing/v1.0.0/`` exactly as delivered. This
module is ours: it pins the version, refuses to run if any delivered file has
changed, holds the previous frame an episode at a time, and returns the same
twelve ``(range, valid)`` pairs ``dns.spencer_link.pack_scan`` produces.

Switch it on per run, never globally::

    from dns import sensing
    ranges, valid = sensing.lidar_scan(image, mapping)                    # today
    ranges, valid = sensing.lidar_scan(image, mapping,
                                       processing="lidar_processing-1.0.0")

``None`` is the default everywhere, so Phase 1 and ``reproduce.py`` are
untouched. See ``lidar_processing/README.md``.
"""
from __future__ import annotations

import hashlib
import importlib.util
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = PROJECT_ROOT / "lidar_processing"
SUMS = PACKAGE_ROOT / "SHA256SUMS"

#: The only processing this repository knows how to switch on. The name is
#: recorded in every evaluation record that used it.
NAME = "lidar_processing-1.0.0"
VERSION = "1.0.0"
CODE = PACKAGE_ROOT / "v1.0.0" / "03_CODE"


class ProcessingError(RuntimeError):
    """The pinned package is absent, the wrong version, or altered."""


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def recorded_hashes() -> dict[str, str]:
    """``SHA256SUMS`` as a mapping, in the usual ``<hash>  <path>`` form."""
    out: dict[str, str] = {}
    for line in SUMS.read_text(encoding="utf8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        value, _, name = line.partition("  ")
        out[name] = value
    return out


def verify() -> dict:
    """Check the pin. Raises :class:`ProcessingError` with what is wrong."""
    if not SUMS.is_file():
        raise ProcessingError(f"{SUMS.relative_to(PROJECT_ROOT)} is missing")
    recorded = recorded_hashes()
    if not recorded:
        raise ProcessingError("SHA256SUMS lists no files")
    changed, missing = [], []
    for name, value in sorted(recorded.items()):
        path = PACKAGE_ROOT / name
        if not path.is_file():
            missing.append(name)
        elif sha256(path) != value:
            changed.append(name)
    if missing or changed:
        raise ProcessingError(
            f"the delivered package does not match SHA256SUMS: "
            f"{len(changed)} changed, {len(missing)} missing "
            f"({', '.join(changed + missing)[:200]})")
    module = _load()
    if module.__version__ != VERSION:
        raise ProcessingError(
            f"processing reports version {module.__version__}, not {VERSION}")
    return {"name": NAME, "version": VERSION, "files": len(recorded),
            "sha256sums": sha256(SUMS)}


def _load():
    """Import her ``processing_v1`` by path, without putting it on sys.path."""
    key = "dns._lidar_processing_v1"
    if key in sys.modules:
        return sys.modules[key]
    target = CODE / "sensor" / "processing_v1.py"
    if not target.is_file():
        raise ProcessingError(f"{target} is missing")
    spec = importlib.util.spec_from_file_location(key, target)
    module = importlib.util.module_from_spec(spec)
    sys.modules[key] = module
    spec.loader.exec_module(module)
    return module


@dataclass
class Processor:
    """Her correction, with the previous frame held per episode.

    ``reset()`` drops the history, which is what an episode reset must do: the
    temporal rule compares consecutive 0.2 s steps and must not compare the
    first frame of one episode with the last of the previous one.
    """

    pin: dict
    _previous: tuple[np.ndarray, np.ndarray] | None = None

    def reset(self) -> None:
        self._previous = None

    def __call__(self, ranges, valid, collision: bool = False):
        correct = _load().correct_sectors
        previous = self._previous or (None, None)
        result = correct(ranges, valid, previous[0], previous[1], collision)
        self._previous = (np.asarray(ranges, dtype=float).copy(),
                          np.asarray(valid, dtype=bool).copy())
        return result.ranges_m, result.valid, result.rejected_sectors


def processor(name: str | None) -> Processor | None:
    """``None`` keeps today's behaviour; the pinned name returns the adapter."""
    if name is None:
        return None
    if name != NAME:
        raise ProcessingError(f"unknown processing {name!r}; this repository "
                              f"knows {NAME!r} only")
    return Processor(pin=verify())
