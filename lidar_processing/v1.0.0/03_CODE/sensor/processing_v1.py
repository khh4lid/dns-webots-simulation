"""LiDAR Processing v1.0 — targeted correction of implausible near returns.

Owner: hy (LiDAR processing, sensor validation, integration).

Design rule (Phase 2 evidence): add only what the anomaly justifies. No noise
filter (configured noise = 0.0), no sector boundary rewrite (binning verified
correct), no generic smoothing. Two checks are implemented:

1. ``self_return_floor`` — a valid sector nearer than the airframe collision
   radius cannot be a real obstacle: ``DnsQuadcopter.proto`` gives
   ``collisionRadius = 0.18 m`` and ``navigation.RADIUS = 0.18``. A return at
   0.0536 m is inside the drone's own bounding cylinder. The earlier 0.075 m
   mount produced exactly this kind of self-return at 0.177 m (PROTO comment).
2. ``temporal_spike`` — a sector that drops from a settled value to below the
   floor in one 0.2 s command step, with no collision flag, is a transient.
   The previous frame is already in the PPO observation contract, so this costs
   no extra sensor and no extra data path.

Both rules mark the sector **unknown** ``(0.0, False)``. They never substitute an
invented distance, and they leave every other sector bit-for-bit unchanged.
This module wraps the *existing* ``dns/sensing.lidar_scan`` output — it does not
replace Spencer's ``pack_scan`` or patch Khaled's environment.

Version: 1.0.0 (``sensor/CHANGELOG.md``).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

__version__ = "1.0.0"

#: Source: protos/DnsQuadcopter.proto (collisionRadius) and navigation.RADIUS.
COLLISION_RADIUS_M = 0.18
DT_S = 0.2


@dataclass(frozen=True)
class CorrectionConfig:
    """Thresholds for the two evidence-backed corrections.

    ``self_return_floor_m`` defaults to the airframe collision radius. It must
    not exceed it: a larger value would discard genuine near obstacles.
    """

    self_return_floor_m: float = COLLISION_RADIUS_M
    temporal_jump_m: float = 0.6
    min_settled_prev_m: float = 0.5
    collision_radius_m: float = COLLISION_RADIUS_M

    def validate(self) -> None:
        if not 0 < self.self_return_floor_m <= self.collision_radius_m:
            raise ValueError("self_return_floor_m must be in (0, collision_radius_m]")
        if self.temporal_jump_m <= 0:
            raise ValueError("temporal_jump_m must be positive")


@dataclass
class CorrectionResult:
    ranges_m: np.ndarray
    valid: np.ndarray
    rejected_sectors: list[int]
    reasons: dict[int, str]


def correct_sectors(ranges: Any, valid: Any, previous_ranges: Any | None = None,
                    previous_valid: Any | None = None, collision: bool = False,
                    config: CorrectionConfig | None = None) -> CorrectionResult:
    """Apply v1.0 corrections to one already-packed 12-sector frame.

    Parameters are the output of the existing ``dns.sensing.lidar_scan`` (or
    the archived ``sector_ranges_m`` / ``sector_valid``). The previous frame is
    optional; when absent only the self-return floor applies.
    """
    cfg = config or CorrectionConfig()
    cfg.validate()
    r = np.asarray(ranges, dtype=float).copy()
    v = np.asarray(valid, dtype=bool).copy()
    if r.shape != v.shape or r.ndim != 1:
        raise ValueError("ranges and valid must be equal-length 1-D vectors")

    if previous_ranges is not None and previous_valid is not None:
        pr, pv = np.asarray(previous_ranges, dtype=float), np.asarray(previous_valid, dtype=bool)
        if pr.shape != r.shape or pv.shape != v.shape:
            raise ValueError("previous frame must have the same shape")

    reasons: dict[int, str] = {}
    for i in range(len(r)):
        if not v[i]:
            continue                      # already unknown; nothing to correct
        if collision:
            continue                      # a real contact explains a near return

        near = r[i] < cfg.self_return_floor_m
        spike = False
        if near and previous_ranges is not None and previous_valid is not None and pv[i]:
            spike = (pr[i] >= cfg.min_settled_prev_m
                     and pr[i] - r[i] >= cfg.temporal_jump_m)

        if near and (spike or previous_ranges is None):
            reasons[i] = ("self_return_and_temporal_spike" if spike
                          else "self_return_floor_no_history")
            r[i], v[i] = 0.0, False

    return CorrectionResult(ranges_m=r, valid=v,
                            rejected_sectors=sorted(reasons), reasons=reasons)


def correct_frame_dict(frame: dict, previous: dict | None = None,
                       config: CorrectionConfig | None = None) -> dict:
    """Convenience wrapper for serialised frames in the handoff schema."""
    out = dict(frame)
    result = correct_sectors(
        frame["ranges"], frame["valid"],
        previous["ranges"] if previous else None,
        previous["valid"] if previous else None,
        bool(frame.get("collision", False)), config,
    )
    out["ranges"] = result.ranges_m.tolist()
    out["valid"] = result.valid.tolist()
    return out
