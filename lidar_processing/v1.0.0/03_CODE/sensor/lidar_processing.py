"""Raw Webots LiDAR range image -> 12 DNS sectors, with explicit validity.

Self-contained by design: numpy only. It implements the same contract as
``navigation.pack_scan`` (Spencer) and ``dns.sensing.lidar_scan`` (Khaled) but
imports neither, so the sensor owner can change, test and version this pipeline
without patching anyone else's environment. :func:`spencer_parity` is the
optional, runtime cross-check against the real functions when they are on the
path.

Encoding contract (``fixed-yaw-frd-sectors-v1``):

* a sector with at least one valid beam -> ``(nearest_m, True)``
* a sector whose beams all returned Webots ``inf`` -> ``(5.0, True)``
  ("observed clear to max range")
* a sector with no valid beam -> ``(0.0, False)`` (*unknown*; never a near obstacle)

Version: 1.0.0. See ``sensor/CHANGELOG.md``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, asdict
from typing import Any

import numpy as np

__version__ = "1.0.0"

#: Mirrors of the shared constants. Deliberately local: this module must load
#: without Spencer's package. ``spencer_parity`` proves they still agree.
SECTORS = 12
RANGE_M = 5.0
MIN_RANGE_M = 0.05
DT_S = 0.2


@dataclass(frozen=True)
class LidarConfig:
    """Confirmed sensor configuration. ``resolution`` is always read at run
    time from ``getHorizontalResolution()``; it is never hard-coded to 720.

    ``direction`` and ``offset_rad`` are the *measured* index -> bearing map
    (Khaled's ``fit_lidar_mapping``): ``direction=+1``, ``offset=+pi``.
    """

    resolution: int
    direction: float = 1.0
    offset_rad: float = math.pi
    max_range_m: float = RANGE_M
    min_range_m: float = MIN_RANGE_M
    sectors: int = SECTORS
    rms_error_m: float = float("nan")

    @classmethod
    def from_device(cls, device: Any) -> "LidarConfig":
        """Build the config from a live Webots ``Lidar`` device."""
        return cls(resolution=int(device.getHorizontalResolution()))

    @classmethod
    def calibrated(cls, resolution: int) -> "LidarConfig":
        """The mapping fitted for the DnsQuadcopter lidar (RMS ~0.027 m)."""
        return cls(resolution=int(resolution), rms_error_m=0.0274)

    def bearings_dns(self) -> np.ndarray:
        """DNS bearing of every beam index, radians (+x forward -> +y right)."""
        index = np.arange(self.resolution)
        return self.direction * (2.0 * math.pi * index / self.resolution) + self.offset_rad

    def to_dict(self) -> dict:
        d = asdict(self)
        d["offset_deg"] = math.degrees(self.offset_rad)
        d["version"] = __version__
        return d


def range_image_to_beams(range_image: Any, config: LidarConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Split a raw Webots range image into angles, distances and validity.

    Rules, matching ``dns.sensing.lidar_scan`` exactly:

    * ``NaN`` -> ``valid=False`` (beam dropped, no distance invented)
    * ``inf`` -> ``valid=True`` with distance kept as ``+inf`` so the binning
      step turns it into "observed clear to 5 m"
    * finite -> clipped to ``[0, max_range_m]``
    """
    distances = np.asarray(range_image, dtype=float)
    if distances.ndim != 1 or distances.size != config.resolution:
        raise ValueError(
            f"range image has {distances.size} beams; device reports "
            f"{config.resolution} (never hard-code the beam count)"
        )
    angles = config.bearings_dns()
    valid = ~np.isnan(distances)
    clipped = np.where(np.isfinite(distances),
                       np.clip(distances, 0.0, config.max_range_m), np.inf)
    return angles, clipped, valid


def pack_sectors(angles_rad: Any, distances_m: Any, valid_beam: Any,
                 sectors: int = SECTORS, max_range_m: float = RANGE_M) -> tuple[np.ndarray, np.ndarray]:
    """Reduce calibrated planar beams to nearest-return sectors.

    This is the sensor owner's implementation of the shared binning contract;
    it is byte-for-byte equivalent to Spencer's unmodified ``pack_scan`` and
    is checked against it by :func:`spencer_parity`.
    """
    a, d, v = map(np.asarray, (angles_rad, distances_m, valid_beam))
    if a.ndim != 1 or d.shape != a.shape or v.shape != a.shape or v.dtype != bool:
        raise ValueError("Supply equal-length beam vectors and a Boolean validity mask")
    good = v & np.isfinite(a) & ~np.isnan(d) & (d >= 0)
    width = 2.0 * math.pi / sectors
    bins = np.floor((a[good] + width / 2.0) / width).astype(int) % sectors
    ranges = np.full(sectors, max_range_m)
    seen = np.zeros(sectors, dtype=bool)
    np.minimum.at(ranges, bins, np.minimum(d[good], max_range_m))
    seen[bins] = True
    ranges[~seen] = 0.0
    return np.clip(ranges, 0.0, max_range_m), seen


def process_range_image(range_image: Any, config: LidarConfig) -> tuple[np.ndarray, np.ndarray]:
    """One-call pipeline: raw 720-beam image -> (12 sector ranges, 12 flags)."""
    angles, distances, valid = range_image_to_beams(range_image, config)
    return pack_sectors(angles, distances, valid, config.sectors, config.max_range_m)


def validate_sector_frame(ranges: Any, valid: Any, sectors: int = SECTORS,
                          max_range_m: float = RANGE_M) -> None:
    """Enforce the encoding before handing a frame to the PPO contract.

    Raises ``ValueError`` on the one mistake that would corrupt the
    observation: an *unknown* sector (``valid=False``) carrying a non-zero
    distance, which the policy would read as a near obstacle.
    """
    d, v = np.asarray(ranges), np.asarray(valid)
    if d.shape != (sectors,) or v.shape != d.shape or v.dtype != bool:
        raise ValueError(f"Expected {sectors} ranges and {sectors} Boolean flags")
    if not np.all(np.isfinite(d)) or np.any((d < 0) | (d > max_range_m)):
        raise ValueError("Invalid sector range")
    if np.any(d[~v] != 0):
        raise ValueError("Unknown sectors must have range 0 and valid=False")


def spencer_parity(range_image: Any, config: LidarConfig) -> dict:
    """Cross-check this module against Spencer + Khaled's live functions.

    Returns a dict with ``available`` and, when the dependencies are importable,
    the maximum absolute difference and Boolean flag mismatches. A clean result
    is ``max_abs_diff == 0`` and ``valid_mismatches == 0``. It never fails the
    import: when the other repositories are absent it reports why, so this
    package stays testable on its own.
    """
    ranges, valid = process_range_image(range_image, config)
    try:
        from dns.sensing import LidarMapping, lidar_scan  # type: ignore
        from dns.spencer_link import pack_scan            # type: ignore
    except Exception as exc:  # pragma: no cover - environment dependent
        return {"available": False, "reason": f"{type(exc).__name__}: {exc}"}

    mapping = LidarMapping.calibrated(config.resolution)
    ref_ranges, ref_valid = lidar_scan(range_image, mapping, config.max_range_m)
    angles, distances, beams_valid = range_image_to_beams(range_image, config)
    sp_ranges, sp_valid = pack_scan(angles, distances, beams_valid)
    return {
        "available": True,
        "max_abs_diff_vs_lidar_scan": float(np.max(np.abs(ranges - ref_ranges))),
        "valid_mismatches_vs_lidar_scan": int(np.count_nonzero(valid != ref_valid)),
        "max_abs_diff_vs_pack_scan": float(np.max(np.abs(ranges - sp_ranges))),
        "valid_mismatches_vs_pack_scan": int(np.count_nonzero(valid != sp_valid)),
    }
