"""Record raw 720-beam scans, for the sensor team (Step 7).

Tao asked for them: the archived ``lidar.npz`` files hold only the 12 packed
sectors, so the beam behind the 0.0536 m spike in ``L00_B_reactive_v00`` cannot
be named. These records keep the beams.

Each frame holds

* ``range_m``      the range image, float32, **with ``inf`` kept** for a beam
                   that returned nothing. The capture client's old
                   ``inf -> 0.0`` serialisation is exactly the defect she
                   reported, so nothing here rounds a missing return to zero;
* ``no_return``    the boolean mask of those beams, so a reader never has to
                   test for ``inf`` itself;
* ``t_s``          simulation time;
* ``pose_xy``      the drone's position in the DNS frame, and ``yaw_rad`` its
                   heading, read from the node rather than from the request;
* ``sector_range_m`` / ``sector_valid``
                   the 12 packed sectors, through the same
                   ``dns.sensing.lidar_scan`` the simulator uses;
* ``truth_range_m`` / ``truth_valid``
                   the ray-cast truth for those same 12 sectors, packed from
                   ``cast_rays`` against the manifest at that time -- the truth
                   W3 compares against.

Written with ``numpy.savez_compressed``. The float32 range image is what keeps
a run small: 720 beams at 4 bytes is 2.9 KB a frame before compression.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from benchworlds import validate as V
from benchworlds.model import LIDAR_RANGE_M
from dns.sensing import SECTORS, LidarMapping, lidar_scan

#: Beams per scan, as the DnsQuadcopter PROTO declares them.
RESOLUTION = 720


class RawScanLog:
    """Collects frames for one world and tier, then writes one ``.npz``."""

    def __init__(self, manifest: dict, label: str):
        self.manifest = manifest
        self.label = label
        self.frames: list[dict] = []
        #: The *measured* index-to-bearing mapping, not an assumed one. At 720
        #: beams it equals ``validate.scan_bearings``, which is what lets the
        #: truth be packed into sectors by the same function as the scan.
        self._mapping = LidarMapping.calibrated(RESOLUTION)

    def add(self, range_image, t: float, xy, yaw: float = 0.0,
            tag: str = "") -> None:
        """Record one frame. ``range_image`` is Webots' own list, inf included."""
        beams = np.asarray(range_image, dtype=np.float64)
        if beams.size != RESOLUTION:
            raise ValueError(f"{self.label}: {beams.size} beams, expected {RESOLUTION}")
        sector_range, sector_valid = lidar_scan(beams, self._mapping,
                                                max_range=LIDAR_RANGE_M)
        truth = V.expected_scan(self.manifest, xy, t, resolution=RESOLUTION,
                                max_range=LIDAR_RANGE_M)
        truth_range, truth_valid = lidar_scan(truth, self._mapping,
                                              max_range=LIDAR_RANGE_M)
        self.frames.append({
            "range_m": beams.astype(np.float32),
            "no_return": ~np.isfinite(beams),
            "t_s": float(t),
            "pose_xy": np.asarray(xy, dtype=np.float64),
            "yaw_rad": float(yaw),
            "sector_range_m": np.asarray(sector_range, dtype=np.float64),
            "sector_valid": np.asarray(sector_valid, dtype=bool),
            "truth_range_m": np.asarray(truth_range, dtype=np.float64),
            "truth_valid": np.asarray(truth_valid, dtype=bool),
            "tag": tag,
        })

    def write(self, path: Path) -> dict:
        """Write the log and return what it contains."""
        path.parent.mkdir(parents=True, exist_ok=True)
        n = len(self.frames)
        if n == 0:
            return {"frames": 0, "path": None}
        payload = {
            "range_m": np.stack([f["range_m"] for f in self.frames]),
            "no_return": np.stack([f["no_return"] for f in self.frames]),
            "t_s": np.array([f["t_s"] for f in self.frames], dtype=np.float64),
            "pose_xy": np.stack([f["pose_xy"] for f in self.frames]),
            "yaw_rad": np.array([f["yaw_rad"] for f in self.frames], dtype=np.float64),
            "sector_range_m": np.stack([f["sector_range_m"] for f in self.frames]),
            "sector_valid": np.stack([f["sector_valid"] for f in self.frames]),
            "truth_range_m": np.stack([f["truth_range_m"] for f in self.frames]),
            "truth_valid": np.stack([f["truth_valid"] for f in self.frames]),
            "tag": np.array([f["tag"] for f in self.frames]),
            "world": self.manifest["world"],
            "tier": self.manifest["tier"],
            "seed": self.manifest["seed"],
            "manifest_sha256": self.manifest["sha256"],
            "resolution": RESOLUTION,
            "sectors": SECTORS,
            "max_range_m": LIDAR_RANGE_M,
            "inf_means": "no return; no_return marks the same beams",
        }
        np.savez_compressed(path, **payload)
        return {"frames": n, "path": str(path),
                "bytes": path.stat().st_size,
                "no_return_beams": int(payload["no_return"].sum())}
