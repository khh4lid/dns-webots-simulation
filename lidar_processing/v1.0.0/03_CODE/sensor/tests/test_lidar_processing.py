"""Offline tests: no Webots, no GPU, no PPO training run required.

Run from the repo root::

    python -m unittest sensor.tests.test_lidar_processing -v

The recorded-data tests read ``results/v2_S6/runs/<run>/lidar.npz`` from this
repository (they skip cleanly if the data is not present). The live-capture
test reads ``results/hy_capture_live.json`` when it exists.
"""
from __future__ import annotations

import json
import math
import os
import unittest
from pathlib import Path

import numpy as np

from sensor import (
    LidarConfig, __version__, process_range_image, spencer_parity,
    validate_sector_frame,
)
from sensor.handoff import check_packet

# In the repo, sensor/ sits at the root. DNS_REPO_ROOT lets the same tests run
# against a checkout while the package is still staged elsewhere.
ROOT = Path(os.environ.get("DNS_REPO_ROOT", Path(__file__).resolve().parents[2]))
RUNS = ROOT / "results" / "v2_S6" / "runs"
LIVE = ROOT / "results" / "hy_capture_live.json"


class TestPipeline(unittest.TestCase):
    def setUp(self):
        self.cfg = LidarConfig.calibrated(720)

    def test_version_is_pinned(self):
        self.assertEqual(__version__, "1.0.0")

    def test_beam_count_is_read_from_device_not_hardcoded(self):
        class FakeDevice:
            def getHorizontalResolution(self):
                return 360
        cfg = LidarConfig.from_device(FakeDevice())
        self.assertEqual(cfg.resolution, 360)
        self.assertEqual(len(cfg.bearings_dns()), 360)

    def test_bearing_mapping_is_measured_convention(self):
        b = self.cfg.bearings_dns()
        self.assertAlmostEqual(b[0], math.pi, places=9)
        self.assertAlmostEqual(b[180], 1.5 * math.pi, places=9)  # index 180 -> +270 deg DNS (left)
        self.assertAlmostEqual(float(np.diff(b)[0]), 2 * math.pi / 720, places=9)

    def test_cardinal_sectors(self):
        # One synthetic beam per cardinal bearing, everything else inf.
        for index, sector in ((360, 0), (540, 3), (0, 6), (180, 9)):
            image = np.full(720, np.inf)
            image[index] = 2.0
            ranges, valid = process_range_image(image, self.cfg)
            self.assertAlmostEqual(ranges[sector], 2.0, places=6, msg=f"beam {index} -> sector {sector}")
            self.assertTrue(np.all(valid))

    def test_inf_means_observed_clear(self):
        ranges, valid = process_range_image(np.full(720, np.inf), self.cfg)
        np.testing.assert_allclose(ranges, 5.0)
        self.assertTrue(np.all(valid))

    def test_nan_is_unknown_not_near_obstacle(self):
        ranges, valid = process_range_image(np.full(720, np.nan), self.cfg)
        np.testing.assert_allclose(ranges, 0.0)
        self.assertFalse(np.any(valid))

    def test_unknown_sector_rejected_by_validator(self):
        with self.assertRaises(ValueError):
            validate_sector_frame([1.0] + [0.0] * 11, [False] * 12)

    @unittest.skipUnless(RUNS.is_dir(), "recorded runs not present")
    def test_recorded_sectors_obey_encoding(self):
        files = sorted(RUNS.glob("*/lidar.npz"))
        self.assertGreater(len(files), 0, "no lidar.npz recordings found")
        checked = 0
        for path in files[:10]:
            data = np.load(path)
            ranges = data["sector_ranges_m"]
            valid = data["sector_valid"]
            self.assertEqual(ranges.shape[1], 12, path)
            for r, v in zip(ranges, valid):
                validate_sector_frame(r, v)
                checked += 1
        self.assertGreater(checked, 0)

    @unittest.skipUnless(LIVE.is_file(), "live capture not present")
    def test_live_capture_packet_is_structurally_valid(self):
        packet = json.loads(LIVE.read_text(encoding="utf8"))
        self.assertEqual(check_packet(packet), [])
        raw = packet["provenance"]["raw_beams"]
        for entry, frame in zip(raw, packet["frames"]):
            distances = np.asarray(entry["distances_m"], dtype=float)
            # Legacy captures serialised Webots inf as 0.0. minRange is 0.05 m,
            # so a genuinely valid 0.0 return cannot occur: restore it to inf.
            legacy = (distances == 0.0) & np.asarray(entry["valid"], dtype=bool)
            distances = np.where(legacy, np.inf, distances)
            ranges, valid = process_range_image(distances, self.cfg)
            np.testing.assert_allclose(ranges, frame["ranges"], atol=1e-9)
            np.testing.assert_array_equal(valid, frame["valid"])

    def test_spencer_parity_if_dependencies_available(self):
        image = np.full(720, np.inf)
        image[0] = 1.5
        image[300] = 2.5
        result = spencer_parity(image, self.cfg)
        if result["available"]:
            self.assertEqual(result["max_abs_diff_vs_lidar_scan"], 0.0)
            self.assertEqual(result["max_abs_diff_vs_pack_scan"], 0.0)
            self.assertEqual(result["valid_mismatches_vs_lidar_scan"], 0)
        else:
            self.skipTest(result["reason"])


if __name__ == "__main__":
    unittest.main()
