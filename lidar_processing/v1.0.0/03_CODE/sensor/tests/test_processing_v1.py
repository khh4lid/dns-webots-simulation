"""Tests for the evidence-backed v1.0 correction, using real recorded frames."""
from __future__ import annotations

import os
import unittest
from pathlib import Path

import numpy as np

from sensor.processing_v1 import (
    COLLISION_RADIUS_M, CorrectionConfig, correct_sectors,
)

ROOT = Path(os.environ.get("DNS_REPO_ROOT", Path(__file__).resolve().parents[2]))
ANOMALY = ROOT / "results" / "v2_S6" / "runs" / "L00_B_reactive_v00" / "lidar.npz"


class TestCorrection(unittest.TestCase):
    def test_floor_is_collision_radius(self):
        self.assertEqual(COLLISION_RADIUS_M, 0.18)

    def test_rejects_self_return_and_marks_unknown(self):
        r = np.array([0.0536] + [2.0] * 11)
        v = np.ones(12, dtype=bool)
        out = correct_sectors(r, v)
        self.assertEqual(out.rejected_sectors, [0])
        self.assertEqual(out.ranges_m[0], 0.0)
        self.assertFalse(out.valid[0])
        np.testing.assert_array_equal(out.ranges_m[1:], r[1:])

    def test_keeps_genuine_near_obstacle_above_floor(self):
        r = np.array([0.25] + [2.0] * 11)
        v = np.ones(12, dtype=bool)
        out = correct_sectors(r, v)
        self.assertEqual(out.rejected_sectors, [])
        self.assertAlmostEqual(out.ranges_m[0], 0.25)

    def test_collision_explains_near_return(self):
        r = np.array([0.05] + [2.0] * 11)
        v = np.ones(12, dtype=bool)
        out = correct_sectors(r, v, collision=True)
        self.assertEqual(out.rejected_sectors, [])
        self.assertAlmostEqual(out.ranges_m[0], 0.05)

    @unittest.skipUnless(ANOMALY.is_file(), "recorded anomaly run not present")
    def test_real_anomaly_is_the_only_correction_in_the_run(self):
        d = np.load(ANOMALY)
        ranges, valid = d["sector_ranges_m"], d["sector_valid"]
        changed = []
        for t in range(len(ranges)):
            prev_r, prev_v = (ranges[t - 1], valid[t - 1]) if t else (None, None)
            out = correct_sectors(ranges[t], valid[t], prev_r, prev_v)
            if out.rejected_sectors:
                changed.append((t, out.rejected_sectors, out.reasons))
        self.assertEqual(len(changed), 1, changed)
        self.assertEqual(changed[0][0], 38)
        self.assertEqual(changed[0][1], [10])

    @unittest.skipUnless(ANOMALY.is_file(), "recorded anomaly run not present")
    def test_no_valid_sector_becomes_a_false_obstacle(self):
        d = np.load(ANOMALY)
        ranges, valid = d["sector_ranges_m"], d["sector_valid"]
        for t in range(len(ranges)):
            prev_r, prev_v = (ranges[t - 1], valid[t - 1]) if t else (None, None)
            out = correct_sectors(ranges[t], valid[t], prev_r, prev_v)
            self.assertTrue(np.all(out.ranges_m[~out.valid] == 0.0))
            self.assertTrue(np.all((out.ranges_m >= 0) & (out.ranges_m <= 5.0)))

    def test_config_rejects_oversized_floor(self):
        with self.assertRaises(ValueError):
            CorrectionConfig(self_return_floor_m=0.5).validate()


if __name__ == "__main__":
    unittest.main()
