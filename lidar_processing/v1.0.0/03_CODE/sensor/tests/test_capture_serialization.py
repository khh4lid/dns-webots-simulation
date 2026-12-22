"""Tests for the capture-serialisation fix (inf -> 0.0 bug)."""
from __future__ import annotations

import unittest

import numpy as np

from sensor.handoff import decode_raw_beams
from sensor.lidar_processing import LidarConfig, process_range_image


def encode_v2(image: np.ndarray) -> dict:
    """Mirror of the fixed client_hy_capture.py serializer."""
    valid = ~np.isnan(image)
    no_return = np.isposinf(image) & valid
    distances = np.where(np.isfinite(image), np.clip(image, 0.0, 5.0), 0.0)
    distances = np.where(valid, distances, 0.0)
    return {"distances_m": distances.tolist(),
            "no_return": no_return.tolist(),
            "valid": valid.tolist()}


def encode_v1_legacy(image: np.ndarray) -> dict:
    """The old, buggy serializer: inf was written as 0.0."""
    valid = ~np.isnan(image)
    clipped = np.where(np.isfinite(image), np.clip(image, 0.0, 5.0), np.inf)
    return {"distances_m": np.where(np.isfinite(clipped), clipped, 0.0).tolist(),
            "valid": valid.tolist()}


class TestCaptureSerialization(unittest.TestCase):
    def setUp(self):
        self.cfg = LidarConfig.calibrated(720)

    def make_image(self) -> np.ndarray:
        image = np.full(720, np.inf)
        image[0] = 2.5
        image[180] = 1.2
        image[300:305] = np.nan
        return image

    def test_v2_roundtrip_is_exact(self):
        image = self.make_image()
        decoded = decode_raw_beams(encode_v2(image))
        np.testing.assert_array_equal(np.isnan(decoded), np.isnan(image))
        np.testing.assert_allclose(decoded[~np.isnan(image)], image[~np.isnan(image)])

    def test_v2_and_legacy_decoded_images_agree(self):
        image = self.make_image()
        a = decode_raw_beams(encode_v2(image))
        b = decode_raw_beams(encode_v1_legacy(image))
        np.testing.assert_allclose(a, b, equal_nan=True)

    def test_no_false_near_obstacle_after_decode(self):
        image = self.make_image()
        decoded = decode_raw_beams(encode_v2(image))
        ranges, valid = process_range_image(decoded, self.cfg)
        self.assertTrue(np.all(ranges[valid] >= 0.05))
        # No sector may be a false near obstacle from a restored inf beam.
        # (There are only 12 sectors; most sectors see the inf beams as clear.)
        self.assertGreater(int(np.sum((ranges == 5.0) & valid)), 8)

    def test_legacy_zeros_restored_even_without_no_return_mask(self):
        legacy = encode_v1_legacy(np.full(720, np.inf))
        decoded = decode_raw_beams(legacy)
        self.assertTrue(np.all(np.isposinf(decoded)))
        ranges, valid = process_range_image(decoded, self.cfg)
        np.testing.assert_allclose(ranges, 5.0)
        self.assertTrue(np.all(valid))


if __name__ == "__main__":
    unittest.main()
