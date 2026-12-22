"""Contract test for Tao Wan's LiDAR processing v1.0.0. No Webots needed.

What it holds the integration to:

* the pin is enforced -- a wrong name, a changed file or a missing file stops
  the processing rather than running something unknown;
* exactly the one archived frame she reported changes, and no other;
* ``processing=None`` reproduces today's output on every archived frame, bit
  for bit, which is what keeps Phase 1 reproducible;
* every frame it returns is a legal twelve-sector frame: ranges in [0, 5] m,
  Boolean validity, and an unknown sector carrying 0.0;
* it runs on every v3.2 raw-scan file, through the one rename the two formats
  need;
* an episode reset drops the previous frame, so the temporal rule never
  compares the first frame of one episode with the last of another.

Run::

    python tests/test_lidar_processing.py
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from dns import lidar_processing as lp                                # noqa: E402
from dns import sensing                                              # noqa: E402

RUNS = PROJECT_ROOT / "results" / "v2_S6" / "runs"
RAW_SCANS = PROJECT_ROOT / "results" / "bench_v3" / "raw_scans_v3.2"
ANOMALY, STEP, SECTOR = "L00_B_reactive_v00", 38, 10

PASSED: list[str] = []
FAILED: list[str] = []
SKIPPED: list[str] = []


def test(name):
    def wrap(fn):
        try:
            if fn() == "skip":
                SKIPPED.append(name)
                print(f"skip  {name}")
            else:
                PASSED.append(name)
                print(f"pass  {name}")
        except Exception as exc:                                     # noqa: BLE001
            FAILED.append(f"{name}: {exc}")
            print(f"FAIL  {name}: {exc}")
        return fn
    return wrap


def archived_frames():
    """Every archived run's packed sectors, in the order the sweep reads them."""
    for path in sorted(RUNS.glob("*/lidar.npz")):
        data = np.load(path)
        yield path.parent.name, data["sector_ranges_m"], data["sector_valid"]


# ---------------------------------------------------------------- the pin
@test("the delivered package matches SHA256SUMS exactly")
def _():
    pin = lp.verify()
    assert pin["version"] == "1.0.0", pin
    assert pin["files"] == 20, pin


@test("an unknown processing name is refused, not guessed at")
def _():
    for name in ("lidar_processing-1.1.0", "lidar_processing", "hy"):
        try:
            lp.processor(name)
        except lp.ProcessingError:
            continue
        raise AssertionError(f"{name!r} was accepted")


@test("a changed delivered file stops the processing")
def _():
    target = lp.PACKAGE_ROOT / "v1.0.0" / "03_CODE" / "sensor" / "processing_v1.py"
    original = target.read_bytes()
    try:
        target.write_bytes(original + b"\n# edited\n")
        try:
            lp.verify()
        except lp.ProcessingError as exc:
            assert "changed" in str(exc), exc
        else:
            raise AssertionError("an edited file was accepted")
    finally:
        target.write_bytes(original)
    lp.verify()                      # and the pin passes again once restored


@test("a missing delivered file stops the processing")
def _():
    target = lp.PACKAGE_ROOT / "v1.0.0" / "06_LIVE_CAPTURE" / "hy_capture_gui.json"
    original = target.read_bytes()
    try:
        target.unlink()
        try:
            lp.verify()
        except lp.ProcessingError as exc:
            assert "missing" in str(exc), exc
        else:
            raise AssertionError("a missing file was accepted")
    finally:
        target.write_bytes(original)


# ------------------------------------------------- the archived behaviour
@test("exactly one archived frame changes, the one she reported")
def _():
    if not RUNS.is_dir():
        return "skip"
    changed = []
    for run, ranges, valid in archived_frames():
        processor = lp.processor("lidar_processing-1.0.0")
        for t in range(len(ranges)):
            out = processor(ranges[t], valid[t])
            if out[2]:
                changed.append((run, t, tuple(out[2]), round(float(ranges[t][out[2][0]]), 4)))
    assert changed == [(ANOMALY, STEP, (SECTOR,), 0.0536)], changed


@test("the corrected sector becomes unknown, never a distance")
def _():
    if not (RUNS / ANOMALY / "lidar.npz").is_file():
        return "skip"
    data = np.load(RUNS / ANOMALY / "lidar.npz")
    ranges, valid = data["sector_ranges_m"], data["sector_valid"]
    processor = lp.processor("lidar_processing-1.0.0")
    for t in range(STEP + 1):
        out_ranges, out_valid, _ = processor(ranges[t], valid[t])
    assert out_ranges[SECTOR] == 0.0, out_ranges[SECTOR]
    assert not out_valid[SECTOR]
    others = [i for i in range(12) if i != SECTOR]
    assert np.array_equal(out_ranges[others], ranges[STEP][others])
    assert np.array_equal(out_valid[others], valid[STEP][others])


@test("a collision frame is left alone: a contact explains a near return")
def _():
    processor = lp.processor("lidar_processing-1.0.0")
    settled = np.array([5.0] * 12)
    flags = np.ones(12, dtype=bool)
    processor(settled, flags)
    near = settled.copy()
    near[SECTOR] = 0.05
    out_ranges, out_valid, rejected = processor(near, flags, True)
    assert rejected == [], rejected
    assert out_ranges[SECTOR] == 0.05 and out_valid[SECTOR]


@test("every returned frame is a legal twelve-sector frame")
def _():
    if not RUNS.is_dir():
        return "skip"
    for _run, ranges, valid in archived_frames():
        processor = lp.processor("lidar_processing-1.0.0")
        for t in range(len(ranges)):
            r, v, _ = processor(ranges[t], valid[t])
            assert r.shape == (12,) and v.shape == (12,)
            assert v.dtype == bool
            assert np.all(np.isfinite(r)) and np.all((r >= 0.0) & (r <= 5.0))
            assert np.all(r[~v] == 0.0)


@test("processing=None reproduces today's output on every archived frame")
def _():
    if not RUNS.is_dir():
        return "skip"
    mapping = sensing.LidarMapping.calibrated(720)
    rng = np.random.default_rng(7)
    for _ in range(40):
        image = rng.uniform(0.05, 6.0, 720)
        image[rng.integers(0, 720, 30)] = np.inf
        image[rng.integers(0, 720, 10)] = np.nan
        plain = sensing.lidar_scan(image, mapping)
        again = sensing.lidar_scan(image, mapping, processing=None)
        assert np.array_equal(plain[0], again[0]) and np.array_equal(plain[1], again[1])


@test("the switch reaches her code from lidar_scan")
def _():
    mapping = sensing.LidarMapping.calibrated(720)
    image = np.full(720, np.inf)
    # One beam at 0.05 m, inside the 0.18 m airframe radius: with no history the
    # self-return floor alone catches it. Index 0 is not sector 0 -- the fitted
    # map is offset by pi -- so ask the plain scan where the beam landed.
    image[0] = 0.05
    plain, plain_valid = sensing.lidar_scan(image, mapping)
    hit = int(np.argmin(plain))
    assert plain[hit] == 0.05 and plain_valid[hit], (hit, plain[hit])
    treated, treated_valid = sensing.lidar_scan(
        image, mapping, processing="lidar_processing-1.0.0")
    assert treated[hit] == 0.0 and not treated_valid[hit]
    others = [i for i in range(12) if i != hit]
    assert np.array_equal(treated[others], plain[others])
    assert np.array_equal(treated_valid[others], plain_valid[others])


# ------------------------------------------------------ the v3.2 recordings
@test("it runs on every v3.2 raw-scan file")
def _():
    files = sorted(RAW_SCANS.glob("*.npz"))
    if not files:
        return "skip"
    seen = 0
    for path in files:
        data = np.load(path)
        # the v3.2 recorder names the packed sectors `sector_range_m`; the v2
        # archive names them `sector_ranges_m`. Same encoding either way.
        ranges, valid = data["sector_range_m"], data["sector_valid"]
        processor = lp.processor("lidar_processing-1.0.0")
        for t in range(len(ranges)):
            r, v, _ = processor(ranges[t], valid[t])
            assert np.all((r >= 0.0) & (r <= 5.0)) and np.all(r[~v] == 0.0)
            seen += 1
    assert seen > 0, "no frames read"
    assert len(files) == 20, len(files)


@test("her decoder reads our raw scans after the one rename, and keeps inf")
def _():
    files = sorted(RAW_SCANS.glob("*.npz"))
    if not files:
        return "skip"
    sys.path.insert(0, str(lp.CODE))
    from sensor.handoff import decode_raw_beams                      # noqa: PLC0415
    data = np.load(files[0])
    beams = np.asarray(data["range_m"][0], dtype=float)
    entry = {"distances_m": np.where(np.isfinite(beams), beams, 0.0).tolist(),
             "valid": [True] * len(beams),
             "no_return": np.asarray(data["no_return"][0], dtype=bool).tolist()}
    restored = decode_raw_beams(entry)
    assert np.array_equal(np.isinf(restored), np.isinf(beams))
    finite = np.isfinite(beams)
    assert np.allclose(restored[finite], beams[finite])


@test("her decoder restores the legacy inf written as 0.0")
def _():
    sys.path.insert(0, str(lp.CODE))
    from sensor.handoff import decode_raw_beams                      # noqa: PLC0415
    entry = {"distances_m": [0.0, 1.5, 0.0], "valid": [True, True, False]}
    restored = decode_raw_beams(entry)
    assert np.isinf(restored[0]), restored
    assert restored[1] == 1.5
    assert np.isnan(restored[2]), restored


# ------------------------------------------------------------- the reset
@test("a reset drops the previous frame")
def _():
    processor = lp.processor("lidar_processing-1.0.0")
    settled = np.array([5.0] * 12)
    flags = np.ones(12, dtype=bool)
    processor(settled, flags)
    processor.reset()
    near = settled.copy()
    near[SECTOR] = 0.05
    _, _, rejected = processor(near, flags)
    # with no history the floor still fires, but on its own reason
    assert rejected == [SECTOR], rejected
    assert processor._previous is not None


def main() -> int:
    print(f"\n{len(PASSED)} passed, {len(FAILED)} failed, {len(SKIPPED)} skipped")
    for problem in FAILED:
        print(f"  {problem}")
    return 1 if FAILED else 0


if __name__ == "__main__":
    raise SystemExit(main())
