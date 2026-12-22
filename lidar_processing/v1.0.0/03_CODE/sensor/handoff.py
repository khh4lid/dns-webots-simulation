"""Two-frame sensor -> PPO handoff, built and checked without external code.

Implements Spencer's ``fixed-yaw-frd-sectors-v1`` shape structurally. It does
not import the PPO package; :func:`check_packet` verifies the parts the sensor
owner is responsible for (schema, timing, 12-sector encoding, 52 features).
The authoritative end-to-end check remains Spencer's own ``handoff.py``.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from .lidar_processing import DT_S, RANGE_M, SECTORS, __version__, validate_sector_frame

SCHEMA = "fixed-yaw-frd-sectors-v1"
OBS_DIM = 4 + 4 * SECTORS


def decode_raw_beams(entry: dict) -> np.ndarray:
    """Rebuild a raw range image from a capture entry, both encodings.

    * v2 (``no_return`` mask present): finite ``distances_m`` plus a Boolean
      ``no_return`` mask marking Webots ``inf``. No information is lost.
    * v1 (legacy): ``inf`` was written as 0.0 while ``valid=True``. Since
      ``minRange`` is 0.05 m, a valid 0.0 cannot be real, so restore it to inf.

    ``valid=False`` beams are set to NaN so they are dropped by the pipeline.
    """
    distances = np.asarray(entry["distances_m"], dtype=float)
    valid = np.asarray(entry["valid"], dtype=bool)
    if "no_return" in entry:
        no_return = np.asarray(entry["no_return"], dtype=bool)
        distances = np.where(no_return, np.inf, distances)
    else:
        distances = np.where((distances == 0.0) & valid, np.inf, distances)
    return np.where(valid, distances, np.nan)


def frame_dict(time_s: float, xy: Any, goal_xy: Any, velocity: Any,
               ranges: Any, valid: Any, collision: bool) -> dict:
    """Serialise one frame, enforcing the sensor encoding on the way out."""
    validate_sector_frame(ranges, valid)
    return {
        "time_s": float(time_s),
        "xy": np.asarray(xy, dtype=float).tolist(),
        "goal_xy": np.asarray(goal_xy, dtype=float).tolist(),
        "velocity": np.asarray(velocity, dtype=float).tolist(),
        "ranges": np.asarray(ranges, dtype=float).tolist(),
        "valid": np.asarray(valid, dtype=bool).tolist(),
        "collision": bool(collision),
    }


def build_packet(frames: list[dict], action: Any, expected: dict,
                 *, source: str = "sensor-processing-v1", scenario: str = "",
                 lidar_beams: int = 0, extra: dict | None = None) -> dict:
    """Assemble a two-frame handoff packet.

    ``expected`` is supplied by whoever ran the environment (reset/next obs,
    reward, episode flags); this module never invents those values.
    """
    if len(frames) != 2:
        raise ValueError("A handoff needs exactly two consecutive frames")
    packet = {
        "schema": SCHEMA,
        "source": source,
        "scenario": scenario,
        "sensing": "lidar",
        "processing_version": __version__,
        "lidar_beams": int(lidar_beams),
        "frames": frames,
        "action": np.asarray(action, dtype=float).tolist(),
        "expected": expected,
    }
    if extra:
        packet.update(extra)
    check_packet(packet)
    return packet


def check_packet(packet: dict) -> list[str]:
    """Return a list of structural problems; an empty list means PASS.

    Checks the sensor-owned invariants only. Reward, action semantics and
    episode logic are Spencer's contract and are validated by ``handoff.py``.
    """
    problems: list[str] = []
    if packet.get("schema") != SCHEMA:
        problems.append(f"schema != {SCHEMA}")
    frames = packet.get("frames")
    if not isinstance(frames, list) or len(frames) != 2:
        return problems + ["expected exactly two frames"]
    try:
        gap = float(frames[1]["time_s"]) - float(frames[0]["time_s"])
    except (KeyError, TypeError, ValueError):
        return problems + ["frames need numeric time_s"]
    if not math.isclose(gap, DT_S, rel_tol=0, abs_tol=1e-4):
        problems.append(f"frame gap {gap:.6f}s != {DT_S}s")
    for i, frame in enumerate(frames):
        try:
            validate_sector_frame(frame["ranges"], frame["valid"])
        except (KeyError, ValueError) as exc:
            problems.append(f"frame {i}: {exc}")
        for key in ("xy", "goal_xy", "velocity"):
            if np.shape(frame.get(key, [])) != (2,):
                problems.append(f"frame {i}: {key} is not a 2-vector")
    expected = packet.get("expected", {})
    for key in ("reset_obs", "next_obs"):
        if len(expected.get(key, [])) != OBS_DIM:
            problems.append(f"expected.{key} is not {OBS_DIM}-dimensional")
    if not np.isscalar(expected.get("reward", None)) or not math.isfinite(float(expected.get("reward", float("nan")))):
        problems.append("expected.reward missing or non-finite")
    return problems
