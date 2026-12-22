"""Capture README media for the v3 worlds: real Webots frames, then stills and GIFs.

For each world this script

1. frames every shot from the arena bounds in the manifest (overview, 3D map,
   top view, close-up, a mover clip, a chase clip along pair 0's A* route, and
   one top view per start/goal pair);
2. writes capture variants ``worlds/CAPTURE3_*.wbt`` (git-ignored): the drone's
   controller is switched off and an invisible camera rig is appended;
3. runs Webots headless (``xvfb-run``) until the rig quits;
4. turns the frames into labelled JPGs and GIFs under ``assets/worlds_v3/``.

The drone in these media is held or moved by the rig along the A* reference
route -- a preview of the world, not a navigation run. Every GIF says so.

Usage (Linux, Webots R2025a)::

    WEBOTS_HOME=/opt/webots python scripts/media/capture_preview.py --worlds park
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
WORLDS = {  # key: (file title, folder, README name)
    "t": ("T", "1_open_hall", "Open Hall"),
    "factory": ("Factory", "2_factory", "Factory"),
    "room": ("Room", "3_office", "Office"),
    "park": ("Park", "4_car_park", "Car Park"),
}
TIER_NAMES = {"static": "empty", "dynamic": "with people", "hard": "rush hour"}
STILL_W, STILL_H = 1600, 900
CLIP_W, CLIP_H = 960, 540
#: rig cameras: name -> (field of view in rad, width, height)
CAMERAS = {"cam_wide": (0.95, STILL_W, STILL_H), "cam_tele": (0.55, STILL_W, STILL_H),
           "cam_top": (0.70, STILL_W, STILL_H), "cam_clip": (0.80, CLIP_W, CLIP_H),
           "cam_chase": (0.60, CLIP_W, CLIP_H)}
FLIGHT_SPEED = 1.0                                  # m/s along the A* route (preview only)
#: The label font, resolved against what is installed. DejaVu first, so a
#: Linux render is byte-comparable with the earlier ones; then the Windows
#: faces, which are metrically close enough that the strip looks the same.
#: Only the label strip uses it -- the framing and the 3D view are Webots'.
FONT_CANDIDATES = (
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "C:/Windows/Fonts/DejaVuSans.ttf",
    "C:/Windows/Fonts/segoeui.ttf",
    "C:/Windows/Fonts/arial.ttf",
)
FONT_BOLD_CANDIDATES = (
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    "C:/Windows/Fonts/DejaVuSans-Bold.ttf",
    "C:/Windows/Fonts/segoeuib.ttf",
    "C:/Windows/Fonts/arialbd.ttf",
)


def _find_font(candidates) -> str:
    for name in candidates:
        if Path(name).is_file():
            return name
    raise SystemExit("no label font found; tried " + ", ".join(candidates))


FONT = _find_font(FONT_CANDIDATES)
FONT_BOLD = _find_font(FONT_BOLD_CANDIDATES)
START_RGB, GOAL_RGB = (0, 158, 115), (0, 114, 178)        # Okabe-Ito green, blue
PROVENANCE = "Webots R2025a capture"
PREVIEW_NOTE = "drone moved along the A* reference route (preview, not a navigation run)"


# --------------------------------------------------------------------- geometry
def to_w(xy):
    """DNS frame (x forward, y right) -> Webots (y left)."""
    return [float(xy[0]), -float(xy[1])]


def _norm(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return [c / n for c in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def camera_axes(eye, target, up=None):
    """Same convention as controllers/dns_capture_rig: forward, left, up."""
    f = _norm([t - e for t, e in zip(target, eye)])
    u0 = list(up) if up else [0.0, 0.0, 1.0]
    if abs(sum(a * b for a, b in zip(f, _norm(u0)))) > 0.999:
        u0 = [0.0, 1.0, 0.0]
    left = _norm(_cross(u0, f))
    return f, left, _cross(f, left)


def project(eye, target, up, fov, size, point):
    """Pixel position of a world point for a Webots pinhole camera (horizontal fov)."""
    w, h = size
    f, left, u = camera_axes(eye, target, up)
    v = [p - e for p, e in zip(point, eye)]
    depth = sum(a * b for a, b in zip(v, f))
    if depth <= 1e-6:
        return None
    fpx = (w / 2) / math.tan(fov / 2)
    x = w / 2 - fpx * sum(a * b for a, b in zip(v, left)) / depth
    y = h / 2 - fpx * sum(a * b for a, b in zip(v, u)) / depth
    return x, y


def fit_eye(center, az, el, fov, corners, size, margin=0.06, up=None):
    """Closest eye on the (az, el) ray whose view holds every corner."""
    def fits(d):
        eye = [center[0] + d * math.cos(el) * math.cos(az),
               center[1] + d * math.cos(el) * math.sin(az),
               center[2] + d * math.sin(el)]
        for c in corners:
            p = project(eye, center, up, fov, size, c)
            if p is None or not (margin * size[0] <= p[0] <= (1 - margin) * size[0]
                                 and margin * size[1] <= p[1] <= (1 - margin) * size[1]):
                return None
        return eye
    lo, hi = 1.0, 400.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if fits(mid):
            hi = mid
        else:
            lo = mid
    return fits(hi)


def route_point(route, s):
    """Point at arc length ``s`` along a polyline (clamped), as in the rig."""
    for a, b in zip(route, route[1:]):
        seg = math.dist(a, b)
        if s <= seg:
            u = 0.0 if seg == 0 else s / seg
            return [a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])]
        s -= seg
    return list(route[-1])


def arena_box(manifest):
    a = manifest["arena"]
    (x0, y0), (x1, y1) = a["low_xy"], a["high_xy"]
    yw0, yw1 = -y1, -y0
    return x0, x1, yw0, yw1, float(a.get("wall_height_m", 2.5))


def collider_hits(manifest, p, pad=0.25):
    """True if a Webots-frame 2D point lies inside (or near) any static collider."""
    for c in manifest.get("static_colliders", []):
        cx, cy = to_w(c["xy"])
        if c.get("shape") == "cylinder":
            if math.hypot(p[0] - cx, p[1] - cy) <= float(c.get("radius_m", c.get("radius", 0.3))) + pad:
                return True
            continue
        sx, sy = c.get("size_xy", [0.5, 0.5])
        yaw = -float(c.get("yaw_rad", 0.0))
        dx, dy = p[0] - cx, p[1] - cy
        lx = dx * math.cos(-yaw) - dy * math.sin(-yaw)
        ly = dx * math.sin(-yaw) + dy * math.cos(-yaw)
        if abs(lx) <= sx / 2 + pad and abs(ly) <= sy / 2 + pad:
            return True
    return False




#: "What the drone must avoid": one Webots close-up per obstacle type. Each
#: entry is (file stem, caption, how to find the subject). ``kind`` matches a
#: static collider's kind, ``asset`` its asset, and ``mover`` an agent's
#: behaviour. ``oblique`` frames from above instead of from eye level, which is
#: the only way to see into the Office's rooms.
OBSTACLE_TILES = {
    "t": [("columns_and_panels", "Columns and wall panels, Open Hall",
           {"kind": "pillar", "count": 3, "extent": 3.2}),
          ("pushed_carts", "A pushed cart, Open Hall",
           {"mover": "lane", "extent": 1.4, "fill": 0.45, "aim_z": 0.6})],
    "factory": [("racks", "Racks with boxes, Factory",
                 {"kind": "rack", "count": 2, "extent": 4.0}),
                ("stacks", "Pallet and carton stacks, Factory",
                 {"asset": ("pallet_stack", "box_stack"), "count": 3,
                  "extent": 3.0}),
                ("people_walking", "People walking, Factory",
                 {"mover": "crossing", "extent": 2.2, "fill": 0.38,
                  "aim_z": 1.0})],
    "room": [("rooms_doors_furniture", "Rooms, doors and furniture, Office",
              {"kind": "door", "count": 2, "extent": 7.0, "fill": 0.34,
               "aim_z": 1.0})],
    "park": [("parked_vans", "Parked vans, Car Park",
              {"kind": "vehicle", "count": 3, "extent": 11.0, "fill": 0.32,
               "aim_z": 1.5}),
             ("pillars", "Pillars, Car Park",
              {"kind": "pillar", "count": 1, "extent": 3.4, "fill": 0.40,
               "aim_z": 1.5}),
             ("van_driving", "The van that drives, Car Park",
              {"mover": "road_vehicle", "extent": 7.0, "fill": 0.42,
               "aim_z": 1.4})],
}


def _matches(body, how):
    if "kind" in how and body.get("kind") != how["kind"]:
        return False
    if "asset" in how:
        wanted = how["asset"]
        wanted = wanted if isinstance(wanted, tuple) else (wanted,)
        if body.get("asset") not in wanted:
            return False
    return True


def tile_subject(manifest, how):
    """Where the tile's subject sits, in Webots coordinates, or None.

    A tile of "pillars" or "parked vans" shows two or three of them, so the
    camera is aimed at the centre of the nearest group rather than at one body
    alone. ``with`` pulls a second kind into the group: the Car Park's pillars
    read as pillars only when a van stands beside them for scale.
    """
    if "mover" in how:
        for record in manifest.get("agents", []):
            if record["behaviour"] == how["mover"]:
                how["mover_id"] = record["id"]
                how["mover_record"] = record
                return to_w(record["waypoints"][0])
        return None

    picked = [c for c in manifest.get("static_colliders", []) if _matches(c, how)]
    if not picked:
        return None
    want = int(how.get("count", 1))
    anchor = to_w(picked[0]["xy"])
    spots = sorted((to_w(c["xy"]) for c in picked),
                   key=lambda s: math.hypot(s[0] - anchor[0], s[1] - anchor[1]))
    group = spots[:want]
    if how.get("with"):
        others = [to_w(c["xy"]) for c in manifest.get("static_colliders", [])
                  if c.get("kind") == how["with"]]
        if others:
            centre = [sum(s[0] for s in group) / len(group),
                      sum(s[1] for s in group) / len(group)]
            nearest = min(others, key=lambda s: math.hypot(s[0] - centre[0],
                                                           s[1] - centre[1]))
            group = group + [nearest]
    return [sum(s[0] for s in group) / len(group),
            sum(s[1] for s in group) / len(group)]


# ------------------------------------------------------------------ stop/turn
def schedule_events(record, period_samples: int = 400):
    """When and where a scheduled walker stops, and when it turns.

    Returns a list of ``(kind, time_s, xy_webots)``. ``kind`` is "stop" or
    "turn". The times come from the manifest's own schedule, sampled over one
    period, so the camera is pointed at the moment the hazard happens rather
    than at a guess.
    """
    motion = record.get("motion") or {}
    if motion.get("type") != "schedule":
        return []
    sys.path.insert(0, str(ROOT))
    from benchworlds import model                                # noqa: PLC0415

    wps, speeds = motion["waypoints"], motion["speeds_mps"]
    dwells, phase = motion["dwell_s"], float(motion["phase_s"])
    period = model.schedule_period(wps, speeds, dwells)
    if period <= 0.0:
        return []
    step = period / period_samples
    states = []
    for k in range(period_samples + 1):
        tk = k * step
        x, y, heading, paused = model.schedule_state(wps, speeds, dwells, phase, tk)
        states.append((tk, x, y, heading, paused))

    out = []
    # the longest unbroken pause
    best_len, best_mid = 0, None
    run_start = None
    for i, (tk, x, y, _h, paused) in enumerate(states):
        if paused and run_start is None:
            run_start = i
        elif not paused and run_start is not None:
            if i - run_start > best_len:
                best_len, best_mid = i - run_start, (run_start + i) // 2
            run_start = None
    if run_start is not None and len(states) - run_start > best_len:
        best_len, best_mid = len(states) - run_start, (run_start + len(states)) // 2
    if best_mid is not None and best_len > 1:
        tk, x, y, _h, _p = states[best_mid]
        out.append(("stop", tk, [x, y]))
    # the largest heading change between neighbouring samples
    worst, worst_i = 0.0, None
    for i in range(1, len(states)):
        a, b = states[i - 1][3], states[i][3]
        delta = abs((b - a + math.pi) % (2 * math.pi) - math.pi)
        if delta > worst:
            worst, worst_i = delta, i
    if worst_i is not None and worst >= math.radians(85):
        tk, x, y, _h, _p = states[worst_i]
        out.append(("turn", tk, [x, y]))
    return out


def body_blocks(body, point_xy, z, t=None, pad=0.0):
    """Does one body cover ``point_xy`` at height ``z``?

    Bodies are extruded footprints, so a ray is blocked where it passes through
    the footprint *below* the body's top. A camera looking down over a 2.7 m van
    is not blocked by it; one at eye level is.
    """
    top = float(body.get("top_m", body.get("top", 2.5)))
    if z > top:
        return False
    cx, cy = to_w(body["xy"])
    if body.get("shape") == "cylinder":
        radius = float(body.get("radius_m", body.get("radius", 0.3)))
        return math.hypot(point_xy[0] - cx, point_xy[1] - cy) <= radius + pad
    sx, sy = body.get("size_xy", [0.5, 0.5])
    yaw = -float(body.get("yaw_rad", 0.0))
    dx, dy = point_xy[0] - cx, point_xy[1] - cy
    lx = dx * math.cos(-yaw) - dy * math.sin(-yaw)
    ly = dx * math.sin(-yaw) + dy * math.cos(-yaw)
    return abs(lx) <= sx / 2 + pad and abs(ly) <= sy / 2 + pad


def movers_at(manifest, t):
    """Every mover as a body at time ``t``, in the manifest's own terms."""
    sys.path.insert(0, str(ROOT))
    from benchworlds import validate as V                        # noqa: PLC0415

    out = []
    for record in manifest.get("agents", []):
        body = dict(record)
        body["xy"] = list(V.mover_xy(record, t))
        out.append(body)
    return out


def sight_clear(manifest, eye, target, t, skip_id=None, samples=22, pad=0.05):
    """Is the straight line from ``eye`` to ``target`` clear at time ``t``?

    Checked against the static bodies **and every mover**, which is what the old
    check missed: it is how a camera ended up directly behind a walker's head.
    ``skip_id`` is the subject itself, which of course covers its own position.
    """
    bodies = list(manifest.get("static_colliders", []))
    bodies += [m for m in movers_at(manifest, t) if m.get("id") != skip_id]
    for k in range(1, samples):
        u = k / samples
        px = eye[0] + u * (target[0] - eye[0])
        py = eye[1] + u * (target[1] - eye[1])
        pz = eye[2] + u * (target[2] - eye[2])
        for body in bodies:
            if body_blocks(body, (px, py), pz, pad=pad):
                return False
    return True


def framed_eye(manifest, focus, extent, times, fov, size, skip_id=None,
               fill=0.45, aim_z=1.0):
    """A raised camera that can actually see ``focus`` for the whole clip.

    Raised 3 to 4 m and set back, looking down 30 to 45 degrees, which is the
    style the card and overview shots use and the only one that clears a van or
    a pillar. The distance is chosen so a subject ``extent`` metres tall spans
    about ``fill`` of the frame height, never closer than 5 m. Every candidate
    is scored by how often the subject's head, torso and feet are hidden over
    the whole clip, and one blocked sample in ten is the most that is accepted.

    Returns ``(eye, target, blocked_fraction)``.
    """
    x0, x1, yw0, yw1, _wall = arena_box(manifest)
    vertical_fov = 2.0 * math.atan(math.tan(fov / 2.0) * size[1] / size[0])
    # The slant range sets how big the subject looks; the ground distance and
    # the height are then its two components for a given pitch.
    slant = min(max(extent / max(fill * vertical_fov, 1e-6), 5.5), 17.0)
    target = [focus[0], focus[1], aim_z]
    checks = [0.05, aim_z, 1.70]          # feet, torso, head
    best = None
    # 30-45 degrees is the look the card and overview shots use. The height has
    # to follow the distance or the angle collapses: at 16 m a 3.5 m camera
    # looks down 12 degrees, which puts the subject on the horizon over a frame
    # of bare floor. The two steeper angles are for the Office, whose 2.5 m
    # room walls hide the floor from any shallow view (D-37).
    pitches = (34.0, 30.0, 40.0, 45.0, 55.0, 65.0)
    for step in range(24):
        angle = math.radians(15.0 * step)
        for pitch in pitches:
            lean = math.radians(pitch)
            ground = slant * math.cos(lean)
            height = slant * math.sin(lean)
            eye = [focus[0] + ground * math.cos(angle),
                   focus[1] + ground * math.sin(angle), height]
            if not (x0 + 0.3 < eye[0] < x1 - 0.3 and yw0 + 0.3 < eye[1] < yw1 - 0.3):
                continue
            if eye[2] > 18.0:
                continue
            blocked = total = 0
            for when, spot in times:
                for z in checks:
                    total += 1
                    if not sight_clear(manifest, eye, [spot[0], spot[1], z],
                                       when, skip_id=skip_id):
                        blocked += 1
            if total == 0:
                continue
            share = blocked / total
            if best is None or share < best[2]:
                best = (eye, [focus[0], focus[1], aim_z], share)
            if share <= 0.1:
                return best
    if best is None:
        return ([focus[0] + ground, focus[1], 3.5], target, 1.0)
    return best


def walker_track(record, t0, t1, step=0.4):
    """``[(time, xy)]`` for one mover across a clip, in Webots coordinates."""
    sys.path.insert(0, str(ROOT))
    from benchworlds import validate as V                        # noqa: PLC0415

    out = []
    when = t0
    while when <= t1 + 1e-9:
        out.append((when, to_w(V.mover_xy(record, when))))
        when += step
    return out



# ------------------------------------------------------------------------ shots
def plan_shots(manifest, frames_dir: Path, full: bool = True):
    x0, x1, yw0, yw1, wall = arena_box(manifest)
    center = [(x0 + x1) / 2, (yw0 + yw1) / 2, 0.0]
    corners = [[x, y, z] for x in (x0, x1) for y in (yw0, yw1) for z in (0.0, wall)]
    size = (STILL_W, STILL_H)
    az = math.atan2(-1.0, -0.8)                         # seen from the south-west
    shots, meta = [], {}

    overview = fit_eye(center, math.radians(-100), math.radians(36), 0.95, corners, size, margin=0.02)
    shots.append({"name": "overview", "type": "still", "t": 3.0, "camera": "cam_wide",
                  "eye": overview, "target": center})
    meta["overview"] = {"eye": overview, "target": center, "up": None, "fov": 0.95}
    if not full:
        return shots, meta

    map3d = fit_eye(center, az, math.radians(58), 0.55, corners, size, margin=0.05)
    shots.append({"name": "map3d", "type": "still", "t": 3.0, "camera": "cam_tele",
                  "eye": map3d, "target": center})
    meta["map3d"] = {"eye": map3d, "target": center, "up": None, "fov": 0.55}

    flat = [[x, y, 0.0] for x in (x0, x1) for y in (yw0, yw1)]
    top_eye = fit_eye(center, 0.0, math.radians(90), 0.7, flat + [[x, y, wall] for x, y, _ in flat],
                      size, margin=0.04, up=[0.0, 1.0, 0.0])
    top = {"eye": top_eye, "target": center, "up": [0.0, 1.0, 0.0], "fov": 0.7}
    shots.append({"name": "topdown", "type": "still", "t": 3.0, "camera": "cam_top",
                  **{k: top[k] for k in ("eye", "target", "up")}})
    meta["topdown"] = top

    ep0 = manifest["episodes"][0]
    s, g = to_w(ep0["start_xy"]), to_w(ep0["goal_xy"])
    heading = _norm([g[0] - s[0], g[1] - s[1]])
    best = None
    for k in range(12):                                   # a clear spot behind the drone
        ang = math.atan2(heading[1], heading[0]) + math.pi + math.radians(30) * ((k + 1) // 2) * (-1) ** k
        eye_xy = [s[0] + 1.8 * math.cos(ang), s[1] + 1.8 * math.sin(ang)]
        inside = x0 + 0.4 < eye_xy[0] < x1 - 0.4 and yw0 + 0.4 < eye_xy[1] < yw1 - 0.4
        clear = inside and not any(collider_hits(manifest, [s[0] + u * (eye_xy[0] - s[0]),
                                                            s[1] + u * (eye_xy[1] - s[1])])
                                   for u in (0.3, 0.5, 0.7, 0.9, 1.0))
        if clear:
            best = eye_xy
            break
    best = best or [s[0] - 1.8 * heading[0], s[1] - 1.8 * heading[1]]
    look = _norm([s[0] - best[0], s[1] - best[1]])
    close_eye = [best[0], best[1], 1.55]
    close_target = [s[0] + 0.5 * look[0], s[1] + 0.5 * look[1], 0.98]
    shots.append({"name": "closeup", "type": "still", "t": 3.0, "camera": "cam_wide",
                  "eye": close_eye, "target": close_target})
    meta["closeup"] = {"eye": close_eye, "target": close_target, "up": None, "fov": 0.95}

    shrink = [[center[0] + 0.72 * (c[0] - center[0]), center[1] + 0.72 * (c[1] - center[1]), c[2]]
              for c in corners]
    movers_eye = fit_eye(center, az + math.radians(25), math.radians(40), 0.8, shrink,
                         (CLIP_W, CLIP_H), margin=0.0)
    shots.append({"name": "movers", "type": "clip", "t0": 4.0, "t1": 12.0, "every_ms": 80,
                  "camera": "cam_clip", "eye": movers_eye, "target": center})
    meta["movers"] = {"eye": movers_eye, "target": center, "up": None, "fov": 0.8}

    route = [to_w(p) for p in ep0["route_waypoints"]]
    length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
    # flight 1: seen from the fixed mover camera; flight 2: chase camera
    f1 = 12.5
    e1 = f1 + length / FLIGHT_SPEED + 0.8
    shots.append({"name": "flight", "type": "clip", "t0": f1, "t1": round(e1, 2), "every_ms": 160,
                  "camera": "cam_clip", "eye": movers_eye, "target": center})
    f2 = round(e1 + 1.0, 2)
    e2 = f2 + length / FLIGHT_SPEED + 0.6
    shots.append({"name": "hero", "type": "clip", "t0": f2, "t1": round(e2, 2), "every_ms": 160,
                  "camera": "cam_chase", "follow": "drone"})
    meta["flight"] = {"eye": movers_eye, "target": center, "up": None, "fov": 0.8,
                      "route": route, "start_time": f1}
    meta["hero"] = {"route_m": round(length, 2), "speed_mps": FLIGHT_SPEED, "playback": "2x"}

    t = e2 + 0.3
    for i, ep in enumerate(manifest["episodes"]):
        si, gi = to_w(ep["start_xy"]), to_w(ep["goal_xy"])
        shots.append({"name": f"pair_{i:02d}", "type": "still", "t": round(t, 2),
                      "pads": [si[0], si[1], gi[0], gi[1]], "drone_xy": si, "camera": "cam_top",
                      **{k: top[k] for k in ("eye", "target", "up")}})
        t += 0.25
    # stop/turn: a fixed camera on the walker at the moment it stops, and at
    # the moment it turns. Two shots join into one GIF where one frame cannot
    # hold both; the Office's single walker does both at the same waypoint.
    clips = []
    for record in manifest["agents"]:
        if (record.get("motion") or {}).get("type") != "schedule":
            continue
        period = float((record.get("motion") or {}).get("period_s") or 0.0)
        for kind, when, xy in schedule_events(record):
            clips.append((record["behaviour"], kind, when, xy, period, record))
    # one stop and one turn, preferring the walker each was designed for
    # Prefer the walker each hazard was designed for: stop_and_go (or the
    # Office's combined stop_and_turn) for the stop, sudden_turn for the turn.
    # A stop_and_go corner can exceed 85 degrees too, so without this the turn
    # shot would be taken of the wrong walker.
    prefer = {"stop": ("stop_and_go", "stop_and_turn"),
              "turn": ("sudden_turn", "stop_and_turn")}
    picked = []
    for want in ("stop", "turn"):
        best = None
        for entry in clips:
            if entry[1] != want:
                continue
            if entry[0] in prefer[want]:
                best = entry
                break
            best = best or entry
        if best is not None:
            picked.append(best)
    stopturn_meta = []
    base = t + 0.5
    for i, (behaviour, kind, when, xy, period, record) in enumerate(picked):
        # The walker repeats its cycle, so take the next occurrence after
        # whatever is already planned rather than rewinding the clock.
        start = when
        if period > 0.1:
            while start < base:
                start += period
        elif start < base:
            start = base
        t0, t1 = round(start - 1.6, 2), round(start + 2.2, 2)
        # Frame on where the walker actually is across the whole clip, not on
        # the event point alone, and keep its head, torso and feet in sight.
        track = walker_track(record, t0, t1)
        middle = [sum(s[0] for _w, s in track) / len(track),
                  sum(s[1] for _w, s in track) / len(track)]
        eye, target, blocked = framed_eye(
            manifest, middle, 2.2, track, 0.8, (CLIP_W, CLIP_H),
            skip_id=record["id"], fill=0.42, aim_z=1.0)
        shots.append({"name": f"stopturn{i}", "type": "clip",
                      "t0": t0, "t1": t1,
                      "every_ms": 80, "camera": "cam_clip",
                      "eye": eye, "target": target})
        stopturn_meta.append({"kind": kind, "behaviour": behaviour,
                              "at_s": round(start, 2), "xy": xy,
                              "id": record["id"], "t0": t0, "t1": t1,
                              "every_ms": 80, "blocked": round(blocked, 3),
                              "eye": eye, "target": target, "fov": 0.8})
        base = start + 2.6
    if stopturn_meta:
        meta["stopturn"] = stopturn_meta
    t = base

    # obstacle tiles: one still per type this world is asked for.
    tile_meta = []
    for stem, caption, how in OBSTACLE_TILES.get(manifest["world"], []):
        xy = tile_subject(manifest, how)
        if xy is None:
            continue
        when = round(t, 2)
        # A mover is not where it started: aim at where it will be when the
        # shot is taken, or the cart is simply not in the picture.
        if how.get("mover_record") is not None:
            sys.path.insert(0, str(ROOT))
            from benchworlds import validate as _V                # noqa: PLC0415
            xy = to_w(_V.mover_xy(how["mover_record"], when))
        extent = float(how.get("extent", 2.4))
        eye, target, blocked = framed_eye(
            manifest, xy, extent, [(when, xy)], 0.95, (STILL_W, STILL_H),
            skip_id=how.get("mover_id"), fill=float(how.get("fill", 0.38)),
            aim_z=float(how.get("aim_z", 1.0)))
        shots.append({"name": f"tile_{stem}", "type": "still", "t": when,
                      "camera": "cam_wide", "eye": eye, "target": target})
        tile_meta.append({"stem": stem, "caption": caption, "xy": xy,
                          "blocked": round(blocked, 3)})
        t += 0.25
    if tile_meta:
        meta["tiles"] = tile_meta

    drone = {"route": route, "speed": FLIGHT_SPEED, "flights": [f1, f2], "z": 1.0}
    return shots, meta, drone


# ------------------------------------------------------------------------ worlds
def capture_variant(world_src: Path, out_world: Path, spec: dict) -> None:
    text = world_src.read_text(encoding="utf8")
    if 'controller "<extern>"' not in text:
        raise SystemExit(f"{world_src.name}: drone controller line not found")
    text = text.replace('controller "<extern>"', 'controller ""', 1)
    data = json.dumps(spec, separators=(",", ":")).replace("\\", "\\\\").replace('"', '\\"')
    cams = "\n".join(
        f'    Camera {{ name "{n}" fieldOfView {fov} width {w} height {h} antiAliasing TRUE }}'
        for n, (fov, w, h) in CAMERAS.items())
    rig = f"""DEF CAPTURE_RIG Robot {{
  translation 0 0 10
  name "capture rig"
  controller "dns_capture_rig"
  supervisor TRUE
  customData "{data}"
  children [
{cams}
  ]
}}
"""
    out_world.write_text(text + rig, encoding="utf8")


def run_webots(world: Path, log: Path, timeout: float) -> float:
    """Open a world, let the rig save its frames, and close Webots.

    The flags, the framing and the look are unchanged. Only how Webots is
    started differs by platform: there is no xvfb on Windows, and the binary
    sits under msys64, so the path and the environment come from
    ``dns.launcher`` -- the same resolver ``scripts/with_webots.py`` uses. The
    rig's cameras are offscreen, so ``--no-rendering`` still produces frames.
    """
    sys.path.insert(0, str(ROOT))
    from dns import launcher                                   # noqa: PLC0415

    home = launcher.find_webots_home()
    binary = launcher.webots_binary(home)
    env = launcher.controller_env(home)
    env.setdefault("LANG", "C.UTF-8")
    flags = ["--batch", "--mode=fast", "--stdout", "--stderr", "--minimize",
             "--no-rendering"]
    if os.name == "nt":
        args = [str(binary), *flags, str(world)]
    else:
        args = ["xvfb-run", "-a", "-s", "-screen 0 1920x1080x24",
                str(binary), *flags, str(world)]
    started = time.time()
    with open(log, "w", encoding="utf8") as handle:
        subprocess.run(args, stdout=handle, stderr=subprocess.STDOUT, env=env,
                       timeout=timeout)
    return time.time() - started


# ---------------------------------------------------------------------- drawing
def font(size, bold=False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT, size)


def label_strip(img: Image.Image, left: str, right: str = "", scale: float = 1.0) -> Image.Image:
    """Dark strip at the bottom with a title on the left and provenance on the right."""
    img = img.convert("RGB")
    w, h = img.size
    sh = max(18, int(30 * scale))
    out = Image.new("RGB", (w, h + sh), (24, 26, 30))
    out.paste(img, (0, 0))
    d = ImageDraw.Draw(out)
    f = font(max(11, int(17 * scale)))
    d.text((int(10 * scale), h + (sh - f.size) // 2 - 1), left, font=f, fill=(240, 240, 240))
    if right:
        tw = d.textlength(right, font=f)
        d.text((w - tw - int(10 * scale), h + (sh - f.size) // 2 - 1), right, font=f, fill=(175, 180, 188))
    return out


def tag(d: ImageDraw.ImageDraw, xy, text, rgb, size=22):
    """Rounded label with a pointer dot."""
    f = font(size, bold=True)
    x, y = xy
    tw = d.textlength(text, font=f)
    pad = 6
    box = [x + 10, y - size - 2 * pad - 6, x + 10 + tw + 2 * pad, y - 6]
    d.rounded_rectangle(box, radius=6, fill=rgb)
    d.text((box[0] + pad, box[1] + pad - 2), text, font=f, fill=(255, 255, 255))
    d.ellipse([x - 5, y - 5, x + 5, y + 5], fill=rgb, outline=(255, 255, 255), width=2)


def save_jpg(img: Image.Image, path: Path, cap_kb: int = 400) -> None:
    for q in (88, 84, 80, 76, 72, 68):
        img.save(path, quality=q, optimize=True, progressive=True)
        if path.stat().st_size <= cap_kb * 1024:
            return


def encode_gif(frames: list[Path], out: Path, fps: float, width: int, cap_mb: float,
               annotate=None) -> dict:
    """Annotate frames, then palette-encode with ffmpeg; shrink until under the cap."""
    tmp = out.parent / (out.stem + "_tmp")
    shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir(parents=True)
    for i, f in enumerate(frames):
        im = Image.open(f).convert("RGB")
        if annotate:
            im = annotate(im, i)
        im.save(tmp / f"f_{i:04d}.png")
    result = {}
    for colors, scale in ((160, 1.0), (128, 1.0), (96, 0.9), (80, 0.8), (64, 0.7)):
        w = int(width * scale) // 2 * 2
        vf = (f"scale={w}:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors={colors}:"
              f"stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i",
                        str(tmp / "f_%04d.png"), "-vf", vf, "-loop", "0", str(out)], check=True)
        size = out.stat().st_size / 1e6
        result = {"width": w, "colors": colors, "mb": round(size, 2), "frames": len(frames), "fps": fps}
        if size <= cap_mb:
            break
    shutil.rmtree(tmp, ignore_errors=True)
    return result


# --------------------------------------------------------------------- per world
def capture_world(key: str, frames_root: Path, timeout: float) -> dict:
    title, _, _ = WORLDS[key]
    runs = {}
    for tier in ("hard", "dynamic", "static"):
        manifest = json.loads((ROOT / "config" / "benchmark_v3" / f"BENCH3_{title}_{tier}_s001.json")
                              .read_text(encoding="utf8"))
        out = frames_root / key / tier
        shutil.rmtree(out, ignore_errors=True)
        out.mkdir(parents=True)
        if tier == "hard":
            shots, meta, drone = plan_shots(manifest, out, full=True)
            end = max(s.get("t", s.get("t1", 0)) for s in shots) + 2
        else:
            shots, meta = plan_shots(manifest, out, full=False)
            ep0 = manifest["episodes"][0]
            drone = {"xy": to_w(ep0["start_xy"]), "z": 1.0}
            end = 6.0
        spec = {"out_dir": str(out), "camera_period_ms": 80, "end_time": end,
                "drone": drone, "shots": shots}
        world = ROOT / "worlds" / f"CAPTURE3_{title}_{tier}_s001.wbt"
        capture_variant(ROOT / "worlds" / f"BENCH3_{title}_{tier}_s001.wbt", world, spec)
        seconds = run_webots(world, out / "webots.log", timeout)
        log = json.loads((out / "rig_log.json").read_text(encoding="utf8"))
        runs[tier] = {"seconds": round(seconds, 1), "shots": log["shots"], "meta": meta,
                      "manifest": manifest}
        print(f"[capture] {key}/{tier}: {len(log['shots'])} shots in {seconds:.0f} s", flush=True)
    return runs


def process_world(key: str, runs: dict, frames_root: Path, assets: Path) -> dict:
    title, folder, name = WORLDS[key]
    out = assets / folder
    out.mkdir(parents=True, exist_ok=True)
    hard = runs["hard"]
    meta, manifest = hard["meta"], hard["manifest"]
    fr = frames_root / key / "hard"
    seed = manifest.get("seed", 1)
    media = {"world": key, "name": name, "seed": seed, "provenance": PROVENANCE,
             "note": "Drone held or moved by the capture rig (kinematic preview).", "files": {}}

    def still(name_, cap_kb=400):
        return Image.open(fr / f"{name_}.png").convert("RGB")

    # overview
    img = label_strip(still("overview"), f"{name} · rush hour · seed {seed}", PROVENANCE, scale=1.5)
    save_jpg(img, out / "overview.jpg")

    # 3D map with start / goal tags
    img = still("map3d")
    d = ImageDraw.Draw(img)
    ep0 = manifest["episodes"][0]
    m = meta["map3d"]
    for label, xy, rgb in (("START", ep0["start_xy"], START_RGB), ("GOAL", ep0["goal_xy"], GOAL_RGB)):
        p = project(m["eye"], m["target"], m["up"], m["fov"], (STILL_W, STILL_H), [*to_w(xy), 0.0])
        if p:
            tag(d, p, label, rgb)
    save_jpg(label_strip(img, f"{name} · 3D map · rush hour", PROVENANCE, scale=1.5), out / "map3d.jpg")

    # top view with tags and a 2 m scale bar
    def top_annotate(im, ep, number=None, route=True):
        d = ImageDraw.Draw(im)
        t = meta["topdown"]
        pts = []
        if route:
            for xy in ep["route_waypoints"]:
                p = project(t["eye"], t["target"], t["up"], t["fov"], (STILL_W, STILL_H), [*to_w(xy), 0.0])
                pts.append(p)
            for a, b in zip(pts, pts[1:]):
                n = max(2, int(math.dist(a, b) / 14))
                for k in range(0, n, 2):
                    u0, u1 = k / n, (k + 1) / n
                    seg = [a[0] + u0 * (b[0] - a[0]), a[1] + u0 * (b[1] - a[1]),
                           a[0] + u1 * (b[0] - a[0]), a[1] + u1 * (b[1] - a[1])]
                    d.line(seg, fill=(20, 20, 20), width=8)
                    d.line(seg, fill=(255, 255, 255), width=4)
        for label, xy, rgb in (("START", ep["start_xy"], START_RGB), ("GOAL", ep["goal_xy"], GOAL_RGB)):
            p = project(t["eye"], t["target"], t["up"], t["fov"], (STILL_W, STILL_H), [*to_w(xy), 0.0])
            tag(d, p, label if number is None else f"{label} {number}", rgb)
        # 2 m scale bar from projected points
        x0, x1, yw0, yw1, _ = arena_box(manifest)
        a = project(t["eye"], t["target"], t["up"], t["fov"], (STILL_W, STILL_H), [x0 + 0.5, yw0 + 0.5, 0.0])
        b = project(t["eye"], t["target"], t["up"], t["fov"], (STILL_W, STILL_H), [x0 + 2.5, yw0 + 0.5, 0.0])
        if a and b:
            y = a[1] + 26
            d.rectangle([a[0], y - 4, b[0], y + 4], fill=(255, 255, 255), outline=(0, 0, 0))
            d.text((a[0], y + 8), "2 m", font=font(18, True), fill=(255, 255, 255),
                   stroke_width=2, stroke_fill=(0, 0, 0))
        return im

    img = top_annotate(still("topdown"), ep0)
    save_jpg(label_strip(img, f"{name} · top view · start/goal pair 0 and its A* route", PROVENANCE,
                         scale=1.5), out / "topdown.jpg")

    img = label_strip(still("closeup"), f"{name} · the drone at the start (LiDAR plane 1.14 m)",
                      PROVENANCE, scale=1.5)
    save_jpg(img, out / "closeup.jpg")

    # tiers panel: empty / with people / rush hour, same camera
    panels = []
    for tier in ("static", "dynamic", "hard"):
        im = Image.open(frames_root / key / tier / "overview.png").convert("RGB").resize((600, 338), Image.LANCZOS)
        panels.append(label_strip(im, TIER_NAMES[tier], "", scale=1.4))
    sheet = Image.new("RGB", (1800 + 20, panels[0].height), (24, 26, 30))
    for i, p in enumerate(panels):
        sheet.paste(p, (i * 610, 0))
    save_jpg(sheet, out / "tiers.jpg")

    # GIFs
    def strip_note(text):
        return lambda im, i: label_strip(im, text, PROVENANCE, scale=0.9)

    movers = sorted(fr.glob("movers_*.png"))
    media["files"]["movers.gif"] = encode_gif(
        movers, out / "movers.gif", 12.5, 800, 2.5,
        strip_note(f"{name} · rush hour · people and vehicles moving (real time)"))

    # flight from the fixed camera: ring around the drone, its trail, start and goal
    fl = meta["flight"]
    flight_log = next(s for s in hard["shots"] if s["name"] == "flight")
    times = flight_log["frame_times"]
    flight = sorted(fr.glob("flight_*.png"))[:len(times)]
    size = (CLIP_W, CLIP_H)

    def drone_at(tt):
        return [*route_point(fl["route"], FLIGHT_SPEED * max(0.0, tt - fl["start_time"])), 1.0]

    def flight_annotate(im, i):
        d = ImageDraw.Draw(im, "RGBA")
        for label, xy, rgb in (("START", ep0["start_xy"], START_RGB), ("GOAL", ep0["goal_xy"], GOAL_RGB)):
            p = project(fl["eye"], fl["target"], fl["up"], fl["fov"], size, [*to_w(xy), 0.0])
            if p:
                tag(d, p, label, rgb, size=15)
        tt = times[i]
        trail = [project(fl["eye"], fl["target"], fl["up"], fl["fov"], size,
                         drone_at(fl["start_time"] + k * 0.1))
                 for k in range(int((tt - fl["start_time"]) / 0.1) + 1)]
        trail = [p for p in trail if p]
        if len(trail) > 1:
            d.line(trail, fill=(255, 196, 0, 230), width=4)
        p = project(fl["eye"], fl["target"], fl["up"], fl["fov"], size, drone_at(tt))
        if p:
            r = 15
            d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], outline=(255, 196, 0, 255), width=4)
            d.text((p[0] + r + 4, p[1] - r - 4), "drone", font=font(17, True), fill=(255, 196, 0),
                   stroke_width=3, stroke_fill=(20, 20, 20))
        return label_strip(im, f"{name} · 2x speed · {PREVIEW_NOTE}", PROVENANCE, scale=0.8)

    media["files"]["flight.gif"] = encode_gif(flight, out / "flight.gif", 12.5, 800, 3.0, flight_annotate)
    media["files"]["card.gif"] = encode_gif(
        flight[::2], out / "card.gif", 6.25, 480, 1.0,
        lambda im, i: label_strip(flight_annotate(im, 2 * i).crop((0, 0, CLIP_W, CLIP_H)),
                                  f"{name}", "Webots", scale=1.6))
    hero = sorted(fr.glob("hero_*.png"))[:48]
    media["files"]["hero.gif"] = encode_gif(
        hero, out / "hero.gif", 12.5, 560, 3.0,
        strip_note(f"{name} · chase view · 2x speed · preview, not a navigation run"))

    pairs = []
    for i, ep in enumerate(manifest["episodes"]):
        im = Image.open(fr / f"pair_{i:02d}.png").convert("RGB")
        pairs.append(top_annotate(im, ep, number=i))
    tmp = fr / "points_frames"
    tmp.mkdir(exist_ok=True)
    paths = []
    for i, im in enumerate(pairs):
        p = tmp / f"p_{i:02d}.png"
        label_strip(im, f"{name} · start/goal pair {i} of 10 (seed {seed}) · a new pair every episode",
                    PROVENANCE, scale=1.5).save(p)
        paths.append(p)
    media["files"]["points.gif"] = encode_gif(paths, out / "points.gif", 1.1, 600, 1.2)

    # stop/turn: the walker Raina's review asked for, caught in the act. The
    # clips are joined so one GIF carries both the stop and the turn where a
    # single frame cannot.
    events = meta.get("stopturn", [])
    shots_by_clip = []
    for i in range(4):
        frames_i = sorted(fr.glob(f"stopturn{i}_*.png"))
        if frames_i:
            shots_by_clip.append((frames_i, events[i] if i < len(events) else None))
    if shots_by_clip:
        sys.path.insert(0, str(ROOT))
        from benchworlds import validate as V                    # noqa: PLC0415

        records = {r["id"]: r for r in manifest["agents"]}
        what = " and ".join(dict.fromkeys(
            {"stop": "a walker stops", "turn": "a walker turns"}[e["kind"]]
            for e in events if e)) or "a walker stops"
        behaviours = ", ".join(dict.fromkeys(e["behaviour"] for e in events if e))

        plan = []                 # one entry per output frame
        stopturn = []
        for frames_i, event in shots_by_clip:
            for k, path in enumerate(frames_i):
                stopturn.append(path)
                plan.append((event, k))

        def stopturn_annotate(im, index):
            event, k = plan[index]
            if event is None:
                return label_strip(im, f"{name} · {what}", PROVENANCE)
            when = event["t0"] + k * event["every_ms"] / 1000.0
            record = records.get(event["id"])
            d = ImageDraw.Draw(im, "RGBA")
            caption = None
            if record is not None:
                xy = to_w(V.mover_xy(record, when))
                feet = project(event["eye"], event["target"], None,
                               event["fov"], (CLIP_W, CLIP_H), [xy[0], xy[1], 0.03])
                if feet:
                    # a ring on the floor, so the eye finds the walker at once
                    rx, ry = 26, 11
                    d.ellipse([feet[0] - rx, feet[1] - ry,
                               feet[0] + rx, feet[1] + ry],
                              outline=(255, 214, 0, 255), width=4)
                    d.ellipse([feet[0] - rx - 2, feet[1] - ry - 2,
                               feet[0] + rx + 2, feet[1] + ry + 2],
                              outline=(20, 20, 20, 170), width=2)
                motion = record.get("motion") or {}
                if motion.get("type") == "schedule":
                    paused = V.schedule_state(
                        motion["waypoints"], motion["speeds_mps"],
                        motion["dwell_s"], float(motion["phase_s"]), when)[3]
                    turning = (not paused and abs(when - event["at_s"]) <= 0.45
                               and event["kind"] == "turn")
                    if paused:
                        caption = "stops"
                    elif turning:
                        caption = "turns"
            if caption:
                head = project(event["eye"], event["target"], None, event["fov"],
                               (CLIP_W, CLIP_H), [xy[0], xy[1], 1.95])
                if head:
                    tag(d, (head[0], head[1]), caption, (214, 70, 40), size=26)
            return label_strip(im, f"{name} · {what} ({behaviours})",
                               f"{PROVENANCE}, annotated")

        media["files"]["stopturn.gif"] = encode_gif(
            stopturn, out / "stopturn.gif", 12.5, 800, 3.0, stopturn_annotate)
        media["stopturn"] = events

    # the obstacle tiles this world contributes
    tiles_dir = assets / "obstacles"
    for entry in meta.get("tiles", []):
        source = fr / f"tile_{entry['stem']}.png"
        if not source.is_file():
            continue
        tiles_dir.mkdir(parents=True, exist_ok=True)
        img = label_strip(Image.open(source).convert("RGB"),
                          entry["caption"], PROVENANCE, scale=1.5)
        save_jpg(img, tiles_dir / f"{entry['stem']}.jpg", cap_kb=320)
        # Kept out of media["files"], which is hashed relative to this world's
        # own folder: the tiles are shared, one folder up.
        media.setdefault("obstacle_tiles", []).append({
            "file": f"obstacles/{entry['stem']}.jpg",
            "caption": entry["caption"],
            "kb": round((tiles_dir / f"{entry['stem']}.jpg").stat().st_size / 1024),
            "sha256": hashlib.sha256(
                (tiles_dir / f"{entry['stem']}.jpg").read_bytes()).hexdigest()})

    for f in ("overview.jpg", "map3d.jpg", "topdown.jpg", "closeup.jpg", "tiers.jpg"):
        media["files"][f] = {"kb": round((out / f).stat().st_size / 1024)}
    for f in list(media["files"]):
        media["files"][f]["sha256"] = hashlib.sha256((out / f).read_bytes()).hexdigest()
    media["runs"] = {tier: {"seconds": r["seconds"], "manifest_sha256": r["manifest"].get("sha256")}
                     for tier, r in runs.items()}
    media["hero"] = meta["hero"]
    (out / "media.json").write_text(json.dumps(media, indent=1), encoding="utf8")
    return media


def montage(assets: Path, frames: Path, keys: list[str]) -> None:
    tiles = []
    for key in keys:
        _, folder, name = WORLDS[key]
        im = Image.open(frames / key / "hard" / "overview.png").convert("RGB").resize((800, 450), Image.LANCZOS)
        d = ImageDraw.Draw(im)
        f = font(30, True)
        tw = d.textlength(name, font=f)
        d.rounded_rectangle([16, 16, 16 + tw + 24, 16 + 46], radius=10, fill=(24, 26, 30))
        d.text((28, 22), name, font=f, fill=(255, 255, 255))
        tiles.append(im)
    cols = 2
    rows = math.ceil(len(tiles) / cols)
    sheet = Image.new("RGB", (cols * 800 + (cols - 1) * 8, rows * 450 + (rows - 1) * 8), (24, 26, 30))
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % cols) * 808, (i // cols) * 458))
    sheet = label_strip(sheet, "DNS benchmark worlds v3.2 · rush-hour tier · seed 1", PROVENANCE,
                        scale=1.3)
    save_jpg(sheet, assets / "worlds_preview.jpg", cap_kb=600)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--worlds", nargs="*", default=list(WORLDS))
    ap.add_argument("--frames", type=Path, default=Path("/tmp/dns_capture"))
    ap.add_argument("--assets", type=Path, default=ROOT / "assets" / "worlds_v3")
    ap.add_argument("--timeout", type=float, default=1800)
    ap.add_argument("--skip-capture", action="store_true", help="reuse frames already captured")
    args = ap.parse_args(argv)
    args.assets.mkdir(parents=True, exist_ok=True)
    summary = {}
    for key in args.worlds:
        if args.skip_capture:
            runs = json.loads((args.frames / key / "runs.json").read_text(encoding="utf8"))
        else:
            runs = capture_world(key, args.frames, args.timeout)
            (args.frames / key / "runs.json").write_text(json.dumps(runs), encoding="utf8")
        summary[key] = process_world(key, runs, args.frames, args.assets)
        print(f"[media] {key}: " + ", ".join(f"{k} {v.get('mb', v.get('kb'))}"
                                             for k, v in summary[key]["files"].items()), flush=True)
    montage(args.assets, args.frames,
            [k for k in WORLDS if (args.frames / k / "hard" / "overview.png").exists()])
    return 0


if __name__ == "__main__":
    sys.exit(main())
