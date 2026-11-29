"""Camera rig for README media: real Webots frames from offscreen Cameras.

The rig robot has no Shape, so it is invisible to the drone's LiDAR and to its
own cameras. It walks through a shot list read from ``customData`` (JSON) and
saves frames with ``Camera.saveImage``:

* ``still`` -- one frame at simulation time ``t``;
* ``clip``  -- frames from ``t0`` to ``t1``, one every ``every_ms``;
* each shot names its Camera device (``cam_wide``, ``cam_tele``, ``cam_top``,
  ``cam_clip``): a Camera's field of view is fixed in the world file;
* ``follow: "drone"`` -- a smoothed chase view behind and above the drone;
* clips log the simulation time of every frame, so overlays can be placed.

A shot may also move the start and goal pads (``pads``) and place the drone
(``drone_xy``), so one run can show several start/goal pairs.

The drone's own controller is switched off in the capture variant; this
supervisor holds it at flight height, or moves it along ``drone.route`` at
``drone.speed``, starting again at every time in ``drone.flights``. That is a kinematic preview of the
A* reference route -- *not* a navigation run -- and the media say so.

Built and driven by ``scripts/media/capture_preview.py``. Webots R2025a, ENU:
a Camera looks along its local +x axis, +z is up.
"""
from __future__ import annotations

import json
import math
import os
import sys

from controller import Supervisor


def _norm(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return [c / n for c in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def camera_axes(eye, target, up=None):
    """Forward, left and up unit vectors of a camera at ``eye`` looking at ``target``."""
    f = _norm([t - e for t, e in zip(target, eye)])
    u0 = list(up) if up else [0.0, 0.0, 1.0]
    if abs(sum(a * b for a, b in zip(f, _norm(u0)))) > 0.999:
        u0 = [0.0, 1.0, 0.0]
    left = _norm(_cross(u0, f))
    return f, left, _cross(f, left)


def look_at(eye, target, up=None):
    """Axis-angle rotation that points the rig's +x from ``eye`` to ``target``."""
    f, left, u = camera_axes(eye, target, up)
    m = [[f[0], left[0], u[0]], [f[1], left[1], u[1]], [f[2], left[2], u[2]]]
    trace = m[0][0] + m[1][1] + m[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle < 1e-9:
        return [0.0, 0.0, 1.0, 0.0]
    if abs(angle - math.pi) < 1e-6:
        x = math.sqrt(max(0.0, (m[0][0] + 1) / 2))
        y = math.sqrt(max(0.0, (m[1][1] + 1) / 2))
        z = math.sqrt(max(0.0, (m[2][2] + 1) / 2))
        if x > 1e-6:
            y = math.copysign(y, m[0][1])
            z = math.copysign(z, m[0][2])
        elif y > 1e-6:
            z = math.copysign(z, m[1][2])
        return [*_norm([x, y, z]), angle]
    s = 2.0 * math.sin(angle)
    axis = [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    return [*_norm(axis), angle]


def route_point(route, s):
    """Point and heading at arc length ``s`` along a polyline (clamped to its ends)."""
    for a, b in zip(route, route[1:]):
        seg = math.dist(a, b)
        if s <= seg:
            u = 0.0 if seg == 0 else s / seg
            return [a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])], _norm([b[0] - a[0], b[1] - a[1]])
        s -= seg
    a, b = route[-2], route[-1]
    return list(route[-1]), _norm([b[0] - a[0], b[1] - a[1]])


def main() -> int:
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    spec = json.loads(robot.getCustomData())
    out = spec["out_dir"]
    os.makedirs(out, exist_ok=True)

    period = int(spec.get("camera_period_ms", 80))
    cams = {}            # device name -> Camera, fetched when a shot first asks for it

    me = robot.getSelf()
    my_t, my_r = me.getField("translation"), me.getField("rotation")
    drone = robot.getFromDef("DNS_DRONE")
    d_t, d_r = drone.getField("translation"), drone.getField("rotation")
    pads = {name: robot.getFromDef(name) for name in ("START_PAD", "GOAL_PAD")}

    dspec = spec["drone"]
    route = dspec.get("route")
    speed = float(dspec.get("speed", 1.0))
    flights = sorted(float(v) for v in dspec.get("flights", []))   # start times of route flights
    z = float(dspec.get("z", 1.0))
    home_xy = dspec.get("xy") or (route[0] if route else [0.0, 0.0])

    def drone_state(t, shot):
        """Drone position and travel direction at time ``t``.

        Before the first flight the drone waits at the route's start; each
        flight restarts from the start; after a flight it waits at the goal.
        """
        if shot and shot.get("drone_xy"):
            return [*shot["drone_xy"], z], [1.0, 0.0]
        if route:
            started = [f for f in flights if f <= t]
            if started:
                (x, y), heading = route_point(route, speed * (t - started[-1]))
                return [x, y, z], heading
            return [route[0][0], route[0][1], z], route_point(route, 0.0)[1]
        return [home_xy[0], home_xy[1], z], [1.0, 0.0]

    shots = spec["shots"]
    log = []
    index, frame, settle, enabled_at, times = 0, 0, 0, None, []
    active = None
    cam_dir = None
    end_time = float(spec.get("end_time", 120.0))
    while robot.step(dt) != -1:
        t = robot.getTime()
        t_ms = int(round(t * 1000))
        shot = shots[index] if index < len(shots) else None
        pos, heading = drone_state(t, shot)
        d_t.setSFVec3f(pos)
        d_r.setSFRotation([0.0, 0.0, 1.0, 0.0])
        drone.resetPhysics()
        if shot is None or t > end_time:
            break
        start = shot.get("t", shot.get("t0", 0.0))
        if t + 1e-9 < start:
            continue

        which = shot.get("camera", "cam_clip" if shot["type"] == "clip" else "cam_wide")
        if which not in cams:
            cams[which] = robot.getDevice(which)
        if active != which:
            for name, cam in cams.items():
                if name == which:
                    cam.enable(period)
                else:
                    cam.disable()
            active, enabled_at, settle = which, t_ms, 0
        camera = cams[which]

        if shot.get("pads"):
            sx, sy, gx, gy = shot["pads"]
            pads["START_PAD"].getField("translation").setSFVec3f([sx, sy, 0.003])
            pads["GOAL_PAD"].getField("translation").setSFVec3f([gx, gy, 0.003])

        if shot.get("follow") == "drone":
            # smoothed chase view: behind the travel direction, high enough to
            # clear every obstacle (the tallest is about 3 m)
            cam_dir = heading if cam_dir is None else _norm(
                [0.97 * c + 0.03 * h for c, h in zip(cam_dir, heading)])
            back, height = float(shot.get("back", 3.0)), float(shot.get("height", 2.3))
            eye = [pos[0] - back * cam_dir[0], pos[1] - back * cam_dir[1], pos[2] + height]
            target = [pos[0] + 1.2 * cam_dir[0], pos[1] + 1.2 * cam_dir[1], pos[2] - 0.2]
            up = None
        else:
            eye, target, up = shot["eye"], shot["target"], shot.get("up")
        my_t.setSFVec3f(list(eye))
        my_r.setSFRotation(look_at(eye, target, up))

        settle += dt
        if settle < 2 * period or t_ms - enabled_at < 2 * period:
            continue
        if shot["type"] == "still":
            path = os.path.join(out, f"{shot['name']}.png")
            camera.saveImage(path, 100)
            log.append({"name": shot["name"], "t": round(t, 3), "eye": eye, "target": target,
                        "up": up, "drone": pos})
            index, settle = index + 1, 0
        else:
            every = int(shot.get("every_ms", period))
            if (t_ms - enabled_at) % every == 0:
                path = os.path.join(out, f"{shot['name']}_{frame:04d}.png")
                camera.saveImage(path, 100)
                times.append(round(t, 3))
                frame += 1
            if t >= shot["t1"]:
                log.append({"name": shot["name"], "t0": start, "t1": round(t, 3),
                            "frames": frame, "every_ms": every, "frame_times": times,
                            "eye": None if shot.get("follow") else eye,
                            "target": None if shot.get("follow") else target})
                index, frame, settle, cam_dir, times = index + 1, 0, 0, None, []
    with open(os.path.join(out, "rig_log.json"), "w", encoding="utf8") as handle:
        json.dump({"shots": log, "camera_period_ms": period}, handle, indent=1)
    robot.simulationQuit(0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
