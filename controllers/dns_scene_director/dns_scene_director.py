"""Scene director for the DNS benchmark worlds v3 (preview).

Moves the bodies that have no controller of their own -- the loaded platform
cart and the van -- along the closed paths stored as JSON in this robot's
``customData`` by ``benchworlds``. Pedestrians are not moved here: Webots' own
``pedestrian`` controller walks them, with the same path rule.

Path rule (identical to Webots' pedestrian controller and to
``benchworlds.model.loop_position``, and tested to agree): at simulation time
t a body is ``speed * t`` metres along its closed polyline, starting at
waypoint 0 and returning from the last waypoint to the first. A vehicle keeps
a fixed heading. ``offset`` moves the PROTO origin back from the body centre
along that heading (the van's origin is its rear axle).

The bodies are kinematic: they have no physics node, so setting their pose
each step is exact and repeatable, like the v2 cart (ADR-006).
"""
import importlib.util
import json
import math
import pathlib

from controller import Supervisor

# The scheduled walkers' maths and Cyberbotics' gait, imported from the
# pedestrian controller rather than copied, so the Apache-2.0 code stays in one
# file under its own header (D-35). Webots will not start that file itself for a
# Pedestrian loaded from a raw URL, which is why this robot drives those walkers;
# the note at the bottom of dns_pedestrian.py has the measurement.
_PED = pathlib.Path(__file__).resolve().parent.parent / "dns_pedestrian" / "dns_pedestrian.py"
_spec = importlib.util.spec_from_file_location("dns_pedestrian_gait", _PED)
ped = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ped)


def loop_position(waypoints, speed, t):
    """Where a body is after ``t`` seconds on its closed path."""
    n = len(waypoints)
    lengths = [math.dist(waypoints[i], waypoints[(i + 1) % n]) for i in range(n)]
    perimeter = sum(lengths)
    if perimeter <= 0.0:
        return float(waypoints[0][0]), float(waypoints[0][1])
    s = (speed * t) % perimeter
    for i, length in enumerate(lengths):
        if s <= length or i == n - 1:
            a, b = waypoints[i], waypoints[(i + 1) % n]
            u = 0.0 if length <= 0.0 else min(s / length, 1.0)
            return (float(a[0] + u * (b[0] - a[0])), float(a[1] + u * (b[1] - a[1])))
        s -= length
    return float(waypoints[0][0]), float(waypoints[0][1])


def shuttle_position(a, b, v_max, a_max, dwell, phase, t):
    """Where a shuttling vehicle is at time ``t``.

    Mirrors ``benchworlds.model.shuttle_position`` exactly, and a test asserts
    the two agree to 1e-6 m. Trapezoidal speed: accelerate at ``a_max``, hold
    ``v_max``, decelerate, wait ``dwell``, then the same in reverse along a
    fixed heading, so the vehicle reverses instead of turning round.
    """
    ax, ay = float(a[0]), float(a[1])
    bx, by = float(b[0]), float(b[1])
    span = math.hypot(bx - ax, by - ay)
    if span <= 0.0:
        return ax, ay
    t = t + phase
    ramp = v_max / a_max
    ramp_distance = 0.5 * a_max * ramp * ramp
    if 2.0 * ramp_distance >= span:
        ramp = math.sqrt(span / a_max)
        ramp_distance = 0.5 * a_max * ramp * ramp
        cruise = 0.0
    else:
        cruise = (span - 2.0 * ramp_distance) / v_max
    leg = 2.0 * ramp + cruise
    period = 2.0 * (leg + dwell)
    phase_t = t % period
    if phase_t < leg:
        u, outbound = phase_t, True
    elif phase_t < leg + dwell:
        return bx, by
    elif phase_t < 2.0 * leg + dwell:
        u, outbound = phase_t - leg - dwell, False
    else:
        return ax, ay
    if u <= ramp:
        travelled = 0.5 * a_max * u * u
    elif u <= ramp + cruise:
        travelled = ramp_distance + v_max * (u - ramp)
    else:
        rest = leg - u
        travelled = span - 0.5 * a_max * rest * rest
    travelled = min(max(travelled, 0.0), span)
    s = travelled if outbound else span - travelled
    fraction = s / span
    return ax + fraction * (bx - ax), ay + fraction * (by - ay)


def pose_of(entry, t):
    """Body-centre position for one director entry at time ``t``."""
    motion = entry.get("motion", {"type": "loop"})
    if motion.get("type") == "shuttle":
        return shuttle_position(motion["a_xy"], motion["b_xy"], motion["v_max_mps"],
                                motion["a_max_mps2"], motion["dwell_s"],
                                motion["phase_s"], t)
    # A coupled body (a roll cage ahead of its pusher) shares the waypoints and
    # runs a fixed distance further along them.
    lead = motion.get("lead_m", 0.0) or 0.0
    speed = entry["speed"]
    offset = (lead / speed) if speed > 0.0 else 0.0
    return loop_position(entry["waypoints"], speed, t + offset)


def main():
    robot = Supervisor()
    step = int(robot.getBasicTimeStep())
    spec = json.loads(robot.getCustomData() or "{}")
    movers = []
    walkers = []
    for entry in spec.get("agents", []):
        node = robot.getFromDef(entry["def"])
        if node is None:
            print(f"[scene director] DEF {entry['def']} not found; skipped")
            continue
        if entry.get("motion", {}).get("type") == "schedule":
            joints = [node.getField(name) for name in ped.JOINT_NAMES]
            walkers.append({"entry": entry, "stand": 0.0,
                            "translation": node.getField("translation"),
                            "rotation": node.getField("rotation"),
                            "joints": joints})
            continue
        movers.append((entry, node.getField("translation"), node.getField("rotation")))
    print(f"[scene director] moving {len(movers)} bodies "
          f"and {len(walkers)} scheduled walker(s)")
    blend = (step / 1000.0) / ped.STAND_BLEND_S
    while robot.step(step) != -1:
        t = robot.getTime()
        for entry, translation, rotation in movers:
            x, y = pose_of(entry, t)
            yaw = entry["yaw"]
            x -= entry["offset"] * math.cos(yaw)
            y -= entry["offset"] * math.sin(yaw)
            translation.setSFVec3f([x, y, entry["z"]])
            rotation.setSFRotation([0.0, 0.0, 1.0, yaw])
        for walker in walkers:
            motion = walker["entry"]["motion"]
            x, y, heading, paused = ped.schedule_state(
                motion["waypoints"], motion["speeds_mps"], motion["dwell_s"],
                motion["phase_s"], t)
            distance = ped.schedule_distance(
                motion["waypoints"], motion["speeds_mps"], motion["dwell_s"],
                motion["phase_s"], t)
            target = 1.0 if paused else 0.0
            walker["stand"] += max(-blend, min(blend, target - walker["stand"]))
            angles, height = ped.gait_pose(distance, walker["stand"])
            for field, angle in zip(walker["joints"], angles):
                if field is not None:
                    field.setSFFloat(angle)
            walker["translation"].setSFVec3f([x, y, ped.ROOT_HEIGHT + height])
            walker["rotation"].setSFRotation([0.0, 0.0, 1.0, heading])


if __name__ == "__main__":
    main()
