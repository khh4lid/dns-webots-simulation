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
import json
import math

from controller import Supervisor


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


def main():
    robot = Supervisor()
    step = int(robot.getBasicTimeStep())
    spec = json.loads(robot.getCustomData() or "{}")
    movers = []
    for entry in spec.get("agents", []):
        node = robot.getFromDef(entry["def"])
        if node is None:
            print(f"[scene director] DEF {entry['def']} not found; skipped")
            continue
        movers.append((entry, node.getField("translation"), node.getField("rotation")))
    print(f"[scene director] moving {len(movers)} bodies")
    while robot.step(step) != -1:
        t = robot.getTime()
        for entry, translation, rotation in movers:
            x, y = loop_position(entry["waypoints"], entry["speed"], t)
            yaw = entry["yaw"]
            x -= entry["offset"] * math.cos(yaw)
            y -= entry["offset"] * math.sin(yaw)
            translation.setSFVec3f([x, y, entry["z"]])
            rotation.setSFRotation([0.0, 0.0, 1.0, yaw])


if __name__ == "__main__":
    main()
