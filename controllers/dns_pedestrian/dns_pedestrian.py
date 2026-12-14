# Copyright 1996-2024 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Changed from the Webots R2025a `pedestrian` controller
# (projects/humans/pedestrian/controllers/pedestrian/pedestrian.py): the
# constant-speed trajectory follower is replaced by the `schedule` motion, which
# takes a speed per segment and a pause at each waypoint; the gait is driven by
# distance walked instead of by time, so it scales with the current speed and
# freezes into a standing pose during a pause. The gait tables, the joint names
# and the body-part count are Cyberbotics' originals, unchanged.

"""Pedestrian that changes speed, stops and turns on the spot (D-20, D-21, D-22).

Run by the `schedule` walkers of the v3.2 benchmark worlds. The schedule arrives
as compact JSON on the command line, in Webots coordinates::

    --schedule={"waypoints":[[x,y],...],"speeds_mps":[...],"dwell_s":[...],"phase_s":0.0}

``speeds_mps[i]`` is the speed on the segment from waypoint i to i+1, the last
entry closing the loop back to waypoint 0. ``dwell_s[i]`` is the pause on
arriving at waypoint i, so ``dwell_s[0]`` is the pause on returning to 0.
"""
from controller import Supervisor

import json
import math
import optparse


# ---------------------------------------------------------------------------
# the timed closed loop -- copied verbatim from benchworlds/model.py (D-20).
#
# This runs in its own process inside Webots, so it cannot import the
# generator. tests/test_benchworlds.py pins this copy to the model's to 1e-6 m
# over two full periods; if you edit one, edit both.
# ---------------------------------------------------------------------------
def schedule_period(waypoints, speeds_mps, dwell_s):
    """One full cycle: every segment walked, every pause taken."""
    n = len(waypoints)
    total = float(sum(dwell_s[i] for i in range(n)))
    for i in range(n):
        length = math.dist(waypoints[i], waypoints[(i + 1) % n])
        speed = speeds_mps[i]
        if speed > 0.0:
            total += length / speed
    return total


def schedule_state(waypoints, speeds_mps, dwell_s, phase_s, t):
    """``(x, y, heading_rad, paused)`` for a walker on a timed closed loop."""
    n = len(waypoints)
    period = schedule_period(waypoints, speeds_mps, dwell_s)
    if period <= 0.0:
        return (float(waypoints[0][0]), float(waypoints[0][1]), 0.0, True)
    tau = (t + phase_s) % period
    for i in range(n):
        a, b = waypoints[i], waypoints[(i + 1) % n]
        length = math.dist(a, b)
        speed = speeds_mps[i]
        heading = (math.atan2(b[1] - a[1], b[0] - a[0]) if length > 0.0 else 0.0)
        walk = (length / speed) if speed > 0.0 else 0.0
        if tau < walk:
            u = tau / walk
            return (float(a[0] + u * (b[0] - a[0])),
                    float(a[1] + u * (b[1] - a[1])), heading, False)
        tau -= walk
        rest = dwell_s[(i + 1) % n]
        if tau < rest:
            return (float(b[0]), float(b[1]), heading, True)
        tau -= rest
    a, b = waypoints[n - 1], waypoints[0]
    return (float(b[0]), float(b[1]),
            math.atan2(b[1] - a[1], b[0] - a[0]), True)


def schedule_distance(waypoints, speeds_mps, dwell_s, phase_s, t):
    """Path length walked by time ``t``.

    The gait reads this instead of ``time * speed``, so a slow segment gives a
    short stride and a pause stops the legs rather than sliding the walker.
    """
    n = len(waypoints)
    period = schedule_period(waypoints, speeds_mps, dwell_s)
    if period <= 0.0:
        return 0.0
    lengths = [math.dist(waypoints[i], waypoints[(i + 1) % n]) for i in range(n)]
    perimeter = float(sum(lengths))
    elapsed = t + phase_s
    total = math.floor(elapsed / period) * perimeter
    tau = elapsed % period
    for i in range(n):
        speed = speeds_mps[i]
        walk = (lengths[i] / speed) if speed > 0.0 else 0.0
        if tau < walk:
            return total + (tau / walk) * lengths[i]
        tau -= walk
        total += lengths[i]
        rest = dwell_s[(i + 1) % n]
        if tau < rest:
            return total
        tau -= rest
    return total


# ---------------------------------------------------------------------------
# the gait, Cyberbotics' originals. Module level so the scene director can use
# them without a second copy: Webots will not start this file as a controller
# for a Pedestrian loaded from a raw URL (see the note at the bottom), so the
# director drives these walkers and imports the gait from here.
# ---------------------------------------------------------------------------
BODY_PARTS_NUMBER = 13
WALK_SEQUENCES_NUMBER = 8
ROOT_HEIGHT = 1.27
CYCLE_TO_DISTANCE_RATIO = 0.22
JOINT_NAMES = [
    "leftArmAngle", "leftLowerArmAngle", "leftHandAngle",
    "rightArmAngle", "rightLowerArmAngle", "rightHandAngle",
    "leftLegAngle", "leftLowerLegAngle", "leftFootAngle",
    "rightLegAngle", "rightLowerLegAngle", "rightFootAngle",
    "headAngle"
]
HEIGHT_OFFSETS = [  # those coefficients are empirical coefficients which result in a realistic walking gait
    -0.02, 0.04, 0.08, -0.03, -0.02, 0.04, 0.08, -0.03
]
ANGLES = [  # those coefficients are empirical coefficients which result in a realistic walking gait
    [-0.52, -0.15, 0.58, 0.7, 0.52, 0.17, -0.36, -0.74],  # left arm
    [0.0, -0.16, -0.7, -0.38, -0.47, -0.3, -0.58, -0.21],  # left lower arm
    [0.12, 0.0, 0.12, 0.2, 0.0, -0.17, -0.25, 0.0],  # left hand
    [0.52, 0.17, -0.36, -0.74, -0.52, -0.15, 0.58, 0.7],  # right arm
    [-0.47, -0.3, -0.58, -0.21, 0.0, -0.16, -0.7, -0.38],  # right lower arm
    [0.0, -0.17, -0.25, 0.0, 0.12, 0.0, 0.12, 0.2],  # right hand
    [-0.55, -0.85, -1.14, -0.7, -0.56, 0.12, 0.24, 0.4],  # left leg
    [1.4, 1.58, 1.71, 0.49, 0.84, 0.0, 0.14, 0.26],  # left lower leg
    [0.07, 0.07, -0.07, -0.36, 0.0, 0.0, 0.32, -0.07],  # left foot
    [-0.56, 0.12, 0.24, 0.4, -0.55, -0.85, -1.14, -0.7],  # right leg
    [0.84, 0.0, 0.14, 0.26, 1.4, 1.58, 1.71, 0.49],  # right lower leg
    [0.0, 0.0, 0.42, -0.07, 0.07, 0.07, -0.07, -0.36],  # right foot
    [0.18, 0.09, 0.0, 0.09, 0.18, 0.09, 0.0, 0.09]  # head
]
#: Seconds to settle into, or out of, the standing pose. Cosmetic only: the
#: walker's position comes from the schedule either way, so this cannot move it
#: and cannot affect a scan.
STAND_BLEND_S = 0.3


def gait_pose(distance: float, stand: float = 0.0):
    """``(joint angles, height offset)`` for a walker ``distance`` metres in.

    Driven by distance walked rather than by ``time * speed``, so a slow segment
    gives a short stride and a pause stops the legs instead of sliding the body.
    ``stand`` eases the whole pose towards standing: 0 walking, 1 still.
    """
    cycle = distance / CYCLE_TO_DISTANCE_RATIO
    current = int(cycle % WALK_SEQUENCES_NUMBER)
    ratio = cycle - int(cycle)
    following = (current + 1) % WALK_SEQUENCES_NUMBER
    angles = [(ANGLES[i][current] * (1 - ratio) + ANGLES[i][following] * ratio)
              * (1.0 - stand) for i in range(BODY_PARTS_NUMBER)]
    height = (HEIGHT_OFFSETS[current] * (1 - ratio)
              + HEIGHT_OFFSETS[following] * ratio) * (1.0 - stand)
    return angles, height


class ScheduledPedestrian (Supervisor):
    """Control a Pedestrian PROTO on a `schedule` motion."""

    def __init__(self):
        """Constructor: initialize constants."""
        self.BODY_PARTS_NUMBER = BODY_PARTS_NUMBER
        self.WALK_SEQUENCES_NUMBER = WALK_SEQUENCES_NUMBER
        self.ROOT_HEIGHT = ROOT_HEIGHT
        self.CYCLE_TO_DISTANCE_RATIO = CYCLE_TO_DISTANCE_RATIO
        self.current_height_offset = 0
        self.joints_position_field = []
        self.joint_names = JOINT_NAMES
        self.height_offsets = HEIGHT_OFFSETS
        self.angles = ANGLES
        self.STAND_BLEND_S = STAND_BLEND_S
        self.stand = 0.0
        Supervisor.__init__(self)

    def run(self):
        """Set the Pedestrian pose and position."""
        opt_parser = optparse.OptionParser()
        opt_parser.add_option("--schedule", default="",
                              help="Specify the schedule as compact JSON: waypoints, "
                                   "speeds_mps, dwell_s, phase_s")
        opt_parser.add_option("--step", type=int, help="Specify time step (otherwise world time step is used)")
        options, args = opt_parser.parse_args()
        if not options.schedule:
            print("You should specify the walk using the '--schedule' option.")
            return
        try:
            plan = json.loads(options.schedule)
        except ValueError as error:
            print(f"--schedule is not valid JSON: {error}")
            return
        self.waypoints = [[float(p[0]), float(p[1])] for p in plan["waypoints"]]
        self.speeds = [float(v) for v in plan["speeds_mps"]]
        self.dwells = [float(d) for d in plan["dwell_s"]]
        self.phase = float(plan.get("phase_s", 0.0))
        n = len(self.waypoints)
        if n < 3:
            print("The schedule should have at least 3 waypoints.")
            return
        if len(self.speeds) != n or len(self.dwells) != n:
            print("speeds_mps and dwell_s must be as long as waypoints.")
            return
        if min(self.speeds) <= 0.0:
            print("every segment speed must be above zero.")
            return
        if options.step and options.step > 0:
            self.time_step = options.step
        else:
            self.time_step = int(self.getBasicTimeStep())

        self.root_node_ref = self.getSelf()
        self.root_translation_field = self.root_node_ref.getField("translation")
        self.root_rotation_field = self.root_node_ref.getField("rotation")
        for i in range(0, self.BODY_PARTS_NUMBER):
            self.joints_position_field.append(self.root_node_ref.getField(self.joint_names[i]))

        while not self.step(self.time_step) == -1:
            time = self.getTime()
            x, y, heading, paused = schedule_state(
                self.waypoints, self.speeds, self.dwells, self.phase, time)
            distance = schedule_distance(
                self.waypoints, self.speeds, self.dwells, self.phase, time)

            # Gait phase from distance walked, so the stride matches the speed
            # of the segment the walker is on.
            # Ease between walking and standing still. A pause is a stop, not a
            # freeze-frame mid-stride.
            target = 1.0 if paused else 0.0
            limit = (self.time_step / 1000.0) / self.STAND_BLEND_S
            self.stand += max(-limit, min(limit, target - self.stand))

            angles, self.current_height_offset = gait_pose(distance, self.stand)
            for i in range(0, self.BODY_PARTS_NUMBER):
                self.joints_position_field[i].setSFFloat(angles[i])

            root_translation = [x, y, self.ROOT_HEIGHT + self.current_height_offset]
            rotation = [0, 0, 1, heading]

            self.root_translation_field.setSFVec3f(root_translation)
            self.root_rotation_field.setSFRotation(rotation)


# ---------------------------------------------------------------------------
# Why the scene director drives these walkers instead of Webots
#
# Webots never starts this file. The v3 worlds reference every PROTO by its raw
# R2025a URL (D-1), and for a Pedestrian loaded that way Webots resolves the
# `controller` field against the PROTO's own remote project, not against this
# repository's controllers/ tree -- so `controller "dns_pedestrian"` finds
# nothing and the walker stands still. Measured: W2 reported
# "movers that never moved (pedestrian controller? D-10): ['ped_6', 'ped_7']"
# and a marker written as the first statement of __main__ never appeared.
# D-10's note had assumed the repository tree is searched; it is not.
#
# `controllers/dns_scene_director` is a plain Robot declared in the world
# itself, so Webots does start it, and it already moves every body that has no
# controller of its own. It imports the schedule functions and `gait_pose` from
# this file and drives the scheduled walkers the same way. Keeping the code
# here keeps Cyberbotics' Apache-2.0 gait in one file, under its own licence
# header, rather than copied into ours (D-35).
#
# The entry point below is kept so this still runs as a controller wherever
# Webots can resolve it -- a world written against a local PROTO checkout.
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    ScheduledPedestrian().run()
