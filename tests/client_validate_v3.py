"""Run the Webots checks W1-W5 for one v3 world file, in one session.

Launched through ``scripts/with_webots.py``, which starts Webots on the world
and runs this script as the drone's extern controller. One session does all of
W1-W5 because a cold world load costs minutes: splitting the checks across
sessions would multiply that for no gain.

| check | what it proves |
|---|---|
| W1 | every node in the ``.wbt`` was really built (D-4) |
| W2 | every mover follows the manifest's path model, and people do walk |
| W3 | the 720-beam scan agrees with ``cast_rays`` at >= 8 poses, by class |
| W4 | the real-time factor, measured after the asset cache is warm |
| W5 | a reset puts the movers and the drone back at their t = 0 pose |

Results go to ``--out`` as JSON. The caller merges the Webots log into W1,
because the log is only complete once Webots has exited.

Usage (through the harness)::

    python scripts/with_webots.py --world worlds/BENCH3_T_hard_s001.wbt \\
        tests/client_validate_v3.py -- --manifest config/benchmark_v3/BENCH3_T_hard_s001.json \\
        --out results/bench_v3/validation/raw/BENCH3_T_hard_s001.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import validate as V             # noqa: E402
from benchworlds.census import census             # noqa: E402
from benchworlds.model import (COMMAND_PERIOD_S, CRUISE_ALTITUDE_M,  # noqa: E402
                               LIDAR_RANGE_M)
from tests.raw_scan import RawScanLog             # noqa: E402

from controller import Supervisor                 # noqa: E402

W3_LIMIT_M = 0.05
#: Khaled's ruling: people keep the 0.30 m cylinder and are exempt from the
#: per-beam threshold; the bias is reported instead (F1).
W3_EXEMPT = {"pedestrian"}
#: Classes Khaled accepted as a documented residual rather than a failure. The
#: loaded platform cart is a Webots mesh plus three boxes, moving, and it is
#: seen by very few beams; 0.076 m worst case against a 0.08 m bound.
W3_TIER = {"cart": 0.08}
W2_LIMIT_M = 0.05
W5_LIMIT_M = 0.01


def agent_def(agent_id: str) -> str:
    return f"AGENT_{agent_id.upper()}"


class Checker:
    def __init__(self, world: Path, manifest: dict, raw_scans: Path | None = None):
        self.world = world
        self.manifest = manifest
        #: Step 7. The W3 poses are the only place in this client where a full
        #: 720-beam scan is taken, so they are what gets recorded for the
        #: sensor team. None means record nothing, which keeps W3 as it was.
        self.raw_path = raw_scans
        self.raw = None
        if raw_scans is not None:
            self.raw = RawScanLog(manifest,
                                  f"{manifest['world']}/{manifest['tier']}")
        self.robot = Supervisor()
        self.ts = int(self.robot.getBasicTimeStep())
        self.steps_per_command = max(1, round(COMMAND_PERIOD_S * 1000.0 / self.ts))
        self.drone = self.robot.getFromDef("DNS_DRONE")
        self.lidar = self.robot.getDevice("lidar")
        if self.lidar is not None:
            self.lidar.enable(self.ts)
        self.notes: list[str] = []

    # -- helpers ------------------------------------------------------------
    def step(self, n: int = 1) -> bool:
        for _ in range(n):
            if self.robot.step(self.ts) == -1:
                return False
        return True

    def root_children(self):
        field = self.robot.getRoot().getField("children")
        return [field.getMFNode(i) for i in range(field.getCount())]

    def mover_nodes(self) -> dict:
        out = {}
        for record in self.manifest["agents"]:
            out[record["id"]] = self.robot.getFromDef(agent_def(record["id"]))
        return out

    def pin(self, xy_dns, altitude: float = CRUISE_ALTITUDE_M) -> None:
        x, y = V.to_webots(xy_dns)
        self.drone.getField("translation").setSFVec3f([x, y, float(altitude)])
        self.drone.getField("rotation").setSFRotation([0.0, 0.0, 1.0, 0.0])

    def teleport(self, xy_dns, altitude: float = CRUISE_ALTITUDE_M) -> None:
        """Place the airframe exactly, the way dns/backend.py does it."""
        self.pin(xy_dns, altitude)
        self.drone.resetPhysics()
        for _ in range(3):
            self.pin(xy_dns, altitude)
            self.step()
        self.pin(xy_dns, altitude)

    def drone_xy(self) -> tuple[float, float]:
        return V.to_dns(self.drone.getPosition())

    def drone_yaw(self) -> float:
        """Heading in the DNS frame. Webots yaw is the negative of ours."""
        axis_angle = self.drone.getField("rotation").getSFRotation()
        return float(-axis_angle[3] if axis_angle[2] >= 0.0 else axis_angle[3])

    # -- W1 -----------------------------------------------------------------
    def w1(self) -> dict:
        declared = census(self.world)
        built = self.root_children()
        built_types: dict[str, int] = {}
        built_names: list[str] = []
        for node in built:
            name = node.getTypeName()
            built_types[name] = built_types.get(name, 0) + 1
            field = node.getField("name")
            if field is not None:
                try:
                    built_names.append(field.getSFString())
                except Exception:          # a field called name that is not SFString
                    pass

        missing_types = {}
        for kind, count in declared.types.items():
            got = built_types.get(kind, 0)
            if got != count:
                missing_types[kind] = {"declared": count, "built": got}
        extra_types = {k: v for k, v in built_types.items() if k not in declared.types}
        missing_defs = [d for d in declared.defs if self.robot.getFromDef(d) is None]
        missing_names = sorted(set(declared.names) - set(built_names))

        problems = []
        if declared.total != sum(built_types.values()):
            problems.append(f"root node count {sum(built_types.values())} != "
                            f"{declared.total} declared in the world file")
        for kind, counts in missing_types.items():
            problems.append(f"{kind}: {counts['built']} built, {counts['declared']} declared")
        for kind, count in extra_types.items():
            problems.append(f"{kind}: {count} built but not declared")
        for name in missing_defs:
            problems.append(f"DEF {name} did not instantiate")
        for name in missing_names:
            problems.append(f"named node {name!r} did not instantiate")
        return {
            "declared_root_nodes": declared.total,
            "built_root_nodes": sum(built_types.values()),
            "declared_types": declared.types,
            "declared_defs": list(declared.defs),
            "declared_named_nodes": len(declared.names),
            "externprotos": len(declared.externprotos),
            "externproto_forms": {
                "raw": sum(1 for u in declared.externprotos
                           if u.startswith("https://raw.githubusercontent.com/")),
                "webots": sum(1 for u in declared.externprotos if u.startswith("webots://")),
                "relative": sum(1 for u in declared.externprotos if u.startswith("..")),
            },
            "problems": problems,
            "pass": not problems,
        }

    # -- W2 and W4 ----------------------------------------------------------
    def w2_w4(self, seconds: float) -> tuple[dict, dict]:
        records = self.manifest["agents"]
        nodes = self.mover_nodes()
        absent = sorted(i for i, n in nodes.items() if n is None)
        samples = int(round(seconds / COMMAND_PERIOD_S))

        # The drone is parked out of the way: this check is about the movers,
        # and a drifting airframe must not collide with one of them.
        self.teleport(self.manifest["start_xy"])

        deviation = {i: 0.0 for i in nodes}
        travelled = {i: 0.0 for i in nodes}
        last = {}
        jumps = {i: 0.0 for i in nodes}
        heading_error = {i: 0.0 for i in nodes}
        # A PROTO's mesh need not face +x, so the absolute yaw of a node says
        # nothing on its own. The offset between node yaw and path heading is
        # calibrated on the first sample; what matters afterwards is whether
        # the body keeps that offset, i.e. keeps facing the way it travels.
        heading_bias: dict[str, float] = {}
        # A scheduled walker must be *still* while it is paused, not merely
        # near its waypoint: the stop is the hazard. Only a step whose *both*
        # ends are inside the pause counts -- the step that enters a pause
        # carries real travel, which is one control step of walking and would
        # read as 0.08 to 0.14 m of creep that is not creep. Samples within
        # 0.1 s of a boundary are skipped as well, because the pause can start
        # between two samples.
        pause_motion = {i: 0.0 for i in nodes}
        pause_samples = {i: 0 for i in nodes}
        was_paused: dict[str, bool] = {}
        overlaps = []
        t0_wall = time.perf_counter()
        t0_sim = self.robot.getTime()
        ok = True
        for k in range(samples + 1):
            t = self.robot.getTime()
            here = {}
            for record in records:
                node = nodes[record["id"]]
                if node is None:
                    continue
                # A vehicle PROTO is not centred on its origin, so the node's
                # position is converted to the footprint centre the manifest
                # describes before anything is compared (a Sprinter's body
                # sits 1.69 m ahead of its origin).
                xy = V.body_xy_of_node(record, V.to_dns(node.getPosition()))
                here[record["id"]] = xy
                want = V.mover_xy(record, t)
                deviation[record["id"]] = max(deviation[record["id"]],
                                              math.dist(xy, want))
                if record["id"] in last:
                    hop = math.dist(xy, last[record["id"]])
                    travelled[record["id"]] += hop
                    jumps[record["id"]] = max(jumps[record["id"]], hop)
                heading = V.mover_heading(record, t)
                if heading is not None:
                    node_yaw = -node.getField("rotation").getSFRotation()[3]
                    diff = (heading - node_yaw + math.pi) % (2 * math.pi) - math.pi
                    bias = heading_bias.setdefault(record["id"], diff)
                    error = abs((diff - bias + math.pi) % (2 * math.pi) - math.pi)
                    heading_error[record["id"]] = max(heading_error[record["id"]], error)
                motion = record.get("motion") or {}
                if motion.get("type") == "schedule":
                    paused = V.schedule_state(
                        motion["waypoints"], motion["speeds_mps"],
                        motion["dwell_s"], float(motion["phase_s"]), t)[3]
                    edge = any(
                        V.schedule_state(
                            motion["waypoints"], motion["speeds_mps"],
                            motion["dwell_s"], float(motion["phase_s"]),
                            t + d)[3] != paused
                        for d in (-0.1, 0.1))
                    if (paused and not edge and record["id"] in last
                            and was_paused.get(record["id"])):
                        pause_samples[record["id"]] += 1
                        pause_motion[record["id"]] = max(
                            pause_motion[record["id"]],
                            math.dist(xy, last[record["id"]]))
                    was_paused[record["id"]] = paused
                last[record["id"]] = xy
            for a in range(len(records)):
                for b in range(a + 1, len(records)):
                    ra, rb = records[a], records[b]
                    if ra["id"] not in here or rb["id"] not in here:
                        continue
                    pa = V.mover_placed(ra, t)
                    pb = V.mover_placed(rb, t)
                    gap = float(pa.surface_distance(np.array([here[rb["id"]]]))[0])
                    if gap <= 0.0 and rb["id"] not in [o["b"] for o in overlaps]:
                        overlaps.append({"a": ra["id"], "b": rb["id"],
                                         "t_s": round(t, 2)})
            if not self.step(self.steps_per_command):
                ok = False
                break
        wall = time.perf_counter() - t0_wall
        sim = self.robot.getTime() - t0_sim

        worst = max(deviation.values(), default=0.0)
        still = sorted(i for i, d in travelled.items() if d < 0.2)
        problems = []
        if absent:
            problems.append(f"movers missing from the world: {absent}")
        if worst > W2_LIMIT_M:
            problems.append(f"max path deviation {worst:.3f} m exceeds {W2_LIMIT_M} m")
        if still:
            problems.append(f"movers that never moved (pedestrian controller? D-10): {still}")
        if overlaps:
            problems.append(f"movers interpenetrated: {overlaps[:4]}")
        creeping = sorted(i for i, m in pause_motion.items() if m > W2_LIMIT_M)
        if creeping:
            problems.append(f"walkers that moved while paused: {creeping}")
        if not ok:
            problems.append("the simulation ended before the window closed")

        w2 = {
            "window_s": round(sim, 2),
            "samples": samples + 1,
            "movers": len(records),
            "max_path_deviation_m": round(worst, 4),
            "per_mover": {i: {"deviation_m": round(deviation[i], 4),
                              "travelled_m": round(travelled[i], 3),
                              "max_step_m": round(jumps[i], 4),
                              "max_heading_error_deg": round(math.degrees(heading_error[i]), 1)}
                          for i in sorted(nodes)},
            "paused_still": {i: {"samples": pause_samples[i],
                                 "max_motion_m": round(pause_motion[i], 4)}
                             for i in sorted(nodes) if pause_samples[i]},
            "interpenetrations": overlaps,
            "problems": problems,
            "pass": not problems,
        }
        factor = (sim / wall) if wall > 0 else float("nan")
        w4 = {"sim_s": round(sim, 2), "wall_s": round(wall, 2),
              "real_time_factor": round(factor, 3),
              "pass": factor >= 1.0,
              "note": "measured headless after the asset cache was warm (D-2)"}
        return w2, w4

    # -- W3 -----------------------------------------------------------------
    def w3(self) -> dict:
        if self.lidar is None:
            return {"problems": ["no lidar device on the drone"], "pass": False}
        poses = V.w3_poses(self.manifest)
        results = []
        per_class: dict[str, list[float]] = {}
        for pose in poses:
            self.teleport(pose["xy"])
            if not self.step():
                break
            t = self.robot.getTime()
            image = self.lidar.getRangeImage()
            if not image:
                continue
            # Compare against where the airframe really is, not where it was
            # asked to be, so a millimetre of settling cannot look like error.
            origin = self.drone_xy()
            if self.raw is not None:
                self.raw.add(image, t, origin, yaw=self.drone_yaw(),
                             tag=f"w3:{pose['label']}")
            error = V.scan_error(image, self.manifest, origin, t,
                                 resolution=len(image), max_range=LIDAR_RANGE_M)
            entry = {"label": pose["label"],
                     "xy": [round(v, 3) for v in origin],
                     "t_s": round(t, 2)}
            entry.update(error.record())
            results.append(entry)
            for kind, stats in error.per_class.items():
                per_class.setdefault(kind, []).extend([stats["mean_abs_m"]] * stats["beams"])

        means = [r["mean_abs_m"] for r in results if r["compared"] > 0]
        overall = float(np.mean(means)) if means else float("nan")
        classes = {k: {"beams": len(v), "mean_abs_m": round(float(np.mean(v)), 4)}
                   for k, v in sorted(per_class.items())}
        # People are exempt from the 0.05 m threshold, and the bias is reported
        # instead. A person keeps the 0.30 m collision cylinder that
        # CrowdNav-based work uses, but a Webots Pedestrian mesh is a torso:
        # measured 0.30 m across the shoulders and 0.12 m front-to-back
        # (results/bench_v3/asset_probe.json). The cylinder is the fair
        # envelope -- F1 only asks that the mesh reach 0.25 m from the body
        # axis at its widest, and 0.30 m does -- so the gap is a known bias in
        # the reference, not an unfair world.
        failing = sorted(k for k, s in classes.items()
                         if s["mean_abs_m"] > W3_TIER.get(k, W3_LIMIT_M)
                         and k not in W3_EXEMPT)
        # The gated aggregate: one mean over every beam whose class is not
        # exempt, weighted by beams because that is what the per-class lists
        # hold. Until this fix it filtered on the *pose* label -- start, goal,
        # pillar, vehicle, open -- against a *class* name, so it excluded
        # nothing and every walker's beams sat in a mean the message called
        # "static". It has read that way since v3.1 (30 Nov); the per-class
        # verdicts below were always right, and the v3.1 results stay as they
        # were recorded. The limit and the exempt class are unchanged, and the
        # van and the carts are in the aggregate, so it was never "static"
        # either (D-36).
        non_exempt = [m for k, v in per_class.items() if k not in W3_EXEMPT for m in v]
        non_exempt_mean = float(np.mean(non_exempt)) if non_exempt else None
        problems = []
        if len(results) < 8:
            problems.append(f"only {len(results)} poses scanned, 8 required")
        if not means or non_exempt_mean is None or non_exempt_mean > W3_LIMIT_M:
            shown = "n/a" if non_exempt_mean is None else f"{non_exempt_mean:.4f} m"
            problems.append(f"mean per-beam error {shown} over non-exempt "
                            f"classes exceeds {W3_LIMIT_M} m")
        if failing:
            problems.append(f"asset classes above the limit: {failing}")
        return {"poses": results, "poses_scanned": len(results),
                "mean_abs_m": round(overall, 4) if means else None,
                "mean_abs_m_note": ("every beam, people included, so it carries the "
                                    "bias below; the gate is non_exempt_mean_m"),
                "non_exempt_mean_m": (round(non_exempt_mean, 4)
                                      if non_exempt_mean is not None else None),
                "non_exempt_beams": len(non_exempt),
                "per_class": classes,
                "exempt_classes": sorted(W3_EXEMPT),
                "people_bias_note": ("a person is a 0.30 m cylinder in the collision "
                                     "model; the Webots mesh measures 0.30 m across "
                                     "and 0.12 m front-to-back, so beams hitting a "
                                     "walker carry that known bias"),
                "problems": problems, "pass": not problems}

    # -- W5 -----------------------------------------------------------------
    def w5(self) -> dict:
        """Does a reset put time, the movers and the drone back to t = 0?

        The movers are pure functions of ``getTime()``, so the claim under test
        is really that the simulator's clock and the controllers restart. An
        extern controller does not always survive ``simulationReset()``, so
        what happened is reported either way and the caller also compares a
        second, fresh launch of the same world.
        """
        records = self.manifest["agents"]
        self.robot.simulationReset()
        if not self.step():
            return {"reset_survived": False,
                    "problems": ["the controller did not survive simulationReset()"],
                    "pass": False, "note": "compare the fresh-launch record instead"}
        t = self.robot.getTime()
        nodes = self.mover_nodes()
        # Compared against the path model at the clock's *actual* value, not at
        # 0. One 8 ms step has to be taken before any node can be read, and a
        # 1.5 m/s walker covers 12 mm in that step: comparing it with its t = 0
        # pose would report that as error when the mover is exactly on track.
        offsets = {}
        allowance = {}
        for record in records:
            node = nodes[record["id"]]
            if node is None:
                continue
            xy = V.body_xy_of_node(record, V.to_dns(node.getPosition()))
            offsets[record["id"]] = round(math.dist(xy, V.mover_xy(record, t)), 4)
            # One physics step of this mover's own travel. A 1.5 m/s walker
            # covers 12 mm in an 8 ms step, so a flat 10 mm limit is below the
            # resolution the simulator can even express for the fast movers.
            allowance[record["id"]] = round(
                max(W5_LIMIT_M, float(record["speed_mps"]) * self.ts / 1000.0 + 0.001), 4)
        worst = max(offsets.values(), default=0.0)
        over = {i: (offsets[i], allowance[i]) for i in offsets
                if offsets[i] > allowance[i]}
        # The drone must also be back where the episode starts.
        drone_offset = round(math.dist(self.drone_xy(), self.manifest["start_xy"]), 4)
        problems = []
        if t > 0.5:
            problems.append(f"simulation time is {t:.3f} s after the reset, not ~0")
        for mover, (got, limit) in over.items():
            problems.append(f"{mover} is {got:.4f} m off its t=0 trajectory, "
                            f"more than the {limit:.4f} m one step of its own travel")
        if drone_offset > 0.05:
            problems.append(f"the drone is {drone_offset:.3f} m from the pair's start "
                            "after the reset")
        return {"reset_survived": True, "time_after_reset_s": round(t, 3),
                "mover_offsets_m": offsets, "one_step_allowance_m": allowance,
                "worst_offset_m": worst,
                "drone_offset_from_start_m": drone_offset,
                "criterion": ("each mover back on its t=0 trajectory to within one "
                              "physics step of its own travel; a flat 0.01 m is below "
                              "what the simulator can express for a 1.5 m/s walker"),
                "problems": problems, "pass": not problems}

    # -- t = 0 fingerprint, for the cross-launch comparison -----------------
    def t0_record(self) -> dict:
        return {"time_s": round(self.robot.getTime(), 3),
                "drone_xy": [round(v, 4) for v in self.drone_xy()],
                "movers": {i: [round(v, 4) for v in V.to_dns(n.getPosition())]
                           for i, n in self.mover_nodes().items() if n is not None}}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--world", type=Path, default=None)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=40.0)
    parser.add_argument("--only-t0", action="store_true",
                        help="record the t=0 fingerprint and exit (fresh-launch W5)")
    parser.add_argument("--raw-scans", type=Path, default=None,
                        help="write the 720-beam scans taken at the W3 poses here "
                             "(.npz), for the sensor team")
    args = parser.parse_args(argv)

    manifest = json.loads(args.manifest.read_text(encoding="utf8"))
    world = args.world or (PROJECT_ROOT / manifest["webots"]["world_file"])
    checker = Checker(world, manifest, raw_scans=args.raw_scans)

    out: dict = {"world_file": str(Path(manifest["webots"]["world_file"]).as_posix()),
                 "manifest": str(args.manifest.relative_to(PROJECT_ROOT).as_posix()),
                 "manifest_sha256": manifest["sha256"],
                 "world": manifest["world"], "tier": manifest["tier"],
                 "seed": manifest["seed"]}

    # A couple of steps so devices produce data before anything is measured.
    checker.step(2)

    if args.only_t0:
        out["t0"] = checker.t0_record()
    else:
        out["t0"] = checker.t0_record()
        out["W1"] = checker.w1()
        out["W3"] = checker.w3()
        out["W2"], out["W4"] = checker.w2_w4(args.seconds)
        out["W5"] = checker.w5()

    if checker.raw is not None:
        out["raw_scans"] = checker.raw.write(args.raw_scans)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n", encoding="utf8")
    for key in ("W1", "W2", "W3", "W4", "W5"):
        if key in out:
            state = "pass" if out[key].get("pass") else "FAIL"
            print(f"CHECK {key}: {state}")
            for problem in out[key].get("problems", [])[:6]:
                print(f"    - {problem}")
    if out.get("raw_scans", {}).get("frames"):
        print(f"CHECK raw scans: {out['raw_scans']['frames']} frame(s), "
              f"{out['raw_scans']['bytes'] / 1e6:.2f} MB -> {args.raw_scans}")
    print(f"CHECK wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
