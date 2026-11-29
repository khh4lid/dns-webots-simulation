"""Build a probe world, measure every in-reach asset in it, and tabulate (D-9).

Why
---
W3 compares the real 720-beam scan with the analytic reference, and the
reference models each body as the box or cylinder its manifest records. The
first full W3 run showed every *mesh* asset over the 0.05 m limit and every
box the generator draws itself comfortably under it:

    pedestrian 0.298   storage 0.196   door 0.153   vehicle 0.065  cart 0.055
    panel 0.031   pillar 0.017   furniture 0.014   rack 0.014   wall 0.011

That is a description problem, not a world problem: a human mesh is not a
0.30 m cylinder. This script measures what each asset actually presents at
1.14 m so the generator can record the footprint the sensor really sees.

Writes ``results/bench_v3/asset_probe.json`` and prints an expected-vs-measured
table. The probe world is generated into ``worlds/_probe_assets.wbt`` and is
never committed (``worlds/_*.wbt``).

Usage::

    python scripts/probe_assets.py
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds import wbt                                      # noqa: E402
from benchworlds.assets import DEFAULT_URL_FORM                  # noqa: E402
from benchworlds.model import (CRUISE_ALTITUDE_M, DRONE_RADIUS_M,  # noqa: E402
                               LIDAR_MOUNT_M, LIDAR_RANGE_M)

WORLD = PROJECT_ROOT / "worlds" / "_probe_assets.wbt"
PLAN = PROJECT_ROOT / "results" / "bench_v3" / "asset_probe_plan.json"
OUT = PROJECT_ROOT / "results" / "bench_v3" / "asset_probe.json"

#: Each asset, how the generator models it today, and the drawing to use.
#: ``expected`` is the footprint the manifest currently records, which is what
#: the W3 reference ray-caster believes.
SPECS = [
    {"asset": "pedestrian", "proto": "Pedestrian", "window_m": 1.0,
     "expected": {"shape": "cylinder", "radius_m": 0.30}},
    {"asset": "van", "proto": "MercedesBenzSprinterSimple", "window_m": 4.5,
     "expected": {"shape": "box", "half_x_m": 3.30, "half_y_m": 1.00}},
    {"asset": "cart_loaded", "proto": "PlatformCart", "window_m": 1.2,
     "expected": {"shape": "box", "half_x_m": 0.45, "half_y_m": 0.25}},
    {"asset": "pallet_stack", "proto": "WoodenPalletStack", "window_m": 1.4,
     "expected": {"shape": "box", "half_x_m": 0.60, "half_y_m": 0.40}},
    {"asset": "box_stack", "proto": "CardboardBox", "window_m": 1.0,
     "expected": {"shape": "box", "half_x_m": 0.30, "half_y_m": 0.30}},
    {"asset": "drum_stack", "proto": "OilBarrel", "window_m": 1.0,
     "expected": {"shape": "cylinder", "radius_m": 0.305}},
    {"asset": "door_closed", "proto": "Door", "window_m": 1.4,
     "expected": {"shape": "box", "half_x_m": 0.50, "half_y_m": 0.06}},
    {"asset": "fridge", "proto": "Fridge", "window_m": 1.2,
     "expected": {"shape": "box", "half_x_m": 0.35, "half_y_m": 0.35}},
]

SPACING = 9.0          # metres between probe stations, so clouds never mix
MARGIN = 6.0


def draw(w: wbt.Writer, spec: dict, xy) -> list:
    """One instance of the asset, centred on ``xy`` in the DNS frame."""
    x, y = wbt.to_w(xy)
    asset, name = spec["asset"], spec["asset"]
    if asset == "pedestrian":
        return [w.node("Pedestrian", translation=(x, y, wbt.PEDESTRIAN_ROOT_Z),
                       rotation=wbt.rot(0.0), name=name,
                       controllerArgs=wbt.MF((f"--trajectory={wbt.num(x)} {wbt.num(y)}",
                                              "--speed=0")))]
    if asset == "van":
        return [wbt.van(w, xy, 0.0, name, (0.9, 0.9, 0.9), None)]
    if asset == "cart_loaded":
        load = [w.node("CardboardBox",
                       translation=(0.03, 0.0, 0.105 + wbt.CART_LOAD[2] * (j + 0.5)),
                       name=f"{name} load {j + 1}", size=wbt.CART_LOAD) for j in range(3)]
        return [w.node("PlatformCart", translation=(x, y, 0.0), rotation=wbt.rot(0.0),
                       name=name, physics=None, slot=load)]
    if asset == "pallet_stack":
        return [w.node("WoodenPalletStack", translation=(x, y, 0.0),
                       rotation=wbt.rot(0.0), name=name, palletNumber=12,
                       palletSize=(1.2, 0.8, 0.14))]
    if asset == "box_stack":
        return [w.node("CardboardBox", translation=(x, y, 0.3 + 0.6 * j),
                       rotation=wbt.rot(0.0), name=f"{name} {j + 1}", size=(0.6, 0.6, 0.6))
                for j in range(3)]
    if asset == "drum_stack":
        return [w.node("OilBarrel", translation=(x, y, 0.44 + 0.88 * j),
                       rotation=wbt.rot(0.0), name=f"{name} {j + 1}",
                       height=0.88, radius=0.305, physics=None) for j in range(2)]
    if asset == "door_closed":
        return [w.node("Door", translation=(x, y, 0.0), rotation=wbt.rot(0.0), name=name,
                       size=(1.0, 0.12, 2.4), canBeOpen=False,
                       doorHandle=w.node("DoorLever", rotation=wbt.rot(0.0),
                                         hasStaticParent=True))]
    if asset == "fridge":
        return [w.node("Fridge", translation=(x, y, 0.0), rotation=wbt.rot(0.0), name=name,
                       mainColor=(0.85, 0.85, 0.87))]
    raise KeyError(asset)


def build_world() -> dict:
    w = wbt.Writer(DEFAULT_URL_FORM)
    stations = [(MARGIN + SPACING * i, 0.0) for i in range(len(SPECS))]
    high_x = MARGIN * 2 + SPACING * (len(SPECS) - 1)
    nodes = [
        w.node("WorldInfo", info=wbt.MF(("DNS asset probe: measure each asset's "
                                         "cross-section at the 1.14 m scan plane",
                                         "Generated by scripts/probe_assets.py; "
                                         "not committed")),
               title="DNS asset probe", basicTimeStep=8, coordinateSystem="ENU"),
        w.node("Viewpoint", orientation=(0.0, 1.0, 0.0, 1.2),
               position=(high_x / 2, -30.0, 22.0), near=0.2),
        w.node("TexturedBackground", texture="factory", luminosity=1.0),
        w.node("TexturedBackgroundLight", texture="factory", luminosity=1.0,
               castShadows=False),
        w.node("Floor", translation=(high_x / 2, 0.0, 0.0), name="floor",
               size=(high_x, 2 * MARGIN), tileSize=(2.0, 2.0),
               appearance=wbt.appearance(w, "RoughConcrete")),
    ]
    assets = []
    for spec, xy in zip(SPECS, stations):
        nodes.extend(draw(w, spec, xy))
        assets.append({**spec, "xy": list(xy), "yaw_rad": 0.0})
    sx, sy = wbt.to_w((MARGIN - 3.0, 0.0))
    nodes.append(w.node("DnsQuadcopter", "DNS_DRONE",
                        translation=(sx, sy, CRUISE_ALTITUDE_M), rotation=wbt.rot(0.0),
                        name="DnsDrone", controller="<extern>", supervisor=True,
                        collisionRadius=DRONE_RADIUS_M, lidarMaxRange=LIDAR_RANGE_M,
                        lidarResolution=720, lidarHeight=LIDAR_MOUNT_M))

    header = ["#VRML_SIM R2025a utf8", "",
              *[f'EXTERNPROTO "{u}"' for _, u in sorted(w.used.items(), key=lambda kv: kv[1])],
              "", "# Asset probe world. GENERATED, never committed.", ""]
    text = "\n".join(header) + "\n".join(w.text(n, 0) for n in nodes) + "\n"
    WORLD.write_text(text, encoding="utf8", newline="\n")
    plan = {"assets": assets}
    PLAN.parent.mkdir(parents=True, exist_ok=True)
    PLAN.write_text(json.dumps(plan, indent=1) + "\n", encoding="utf8")
    return plan


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, default=900.0)
    parser.add_argument("--boot-wait", type=float, default=12.0)
    parser.add_argument("--keep-world", action="store_true")
    args = parser.parse_args(argv)

    build_world()
    print(f"[probe] wrote {WORLD.relative_to(PROJECT_ROOT)} with {len(SPECS)} assets")
    completed = subprocess.run(
        [sys.executable, str(PROJECT_ROOT / "scripts" / "with_webots.py"),
         "--world", str(WORLD), "--timeout", str(args.timeout),
         "--boot-wait", str(args.boot_wait),
         str(PROJECT_ROOT / "tests" / "client_probe_assets.py"), "--",
         "--plan", str(PLAN), "--out", str(OUT)],
        cwd=str(PROJECT_ROOT), capture_output=True, text=True)
    print(completed.stdout[-2500:])
    if not OUT.is_file():
        print(completed.stderr[-1500:])
        print("[probe] no result file")
        return 1

    document = json.loads(OUT.read_text(encoding="utf8"))
    print(f"\n{'asset':<16}{'shape':<10}{'expected':<22}{'measured':<24}verdict")
    for entry in document["assets"]:
        want, got = entry["expected"], entry["measured"]
        if got is None:
            print(f"{entry['asset']:<16}{want['shape']:<10}{'':<22}{'NOT MEASURABLE':<24}-")
            continue
        if want["shape"] == "cylinder":
            expected = f"r={want['radius_m']:.3f}"
            measured = f"r={got['radius_m']:.3f} p95={got['p95_radius_m']:.3f}"
            delta = got["radius_m"] - want["radius_m"]
        else:
            expected = f"{want['half_x_m']:.2f} x {want['half_y_m']:.2f}"
            measured = f"{got['half_x_m']:.2f} x {got['half_y_m']:.2f}"
            delta = max(got["half_x_m"] - want["half_x_m"],
                        got["half_y_m"] - want["half_y_m"])
        flag = "ok" if abs(delta) <= 0.05 else f"model off by {delta:+.3f} m"
        print(f"{entry['asset']:<16}{want['shape']:<10}{expected:<22}{measured:<24}{flag}")

    if not args.keep_world:
        WORLD.unlink(missing_ok=True)
    print(f"\n[probe] wrote {OUT.relative_to(PROJECT_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
