"""Benchmark worlds v3: four Webots worlds matched to the TVT 2026 benchmark.

The benchmark (Wang, Zhou & Wu, IEEE TVT 2026) trains and tests in four
Gazebo worlds: Factory, Room, T and Park. This package builds Webots versions
of the same four scene types and adds what the benchmark leaves out:

* a new start and goal for every seed, instead of one fixed goal;
* static obstacles that change with the seed, instead of one fixed layout;
* pedestrians whose paths, speeds and looks change with the seed, plus a
  pedestrian that comes from behind and a moving vehicle in the ``hard`` tier;
* Webots' own textured assets (racks, vans, doors, people), checked against
  the R2025a source;
* rules that keep the scene fair for a single-plane LiDAR (``model.py``).

Status: **preview**. The generator, its rules and the files it writes are
checked by ``tests/test_benchworlds.py`` without Webots. The worlds have not
yet been opened in Webots; ``docs/benchmark/WORLDS_V3.md`` lists the checks to
run when they are.

Run::

    python -m benchworlds --all            # every world and tier, seed 1
    python -m benchworlds factory hard 7   # one world, one tier, one seed
"""

__all__ = ["assets", "model", "designs", "build", "wbt", "maps"]

#: v3.1 added ``episodes``: the ten start/goal pairs a seed carries. ``start_xy``
#: and ``goal_xy`` stay at the top level and are pair 0, so anything written
#: against the preview schema keeps working.
#:
#: v3.2 adds the ``schedule`` motion -- a speed per segment and a pause per
#: waypoint -- and the movers that use it, in the ``hard`` tier only. The
#: ``static`` and ``dynamic`` tiers are byte-identical to v3.1 apart from the
#: version and hash fields.
SCHEMA = "dns-bench-world-v3.2"
