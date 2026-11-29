"""Attach, report how many root nodes Webots built, and exit.

Used by ``scripts/warm_webots_cache.py``: opening the world is what warms the
asset cache, and the node count is a first, cheap sign that every PROTO
resolved (the full check is W1 in ``tests/client_validate_v3.py``).
"""
from __future__ import annotations

from controller import Supervisor

robot = Supervisor()
robot.step(int(robot.getBasicTimeStep()))
children = robot.getRoot().getField("children")
print(f"PROBE nodes={children.getCount()}")
print(f"PROBE time={robot.getTime():.3f}")
