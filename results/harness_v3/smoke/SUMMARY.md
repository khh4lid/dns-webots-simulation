# Harness smoke test on the v3.2 worlds

**A smoke test, not a result.** One episode per world — the hard tier, seed 1,
start/goal pair 0 — for each Phase 1 controller and the A* follower, with
Tao Wan's LiDAR processing 1.0.0 switched on. It says the harness runs every
method on every world and writes a record; it says nothing about how well any
of them navigates. The 300-episode protocol runs are a separate task.

```
python scripts/run_harness_v3.py --smoke
```

| Controller | World | Outcome | Success 0.4 m | Success 1 m | Min clearance | Steps |
|---|---|---|:-:|:-:|--:|--:|
| `astar` | Factory | goal | yes | yes | 0.0 m | 65 |
| `astar` | Car Park | timeout | no | no | 0.0 m | 150 |
| `astar` | Office | goal | yes | yes | 0.1842 m | 54 |
| `astar` | Open Hall | goal | yes | yes | 0.0 m | 52 |
| `direct` | Factory | collision | no | no | 0.1083 m | 18 |
| `direct` | Car Park | collision | no | no | 0.1172 m | 18 |
| `direct` | Office | collision | no | no | 0.1723 m | 31 |
| `direct` | Open Hall | goal | yes | yes | 0.576 m | 39 |
| `ppo_seed7` | Factory | collision | no | no | 0.1751 m | 18 |
| `ppo_seed7` | Car Park | collision | no | no | 0.1424 m | 25 |
| `ppo_seed7` | Office | timeout | no | no | 0.6479 m | 150 |
| `ppo_seed7` | Open Hall | collision | no | no | 0.0389 m | 23 |
| `reactive` | Factory | collision | no | no | 0.0234 m | 26 |
| `reactive` | Car Park | collision | no | no | 0.0303 m | 18 |
| `reactive` | Office | collision | no | no | 0.0884 m | 14 |
| `reactive` | Open Hall | timeout | no | no | 0.3931 m | 150 |

16 records, 4 of them reaching the goal, in 4.7 minutes, with 0 failed session(s).
Every record carries the manifest's SHA-256, the controller's file hash and the
processing it ran with, so a row can always be traced back to the exact world and
code that produced it.

**Two things these rows do not mean.** The Phase 1 PPO checkpoint was trained on a
10 x 6 m warehouse with one moving cart; these are worlds it has never seen, and
`reactive` and `direct` are untuned references rather than methods. And the A*
follower is the environment's own test tool: it does **not** stop on contact, so its
outcome is whether it reached the goal and its 0.0 m clearances are walkers passing
through it. For every other controller the harness ends the episode at a contact, so
an `astar` row is not comparable with the rows above it.
