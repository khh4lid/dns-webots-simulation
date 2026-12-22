# LiDAR processing v1.0.0 on the v3.2 worlds

Run over the 20 recorded raw scans with `python scripts/check_lidar_processing.py --set v3`. Each scan carries the ray-cast truth for the same twelve sectors, so the error is measured against the geometry rather than against another sensor.

| World | Tier | From | Frames | Frames changed | Sectors changed | Error before | Error after | Walkers in range | Seen before | Seen after |
|---|---|---|--:|--:|--:|--:|--:|--:|--:|--:|
| Factory | dynamic | W3 poses | 8 | 0 | 0 | 0.0218 m | 0.0218 m | 1 | 1 | 1 |
| Factory | hard | W3 poses | 8 | 0 | 0 | 0.0361 m | 0.0361 m | 4 | 4 | 4 |
| Factory | static | W3 poses | 8 | 0 | 0 | 0.0164 m | 0.0164 m | 0 | 0 | 0 |
| Car Park | dynamic | W3 poses | 8 | 0 | 0 | 0.0158 m | 0.0158 m | 2 | 2 | 2 |
| Car Park | hard | W3 poses | 8 | 0 | 0 | 0.0635 m | 0.0635 m | 8 | 8 | 8 |
| Car Park | static | W3 poses | 8 | 0 | 0 | 0.0155 m | 0.0155 m | 0 | 0 | 0 |
| Office | dynamic | W3 poses | 8 | 0 | 0 | 0.0098 m | 0.0098 m | 2 | 2 | 2 |
| Office | hard | W3 poses | 8 | 1 | 2 | 0.0259 m | 0.0263 m | 3 | 3 | 2 |
| Office | static | W3 poses | 8 | 0 | 0 | 0.0041 m | 0.0041 m | 0 | 0 | 0 |
| Open Hall | dynamic | W3 poses | 8 | 0 | 0 | 0.0401 m | 0.0401 m | 4 | 4 | 4 |
| Open Hall | hard | W3 poses | 8 | 0 | 0 | 0.0994 m | 0.0994 m | 10 | 10 | 10 |
| Open Hall | static | W3 poses | 8 | 0 | 0 | 0.0284 m | 0.0284 m | 0 | 0 | 0 |
| Factory | dynamic | flight | 192 | 2 | 4 | 0.0719 m | 0.068 m | 197 | 194 | 194 |
| Factory | hard | flight | 195 | 6 | 15 | 0.1163 m | 0.1042 m | 297 | 283 | 283 |
| Car Park | dynamic | flight | 247 | 2 | 3 | 0.0354 m | 0.0353 m | 87 | 84 | 84 |
| Car Park | hard | flight | 296 | 19 | 49 | 0.3867 m | 0.3674 m | 294 | 251 | 250 |
| Office | dynamic | flight | 152 | 1 | 1 | 0.0326 m | 0.0314 m | 38 | 38 | 38 |
| Office | hard | flight | 152 | 1 | 1 | 0.0432 m | 0.042 m | 119 | 116 | 116 |
| Open Hall | dynamic | flight | 167 | 0 | 0 | 0.0444 m | 0.0444 m | 196 | 194 | 194 |
| Open Hall | hard | flight | 179 | 3 | 7 | 0.0712 m | 0.0671 m | 235 | 227 | 227 |

**Totals:** 1676 frames, 35 changed, 82 sectors changed. Latency 10.022 µs mean and 13.2 µs p95 per frame, against a 0.2 s command step.

A walker counts as **in range** when it is within 5 m and the ray-cast truth agrees that it is the nearest surface in its sector, to 0.25 m. It counts as **seen** when the sector is valid and reads that truth to the same band. Of 1497 walker sightings, 1421 were read correctly before the processing and 1419 after: it costs 2.

## The safety count

A sector marked unknown while the ray-cast truth has a real surface within 2.0 m: **47** of 82 silenced sectors. They are two different things, so they are counted apart.

**20 where the drone really was that close** — the truth is inside the 0.18 m floor, so the near reading was broadly right and the processing silenced it anyway. Every one is a flight frame in which a kinematic walker passed through the drone: the A* follower does not stop on contact, and the recorder passes no collision flag, so her `collision` escape could not fire. **The harness must pass that flag** (D-39); with it, these frames are left alone by design.

**27 where the near reading was false** — the truth is 0.2 to 2.0 m while the scan read under 0.18 m. The processing is right to refuse the reading, but the sector becomes unknown rather than reporting the real surface further out. That is the coverage her own limitations section names, measured here for the first time.

Split by what is nearest in the silenced sector:

| Nearest thing | Count |
|---|--:|
| `static` | 31 |
| `overtaking` | 5 |
| `road_vehicle` | 4 |
| `crossing` | 2 |
| `stop_and_go` | 2 |
| `emerging` | 1 |
| `sudden_turn` | 1 |
| `wandering` | 1 |

Every one of those frames:

| File | Frame | t (s) | Sector | Truth | Measured | Really touching | Nearest |
|---|--:|--:|--:|--:|--:|:-:|---|
| `flight_BENCH3_Factory_dynamic_s001.npz` | 20 | 5.77 | 8 | 0.0246 m | 0.167 m | yes | `static` |
| `flight_BENCH3_Factory_dynamic_s001.npz` | 105 | 22.62 | 1 | 0.7505 m | 0.1121 m | no | `crossing` |
| `flight_BENCH3_Factory_hard_s001.npz` | 16 | 4.97 | 3 | 1.0068 m | 0.0509 m | no | `crossing` |
| `flight_BENCH3_Factory_hard_s001.npz` | 16 | 4.97 | 9 | 1.3181 m | 0.1321 m | no | `static` |
| `flight_BENCH3_Factory_hard_s001.npz` | 16 | 4.97 | 10 | 1.2741 m | 0.1024 m | no | `overtaking` |
| `flight_BENCH3_Factory_hard_s001.npz` | 19 | 5.57 | 5 | 0.1315 m | 0.1629 m | yes | `static` |
| `flight_BENCH3_Factory_hard_s001.npz` | 106 | 22.82 | 1 | 0.6689 m | 0.0708 m | no | `emerging` |
| `flight_BENCH3_Factory_hard_s001.npz` | 106 | 22.82 | 3 | 1.6215 m | 0.0628 m | no | `static` |
| `flight_BENCH3_Factory_hard_s001.npz` | 106 | 22.82 | 4 | 1.4541 m | 0.1311 m | no | `overtaking` |
| `flight_BENCH3_Park_dynamic_s001.npz` | 72 | 16.17 | 3 | 0.0217 m | 0.1768 m | yes | `static` |
| `flight_BENCH3_Park_dynamic_s001.npz` | 96 | 20.97 | 8 | 0.1936 m | 0.0991 m | no | `static` |
| `flight_BENCH3_Park_dynamic_s001.npz` | 96 | 20.97 | 9 | 0.14 m | 0.0949 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 36 | 8.97 | 0 | 0.035 m | 0.0805 m | yes | `road_vehicle` |
| `flight_BENCH3_Park_hard_s001.npz` | 36 | 8.97 | 1 | 0.0362 m | 0.0816 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 36 | 8.97 | 10 | 0.0499 m | 0.1351 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 36 | 8.97 | 11 | 0.0363 m | 0.0974 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 37 | 9.17 | 5 | 1.1773 m | 0.0837 m | no | `stop_and_go` |
| `flight_BENCH3_Park_hard_s001.npz` | 56 | 12.97 | 9 | 0.2323 m | 0.0805 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 56 | 12.97 | 10 | 0.083 m | 0.0898 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 57 | 13.17 | 4 | 1.6837 m | 0.076 m | no | `stop_and_go` |
| `flight_BENCH3_Park_hard_s001.npz` | 59 | 13.57 | 0 | 0.2171 m | 0.1309 m | no | `road_vehicle` |
| `flight_BENCH3_Park_hard_s001.npz` | 59 | 13.57 | 9 | 0.867 m | 0.1519 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 59 | 13.57 | 10 | 0.3097 m | 0.1231 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 59 | 13.57 | 11 | 0.2253 m | 0.1219 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 61 | 13.97 | 1 | 0.1075 m | 0.0919 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 61 | 13.97 | 2 | 0.1469 m | 0.0805 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 61 | 13.97 | 3 | 0.4013 m | 0.0827 m | no | `overtaking` |
| `flight_BENCH3_Park_hard_s001.npz` | 62 | 14.17 | 0 | 0.1716 m | 0.0814 m | yes | `road_vehicle` |
| `flight_BENCH3_Park_hard_s001.npz` | 62 | 14.17 | 9 | 0.6852 m | 0.0811 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 64 | 14.57 | 11 | 0.1359 m | 0.166 m | yes | `road_vehicle` |
| `flight_BENCH3_Park_hard_s001.npz` | 66 | 14.97 | 9 | 0.0 m | 0.1479 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 67 | 15.17 | 7 | 0.0 m | 0.0665 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 68 | 15.37 | 1 | 0.1576 m | 0.1197 m | yes | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 68 | 15.37 | 2 | 0.2153 m | 0.0921 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 147 | 31.17 | 4 | 1.6973 m | 0.0578 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 147 | 31.17 | 6 | 1.156 m | 0.0736 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 147 | 31.17 | 7 | 1.1885 m | 0.0781 m | no | `static` |
| `flight_BENCH3_Park_hard_s001.npz` | 216 | 44.86 | 0 | 0.1181 m | 0.1283 m | yes | `sudden_turn` |
| `flight_BENCH3_Park_hard_s001.npz` | 216 | 44.86 | 11 | 0.1387 m | 0.1428 m | yes | `static` |
| `flight_BENCH3_T_hard_s001.npz` | 19 | 5.57 | 7 | 1.165 m | 0.1642 m | no | `static` |
| `flight_BENCH3_T_hard_s001.npz` | 19 | 5.57 | 8 | 1.1624 m | 0.1248 m | no | `static` |
| `flight_BENCH3_T_hard_s001.npz` | 19 | 5.57 | 9 | 1.1665 m | 0.1204 m | no | `overtaking` |
| `flight_BENCH3_T_hard_s001.npz` | 19 | 5.57 | 10 | 1.252 m | 0.1304 m | no | `static` |
| `flight_BENCH3_T_hard_s001.npz` | 38 | 9.37 | 4 | 1.8189 m | 0.0551 m | no | `wandering` |
| `flight_BENCH3_T_hard_s001.npz` | 152 | 31.86 | 8 | 0.7775 m | 0.1222 m | no | `static` |
| `w3_BENCH3_Room_hard_s001.npz` | 2 | 0.11 | 2 | 0.1104 m | 0.111 m | yes | `static` |
| `w3_BENCH3_Room_hard_s001.npz` | 2 | 0.11 | 3 | 0.0973 m | 0.1094 m | yes | `overtaking` |
