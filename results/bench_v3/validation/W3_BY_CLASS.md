# W3 by asset class

Mean absolute per-beam error between the 720-beam Webots scan and `dns.sensing.cast_rays` over the manifest geometry. Limit 0.05 m (v2 reached 0.048 m).

| Asset class | mean (m) | worst world mean (m) | beams | verdict | how it is built |
|---|---|---|---|---|---|
| `pedestrian` | 0.2977 | 0.4030 | 1347 | **over the limit** | Webots Pedestrian mesh (a human, not a cylinder) |
| `storage` | 0.1961 | 0.1961 | 1230 | **over the limit** | Webots mesh (pallet/box/barrel stacks) |
| `door` | 0.1530 | 0.1543 | 692 | **over the limit** | Webots Door mesh (leaf plus frame) |
| `vehicle` | 0.0653 | 0.0654 | 9416 | **over the limit** | Webots MercedesBenzSprinterSimple mesh, parked |
| `cart` | 0.0548 | 0.0785 | 115 | **over the limit** | Webots PlatformCart mesh plus load, moving |
| `panel` | 0.0305 | 0.0305 | 1023 | pass | box we draw |
| `van` | 0.0179 | 0.0179 | 44 | pass | the same Sprinter mesh, moving (scene director) |
| `pillar` | 0.0170 | 0.0195 | 3777 | pass | box we draw |
| `furniture` | 0.0142 | 0.0142 | 2753 | pass | Webots mesh (Fridge) or box we draw |
| `rack` | 0.0139 | 0.0147 | 3254 | pass | box we draw |
| `wall` | 0.0110 | 0.0117 | 29988 | pass | box we draw |

## What this says

Every class over the limit is a Webots **mesh** PROTO; every class under it is a box this generator draws itself. The reference ray-caster models each body as the box or cylinder the manifest records, so a mesh whose cross-section at 1.14 m is not that box cannot agree with it.

Over the limit: `pedestrian`, `storage`, `door`, `vehicle`, `cart`.
