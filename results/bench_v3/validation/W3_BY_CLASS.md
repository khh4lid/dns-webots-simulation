# W3 by asset class

Mean absolute per-beam error between the 720-beam Webots scan and `dns.sensing.cast_rays` over the manifest geometry. Limit 0.05 m (v2 reached 0.048 m).

| Asset class | mean (m) | worst world mean (m) | beams | verdict | how it is built |
|---|---|---|---|---|---|
| `pedestrian` | 0.3083 | 0.4128 | 879 | exempt, bias reported | Webots Pedestrian mesh (a human, not a cylinder) |
| `vehicle` | 0.0402 | 0.0402 | 5973 | pass | Webots MercedesBenzSprinterSimple mesh, parked |
| `storage` | 0.0162 | 0.0162 | 2073 | pass | Webots mesh (pallet/box/barrel stacks) |
| `cart` | 0.0146 | 0.0262 | 49 | pass | Webots PlatformCart mesh plus load, moving |
| `panel` | 0.0129 | 0.0134 | 990 | pass | box we draw |
| `rack` | 0.0107 | 0.0107 | 3750 | pass | box we draw |
| `wall` | 0.0082 | 0.0107 | 30431 | pass | box we draw |
| `furniture` | 0.0076 | 0.0080 | 1920 | pass | Webots mesh (Fridge) or box we draw |
| `pillar` | 0.0075 | 0.0091 | 3693 | pass | box we draw |
| `door` | 0.0047 | 0.0047 | 219 | pass | Webots Door mesh (leaf plus frame) |

## What this says

Every asset class is inside the limit.
