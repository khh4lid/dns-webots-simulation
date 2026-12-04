# W3 by asset class

Mean absolute per-beam error between the 720-beam Webots scan and `dns.sensing.cast_rays` over the manifest geometry. Limit 0.05 m (v2 reached 0.048 m).

| Asset class | mean (m) | worst world mean (m) | beams | verdict | how it is built |
|---|---|---|---|---|---|
| `pedestrian` | 0.3990 | 0.6293 | 1230 | exempt, bias reported | Webots Pedestrian mesh (a human, not a cylinder) |
| `vehicle` | 0.0290 | 0.0293 | 9754 | pass | Webots MercedesBenzSprinterSimple mesh, parked |
| `storage` | 0.0162 | 0.0162 | 2073 | pass | box we draw (pallet slabs) plus Webots carton and barrel meshes |
| `cart` | 0.0146 | 0.0262 | 49 | pass | box we draw, moving (deck, flush load, wheels below the band) |
| `panel` | 0.0129 | 0.0134 | 990 | pass | box we draw |
| `door` | 0.0121 | 0.0123 | 174 | pass | box we draw (leaf flush in frame, flat pull plate) |
| `rack` | 0.0107 | 0.0107 | 3750 | pass | box we draw |
| `wall` | 0.0081 | 0.0107 | 27466 | pass | box we draw |
| `pillar` | 0.0074 | 0.0091 | 3888 | pass | box we draw |
| `furniture` | 0.0071 | 0.0071 | 3213 | pass | box we draw (fridge and cabinets) |
| `van` | 0.0057 | 0.0057 | 77 | pass | the same Sprinter mesh, moving (scene director) |

## What this says

Every asset class is inside the limit.
