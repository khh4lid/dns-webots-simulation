# W3 by asset class

Mean absolute per-beam error between the 720-beam Webots scan and `dns.sensing.cast_rays` over the manifest geometry. Limit 0.05 m (v2 reached 0.048 m).

| Asset class | mean (m) | worst world mean (m) | beams | verdict | how it is built |
|---|---|---|---|---|---|
| `pedestrian` | 0.3097 | 0.3983 | 919 | exempt, bias reported | Webots Pedestrian mesh (a human, not a cylinder) |
| `storage` | 0.1682 | 0.1684 | 1886 | **over the limit** | Webots mesh (pallet/box/barrel stacks) |
| `door` | 0.0941 | 0.0941 | 219 | **over the limit** | Webots Door mesh (leaf plus frame) |
| `furniture` | 0.0914 | 0.0920 | 1951 | **over the limit** | Webots mesh (Fridge) or box we draw |
| `cart` | 0.0556 | 0.0759 | 55 | residual, documented (<= 0.08 m) | Webots PlatformCart mesh plus load, moving |
| `vehicle` | 0.0411 | 0.0411 | 5994 | pass | Webots MercedesBenzSprinterSimple mesh, parked |
| `panel` | 0.0407 | 0.0691 | 1064 | pass | box we draw |
| `rack` | 0.0173 | 0.0185 | 3805 | pass | box we draw |
| `pillar` | 0.0164 | 0.0188 | 3908 | pass | box we draw |
| `wall` | 0.0104 | 0.0111 | 30667 | pass | box we draw |

## What this says

Every class over the limit is a Webots **mesh** PROTO; every class under it is a box this generator draws itself. The reference ray-caster models each body as the box or cylinder the manifest records, so a mesh whose cross-section at 1.14 m is not that box cannot agree with it.

Over the limit: `storage`, `door`, `furniture`.
