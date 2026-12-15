# Webots validation of the v3 worlds

`--` means not run yet. W6 is filled in by the media step.

| World | W1 | W2 | W3 | W4 | W5 | W6 | W7 |
|---|---|---|---|---|---|---|---|
| Factory | pass | pass | pass | pass | pass | -- | pass |
| Park | pass | pass | pass | pass | pass | -- | pass |
| Room | pass | pass | pass | pass | pass | -- | pass |
| T | pass | pass | pass | pass | pass | -- | pass |

**W8 (pass):** the drone's look is visual only. One check on the drone, run in two static worlds, so it has no per-world column. [`w8.json`](w8.json)

## Recording flights (for the sensor team, not W7)

The A* follower flown on the tiers that have movers, with the 720-beam scan recorded at every control step. Walkers are kinematic, so a contact does not stop a flight; what matters here is the scan record, not whether the goal was reached.

| World | Tier | Pairs reached | Frames | MB |
|---|---|---|---|---|
| Factory | dynamic | 3/3 | 192 | 0.38 |
| Factory | hard | 3/3 | 195 | 0.40 |
| Park | dynamic | 3/3 | 247 | 0.38 |
| Park | hard | 2/3 | 296 | 0.62 |
| Room | dynamic | 3/3 | 152 | 0.39 |
| Room | hard | 3/3 | 152 | 0.40 |
| T | dynamic | 3/3 | 167 | 0.30 |
| T | hard | 3/3 | 179 | 0.35 |
