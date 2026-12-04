# Archive: Phase 1 (v2), the warehouse study

The first study of this project, presented at the 27 November 2026 meeting; the benchmark phase began the next day. It flew three PPO checkpoints through one 10 × 6 m warehouse with a moving cart, on six test layouts. Its worlds, scenarios, results and evidence are kept unchanged, so every number below can be re-run.

| | |
|---|---|
| **Full write-up** | [README_v2_phase1.md](README_v2_phase1.md): world specification, the 14 design decisions, verification, the reset cohorts, the v1 corrections, limitations, figures and references |
| **Meeting deck** | [DNS_SimEnv_FINAL_2026-11-27.pdf](../meetings/2026-11-27/DNS_SimEnv_FINAL_2026-11-27.pdf) |
| **Frozen build** | tag [`meeting-2026-11-27-v3`](https://github.com/khh4lid/dns-webots-simulation/tree/meeting-2026-11-27-v3) |
| **Data** | `results/v2_S6/`; every claim traced to a file in [`CLAIMS_EVIDENCE.csv`](../../evidence/CLAIMS_EVIDENCE.csv) |
| **Everything archived** | [docs/archive/](README.md) |

## Results

<img src="../../assets/gifs/hero_l00_success.gif" width="640" alt="A quadcopter flying through a warehouse past two storage racks while an orange cart crosses the aisle, reaching the blue goal pad">

<sub>Phase 1: PPO checkpoint `seed7` reaching the goal while a cart sweeps the aisle · WEBOTS CAPTURE · run `L00_C_ppo_seed7_v01`</sub>

One 10 × 6 m warehouse with a moving cart, and six layouts on a ladder from "barely changed" to "deliberately hard". Each layout was validated and frozen before any controller saw it. **540 episodes, 480 distinct configurations.**

| Layout | What changes | PPO, pooled over 3 checkpoints [Wilson 95 %] | Reference traversal |
|---|---|---|---|
| **L00** training | — | **24/45 = 0.533** [0.391, 0.671] | goal, 50 steps |
| **L01** perturbed | positions ±0.3 m, yaw ±10° | **20/45 = 0.444** [0.309, 0.588] | goal, 50 steps |
| **L02** mirrored | reflected about y = 0 | **24/45 = 0.533** [0.391, 0.671] | goal, 51 steps |
| **L03** aisle shift | racks moved, sides swapped | **20/45 = 0.444** [0.309, 0.588] | goal, 52 steps |
| **L04** clutter | extra crate stacks | *0/45, excluded:* the reference never reached the goal either | not reached |
| **L05** hard | narrow gate, hidden goal | **0/45** [0.000, 0.079] | goal, 56 steps |

- **Mirror test:** the same success on the exact mirror image of the training layout (24/45 on both), flown by a genuinely different route. This is no sign of left–right memorisation, but it does not prove there is none.
- **Generalisation limit:** 0/45 on L05, a layout the reference traversal proved passable.
- **Verification:**
  - the observation interval is 0.200000 s;
  - the LiDAR matches an analytic ray cast to 0.048 m per beam, and the moving cart to 0.0193 m (n = 650);
  - L00 reproduces 10/10 cells of v1 when the session is replayed in order, while a single episode run in isolation can drift up to 0.287 m ([detail](../verification/RESET_DETERMINISM.md));
  - six defects were found by these checks: five are fixed, and the reset is still open.

> [!IMPORTANT]
> **The Wilson intervals are approximate.** A Wilson interval assumes independent trials. The 15 cart-phase variants inside a cell are run back to back and are coupled through residual airframe state across the reset (`docs/verification/RESET_DETERMINISM.md`), so they are not strictly independent draws, and the intervals should be read as indicative rather than exact. Six layouts with one seed per family is a pilot; no trend is fitted.
