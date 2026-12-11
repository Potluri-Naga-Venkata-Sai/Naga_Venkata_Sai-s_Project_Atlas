# Level 2 — Efficiency Optimization Notes

## Hypothesis
Our Level 1 baseline (`avgTime = 8.1369s`, `avgCmds = 10.0`) left significant cycle time on the table due to:
1. Conservative `speedScale` values (`0.4–0.8`) instead of the documented legal maximum `1.0`.
2. Excess vertical hover clearances (`+0.14 m` pick, `+0.18 m` place) and an unnecessary post-release retract command (`+0.15 s` dispatch overhead + travel time).
3. Multi-hop Dijkstra paths without post-processing shortcutting.

## Changes Applied (`candidate/controller/mission_controller.py`)
- Added **greedy path shortcutting** after Dijkstra planning, skipping redundant intermediate waypoints whenever `checkCollision()` confirms the direct segment is clear.
- Raised `speedScale` to `1.0` across transit and pick/place moves (within `[0.05, 1.0]`).
- Reduced hover clearances to `+0.09 m` (pick) and `+0.10 m` (place) and removed the redundant post-release retract move.

## Measured Results (6 Scenarios × 2 Seeds = 12 Runs)
| Metric | Level 1 Baseline | Optimized | Improvement |
|---|---|---|---|
| Pass Rate | 12/12 (100%) | 12/12 (100%) | Maintained |
| Avg `simTime` | 8.1369 s | 5.3363 s | **+34.42%** |
| Avg `totalJointMovement` | 9.6624 rad | 8.7827 rad | **+9.10%** |
| Avg `endEffectorPathLength` | 2.0334 m | 1.7620 m | **+13.35%** |
| Avg `commandCount` | 10.00 | 9.17 | **+8.30%** |
| Collisions / Violations | 0 / 0 | 0 / 0 | Maintained |

## Trade-Off Accepted
Tighter hover clearances (`0.09–0.10 m`) and higher speeds (`speedScale = 1.0`) reduce vertical safety margin during approach and leave the arm positioned above Station B after release rather than retracted. This is safe in simulation because every transit segment is still swept-collision-checked with `checkCollision()`, and zero collisions or violations occurred across all 12 runs.
