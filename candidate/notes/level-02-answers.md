# Level 2 Engineering Questionnaire Answers

1. **Black Box Design**:
   I created a persistent three-file handover under `candidate/black-box/`: `handover.json` (structured store separating `verified_facts`, `outdated_or_false_claims`, `key_files`, and `next_actions` with exact citations), `handover.md` (scannable summary for a fresh LLM chat or teammate), and `query_handover.py` (a zero-dependency CLI lookup script). Separating verified facts from debunked claims in JSON + Markdown prevents future shifts from repeating outdated assumptions.

2. **Contradictions Caught**:
   First, `01_shift_alpha_log.md` claimed `z = 0.36 m` clears `baffle_main` (0.28 m), which was invalidated by `MC-412` (`04_maintenance_change_order.txt`) raising the barrier to `0.42 m`. Second, `REC-02` and `05_shift_beta_contradiction.md` claimed `speedScale` cannot exceed `0.80` and blamed Station A grasp failures on IK; verifying against `REC-02`'s own error message (`[0.05, 1]`), `docs/API_AND_ROBOT.md`, and `REC-06` (`dXY = 9.4 mm`, `GRIPPER_SLIP_FAULT`) proved `speedScale = 1.0` is valid and the slip fault is a gripper issue, not IK.

3. **Optimization Hypothesis & Result**:
   I targeted conservative `speedScale` (`0.4–0.8`), excess hover heights (`+0.14/+0.18 m`), redundant post-release retraction, and unpruned Dijkstra waypoints. Adding greedy collision-checked path shortcutting, raising `speedScale` to `1.0`, tightening hover offsets to `+0.09/+0.10 m`, and removing the post-release retract improved average `simTime` from `8.1369 s` to `5.3363 s` (+34.42%), `totalJointMovement` from `9.6624 rad` to `8.7827 rad` (+9.10%), `endEffectorPathLength` from `2.0334 m` to `1.7620 m` (+13.35%), and `commandCount` from `10` to `9.17` (+8.30%) with 12/12 passes and 0 collisions.

4. **Trade-Offs & Continuity**:
   Tighter hover offsets and full `1.0` speed reduce passive clearance margin during approach and leave the gripper at the release pose rather than retracted, trading extra buffer for a 34.4% cycle-time gain while keeping swept collision checking intact. A fresh reader or LLM chat can immediately inspect `candidate/black-box/handover.md` or run `query_handover.py` to see exact physical limits, debunked claims, and active controller behavior without re-reading raw shift logs.
