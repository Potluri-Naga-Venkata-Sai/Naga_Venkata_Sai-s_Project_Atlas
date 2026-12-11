# ATLAS-6R Cell 04 — Engineering Shift Handover (Black Box)

## 1. Verified Facts & Physical Limits
- **Geometry & Clearance (`01_shift_alpha_log.md`, `packages/robot-model/index.js`, `packages/collision-engine/index.js`):** `dTool = 0.14 m`, `EM-01` height = `0.08 m`. Swept collision checks include the carried box OBB, so TCP must clear obstacle tops by `>= 0.04 m` plus margin.
- **Speed Limit (`REC-02`, `docs/API_AND_ROBOT.md`):** Valid `speedScale` is `[0.05, 1.0]` (full `1.0` is legal and verified).
- **IK Continuity (`REC-03`, `packages/kinematics/index.js`):** Always pass `{ seedJoints: currentJoints }` to `solveIK` to prevent ~180° wrist flips.
- **Workcell Changes (`MC-412`):** `baffle_main` is now **0.42 m** tall (was 0.28 m); Station B shifted `+40 mm` in `+Y`; bounded sensor noise (`<= 12 mm`) is active on unheld scans.
- **Grasp & Release (`MC-412`, `REC-06`, `packages/simulation-engine/index.js`):** `graspRadiusXY = 0.032 m`, destination tolerance = `0.025 m`, max drop height = `45 mm` (`UNSAFE_DROP_HEIGHT`). On `GRIPPER_SLIP_FAULT`, call `openGripper()` and retry.

## 2. Outdated or False Claims (Do Not Repeat)
| Claim in Raw Logs | Source | Verdict | Verified Truth |
|---|---|---|---|
| `z = 0.36 m` clears `baffle_main` | `01_shift_alpha_log.md` | **OUTDATED** | `MC-412` raised `baffle_main` to `0.42 m`. |
| Max `speedScale` is `0.80` | `REC-02`, `05_shift_beta_contradiction.md` | **FALSE** | Engine allows `[0.05, 1.0]`; `1.2` failed, not `1.0`. |
| Grasp failure is an IK bug; rewrite `packages/kinematics/index.js` | `05_shift_beta_contradiction.md` | **FALSE** | `REC-06` shows `dXY = 9.4 mm` (accurate IK); failure was `GRIPPER_SLIP_FAULT`. |

## 3. Key Files & Next Actions
- **Active controller:** `candidate/controller/mission_controller.py` (configured via `candidate/atlas.config.json` in `command` mode).
- **Status:** Dynamic obstacle routing, `seedJoints` continuity, `speedScale = 1.0`, greedy path shortcutting, and `GRIPPER_SLIP_FAULT` recovery are implemented and passing 12/12 benchmark runs.
- **Next:** Run `npm run validate -- --level 2`, commit `candidate/` + `assessment/results.json`, and begin Level 3 (`assessment/level-03/TASK.md`).
