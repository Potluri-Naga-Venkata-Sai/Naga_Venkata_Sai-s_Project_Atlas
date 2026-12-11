# Level 1 Engineering Questionnaire Answers

1. **Language & Routing Approach**:
   I chose Python (`candidate/controller/mission_controller.py`) running in `command` mode via `candidate/atlas.config.json`. The controller reads object, destination, and obstacle state dynamically from `scanEnvironment()` and `getObjectPose()`, then plans each transit move with a deterministic IK + swept-collision roadmap: it first tests a direct joint-space segment using `checkCollision()`, and if blocked, builds a fixed 3D waypoint grid covering over-wall, outer-arc, and side detours and runs Dijkstra's algorithm in joint space to find the shortest collision-free path.

2. **Physical Limits & Swept Collisions**:
   Swept link/carried-box collision checking and safe release height mattered most. Every candidate segment had to be verified with `checkCollision({ fromJoints, toJoints })` while carrying EM-01 so neither the arm links nor the 0.07 × 0.07 × 0.08 m module clipped obstacles, and the final drop height had to stay safely below the 45 mm `UNSAFE_DROP_HEIGHT` limit (`dest_pos[2] + 0.01 m`) to avoid constraint violations.

3. **Fault & Uncertainty Recovery**:
   In `grasp_with_retry()`, the controller re-queries `getObjectPose("EM-01")` on each attempt without adding artificial XY offsets, keeping the grasp centered under ±10 mm bounded sensor noise. After calling `closeGripper()`, it checks both the return code (`GRIPPER_SLIP_FAULT`) and `inspectGripper()` holding state; on a slip, it calls `openGripper()`, retracts to hover, and retries cleanly.

4. **Custom Scenario & Verification**:
   I added `candidate/experiments/custom_dual_obstacle.json`, combining the central barrier with an additional inner-corridor box obstacle, and verified it passes with zero collisions. A tight narrow-tunnel or overhead-ceiling layout that blocks all nodes in the fixed 3D waypoint grid could still break this planner (requiring finer adaptive sampling or RRT-Connect). I verified the exact `checkCollision()` response schema (`colliding` key) directly in `docs/API_AND_ROBOT.md` and `sdk/python/atlas_client.py` rather than assuming standard field names.
