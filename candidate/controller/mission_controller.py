"""
PROJECT ATLAS — Python Candidate Mission Controller (Level 1)
Fault-resilient pick-and-place with deterministic IK + swept-collision planning.
"""

import heapq
import math
import sys
from pathlib import Path

# Allow importing the zero-dependency SDK client from sdk/python/
REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402


# ---------- Helper Utilities ----------

def joint_distance(q1: list[float], q2: list[float]) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(q1, q2)))


def extract_joints(state_data: dict) -> list[float]:
    return state_data.get("joints") or state_data.get("jointAngles") or state_data["q"]


def extract_position(entry: dict) -> list[float]:
    if "position" in entry:
        return list(entry["position"])
    if "center" in entry:
        return list(entry["center"])
    if "pose" in entry and "position" in entry["pose"]:
        return list(entry["pose"]["position"])
    raise KeyError(f"Could not find position in: {entry}")


def extract_yaw(entry: dict) -> float:
    if "yaw" in entry:
        return float(entry["yaw"])
    if "pose" in entry and "yaw" in entry["pose"]:
        return float(entry["pose"]["yaw"])
    return 0.0


def solve_ik_safe(client: AtlasClient, position: list[float], yaw: float, seed_joints: list[float]):
    res = client.solve_ik({"position": position, "yaw": yaw}, {"seedJoints": seed_joints})
    if not res.get("ok"):
        return None
    data = res.get("data") or {}
    return data.get("joints") or data.get("jointAngles") or data.get("solution")


def segment_is_clear(client: AtlasClient, q_from: list[float], q_to: list[float]) -> bool:
    res = client.check_collision({"fromJoints": q_from, "toJoints": q_to})
    if not res.get("ok"):
        return False
    data = res.get("data") or {}
    # Handle common collision response keys
    if "collision" in data:
        return not bool(data["collision"])
    if "collides" in data:
        return not bool(data["collides"])
    if "hasCollision" in data:
        return not bool(data["hasCollision"])
    if "clear" in data:
        return bool(data["clear"])
    return True


# ---------- Deterministic Motion Planner ----------

def plan_collision_free_path(
    client: AtlasClient,
    start_joints: list[float],
    goal_pose: dict,
) -> list[list[float]]:
    """
    Plans a deterministic, collision-free joint-space path:
    1. Tries a direct segment first.
    2. Falls back to a deterministic 3D waypoint graph + Dijkstra shortest path.
    """
    goal_pos = goal_pose["position"]
    goal_yaw = goal_pose.get("yaw", 0.0)

    goal_joints = solve_ik_safe(client, goal_pos, goal_yaw, start_joints)
    if goal_joints is None:
        raise RuntimeError(f"IK failed for goal pose: {goal_pose}")

    # Fast path: direct move is collision-free
    if segment_is_clear(client, start_joints, goal_joints):
        return [goal_joints]

    # Deterministic 3D grid covering over-wall, outer-arc, and side detours
    candidate_positions = []
    for x in (0.20, 0.34, 0.48, 0.62):
        for y in (-0.38, -0.20, 0.0, 0.20, 0.38):
            for z in (0.24, 0.44, 0.62):
                candidate_positions.append([x, y, z])

    nodes = [start_joints, goal_joints]
    for pos in candidate_positions:
        q = solve_ik_safe(client, pos, goal_yaw, start_joints)
        if q is not None:
            nodes.append(q)

    # Dijkstra over collision-free segments
    n = len(nodes)
    dist = [float("inf")] * n
    parent = [-1] * n
    dist[0] = 0.0
    pq = [(0.0, 0)]

    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        if u == 1:  # Reached goal node
            break
        for v in range(n):
            if u == v:
                continue
            w = joint_distance(nodes[u], nodes[v])
            if d + w < dist[v] and segment_is_clear(client, nodes[u], nodes[v]):
                dist[v] = d + w
                parent[v] = u
                heapq.heappush(pq, (dist[v], v))

    if parent[1] == -1:
        raise RuntimeError(f"No collision-free path found to {goal_pose}")

    path = []
    curr = 1
    while curr != 0:
        path.append(nodes[curr])
        curr = parent[curr]
    path.reverse()
    return path


def execute_planned_move(client: AtlasClient, goal_pose: dict, speed_scale: float = 0.8) -> None:
    state = client.get_robot_state()["data"]
    start_joints = extract_joints(state)
    path = plan_collision_free_path(client, start_joints, goal_pose)

    for q in path:
        res = client.move_joints(q, {"speedScale": speed_scale})
        if not res.get("ok"):
            raise RuntimeError(f"move_joints failed: {res.get('code')} - {res.get('message')}")


# ---------- Grasp & Place Routines ----------

def grasp_with_retry(client: AtlasClient, obj_id: str, max_attempts: int = 4) -> None:
    for attempt in range(1, max_attempts + 1):
        # Always re-read pose dynamically (handles ±10 mm bounded sensor noise without extra bias)
        obj_res = client.get_object_pose(obj_id)
        if not obj_res.get("ok"):
            raise RuntimeError(f"get_object_pose failed: {obj_res}")
        obj_data = obj_res["data"]
        pos = extract_position(obj_data)
        yaw = extract_yaw(obj_data)

        hover_pose = {"position": [pos[0], pos[1], pos[2] + 0.14], "yaw": yaw}
        grasp_pose = {"position": [pos[0], pos[1], pos[2]], "yaw": yaw}

        if attempt == 1:
            execute_planned_move(client, hover_pose, speed_scale=0.8)
        else:
            client.move_to_pose(hover_pose, {"mode": "linear", "speedScale": 0.5})

        # Descend straight into the capture zone
        desc = client.move_to_pose(grasp_pose, {"mode": "linear", "speedScale": 0.4})
        if not desc.get("ok"):
            execute_planned_move(client, grasp_pose, speed_scale=0.4)

        close_res = client.close_gripper()
        grip_data = client.inspect_gripper().get("data") or {}
        holding = bool(grip_data.get("holding") or grip_data.get("isHolding") or grip_data.get("heldObjectId"))

        if close_res.get("ok") and close_res.get("code") != "GRIPPER_SLIP_FAULT" and holding:
            print(f"[mission] Grasped {obj_id} on attempt {attempt}.")
            client.move_to_pose(hover_pose, {"mode": "linear", "speedScale": 0.5})
            return

        print(f"[mission] Grasp attempt {attempt} failed ({close_res.get('code')}). Retrying...")
        client.open_gripper()

    raise RuntimeError(f"Failed to grasp {obj_id} after {max_attempts} attempts.")


def run_mission(client: AtlasClient) -> None:
    env = client.scan_environment()["data"]
    state = client.get_robot_state()["data"]
    print(f"[mission] Scenario: {env['scenarioId']} | TCP: {state['endEffectorPose']['position']}")

    # 1. Read destination dynamically from env
    dest = env["destination"]
    dest_pos = extract_position(dest)
    dest_yaw = extract_yaw(dest)

    # 2. Pick up EM-01 with slip recovery
    grasp_with_retry(client, "EM-01")

    # 3. Transit safely around/over obstacles to hover above Processing Station B
    pre_place_pose = {
        "position": [dest_pos[0], dest_pos[1], dest_pos[2] + 0.18],
        "yaw": dest_yaw,
    }
    execute_planned_move(client, pre_place_pose, speed_scale=0.8)

    # 4. Descend within safe release height (EM-01 is 0.08 m tall -> center at surface + 0.045 m)
    place_pose = {
        "position": [dest_pos[0], dest_pos[1], dest_pos[2] + 0.045],
        "yaw": dest_yaw,
    }
    desc = client.move_to_pose(place_pose, {"mode": "linear", "speedScale": 0.4})
    if not desc.get("ok"):
        execute_planned_move(client, place_pose, speed_scale=0.4)

    # 5. Release and retract cleanly
    rel = client.open_gripper()
    if not rel.get("ok"):
        raise RuntimeError(f"open_gripper failed: {rel}")

    client.move_to_pose(pre_place_pose, {"mode": "linear", "speedScale": 0.6})

    status = client.get_mission_status()
    print(f"[mission] Final status: {status}")


if __name__ == "__main__":
    atlas = AtlasClient()
    run_mission(atlas)
