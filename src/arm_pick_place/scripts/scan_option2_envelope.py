#!/usr/bin/env python3
import math
import sys
import numpy as np

sys.path.insert(0, "/home/yash/arm_v2_ws/install/arm_pick_place/lib/arm_pick_place")
import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetPositionIK
from shape_msgs.msg import SolidPrimitive
from pick_and_place_node import (
    PickAndPlaceNode,
    R_TOPDOWN_REF,
    REF_AZIMUTH,
    mat_to_quat,
    make_pose,
    set_gazebo_pose,
)

JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


def tilted_frame(x: float, y: float, pitch_deg: float, R_ref: np.ndarray):
    """
    Build target orientation R_target and wrist backoff unit vector (R_target @ [0, 1, 0]).
    Positive pitch_deg tilts inward (r<=0.185); negative pitch_deg tilts wrist back so fingertips reach outward (r>0.185).
    """
    az = math.atan2(y, x)
    theta = az - REF_AZIMUTH
    cz, sz = math.cos(theta), math.sin(theta)
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    p = math.radians(pitch_deg)
    cp, sp = math.cos(p), math.sin(p)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    ca, sa = math.cos(az), math.sin(az)
    R_az = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
    R_target = (R_az @ Ry @ R_az.T) @ (Rz @ R_ref)
    # In link_5 / grasp_contact, -Y points toward fingertips, +Y points back up gripper shaft
    backoff_dir = R_target @ np.array([0.0, 1.0, 0.0])
    backoff_dir = backoff_dir / np.linalg.norm(backoff_dir)
    qx, qy, qz, qw = mat_to_quat(R_target)
    return R_target, (qx, qy, qz, qw), backoff_dir


def solve_ik_pose(node: PickAndPlaceNode, x: float, y: float, z: float, quat, seed_offset=None):
    az = math.atan2(y, x)
    j1 = max(-1.55, min(1.55, 0.42 - az))
    seeds = [
        [j1, -0.30, 0.40, -1.20, 0.40],
        [j1, 0.40, -0.10, -1.10, 0.10],
        [j1, 0.80, -0.45, -1.00, 0.00],
    ]
    if seed_offset is not None:
        seeds.insert(0, seed_offset)

    for s in seeds:
        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = "grasp_contact"
        req.ik_request.avoid_collisions = True
        req.ik_request.robot_state.joint_state.name = list(JOINT_NAMES)
        req.ik_request.robot_state.joint_state.position = list(s)

        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = make_pose(x, y, z, *quat)
        req.ik_request.pose_stamped = ps

        fut = node.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        res = fut.result()
        if res and res.error_code.val == 1:
            nv = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            return [float(nv[j]) for j in JOINT_NAMES]
    return None


def main():
    rclpy.init()
    node = PickAndPlaceNode(cli_mode="standard", cli_speed="fast", grid_world=True)
    node.wait_ready()

    # Load larger 0.62 x 0.56 m flat workcell baseplate into PlanningScene
    scene = PlanningScene()
    scene.is_diff = True
    bp = CollisionObject()
    bp.header.frame_id = "world"
    bp.id = "workcell_baseplate"
    bp.operation = CollisionObject.ADD
    bp.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.62, 0.56, 0.010]))
    bp.primitive_poses.append(make_pose(0.130, 0.0, 0.005))
    scene.world.collision_objects.append(bp)
    node._apply_scene(scene)
    node.set_acm_entry("workcell_baseplate", True, ["base_link"])

    print("=== PART 1: Outer Radial Pitch vs Reach Scan (theta=0deg, r=0.180..0.280m, 5mm steps) ===", flush=True)
    pitches = [0.0, -5.0, -10.0, -15.0, -20.0, -25.0, -30.0, -35.0, -40.0, -45.0]
    radii = [round(0.180 + 0.005 * i, 3) for i in range(21)]  # 0.180..0.280
    for r in radii:
        passing = []
        for p in pitches:
            R_t, q, bdir = tilted_frame(r, 0.0, p, node.R_ref)
            # Grasp midpoint at z=0.045; pregrasp backed off 0.055 along gripper's own axis
            pg = (r + 0.055 * bdir[0], 0.0 + 0.055 * bdir[1], 0.045 + 0.055 * bdir[2])
            sg = solve_ik_pose(node, r, 0.0, 0.045, q)
            sp = solve_ik_pose(node, pg[0], pg[1], pg[2], q, seed_offset=sg) if sg is not None else None
            if sg is not None and sp is not None:
                # Angle from world +Z
                tilt_from_vert = math.degrees(math.acos(max(-1.0, min(1.0, bdir[2]))))
                passing.append((p, round(tilt_from_vert, 1), [round(v, 2) for v in sg]))
        if passing:
            p_str = ", ".join(f"p={p:+.0f}(tilt={tv}deg)" for p, tv, _ in passing)
            print(f"  r={r:.3f}m: {p_str} | sample_j={passing[0][2]}", flush=True)
        else:
            print(f"  r={r:.3f}m: NONE", flush=True)

    print("\n=== PART 2: Compact Wing Bin Candidates (z_place=0.085, z_preplace=0.098, 7.6x7.6cm, h=5.5cm) ===", flush=True)
    candidates = [
        ("L_62_r180", 0.180, 62.0),
        ("L_65_r195", 0.195, 65.0),
        ("L_75_r180", 0.180, 75.0),
        ("L_85_r135_inner", 0.135, 85.0),
        ("L_95_r140_inner", 0.140, 95.0),
        ("L_105_r195", 0.195, 105.0),
        ("L_110_r180", 0.180, 110.0),
        ("R_-58_r180", 0.180, -58.0),
        ("R_-58_r195", 0.195, -58.0),
        ("R_-55_r180", 0.180, -55.0),
    ]
    for name, r, th_deg in candidates:
        rad = math.radians(th_deg)
        bx, by = r * math.cos(rad), r * math.sin(rad)
        _, q0, _ = tilted_frame(bx, by, 0.0, node.R_ref)
        _, qm5, _ = tilted_frame(bx, by, -5.0, node.R_ref)
        ok_0 = (solve_ik_pose(node, bx, by, 0.085, q0) is not None) and (solve_ik_pose(node, bx, by, 0.098, q0) is not None)
        ok_m5 = (solve_ik_pose(node, bx, by, 0.085, qm5) is not None) and (solve_ik_pose(node, bx, by, 0.098, qm5) is not None)
        print(f"  {name:16s} ({bx:+.3f}, {by:+.3f}) r={r:.3f} th={th_deg:+.0f}deg -> p0={ok_0} p-5={ok_m5}", flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
