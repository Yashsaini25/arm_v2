#!/usr/bin/env python3
import math
import sys
import numpy as np

sys.path.insert(0, "/home/yash/arm_v2_ws/install/arm_pick_place/lib/arm_pick_place")
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from shape_msgs.msg import SolidPrimitive
from pick_and_place_node import R_TOPDOWN_REF, REF_AZIMUTH, mat_to_quat, make_pose


JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]


class WorkspaceScanner(Node):
    def __init__(self):
        super().__init__("workspace_scanner")
        self.apply_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        assert self.apply_cli.wait_for_service(timeout_sec=30.0)
        assert self.ik_cli.wait_for_service(timeout_sec=30.0)
        U, _, Vt = np.linalg.svd(R_TOPDOWN_REF)
        self.R_ref = U @ Vt

    def set_flat_scene(self):
        scene = PlanningScene()
        scene.is_diff = True
        bp = CollisionObject()
        bp.header.frame_id = "world"
        bp.id = "workcell_baseplate"
        bp.operation = CollisionObject.ADD
        bp.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.55, 0.48, 0.010]))
        bp.primitive_poses.append(make_pose(0.095, 0.0, 0.005))
        scene.world.collision_objects.append(bp)
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.apply_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        assert fut.result() and fut.result().success

    def solve_ik(self, x: float, y: float, z: float, pitch_deg: float = 0.0):
        az = math.atan2(y, x)
        theta = az - REF_AZIMUTH
        cz, sz = math.cos(theta), math.sin(theta)
        Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        p = math.radians(pitch_deg)
        cp, sp = math.cos(p), math.sin(p)
        Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        ca, sa = math.cos(az), math.sin(az)
        R_az = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
        R_target = (R_az @ Ry @ R_az.T) @ (Rz @ self.R_ref)
        qx, qy, qz, qw = mat_to_quat(R_target)

        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = "grasp_contact"
        req.ik_request.avoid_collisions = True
        req.ik_request.robot_state.joint_state.name = list(JOINT_NAMES)
        req.ik_request.robot_state.joint_state.position = [
            max(-1.5, min(1.5, 0.42 - az)), -0.30, 0.40, -1.20, 0.40
        ]

        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = make_pose(x, y, z, qx, qy, qz, qw)
        req.ik_request.pose_stamped = ps

        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res and res.error_code.val == 1:
            nv = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            return [float(nv[j]) for j in JOINT_NAMES]
        return None


def main():
    rclpy.init()
    node = WorkspaceScanner()
    node.set_flat_scene()

    radii = [round(0.100 + 0.005 * i, 3) for i in range(33)]
    print("=== PART 1: Radial sweep at theta=0deg (5mm steps) ===", flush=True)
    for pre_z in (0.095, 0.090, 0.100):
        for pitch in (0.0, 10.0, 15.0, -10.0):
            valid = []
            first_fail_low = None
            first_fail_high = None
            for r in radii:
                sg = node.solve_ik(r, 0.0, 0.045, pitch_deg=pitch)
                sp = node.solve_ik(r, 0.0, pre_z, pitch_deg=pitch) if sg is not None else None
                if sg is not None and sp is not None:
                    valid.append((r, sg, sp))
                else:
                    if not valid:
                        first_fail_low = (r, sg is not None, sp is not None)
                    elif first_fail_high is None:
                        first_fail_high = (r, sg is not None, sp is not None)
            if valid:
                r_lo, sg_lo, sp_lo = valid[0]
                r_hi, sg_hi, sp_hi = valid[-1]
                print(
                    f"pre_z={pre_z:.3f} pitch={pitch:+5.1f}deg -> r in [{r_lo:.3f}, {r_hi:.3f}]m "
                    f"({len(valid)} pts, span={(r_hi - r_lo)*1000:.0f}mm) | fail_lo={first_fail_low} fail_hi={first_fail_high}",
                    flush=True,
                )
                print(f"   r_lo={r_lo:.3f}: grasp={[round(v,3) for v in sg_lo]} pre={[round(v,3) for v in sp_lo]}", flush=True)
                print(f"   r_hi={r_hi:.3f}: grasp={[round(v,3) for v in sg_hi]} pre={[round(v,3) for v in sp_hi]}", flush=True)
            else:
                print(f"pre_z={pre_z:.3f} pitch={pitch:+5.1f}deg -> NONE", flush=True)

    print("\n=== PART 2: Angular sweep at pre_z=0.095, pitch=+10deg & 0deg across [-80, +80]deg ===", flush=True)
    for pitch in (0.0, 10.0):
        print(f"--- pitch={pitch:+.1f}deg ---", flush=True)
        for th in range(-80, 85, 5):
            rad = math.radians(th)
            valid_rs = []
            for r in [round(0.130 + 0.005 * i, 3) for i in range(25)]:
                x, y = r * math.cos(rad), r * math.sin(rad)
                sg = node.solve_ik(x, y, 0.045, pitch_deg=pitch)
                sp = node.solve_ik(x, y, 0.095, pitch_deg=pitch) if sg is not None else None
                if sg is not None and sp is not None:
                    valid_rs.append(r)
            if valid_rs:
                print(f"  theta={th:+4d}deg: r in [{min(valid_rs):.3f}, {max(valid_rs):.3f}]m ({len(valid_rs)} pts)", flush=True)
            else:
                print(f"  theta={th:+4d}deg: NONE", flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
