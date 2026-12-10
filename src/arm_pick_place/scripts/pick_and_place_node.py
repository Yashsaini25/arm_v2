#!/usr/bin/env python3
import json
import math
import time
import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    BoundingVolume,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionIK
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


R_TOPDOWN_REF = np.array([
    [ 0.024977, -0.290156,  0.956653],
    [ 0.982260, -0.170783, -0.077445],
    [ 0.185851,  0.941617,  0.280743],
], dtype=float)
REF_AZIMUTH = 0.133362


def mat_to_quat(R: np.ndarray):
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return (x, y, z, w)


def make_pose(x: float, y: float, z: float, qx=0.0, qy=0.0, qz=0.0, qw=1.0) -> Pose:
    p = Pose()
    p.position.x = float(x)
    p.position.y = float(y)
    p.position.z = float(z)
    p.orientation.x = float(qx)
    p.orientation.y = float(qy)
    p.orientation.z = float(qz)
    p.orientation.w = float(qw)
    return p


class PickAndPlaceNode(Node):
    GRIPPER_OPEN = -0.05     # ~54 mm inner gap
    GRIPPER_CLOSED = -0.80   # ~23 mm inner gap (pinches 26 mm cylinder)

    ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
    READY_JOINTS = {
        "joint_1": 0.42,
        "joint_2": -0.30,
        "joint_3": 0.40,
        "joint_4": -1.20,
        "joint_5": 0.40,
    }

    BINS = {
        "red": (0.080, 0.155),
        "green": (-0.020, 0.175),
        "blue": (0.108, -0.142),
    }

    BUILTIN_TARGETS = [
        {"color": "red", "name": "cylinder_red", "x": 0.155, "y": 0.075, "z": 0.090},
        {"color": "green", "name": "cylinder_green", "x": 0.170, "y": 0.000, "z": 0.090},
        {"color": "blue", "name": "cylinder_blue", "x": 0.155, "y": -0.075, "z": 0.090},
    ]

    def __init__(self):
        super().__init__("pick_and_place_node")
        self.declare_parameter("use_builtin_targets", True)

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.apply_scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")

        self.detected_targets = None
        self.create_subscription(String, "/detected_objects", self._detected_cb, 10)
        self.gz_poses = {}
        for cname in ["cylinder_red", "cylinder_green", "cylinder_blue"]:
            self.create_subscription(
                PoseStamped,
                f"/model/{cname}/pose",
                lambda msg, n=cname: self._pose_cb(n, msg),
                10,
            )

        U, _, Vt = np.linalg.svd(R_TOPDOWN_REF)
        self.R_ref = U @ Vt

    def _pose_cb(self, name: str, msg: PoseStamped):
        p = msg.pose.position
        self.gz_poses[name] = (float(p.x), float(p.y), float(p.z))

    def _detected_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, list) and data:
                self.detected_targets = data
        except Exception as exc:
            self.get_logger().warning(f"Invalid /detected_objects payload: {exc}")

    def wait_ready(self, timeout_sec: float = 30.0):
        self.get_logger().info("Waiting for MoveIt and gripper controller servers...")
        assert self.move_client.wait_for_server(timeout_sec=timeout_sec), "/move_action unavailable"
        assert self.gripper_client.wait_for_server(timeout_sec=timeout_sec), "gripper action unavailable"
        assert self.apply_scene_cli.wait_for_service(timeout_sec=timeout_sec), "/apply_planning_scene unavailable"
        assert self.get_scene_cli.wait_for_service(timeout_sec=timeout_sec), "/get_planning_scene unavailable"
        assert self.ik_cli.wait_for_service(timeout_sec=timeout_sec), "/compute_ik unavailable"

    def _radial_quat(self, x: float, y: float):
        theta = math.atan2(y, x) - REF_AZIMUTH
        c, s = math.cos(theta), math.sin(theta)
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return mat_to_quat(Rz @ self.R_ref)

    def _apply_scene(self, scene: PlanningScene) -> bool:
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.apply_scene_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        res = fut.result()
        return bool(res and res.success)

    def populate_scene(self, targets):
        scene = PlanningScene()
        scene.is_diff = True

        table = CollisionObject()
        table.header.frame_id = "world"
        table.id = "pickup_table"
        table.operation = CollisionObject.ADD
        table.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.09, 0.180, 0.06]))
        table.primitive_poses.append(make_pose(0.162, 0.0, 0.030))
        scene.world.collision_objects.append(table)

        for color, (bx, by) in self.BINS.items():
            bobj = CollisionObject()
            bobj.header.frame_id = "world"
            bobj.id = f"bin_{color}"
            bobj.operation = CollisionObject.ADD
            parts = [
                ([0.09, 0.09, 0.015], (bx, by, 0.0075)),
                ([0.008, 0.09, 0.045], (bx + 0.041, by, 0.0375)),
                ([0.008, 0.09, 0.045], (bx - 0.041, by, 0.0375)),
                ([0.074, 0.008, 0.045], (bx, by + 0.041, 0.0375)),
                ([0.074, 0.008, 0.045], (bx, by - 0.041, 0.0375)),
            ]
            for dims, (px, py, pz) in parts:
                bobj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dims))
                bobj.primitive_poses.append(make_pose(px, py, pz))
            scene.world.collision_objects.append(bobj)

        for t in targets:
            cobj = CollisionObject()
            cobj.header.frame_id = "world"
            cobj.id = t.get("name", f"cylinder_{t['color']}")
            cobj.operation = CollisionObject.ADD
            cobj.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[0.060, 0.013]))
            cobj.primitive_poses.append(make_pose(t["x"], t["y"], t["z"]))
            scene.world.collision_objects.append(cobj)

        ok = self._apply_scene(scene)
        self.get_logger().info(f"Populated MoveIt PlanningScene: {ok}")
        return ok

    def set_acm_entry(self, obj_id: str, allow: bool, links=None):
        greq = GetPlanningScene.Request()
        greq.components.components = greq.components.ALLOWED_COLLISION_MATRIX
        gfut = self.get_scene_cli.call_async(greq)
        rclpy.spin_until_future_complete(self, gfut, timeout_sec=10.0)
        acm = gfut.result().scene.allowed_collision_matrix

        if links is None:
            links = ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "pickup_table"]
        for name in [obj_id] + list(links):
            if name not in acm.entry_names:
                idx_new = len(acm.entry_names)
                acm.entry_names.append(name)
                for row in acm.entry_values:
                    row.enabled.append(False)
                new_row = AllowedCollisionEntry()
                new_row.enabled = [False] * (idx_new + 1)
                acm.entry_values.append(new_row)

        idx_obj = acm.entry_names.index(obj_id)
        for ln in links:
            idx_l = acm.entry_names.index(ln)
            acm.entry_values[idx_obj].enabled[idx_l] = allow
            acm.entry_values[idx_l].enabled[idx_obj] = allow

        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix = acm
        return self._apply_scene(scene)

    def attach_cylinder(self, obj_id: str):
        aco = AttachedCollisionObject()
        aco.link_name = "grasp_contact"
        aco.object.id = obj_id
        aco.object.header.frame_id = "grasp_contact"
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = ["finger_1", "finger_2", "link_5", "gripper_servo_fixed"]
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        return self._apply_scene(scene)

    def detach_cylinder(self, obj_id: str, x: float, y: float, z: float):
        aco = AttachedCollisionObject()
        aco.link_name = "grasp_contact"
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)

        cobj = CollisionObject()
        cobj.header.frame_id = "world"
        cobj.id = obj_id
        cobj.operation = CollisionObject.ADD
        cobj.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[0.060, 0.013]))
        cobj.primitive_poses.append(make_pose(x, y, z))
        scene.world.collision_objects.append(cobj)
        return self._apply_scene(scene)

    def _sleep_sim(self, sec: float):
        end = time.monotonic() + sec
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def command_gripper(self, position: float, duration_sec: float = 1.2) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["gripper_joint_1"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(position)]
        pt.time_from_start.sec = int(duration_sec)
        pt.time_from_start.nanosec = int((duration_sec % 1.0) * 1e9)
        goal.trajectory.points.append(pt)

        fut = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=15.0)
        res = rfut.result()
        self._sleep_sim(0.4)
        return bool(res and res.result.error_code == 0)

    def solve_topdown_ik(self, x: float, y: float, z: float):
        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = "grasp_contact"
        req.ik_request.avoid_collisions = True

        j1_seed = max(-1.5, min(1.5, 0.42 - math.atan2(y, x)))
        req.ik_request.robot_state.joint_state.name = list(self.ARM_JOINTS)
        req.ik_request.robot_state.joint_state.position = [j1_seed, -0.30, 0.40, -1.20, 0.40]

        qx, qy, qz, qw = self._radial_quat(x, y)
        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = make_pose(x, y, z, qx, qy, qz, qw)
        req.ik_request.pose_stamped = ps

        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if not res or res.error_code.val != 1:
            return None
        name_to_val = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return {jn: float(name_to_val[jn]) for jn in self.ARM_JOINTS}

    def move_pose_ompl(self, x: float, y: float, z: float) -> bool:
        joint_sol = self.solve_topdown_ik(x, y, z)
        if joint_sol is None:
            self.get_logger().warning(f"IK failed for OMPL target ({x:.3f}, {y:.3f}, {z:.3f})")
            return False
        return self.move_joints(joint_sol)

    def move_pose_lin(self, x: float, y: float, z: float) -> bool:
        for _ in range(3):
            if self._move_pose_lin_once(x, y, z):
                return True
        return False

    def _move_pose_lin_once(self, x: float, y: float, z: float) -> bool:
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "LIN"
        req.start_state.is_diff = True
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.15
        req.max_acceleration_scaling_factor = 0.15

        qx, qy, qz, qw = self._radial_quat(x, y)
        target = make_pose(x, y, z, qx, qy, qz, qw)

        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = "grasp_contact"
        bv = BoundingVolume()
        bv.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.008]))
        bv.primitive_poses.append(target)
        pc.constraint_region = bv
        pc.weight = 1.0

        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = "grasp_contact"
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = 0.35
        oc.absolute_y_axis_tolerance = 0.35
        oc.absolute_z_axis_tolerance = 0.35
        oc.weight = 1.0

        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        req.goal_constraints.append(c)

        goal.request = req
        goal.planning_options.plan_only = False

        fut = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=45.0)
        res = rfut.result().result
        return res.error_code.val == 1

    def move_joints(self, joint_map: dict) -> bool:
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.start_state.is_diff = True
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.35
        req.max_acceleration_scaling_factor = 0.35

        c = Constraints()
        for jn, val in joint_map.items():
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)
        goal.request = req
        goal.planning_options.plan_only = False

        fut = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=45.0)
        res = rfut.result().result
        return res.error_code.val == 1

    def run_cycle(self, target: dict) -> dict:
        color = target["color"]
        obj_id = target.get("name", f"cylinder_{color}")
        tx, ty, tz = float(target["x"]), float(target["y"]), float(target["z"])
        bx, by = self.BINS[color]

        z_grasp = tz + 0.005       # 0.095 m
        z_pregrasp = tz + 0.065    # 0.155 m
        z_place = 0.095
        z_preplace = 0.155

        stages = {
            "pre_grasp": False,
            "approach": False,
            "grasp": False,
            "lift": False,
            "transit": False,
            "place": False,
        }

        bin_id = f"bin_{color}"
        attached = False
        try:
            if not self.command_gripper(self.GRIPPER_OPEN):
                return stages
            if not self.move_pose_ompl(tx, ty, z_pregrasp):
                return stages
            stages["pre_grasp"] = True

            self.set_acm_entry(
                obj_id,
                True,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "pickup_table"],
            )
            if not self.move_pose_lin(tx, ty, z_grasp):
                return stages
            stages["approach"] = True

            if not self.command_gripper(self.GRIPPER_CLOSED):
                return stages
            self.attach_cylinder(obj_id)
            attached = True
            stages["grasp"] = True

            if not self.move_pose_lin(tx, ty, z_pregrasp):
                return stages
            stages["lift"] = True

            if not self.move_pose_ompl(bx, by, z_preplace):
                return stages
            stages["transit"] = True

            self.set_acm_entry(obj_id, True, [bin_id])
            if not self.move_pose_lin(bx, by, z_place):
                return stages
            if not self.command_gripper(self.GRIPPER_OPEN):
                return stages
            self.detach_cylinder(obj_id, bx, by, 0.046)
            attached = False
            self.set_acm_entry(
                obj_id,
                False,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "pickup_table"],
            )
            if not self.move_pose_lin(bx, by, z_preplace):
                return stages
            stages["place"] = True
        finally:
            if attached:
                gzp = self.gz_poses.get(obj_id, (tx, ty, tz))
                self.detach_cylinder(obj_id, gzp[0], gzp[1], gzp[2])
            if not stages["place"]:
                self.set_acm_entry(
                    obj_id,
                    False,
                    ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "pickup_table"],
                )
                self.command_gripper(self.GRIPPER_OPEN)
            self.move_joints(self.READY_JOINTS)

        return stages

    def run(self):
        self.wait_ready()
        use_builtin = self.get_parameter("use_builtin_targets").value
        if use_builtin:
            targets = list(self.BUILTIN_TARGETS)
        else:
            self.get_logger().info("Waiting for /detected_objects message...")
            while rclpy.ok() and self.detected_targets is None:
                rclpy.spin_once(self, timeout_sec=0.2)
            targets = self.detected_targets or []

        self.populate_scene(targets)
        self.move_joints(self.READY_JOINTS)

        summary = []
        for t in targets:
            cname = t.get("name", f"cylinder_{t['color']}")
            self.get_logger().info(f"=== Sorting {t['color']} ({cname}) ===")
            st = self.run_cycle(t)
            self._sleep_sim(0.5)
            gzp = self.gz_poses.get(cname)
            bx, by = self.BINS[t["color"]]
            in_bin = False
            if gzp is not None:
                in_bin = abs(gzp[0] - bx) <= 0.045 and abs(gzp[1] - by) <= 0.045
                self.get_logger().info(
                    f"Gazebo pose {cname}: ({gzp[0]:.4f}, {gzp[1]:.4f}, {gzp[2]:.4f}) "
                    f"bin=({bx:.3f}, {by:.3f}) in_bin={in_bin}"
                )
            else:
                self.get_logger().warning(f"No bridged Gazebo pose for {cname}")
            ok = all(st.values())
            summary.append((t["color"], ok, st, in_bin, gzp))
            self.get_logger().info(f"Result {t['color']}: ok={ok}, in_bin={in_bin}, stages={st}")
        return summary


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    try:
        results = node.run()
        passed = sum(1 for _, ok, _, _, _ in results if ok)
        phys_passed = sum(1 for _, ok, _, in_bin, _ in results if ok and in_bin)
        node.get_logger().info(
            f"PICK_PLACE_COMPLETE: plan_exec={passed}/{len(results)}, phys_in_bin={phys_passed}/{len(results)}"
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
