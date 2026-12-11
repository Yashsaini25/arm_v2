#!/usr/bin/env python3
import argparse
import json
import math
import random
import subprocess
import time
import numpy as np

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, PoseStamped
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
from std_msgs.msg import ColorRGBA, String
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray


R_TOPDOWN_REF = np.array([
    [ 0.024977, -0.290156,  0.956653],
    [ 0.982260, -0.170783, -0.077445],
    [ 0.185851,  0.941617,  0.280743],
], dtype=float)
REF_AZIMUTH = 0.133362

# Flat workcell geometry (top surface z = 0.010 m)
BASEPLATE_Z = 0.010
WORKCELL_DIMS = [0.550, 0.480, 0.010]
WORKCELL_CENTER = (0.095, 0.000, 0.005)
R_MIN, R_MAX = 0.125, 0.200
TH_MIN_DEG, TH_MAX_DEG = -24.0, 36.0
CYL_Z_CENTER = 0.040

SPEED_PROFILES = {
    "safe": {
        "ompl_empty": (0.35, 0.35),
        "ompl_carry": (0.35, 0.35),
        "lin_empty": (0.15, 0.15),
        "lin_carry": (0.15, 0.15),
        "lin_fallback": (0.15, 0.15),
        "ready": (0.35, 0.35),
        "gripper_dur": 1.2,
        "gripper_settle": 0.40,
        "post_cycle_settle": 0.50,
    },
    "fast": {
        "ompl_empty": (0.85, 0.70),
        "ompl_carry": (0.60, 0.50),
        "lin_empty": (0.50, 0.50),
        "lin_carry": (0.48, 0.48),
        "lin_fallback": (0.35, 0.35),
        "ready": (0.85, 0.70),
        "gripper_dur": 0.45,
        "gripper_settle": 0.12,
        "post_cycle_settle": 0.10,
    },
}


def pitch_for_radius(r: float) -> float:
    """Adaptive radial wrist pitch (+10 deg at r<=0.125 m to 0 deg at r>=0.190 m)."""
    if r >= 0.190:
        return 0.0
    if r <= 0.125:
        return 10.0
    return 10.0 * (0.190 - r) / (0.190 - 0.125)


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


def in_active_pickup_zone(x: float, y: float) -> bool:
    r = math.hypot(x, y)
    th = math.degrees(math.atan2(y, x))
    return (R_MIN <= r <= R_MAX) and (TH_MIN_DEG <= th <= TH_MAX_DEG)


def sample_point_with_clearance(
    chosen,
    remaining_count: int = 1,
    rng=None,
    r_range=(0.127, 0.196),
    theta_range=(math.radians(-22.0), math.radians(34.0)),
    min_dist: float = 0.075,
):
    rng = rng or random.Random()
    chosen_xy = [(float(c["x"]), float(c["y"])) for c in chosen]
    for _ in range(8000):
        cand_pts = []
        for _ in range(remaining_count):
            # Sample area-uniformly in polar sector: sqrt(u) for uniform radial area density
            u = rng.random()
            r = math.sqrt(r_range[0] ** 2 + u * (r_range[1] ** 2 - r_range[0] ** 2))
            th = rng.uniform(*theta_range)
            cand_pts.append((r * math.cos(th), r * math.sin(th)))
        all_pts = chosen_xy + cand_pts
        ok = True
        for i in range(len(chosen_xy), len(all_pts)):
            for j in range(i):
                if math.hypot(all_pts[i][0] - all_pts[j][0], all_pts[i][1] - all_pts[j][1]) < min_dist:
                    ok = False
                    break
            if not ok:
                break
        if ok:
            return round(cand_pts[0][0], 4), round(cand_pts[0][1], 4)
    return None


def sample_random_targets(
    rng=None,
    r_range=(0.127, 0.196),
    theta_range=(math.radians(-22.0), math.radians(34.0)),
    min_dist=0.075,
    z=CYL_Z_CENTER,
):
    rng = rng or random.Random()
    colors = ["red", "green", "blue"]
    for _ in range(8000):
        c_order = colors[:]
        rng.shuffle(c_order)
        pts = []
        for _ in colors:
            u = rng.random()
            r = math.sqrt(r_range[0] ** 2 + u * (r_range[1] ** 2 - r_range[0] ** 2))
            th = rng.uniform(*theta_range)
            pts.append((r * math.cos(th), r * math.sin(th)))
        ok = True
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                if math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]) < min_dist:
                    ok = False
                    break
            if not ok:
                break
        if ok:
            return [
                {"color": c, "name": f"cylinder_{c}", "x": round(x, 4), "y": round(y, 4), "z": z}
                for c, (x, y) in zip(c_order, pts)
            ]
    raise RuntimeError("Failed to sample 3 non-overlapping reachable workcell positions")


def set_gazebo_pose(world_name: str, model_name: str, x: float, y: float, z: float) -> bool:
    req = f'name: "{model_name}" position {{ x: {x:.5f} y: {y:.5f} z: {z:.5f} }} orientation {{ w: 1.0 }}'
    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{world_name}/set_pose",
        "--reqtype",
        "gz.msgs.Pose",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "5000",
        "--req",
        req,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    return res.returncode == 0 and "true" in res.stdout.lower()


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

    # Outer-wing bins flush on z = 0.010 m workcell sheet
    BINS = {
        "red": (0.102, -0.148),
        "green": (0.040, 0.172),
        "blue": (-0.064, 0.167),
    }

    BUILTIN_TARGETS = [
        {"color": "red", "name": "cylinder_red", "x": 0.142, "y": 0.082, "z": CYL_Z_CENTER},
        {"color": "green", "name": "cylinder_green", "x": 0.165, "y": 0.000, "z": CYL_Z_CENTER},
        {"color": "blue", "name": "cylinder_blue", "x": 0.155, "y": -0.062, "z": CYL_Z_CENTER},
    ]

    def __init__(self, cli_mode=None, cli_speed=None, cli_rounds=None, grid_world=False):
        super().__init__("pick_and_place_node")
        self.declare_parameter("use_builtin_targets", True)
        self.declare_parameter("mode", cli_mode or "standard")
        self.declare_parameter("speed_profile", cli_speed or "fast")
        self.declare_parameter("rounds", int(cli_rounds or 1))
        self.declare_parameter("world_name", "pick_place_world")
        self.declare_parameter("grid_world", bool(grid_world))

        self.mode = str(cli_mode or self.get_parameter("mode").value).strip().lower()
        self.speed_profile_name = str(
            cli_speed or self.get_parameter("speed_profile").value
        ).strip().lower()
        if self.speed_profile_name not in SPEED_PROFILES:
            raise ValueError(f"Unknown speed_profile '{self.speed_profile_name}'")
        self.sp = SPEED_PROFILES[self.speed_profile_name]
        self.rounds = int(cli_rounds or self.get_parameter("rounds").value)
        self.world_name = str(self.get_parameter("world_name").value)
        self.grid_world = bool(grid_world or self.get_parameter("grid_world").value)

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.apply_scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")

        marker_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/workcell_markers", marker_qos)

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
        self.publish_workcell_markers()
        self.get_logger().info(
            f"Initialized PickAndPlaceNode (mode={self.mode}, speed_profile={self.speed_profile_name}, grid_world={self.grid_world})"
        )

    def publish_workcell_markers(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        z_draw = BASEPLATE_Z + 0.0015

        # 1. Board outer perimeter
        border = Marker()
        border.header.frame_id = "world"
        border.header.stamp = stamp
        border.ns = "workcell_board"
        border.id = 1
        border.type = Marker.LINE_STRIP
        border.action = Marker.ADD
        border.scale.x = 0.003
        border.color = ColorRGBA(r=0.35, g=0.45, b=0.52, a=0.9)
        bx0, bx1 = -0.180, 0.370
        by0, by1 = -0.240, 0.240
        for px, py in [(bx0, by0), (bx1, by0), (bx1, by1), (bx0, by1), (bx0, by0)]:
            border.points.append(Point(x=px, y=py, z=z_draw))
        ma.markers.append(border)

        # 2. Highlighted Active Pickup Zone fill (TRIANGLE_LIST) + outline
        fill = Marker()
        fill.header.frame_id = "world"
        fill.header.stamp = stamp
        fill.ns = "pickup_zone"
        fill.id = 2
        fill.type = Marker.TRIANGLE_LIST
        fill.action = Marker.ADD
        fill.scale.x = 1.0
        fill.scale.y = 1.0
        fill.scale.z = 1.0
        fill.color = ColorRGBA(r=0.15, g=0.65, b=0.60, a=0.35)

        outline = Marker()
        outline.header.frame_id = "world"
        outline.header.stamp = stamp
        outline.ns = "pickup_zone"
        outline.id = 3
        outline.type = Marker.LINE_STRIP
        outline.action = Marker.ADD
        outline.scale.x = 0.003
        outline.color = ColorRGBA(r=0.0, g=0.45, b=0.40, a=0.95)

        segs = 36
        thetas = [math.radians(TH_MIN_DEG + (TH_MAX_DEG - TH_MIN_DEG) * i / segs) for i in range(segs + 1)]
        for i in range(segs):
            t0, t1 = thetas[i], thetas[i + 1]
            p_in0 = Point(x=R_MIN * math.cos(t0), y=R_MIN * math.sin(t0), z=z_draw)
            p_in1 = Point(x=R_MIN * math.cos(t1), y=R_MIN * math.sin(t1), z=z_draw)
            p_out0 = Point(x=R_MAX * math.cos(t0), y=R_MAX * math.sin(t0), z=z_draw)
            p_out1 = Point(x=R_MAX * math.cos(t1), y=R_MAX * math.sin(t1), z=z_draw)
            fill.points.extend([p_in0, p_out0, p_out1, p_in0, p_out1, p_in1])

        for t in thetas:
            outline.points.append(Point(x=R_MAX * math.cos(t), y=R_MAX * math.sin(t), z=z_draw + 0.0005))
        for t in reversed(thetas):
            outline.points.append(Point(x=R_MIN * math.cos(t), y=R_MIN * math.sin(t), z=z_draw + 0.0005))
        outline.points.append(Point(x=R_MAX * math.cos(thetas[0]), y=R_MAX * math.sin(thetas[0]), z=z_draw + 0.0005))
        ma.markers.extend([fill, outline])

        # 3. Color-coded outer-wing bin footprints
        bin_colors = {
            "red": ColorRGBA(r=0.85, g=0.15, b=0.15, a=0.9),
            "green": ColorRGBA(r=0.15, g=0.70, b=0.25, a=0.9),
            "blue": ColorRGBA(r=0.15, g=0.35, b=0.90, a=0.9),
        }
        mid = 10
        for cname, (bx, by) in self.BINS.items():
            bm = Marker()
            bm.header.frame_id = "world"
            bm.header.stamp = stamp
            bm.ns = "bin_zones"
            bm.id = mid
            mid += 1
            bm.type = Marker.LINE_STRIP
            bm.action = Marker.ADD
            bm.scale.x = 0.003
            bm.color = bin_colors[cname]
            for dx, dy in [(-0.045, -0.045), (0.045, -0.045), (0.045, 0.045), (-0.045, 0.045), (-0.045, -0.045)]:
                bm.points.append(Point(x=bx + dx, y=by + dy, z=z_draw + 0.0005))
            ma.markers.append(bm)

        self.marker_pub.publish(ma)

    def _now_sim(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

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
        az = math.atan2(y, x)
        r = math.hypot(x, y)
        pitch_deg = pitch_for_radius(r)
        theta = az - REF_AZIMUTH
        cz, sz = math.cos(theta), math.sin(theta)
        Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        p = math.radians(pitch_deg)
        cp, sp = math.cos(p), math.sin(p)
        Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        ca, sa = math.cos(az), math.sin(az)
        R_az = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
        return mat_to_quat((R_az @ Ry @ R_az.T) @ (Rz @ self.R_ref))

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

        bp = CollisionObject()
        bp.header.frame_id = "world"
        bp.id = "workcell_baseplate"
        bp.operation = CollisionObject.ADD
        bp.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=WORKCELL_DIMS))
        bp.primitive_poses.append(make_pose(*WORKCELL_CENTER))
        scene.world.collision_objects.append(bp)

        bins_to_add = {"green": self.BINS["green"]} if self.grid_world else self.BINS
        for color, (bx, by) in bins_to_add.items():
            bobj = CollisionObject()
            bobj.header.frame_id = "world"
            bobj.id = f"bin_{color}"
            bobj.operation = CollisionObject.ADD
            # Bins rest flush on z = 0.010 m (floor center 0.0175, wall center 0.0475)
            parts = [
                ([0.09, 0.09, 0.015], (bx, by, 0.0175)),
                ([0.008, 0.09, 0.045], (bx + 0.041, by, 0.0475)),
                ([0.008, 0.09, 0.045], (bx - 0.041, by, 0.0475)),
                ([0.074, 0.008, 0.045], (bx, by + 0.041, 0.0475)),
                ([0.074, 0.008, 0.045], (bx, by - 0.041, 0.0475)),
            ]
            for bdims, (px, py, pz) in parts:
                bobj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=bdims))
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
        # Allow flush base_link <-> workcell_baseplate contact in MoveIt ACM
        self.set_acm_entry("workcell_baseplate", True, ["base_link"])
        self.get_logger().info(f"Populated MoveIt PlanningScene: {ok}")
        return ok

    def set_acm_entry(self, obj_id: str, allow: bool, links=None):
        greq = GetPlanningScene.Request()
        greq.components.components = greq.components.ALLOWED_COLLISION_MATRIX
        gfut = self.get_scene_cli.call_async(greq)
        rclpy.spin_until_future_complete(self, gfut, timeout_sec=10.0)
        acm = gfut.result().scene.allowed_collision_matrix

        if links is None:
            links = ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"]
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
        if sec <= 0.0:
            return
        t0 = self._now_sim()
        end_w = time.monotonic() + max(sec * 3.0, sec + 0.5)
        while rclpy.ok() and time.monotonic() < end_w:
            rclpy.spin_once(self, timeout_sec=0.02)
            if t0 > 0.0 and (self._now_sim() - t0) >= sec:
                return
            if t0 <= 0.0 and (time.monotonic() + sec) >= end_w:
                return

    def command_gripper(self, position: float, duration_sec=None):
        dur = float(duration_sec if duration_sec is not None else self.sp["gripper_dur"])
        t_w0 = time.monotonic()
        t_s0 = self._now_sim()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["gripper_joint_1"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(position)]
        pt.time_from_start.sec = int(dur)
        pt.time_from_start.nanosec = int((dur % 1.0) * 1e9)
        goal.trajectory.points.append(pt)

        fut = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False, {"plan_s": 0.0, "exec_wall_s": time.monotonic() - t_w0, "exec_sim_s": max(0.0, self._now_sim() - t_s0)}
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=15.0)
        res = rfut.result()
        self._sleep_sim(self.sp["gripper_settle"])
        ok = bool(res and res.result.error_code == 0)
        return ok, {
            "plan_s": 0.0,
            "exec_wall_s": time.monotonic() - t_w0,
            "exec_sim_s": max(0.0, self._now_sim() - t_s0),
        }

    def solve_topdown_ik(self, x: float, y: float, z: float, attempts: int = 2):
        for _ in range(attempts):
            req = GetPositionIK.Request()
            req.ik_request.group_name = "arm"
            req.ik_request.ik_link_name = "grasp_contact"
            req.ik_request.avoid_collisions = True

            j1_seed = max(-1.55, min(1.55, 0.42 - math.atan2(y, x)))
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
            if res and res.error_code.val == 1:
                name_to_val = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
                return {jn: float(name_to_val[jn]) for jn in self.ARM_JOINTS}
        return None

    def _send_move_group(self, req: MotionPlanRequest):
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False

        t_w0 = time.monotonic()
        t_s0 = self._now_sim()
        exec_wall_start = [None]
        exec_sim_start = [None]

        def fb_cb(fb_msg):
            st = getattr(fb_msg.feedback, "state", "")
            if st == "MONITOR" and exec_wall_start[0] is None:
                exec_wall_start[0] = time.monotonic()
                exec_sim_start[0] = self._now_sim()

        fut = self.move_client.send_goal_async(goal, feedback_callback=fb_cb)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return False, {"ok": False, "has_traj": False, "error_code": -999, "plan_s": 0.0, "exec_wall_s": 0.0, "exec_sim_s": 0.0}
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=45.0)
        wrapped = rfut.result()
        t_w1 = time.monotonic()
        t_s1 = self._now_sim()

        if not wrapped:
            return False, {"ok": False, "has_traj": False, "error_code": -998, "plan_s": t_w1 - t_w0, "exec_wall_s": 0.0, "exec_sim_s": 0.0}

        res = wrapped.result
        has_traj = (exec_wall_start[0] is not None)
        plan_s = float(res.planning_time) if res.planning_time > 0.0 else (
            (exec_wall_start[0] - t_w0) if exec_wall_start[0] else (t_w1 - t_w0)
        )
        if exec_wall_start[0] is not None:
            exec_wall_s = max(0.0, t_w1 - exec_wall_start[0])
            exec_sim_s = max(0.0, t_s1 - exec_sim_start[0])
        else:
            exec_wall_s = max(0.0, (t_w1 - t_w0) - plan_s) if has_traj else 0.0
            exec_sim_s = max(0.0, t_s1 - t_s0) if has_traj else 0.0

        ok = res.error_code.val == 1
        return ok, {
            "ok": ok,
            "has_traj": has_traj,
            "error_code": int(res.error_code.val),
            "plan_s": plan_s,
            "exec_wall_s": exec_wall_s,
            "exec_sim_s": exec_sim_s,
        }

    def move_pose_ompl(self, x: float, y: float, z: float, carrying: bool = False):
        t0 = time.monotonic()
        joint_sol = self.solve_topdown_ik(x, y, z)
        ik_s = time.monotonic() - t0
        if joint_sol is None:
            self.get_logger().warning(f"IK failed for OMPL target ({x:.3f}, {y:.3f}, {z:.3f})")
            return False, {"ok": False, "has_traj": False, "error_code": -31, "plan_s": ik_s, "exec_wall_s": 0.0, "exec_sim_s": 0.0}
        vel, acc = self.sp["ompl_carry"] if carrying else self.sp["ompl_empty"]
        ok, m = self.move_joints(joint_sol, vel_scale=vel, acc_scale=acc)
        m["plan_s"] += ik_s
        return ok, m

    def move_pose_lin(self, x: float, y: float, z: float, carrying: bool = False):
        primary = self.sp["lin_carry"] if carrying else self.sp["lin_empty"]
        attempts = [primary, primary, self.sp["lin_fallback"]]
        total_plan = 0.0
        last_m = {"ok": False, "has_traj": False, "error_code": -1, "plan_s": 0.0, "exec_wall_s": 0.0, "exec_sim_s": 0.0}
        for vel, acc in attempts:
            ok, m = self._move_pose_lin_once(x, y, z, vel, acc)
            total_plan += m["plan_s"]
            last_m = dict(m)
            last_m["plan_s"] = total_plan
            if ok:
                return True, last_m
        return False, last_m

    def _move_pose_lin_once(self, x: float, y: float, z: float, vel_scale: float, acc_scale: float):
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "LIN"
        req.start_state.is_diff = True
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = float(vel_scale)
        req.max_acceleration_scaling_factor = float(acc_scale)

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

        return self._send_move_group(req)

    def move_joints(self, joint_map: dict, vel_scale=None, acc_scale=None):
        vel = float(vel_scale if vel_scale is not None else self.sp["ready"][0])
        acc = float(acc_scale if acc_scale is not None else self.sp["ready"][1])
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.start_state.is_diff = True
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = acc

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

        return self._send_move_group(req)

    def run_cycle(self, target: dict):
        color = target["color"]
        obj_id = target.get("name", f"cylinder_{color}")
        tx, ty, tz = float(target["x"]), float(target["y"]), float(target["z"])
        bx, by = self.BINS[color]

        z_grasp = tz + 0.005       # 0.045 m (5 mm above cylinder center on z=0.010 m sheet)
        z_pregrasp = tz + 0.055    # 0.095 m (+50 mm above grasp, clearing 60 mm cylinder top at 0.070 m)
        z_place = 0.090            # fingers clear 0.070 m bin rim while dropping cleanly inside cavity
        z_preplace = 0.106

        stages = {
            "pre_grasp": False,
            "approach": False,
            "grasp": False,
            "lift": False,
            "transit": False,
            "place": False,
        }
        timings = {}
        failure_kind = None

        bin_id = f"bin_{color}"
        attached = False
        try:
            g_ok, gm = self.command_gripper(self.GRIPPER_OPEN)
            if not g_ok:
                failure_kind = "GRIP_OR_EXEC_FAIL"
                return stages, timings, failure_kind
            ok, m = self.move_pose_ompl(tx, ty, z_pregrasp, carrying=False)
            timings["pre_grasp"] = {
                "plan_s": m["plan_s"],
                "exec_wall_s": m["exec_wall_s"] + gm["exec_wall_s"],
                "exec_sim_s": m["exec_sim_s"] + gm["exec_sim_s"],
            }
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["pre_grasp"] = True

            self.set_acm_entry(
                obj_id,
                True,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
            )
            ok, m = self.move_pose_lin(tx, ty, z_grasp, carrying=False)
            timings["approach"] = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["approach"] = True

            g_ok, gm = self.command_gripper(self.GRIPPER_CLOSED)
            timings["grasp"] = gm
            if not g_ok:
                failure_kind = "GRIP_OR_EXEC_FAIL"
                return stages, timings, failure_kind
            self.attach_cylinder(obj_id)
            attached = True
            stages["grasp"] = True

            ok, m = self.move_pose_lin(tx, ty, z_pregrasp, carrying=True)
            timings["lift"] = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["lift"] = True

            ok, m = self.move_pose_ompl(bx, by, z_preplace, carrying=True)
            timings["transit"] = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["transit"] = True

            self.set_acm_entry(obj_id, True, [bin_id])
            ok, m1 = self.move_pose_lin(bx, by, z_place, carrying=True)
            if not ok:
                timings["place"] = {k: m1[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
                failure_kind = "GRIP_OR_EXEC_FAIL" if m1["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind

            g_ok, gm_open = self.command_gripper(self.GRIPPER_OPEN)
            if not g_ok:
                timings["place"] = {
                    "plan_s": m1["plan_s"],
                    "exec_wall_s": m1["exec_wall_s"] + gm_open["exec_wall_s"],
                    "exec_sim_s": m1["exec_sim_s"] + gm_open["exec_sim_s"],
                }
                failure_kind = "GRIP_OR_EXEC_FAIL"
                return stages, timings, failure_kind

            self.detach_cylinder(obj_id, bx, by, 0.055)
            attached = False
            self.set_acm_entry(
                obj_id,
                False,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
            )
            ok, m2 = self.move_pose_lin(bx, by, z_preplace, carrying=False)
            timings["place"] = {
                "plan_s": m1["plan_s"] + m2["plan_s"],
                "exec_wall_s": m1["exec_wall_s"] + gm_open["exec_wall_s"] + m2["exec_wall_s"],
                "exec_sim_s": m1["exec_sim_s"] + gm_open["exec_sim_s"] + m2["exec_sim_s"],
            }
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m2["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["place"] = True
        finally:
            if attached:
                gzp = self.gz_poses.get(obj_id, (tx, ty, tz))
                self.detach_cylinder(obj_id, gzp[0], gzp[1], gzp[2])
            if not stages["place"]:
                self.set_acm_entry(
                    obj_id,
                    False,
                    ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
                )
                self.command_gripper(self.GRIPPER_OPEN)
            self.move_joints(self.READY_JOINTS)

        return stages, timings, failure_kind

    def teleport_and_populate(self, targets):
        for t in targets:
            cname = t.get("name", f"cylinder_{t['color']}")
            ok = set_gazebo_pose(self.world_name, cname, t["x"], t["y"], t["z"])
            if not ok:
                self.get_logger().warning(f"Failed gz set_pose for {cname}")
        self._sleep_sim(0.4)
        self.populate_scene(targets)

    def run_targets(self, targets, teleport_first: bool = False):
        if teleport_first:
            self.teleport_and_populate(targets)
        else:
            self.populate_scene(targets)
        self.move_joints(self.READY_JOINTS)

        t_round_w0 = time.monotonic()
        t_round_s0 = self._now_sim()
        summary = []
        for t in targets:
            cname = t.get("name", f"cylinder_{t['color']}")
            self.get_logger().info(
                f"=== Sorting {t['color']} ({cname}) at ({t['x']:.3f}, {t['y']:.3f}, {t['z']:.3f}) ==="
            )
            t_c_w0 = time.monotonic()
            t_c_s0 = self._now_sim()
            st, timings, failure_kind = self.run_cycle(t)
            self._sleep_sim(self.sp["post_cycle_settle"])
            c_wall = time.monotonic() - t_c_w0
            c_sim = max(0.0, self._now_sim() - t_c_s0)

            gzp = self.gz_poses.get(cname)
            bx, by = self.BINS[t["color"]]
            in_bin = False
            err_mm = None
            if gzp is not None:
                in_bin = abs(gzp[0] - bx) <= 0.045 and abs(gzp[1] - by) <= 0.045 and gzp[2] < 0.09
                err_mm = math.hypot(gzp[0] - bx, gzp[1] - by) * 1000.0
                self.get_logger().info(
                    f"Gazebo pose {cname}: ({gzp[0]:.4f}, {gzp[1]:.4f}, {gzp[2]:.4f}) "
                    f"bin=({bx:.3f}, {by:.3f}) err={err_mm:.1f}mm in_bin={in_bin}"
                )
            else:
                self.get_logger().warning(f"No bridged Gazebo pose for {cname}")

            ok = all(st.values())
            if ok and not in_bin:
                failure_kind = "GRIP_OR_EXEC_FAIL"
            status = "SUCCESS" if (ok and in_bin) else (failure_kind or "GRIP_OR_EXEC_FAIL")
            summary.append({
                "color": t["color"],
                "name": cname,
                "target": (t["x"], t["y"], t["z"]),
                "ok": ok,
                "in_bin": in_bin,
                "status": status,
                "stages": st,
                "timings": timings,
                "gz_pose": gzp,
                "bin": (bx, by),
                "err_mm": err_mm,
                "cycle_wall_s": c_wall,
                "cycle_sim_s": c_sim,
            })
            self.get_logger().info(
                f"Result {t['color']}: status={status}, wall={c_wall:.2f}s, sim={c_sim:.2f}s, stages={st}"
            )

        round_wall = time.monotonic() - t_round_w0
        round_sim = max(0.0, self._now_sim() - t_round_s0)
        return summary, round_wall, round_sim

    def evaluate_grid_point(self, x: float, y: float, z: float = CYL_Z_CENTER):
        cname = "cylinder_green"
        target = {"color": "green", "name": cname, "x": float(x), "y": float(y), "z": float(z)}

        rm = CollisionObject()
        rm.header.frame_id = "world"
        rm.id = cname
        rm.operation = CollisionObject.REMOVE
        sc = PlanningScene()
        sc.is_diff = True
        sc.world.collision_objects.append(rm)
        self._apply_scene(sc)
        self.populate_scene([])

        ik_grasp = self.solve_topdown_ik(x, y, z + 0.005, attempts=2)
        ik_pre = self.solve_topdown_ik(x, y, z + 0.055, attempts=2)
        if ik_grasp is None or ik_pre is None:
            return {
                "x": float(x),
                "y": float(y),
                "ik_reachable": False,
                "status": "OUT_OF_REACH",
                "in_bin": False,
                "err_mm": None,
                "cycle_wall_s": 0.0,
                "cycle_sim_s": 0.0,
                "stages": {s: False for s in ("pre_grasp", "approach", "grasp", "lift", "transit", "place")},
            }

        self.set_acm_entry(cname, False, ["bin_green", "finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"])
        summary, _, _ = self.run_targets([target], teleport_first=True)
        r = summary[0]
        return {
            "x": float(x),
            "y": float(y),
            "ik_reachable": True,
            "status": r["status"],
            "in_bin": r["in_bin"],
            "err_mm": r["err_mm"],
            "cycle_wall_s": r["cycle_wall_s"],
            "cycle_sim_s": r["cycle_sim_s"],
            "stages": r["stages"],
        }

    def prompt_interactive_targets(self):
        print(
            f"\n--- Interactive Flat Workcell Pick & Place "
            f"(Active Pickup Zone: r=[{R_MIN:.3f}..{R_MAX:.3f}]m, theta=[{TH_MIN_DEG:+.0f}..{TH_MAX_DEG:+.0f}]deg, min spacing >= 0.075m) ---",
            flush=True,
        )
        print("Enter 'x y' for each color, press Enter for random valid placement, 'r' for full random round, or 'q' to quit.", flush=True)
        colors = ["red", "green", "blue"]
        chosen = []
        for idx, color in enumerate(colors):
            rem = len(colors) - idx
            while True:
                raw = input(f"  {color} (x y | Enter=auto | r=all random | q=quit): ").strip().lower()
                if raw in ("q", "quit"):
                    return None
                if raw in ("r", "rand", "random"):
                    chosen = sample_random_targets()
                    for t in chosen:
                        print(f"    -> {t['color']}: ({t['x']:.4f}, {t['y']:.4f})", flush=True)
                    return chosen
                if raw == "":
                    pt = sample_point_with_clearance(chosen, remaining_count=rem, min_dist=0.075)
                    if pt is None:
                        print("    Cannot place remaining cylinders with >=0.075m spacing around current picks; type 'r' for fresh random layout.", flush=True)
                        continue
                    ok_pt = {"color": color, "name": f"cylinder_{color}", "x": pt[0], "y": pt[1], "z": CYL_Z_CENTER}
                    chosen.append(ok_pt)
                    print(f"    -> {color}: ({ok_pt['x']:.4f}, {ok_pt['y']:.4f})", flush=True)
                    break
                parts = raw.replace(",", " ").split()
                if len(parts) != 2:
                    print("    Invalid input. Enter two numbers like: 0.165 0.000", flush=True)
                    continue
                try:
                    x_val, y_val = float(parts[0]), float(parts[1])
                except ValueError:
                    print("    Invalid numbers.", flush=True)
                    continue
                r_val = math.hypot(x_val, y_val)
                th_val = math.degrees(math.atan2(y_val, x_val))
                if not in_active_pickup_zone(x_val, y_val):
                    print(
                        f"    Warning: ({x_val:.4f}, {y_val:.4f}) is outside verified pickup zone "
                        f"(r={r_val:.4f}m, theta={th_val:+.1f}deg; need r={R_MIN:.3f}..{R_MAX:.3f}m and theta={TH_MIN_DEG:+.0f}..{TH_MAX_DEG:+.0f}deg).",
                        flush=True,
                    )
                    continue
                too_close = [
                    (c["color"], math.hypot(x_val - c["x"], y_val - c["y"]))
                    for c in chosen
                    if math.hypot(x_val - c["x"], y_val - c["y"]) < 0.075
                ]
                if too_close:
                    msg = ", ".join(f"{cn} ({d:.4f}m)" for cn, d in too_close)
                    print(f"    Collision clearance violation (<0.075m) with {msg}. Re-enter or press Enter.", flush=True)
                    continue
                cand = {"color": color, "name": f"cylinder_{color}", "x": x_val, "y": y_val, "z": CYL_Z_CENTER}
                if rem > 1 and sample_point_with_clearance(chosen + [cand], remaining_count=rem - 1, min_dist=0.075) is None:
                    print("    Warning: this placement leaves insufficient room (>=0.075m) for remaining cylinders. Re-enter or type 'r'.", flush=True)
                    continue
                chosen.append(cand)
                break
        return chosen

    def run(self):
        self.wait_ready()
        self.publish_workcell_markers()

        if self.mode == "interactive":
            round_idx = 0
            all_summaries = []
            while rclpy.ok():
                targets = self.prompt_interactive_targets()
                if targets is None:
                    break
                round_idx += 1
                res, rw, rs = self.run_targets(targets, teleport_first=True)
                passed = sum(1 for r in res if r["in_bin"] and r["ok"])
                self.get_logger().info(
                    f"INTERACTIVE_ROUND_{round_idx}: {passed}/{len(res)} sorted (wall={rw:.2f}s, sim={rs:.2f}s)"
                )
                all_summaries.extend(res)
            return all_summaries

        if self.mode == "random":
            rng = random.Random(42)
            all_summaries = []
            for r_idx in range(1, self.rounds + 1):
                targets = sample_random_targets(rng=rng)
                self.get_logger().info(f"=== RANDOM ROUND {r_idx}/{self.rounds} ===")
                res, rw, rs = self.run_targets(targets, teleport_first=True)
                passed = sum(1 for r in res if r["in_bin"] and r["ok"])
                self.get_logger().info(
                    f"RANDOM_ROUND_{r_idx}: phys_in_bin={passed}/{len(res)}, wall={rw:.2f}s, sim={rs:.2f}s"
                )
                all_summaries.extend(res)
            return all_summaries

        use_builtin = self.get_parameter("use_builtin_targets").value
        if use_builtin:
            targets = list(self.BUILTIN_TARGETS)
        else:
            self.get_logger().info("Waiting for /detected_objects message...")
            while rclpy.ok() and self.detected_targets is None:
                rclpy.spin_once(self, timeout_sec=0.2)
            targets = self.detected_targets or []

        res, rw, rs = self.run_targets(targets, teleport_first=False)
        passed = sum(1 for r in res if r["ok"])
        phys = sum(1 for r in res if r["ok"] and r["in_bin"])
        self.get_logger().info(
            f"PICK_PLACE_COMPLETE: plan_exec={passed}/{len(res)}, phys_in_bin={phys}/{len(res)}, wall={rw:.2f}s, sim={rs:.2f}s"
        )
        return res


def parse_cli_args():
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument("--mode", choices=["standard", "random", "interactive"], default=None)
    parser.add_argument("--speed-profile", choices=["fast", "safe"], default=None)
    parser.add_argument("--rounds", type=int, default=None)
    parser.add_argument("--grid-world", action="store_true")
    args, _ = parser.parse_known_args()
    return args


def main(args=None):
    cli = parse_cli_args()
    rclpy.init(args=args)
    node = PickAndPlaceNode(
        cli_mode=cli.mode,
        cli_speed=cli.speed_profile,
        cli_rounds=cli.rounds,
        grid_world=cli.grid_world,
    )
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
