#!/usr/bin/env python3
import argparse
import json
import math
import random
import statistics
import subprocess
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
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
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray


R_TOPDOWN_REF = np.array([
    [ 0.024977, -0.290156,  0.956653],
    [ 0.982260, -0.170783, -0.077445],
    [ 0.185851,  0.941617,  0.280743],
], dtype=float)
REF_AZIMUTH = 0.133362

# Flat workcell geometry (top surface z = 0.010 m), Option 2 expanded workspace
BASEPLATE_Z = 0.010
WORKCELL_DIMS = [0.420, 0.594, 0.010]
WORKCELL_CENTER = (0.075, 0.027, 0.005)
R_MIN, R_MAX = 0.125, 0.260
TH_MIN_DEG, TH_MAX_DEG = -50.0, 50.0
CYL_Z_CENTER = 0.040

ALL_CYL_MODELS = [
    ("red", "cylinder_red"),
    ("green", "cylinder_green"),
    ("blue", "cylinder_blue"),
    ("red", "cylinder_red_2"),
    ("green", "cylinder_green_2"),
    ("blue", "cylinder_blue_2"),
]

PARKED_SECONDARY = [
    ("cylinder_red_2", -0.105, -0.165, CYL_Z_CENTER),
    ("cylinder_green_2", -0.105, -0.115, CYL_Z_CENTER),
    ("cylinder_blue_2", -0.105, -0.065, CYL_Z_CENTER),
]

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
        "lin_empty": (0.38, 0.35),
        "lin_carry": (0.40, 0.35),
        "lin_fallback": (0.10, 0.08),
        "ready": (0.85, 0.70),
        "gripper_dur": 0.45,
        "gripper_settle": 0.12,
        "post_cycle_settle": 0.10,
    },
}


def pitch_for_radius(r: float) -> float:
    """Progressive radial wrist pitch: +10 deg at r<=0.125 m -> 0 deg at 0.185 m -> -10 deg at r>=0.260 m."""
    if r <= 0.125:
        return 10.0
    if r <= 0.185:
        return 10.0 * (0.185 - r) / (0.185 - 0.125)
    t = min(1.0, (r - 0.185) / (0.260 - 0.185))
    return -10.0 * t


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
    return (float(x), float(y), float(z), float(w))


def make_pose(x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0) -> Pose:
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
    chosen_xy,
    remaining_count: int = 1,
    rng=None,
    r_range=(0.130, 0.255),
    theta_range=(math.radians(-48.0), math.radians(48.0)),
    min_dist: float = 0.075,
    max_tries: int = 5000,
):
    """Sample a random valid point inside the active pickup zone that keeps >= min_dist from all chosen points
    AND leaves enough room to place any remaining cylinders with >= min_dist."""
    rng = rng or random.Random()
    if isinstance(chosen_xy, list) and chosen_xy and isinstance(chosen_xy[0], dict):
        chosen_xy = [(c["x"], c["y"]) for c in chosen_xy]
    for _ in range(max_tries):
        cand_pts = []
        for _k in range(max(1, remaining_count)):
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
    count: int = 3,
    r_range=(0.130, 0.255),
    theta_range=(math.radians(-48.0), math.radians(48.0)),
    min_dist=0.075,
    z=CYL_Z_CENTER,
):
    rng = rng or random.Random()
    if count not in (3, 6):
        raise ValueError(f"Supported cylinder count is 3 or 6 (got {count})")
    models = ALL_CYL_MODELS[:count]
    for _ in range(12000):
        order = models[:]
        rng.shuffle(order)
        pts = []
        for _m in order:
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
                {"color": c, "name": cname, "x": round(x, 4), "y": round(y, 4), "z": z}
                for (c, cname), (x, y) in zip(order, pts)
            ]
    raise RuntimeError(f"Failed to sample {count} non-overlapping reachable workcell positions")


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
    GRIPPER_OPEN = 0.00      # max open (~60 mm inner gap)
    GRIPPER_CLOSED = -0.80   # ~23 mm inner gap (pinches 26 mm cylinder)

    ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
    READY_JOINTS = {
        "joint_1": 0.42,
        "joint_2": -0.30,
        "joint_3": 0.40,
        "joint_4": -1.20,
        "joint_5": 0.40,
    }
    # Non-occluding right-wing open scan pose (joint_1=+1.55 -> theta ~ -65 deg, -Y side):
    # leaves BOTH the pickup zone [-50, +50] deg AND all 3 left-wing bins [+80, +102] deg
    # (plus parked cylinders and all 4 ArUco markers) 100% unobstructed.
    SCAN_JOINTS = {
        "joint_1": 1.55,
        "joint_2": -0.30,
        "joint_3": 0.40,
        "joint_4": -1.20,
        "joint_5": 0.40,
    }

    # Compact 7.6 x 7.6 cm left-wing bin cluster flush on z = 0.010 m workcell sheet
    BINS = {
        "red": (0.036, 0.228),
        "green": (-0.008, 0.145),
        "blue": (-0.056, 0.228),
    }

    BUILTIN_TARGETS = [
        {"color": "red", "name": "cylinder_red", "x": 0.165, "y": -0.090, "z": CYL_Z_CENTER},
        {"color": "green", "name": "cylinder_green", "x": 0.235, "y": 0.000, "z": CYL_Z_CENTER},
        {"color": "blue", "name": "cylinder_blue", "x": 0.175, "y": 0.095, "z": CYL_Z_CENTER},
    ]

    BUILTIN_TARGETS_6 = [
        {"color": "red", "name": "cylinder_red", "x": 0.130, "y": -0.080, "z": CYL_Z_CENTER},
        {"color": "green", "name": "cylinder_green", "x": 0.155, "y": 0.005, "z": CYL_Z_CENTER},
        {"color": "blue", "name": "cylinder_blue", "x": 0.135, "y": 0.085, "z": CYL_Z_CENTER},
        {"color": "red", "name": "cylinder_red_2", "x": 0.195, "y": -0.145, "z": CYL_Z_CENTER},
        {"color": "green", "name": "cylinder_green_2", "x": 0.240, "y": -0.040, "z": CYL_Z_CENTER},
        {"color": "blue", "name": "cylinder_blue_2", "x": 0.215, "y": 0.115, "z": CYL_Z_CENTER},
    ]

    def __init__(
        self,
        cli_mode=None,
        cli_speed=None,
        cli_rounds=None,
        cli_count=None,
        cli_perception=None,
        cli_verify_vision=None,
        cli_max_retries=None,
        cli_inject_fault=None,
        cli_fault_pick_index=None,
        grid_world=False,
    ):
        super().__init__("pick_and_place_node")
        self.declare_parameter("use_builtin_targets", True)
        self.declare_parameter("mode", cli_mode or "standard")
        self.declare_parameter("speed_profile", cli_speed or "fast")
        self.declare_parameter("rounds", int(cli_rounds or 1))
        self.declare_parameter("count", int(cli_count or 3))
        self.declare_parameter("perception", cli_perception or "ground_truth")
        self.declare_parameter("verify_vision", True if cli_verify_vision is None else bool(cli_verify_vision))
        self.declare_parameter("max_retries", 2 if cli_max_retries is None else int(cli_max_retries))
        self.declare_parameter("inject_fault", cli_inject_fault or "none")
        self.declare_parameter("fault_pick_index", 0 if cli_fault_pick_index is None else int(cli_fault_pick_index))
        self.declare_parameter("bin_delta_thresh_px", 220)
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
        self.count = int(cli_count or self.get_parameter("count").value)
        if self.count not in (3, 6):
            raise ValueError(f"Unsupported count '{self.count}' (use 3 or 6)")
        self.perception = str(cli_perception or self.get_parameter("perception").value).strip().lower()
        if self.perception not in ("ground_truth", "vision"):
            raise ValueError(f"Unsupported perception '{self.perception}' (use ground_truth or vision)")
        self.verify_vision = bool(self.get_parameter("verify_vision").value if cli_verify_vision is None else cli_verify_vision)
        self.max_retries = max(0, int(self.get_parameter("max_retries").value if cli_max_retries is None else cli_max_retries))
        self.inject_fault = str(cli_inject_fault or self.get_parameter("inject_fault").value).strip().lower()
        if self.inject_fault not in ("none", "grasp_slip", "pre_pick_nudge"):
            raise ValueError(f"Unsupported inject_fault '{self.inject_fault}'")
        self.fault_pick_index = int(self.get_parameter("fault_pick_index").value if cli_fault_pick_index is None else cli_fault_pick_index)
        self.bin_delta_thresh_px = int(self.get_parameter("bin_delta_thresh_px").value)
        self.world_name = str(self.get_parameter("world_name").value)
        self.grid_world = bool(grid_world or self.get_parameter("grid_world").value)

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.apply_scene_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        self.ik_cli = self.create_client(GetPositionIK, "/compute_ik")
        self.reset_baseline_cli = self.create_client(Trigger, "/arm_vision/reset_bin_baseline")
        self._active_baseline_epoch = 0

        marker_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.marker_pub = self.create_publisher(MarkerArray, "/workcell_markers", marker_qos)

        self.detected_targets = None
        self.det_seq = 0
        self.create_subscription(String, "/detected_objects", self._detected_cb, 10)
        self.latest_verification = None
        self.verif_seq = 0
        self.create_subscription(String, "/workcell_verification", self._verif_cb, 5)
        self.gz_poses = {}
        for _, cname in ALL_CYL_MODELS:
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
            f"Initialized PickAndPlaceNode (mode={self.mode}, speed_profile={self.speed_profile_name}, "
            f"count={self.count}, perception={self.perception}, verify_vision={self.verify_vision}, "
            f"max_retries={self.max_retries}, inject_fault={self.inject_fault}@{self.fault_pick_index}, "
            f"grid_world={self.grid_world})"
        )

    def publish_workcell_markers(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        z_draw = BASEPLATE_Z + 0.0015

        # 1. Board outer perimeter (0.62 x 0.60 m centered at 0.130, 0.0)
        border = Marker()
        border.header.frame_id = "world"
        border.header.stamp = stamp
        border.ns = "workcell_board"
        border.id = 1
        border.type = Marker.LINE_STRIP
        border.action = Marker.ADD
        border.scale.x = 0.003
        border.color = ColorRGBA(r=0.35, g=0.45, b=0.52, a=0.9)
        bx0, bx1 = -0.135, 0.285
        by0, by1 = -0.270, 0.324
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

        segs = 48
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

        # 3. Color-coded compact left-wing bin footprints (7.6 x 7.6 cm)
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
            for dx, dy in [(-0.038, -0.038), (0.038, -0.038), (0.038, 0.038), (-0.038, 0.038), (-0.038, -0.038)]:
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
            if isinstance(data, list):
                self.detected_targets = data
                self.det_seq += 1
        except Exception as exc:
            self.get_logger().warning(f"Invalid /detected_objects payload: {exc}")

    def _verif_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.latest_verification = data
                self.verif_seq += 1
        except Exception as exc:
            self.get_logger().warning(f"Invalid /workcell_verification payload: {exc}")

    def wait_ready(self, timeout_sec: float = 30.0):
        self.get_logger().info("Waiting for MoveIt and gripper controller servers...")
        assert self.move_client.wait_for_server(timeout_sec=timeout_sec), "/move_action unavailable"
        assert self.gripper_client.wait_for_server(timeout_sec=timeout_sec), "gripper action unavailable"
        assert self.apply_scene_cli.wait_for_service(timeout_sec=timeout_sec), "/apply_planning_scene unavailable"
        assert self.get_scene_cli.wait_for_service(timeout_sec=timeout_sec), "/get_planning_scene unavailable"
        assert self.ik_cli.wait_for_service(timeout_sec=timeout_sec), "/compute_ik unavailable"

    def _frame_for(self, x: float, y: float):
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
        R_target = (R_az @ Ry @ R_az.T) @ (Rz @ self.R_ref)
        if r <= 0.185:
            bdir = np.array([0.0, 0.0, 1.0])
        else:
            bdir = R_target @ np.array([0.0, 1.0, 0.0])
            bdir = bdir / np.linalg.norm(bdir)
        return R_target, mat_to_quat(R_target), bdir

    def _radial_quat(self, x: float, y: float):
        return self._frame_for(x, y)[1]

    def _grasp_z_and_backoff(self, x: float, y: float, z_center: float):
        if math.hypot(x, y) > 0.185:
            return z_center + 0.007, 0.062
        return z_center + 0.005, 0.055

    def _pregrasp_for(self, x: float, y: float, z_grasp: float, backoff_m: float = 0.055):
        _, quat, bdir = self._frame_for(x, y)
        px = x + backoff_m * bdir[0]
        py = y + backoff_m * bdir[1]
        pz = z_grasp + backoff_m * bdir[2]
        return px, py, pz, quat, bdir

    def _apply_scene(self, scene: PlanningScene) -> bool:
        req = ApplyPlanningScene.Request()
        req.scene = scene
        fut = self.apply_scene_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        res = fut.result()
        return bool(res and res.success)

    def _existing_world_objects(self):
        greq = GetPlanningScene.Request()
        greq.components.components = greq.components.WORLD_OBJECT_NAMES
        gfut = self.get_scene_cli.call_async(greq)
        rclpy.spin_until_future_complete(self, gfut, timeout_sec=10.0)
        res = gfut.result()
        if not res:
            return []
        return [co.id for co in res.scene.world.collision_objects]

    def populate_scene(self, targets):
        scene = PlanningScene()
        scene.is_diff = True

        existing = set(self._existing_world_objects())
        active_ids = {t.get("name", f"cylinder_{t['color']}") for t in targets}
        removable = set(c for _, c in ALL_CYL_MODELS) | {e for e in existing if e.startswith("vision_")}
        for cname in sorted(removable):
            if cname in existing and cname not in active_ids:
                rm = CollisionObject()
                rm.header.frame_id = "world"
                rm.id = cname
                rm.operation = CollisionObject.REMOVE
                scene.world.collision_objects.append(rm)

        bp = CollisionObject()
        bp.header.frame_id = "world"
        bp.id = "workcell_baseplate"
        bp.operation = CollisionObject.ADD
        bp.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=WORKCELL_DIMS))
        bp.primitive_poses.append(make_pose(*WORKCELL_CENTER))
        scene.world.collision_objects.append(bp)

        for color, (bx, by) in self.BINS.items():
            bobj = CollisionObject()
            bobj.header.frame_id = "world"
            bobj.id = f"bin_{color}"
            bobj.operation = CollisionObject.ADD
            # Compact 7.6 x 7.6 cm bins flush on z = 0.010 m (floor 0.010..0.020, walls up to 0.065 m)
            parts = [
                ([0.076, 0.076, 0.010], (bx, by, 0.015)),
                ([0.006, 0.076, 0.045], (bx + 0.035, by, 0.0425)),
                ([0.006, 0.076, 0.045], (bx - 0.035, by, 0.0425)),
                ([0.064, 0.006, 0.045], (bx, by + 0.035, 0.0425)),
                ([0.064, 0.006, 0.045], (bx, by - 0.035, 0.0425)),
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

        cobj = CollisionObject()
        cobj.header.frame_id = "world"
        cobj.id = obj_id
        cobj.operation = CollisionObject.ADD
        cobj.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[0.060, 0.013]))
        cobj.primitive_poses.append(make_pose(x, y, z))

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        scene.world.collision_objects.append(cobj)
        return self._apply_scene(scene)

    def remove_attached_cylinder(self, obj_id: str):
        """Remove an attached object cleanly from both robot_state and world (no phantom cylinder)."""
        aco = AttachedCollisionObject()
        aco.link_name = "grasp_contact"
        aco.object.id = obj_id
        aco.object.operation = CollisionObject.REMOVE

        rm = CollisionObject()
        rm.header.frame_id = "world"
        rm.id = obj_id
        rm.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        scene.world.collision_objects.append(rm)
        return self._apply_scene(scene)

    def _sleep_sim(self, sec: float):
        if sec <= 0.0:
            return
        t0 = self._now_sim()
        deadline_wall = time.monotonic() + max(sec * 8.0, 2.0)
        while rclpy.ok() and time.monotonic() < deadline_wall:
            rclpy.spin_once(self, timeout_sec=0.02)
            if (self._now_sim() - t0) >= sec:
                break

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
        goal.trajectory.points = [pt]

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

    def solve_topdown_ik(self, x: float, y: float, z: float, attempts: int = 3, quat=None):
        qx, qy, qz, qw = quat if quat is not None else self._radial_quat(x, y)
        j1_seed = max(-1.55, min(1.55, 0.42 - math.atan2(y, x)))
        seeds = [
            [j1_seed, -0.30, 0.40, -1.20, 0.40],
            [j1_seed, 0.65, -0.48, -1.17, 0.22],
            [j1_seed, 0.40, -0.10, -1.10, 0.10],
        ]
        for i in range(min(attempts, len(seeds))):
            req = GetPositionIK.Request()
            req.ik_request.group_name = "arm"
            req.ik_request.ik_link_name = "grasp_contact"
            req.ik_request.avoid_collisions = True
            req.ik_request.timeout.nanosec = int(8e7)
            req.ik_request.robot_state.joint_state.name = list(self.ARM_JOINTS)
            req.ik_request.robot_state.joint_state.position = seeds[i]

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

    def move_pose_ompl(
        self,
        x: float,
        y: float,
        z: float,
        carrying: bool = False,
        quat=None,
        allowed_planning_time: float = 5.0,
        num_planning_attempts: int = 10,
    ):
        t0 = time.monotonic()
        joint_sol = self.solve_topdown_ik(x, y, z, attempts=3, quat=quat)
        ik_s = time.monotonic() - t0
        if joint_sol is None:
            self.get_logger().warning(f"IK failed for OMPL target ({x:.3f}, {y:.3f}, {z:.3f})")
            return False, {"ok": False, "has_traj": False, "error_code": -31, "plan_s": ik_s, "exec_wall_s": 0.0, "exec_sim_s": 0.0}
        vel, acc = self.sp["ompl_carry"] if carrying else self.sp["ompl_empty"]
        ok, m = self.move_joints(
            joint_sol,
            vel_scale=vel,
            acc_scale=acc,
            allowed_planning_time=allowed_planning_time,
            num_planning_attempts=num_planning_attempts,
        )
        m["plan_s"] += ik_s
        return ok, m

    def move_pose_lin(self, x: float, y: float, z: float, carrying: bool = False, quat=None):
        primary = self.sp["lin_carry"] if carrying else self.sp["lin_empty"]
        attempts = [primary, primary, self.sp["lin_fallback"]]
        total_plan = 0.0
        last_m = {"ok": False, "has_traj": False, "error_code": -1, "plan_s": 0.0, "exec_wall_s": 0.0, "exec_sim_s": 0.0}
        for vel, acc in attempts:
            ok, m = self._move_pose_lin_once(x, y, z, vel, acc, quat=quat)
            total_plan += m["plan_s"]
            last_m = dict(m)
            last_m["plan_s"] = total_plan
            if ok:
                return True, last_m
        return False, last_m

    def _move_pose_lin_once(self, x: float, y: float, z: float, vel_scale: float, acc_scale: float, quat=None):
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = "LIN"
        req.start_state.is_diff = True
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = float(vel_scale)
        req.max_acceleration_scaling_factor = float(acc_scale)

        qx, qy, qz, qw = quat if quat is not None else self._radial_quat(x, y)
        target = make_pose(x, y, z, qx, qy, qz, qw)

        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = "grasp_contact"
        bv = BoundingVolume()
        bv.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.004]))
        bv.primitive_poses.append(target)
        pc.constraint_region = bv
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = "grasp_contact"
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = 0.08
        oc.absolute_y_axis_tolerance = 0.08
        oc.absolute_z_axis_tolerance = 0.15
        oc.weight = 1.0
        c.orientation_constraints.append(oc)

        req.goal_constraints.append(c)
        return self._send_move_group(req)

    def move_joints(
        self,
        joint_map: dict,
        vel_scale=None,
        acc_scale=None,
        allowed_planning_time: float = 5.0,
        num_planning_attempts: int = 10,
    ):
        def_vel, def_acc = self.sp["ready"]
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.start_state.is_diff = True
        req.num_planning_attempts = int(num_planning_attempts)
        req.allowed_planning_time = float(allowed_planning_time)
        req.max_velocity_scaling_factor = float(vel_scale if vel_scale is not None else def_vel)
        req.max_acceleration_scaling_factor = float(acc_scale if acc_scale is not None else def_acc)

        c = Constraints()
        for jn, val in joint_map.items():
            jc = JointConstraint()
            jc.joint_name = jn
            jc.position = float(val)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)

        return self._send_move_group(req)

    def execute_transit(self, pre_bx: float, pre_by: float, pre_bz: float, drop_quat):
        """Two-tier OMPL transit fallback: direct -> boosted direct retry -> READY_JOINTS waypoint -> pre_place."""
        ok, m = self.move_pose_ompl(
            pre_bx, pre_by, pre_bz, carrying=True, quat=drop_quat,
            allowed_planning_time=5.0, num_planning_attempts=10,
        )
        total = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
        if ok:
            return True, total, m, "direct"

        if not m.get("has_traj", False):
            self.get_logger().warning(
                "TRANSIT_RETRY_T1: direct OMPL PLAN_FAIL; retrying with boosted timeout (7.5s, 15 attempts)."
            )
            ok1, m1 = self.move_pose_ompl(
                pre_bx, pre_by, pre_bz, carrying=True, quat=drop_quat,
                allowed_planning_time=7.5, num_planning_attempts=15,
            )
            for k in total:
                total[k] += m1[k]
            if ok1:
                return True, total, m1, "tier1_retry"
            m = m1

        self.get_logger().warning("TRANSIT_RETRY_T2_WAYPOINT: routing carry transit via elevated READY_JOINTS.")
        c_vel, c_acc = self.sp["ompl_carry"]
        ok_wp, m_wp = self.move_joints(
            self.READY_JOINTS, vel_scale=c_vel, acc_scale=c_acc,
            allowed_planning_time=7.5, num_planning_attempts=15,
        )
        for k in total:
            total[k] += m_wp[k]
        if not ok_wp:
            self.get_logger().error("TRANSIT_ABORT: failed to reach READY_JOINTS intermediate waypoint.")
            return False, total, m_wp, "tier2_wp_fail"

        ok2, m2 = self.move_pose_ompl(
            pre_bx, pre_by, pre_bz, carrying=True, quat=drop_quat,
            allowed_planning_time=7.5, num_planning_attempts=15,
        )
        for k in total:
            total[k] += m2[k]
        if ok2:
            return True, total, m2, "tier2_via_ready"

        self.get_logger().error("TRANSIT_ABORT: Tier-2 READY_JOINTS -> pre_place failed.")
        return False, total, m2, "tier2_fail"

    def run_cycle(
        self,
        target: dict,
        bin_slot_idx: int = 0,
        bin_slot_total: int = 1,
        simulate_slip: bool = False,
        return_to_scan_on_abort: bool = False,
        is_vision_mode: bool = False,
    ):
        color = target["color"]
        obj_id = target.get("name", f"cylinder_{color}")
        tx, ty, tz = float(target["x"]), float(target["y"]), float(target["z"])
        bx_c, by_c = self.BINS[color]
        if bin_slot_total > 1:
            offsets = [(-0.015, -0.015), (0.015, 0.015)]
            dx_off, dy_off = offsets[min(bin_slot_idx, len(offsets) - 1)]
            bx, by = bx_c + dx_off, by_c + dy_off
        else:
            bx, by = bx_c, by_c

        z_grasp, backoff_m = self._grasp_z_and_backoff(tx, ty, tz)
        px, py, pz, quat, bdir = self._pregrasp_for(tx, ty, z_grasp, backoff_m)
        lx, ly, lz = tx + 0.025 * bdir[0], ty + 0.025 * bdir[1], z_grasp + 0.055

        _, drop_quat, drop_bdir = self._frame_for(bx, by)
        z_place = 0.088            # fingers clear 0.065 m compact bin rim while dropping inside cavity
        pre_bx = bx + 0.020 * drop_bdir[0]
        pre_by = by + 0.020 * drop_bdir[1]
        pre_bz = 0.106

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
            ok, m = self.move_pose_ompl(px, py, pz, carrying=False, quat=quat)
            timings["pre_grasp"] = {
                "plan_s": m["plan_s"],
                "exec_wall_s": m["exec_wall_s"] + gm["exec_wall_s"],
                "exec_sim_s": m["exec_sim_s"] + gm["exec_sim_s"],
            }
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["pre_grasp"] = True
            self._sleep_sim(0.08)

            self.set_acm_entry(
                obj_id,
                True,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
            )
            ok, m = self.move_pose_lin(tx, ty, z_grasp, carrying=False, quat=quat)
            timings["approach"] = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["approach"] = True

            if simulate_slip:
                self.get_logger().warning(f"FAULT_INJECT grasp_slip: keeping gripper OPEN on {obj_id} (attempt #1).")
                g_ok, gm = self.command_gripper(self.GRIPPER_OPEN)
                timings["grasp"] = gm
                if not g_ok:
                    failure_kind = "GRIP_OR_EXEC_FAIL"
                    return stages, timings, failure_kind
                attached = False
                stages["grasp"] = True
            else:
                g_ok, gm = self.command_gripper(self.GRIPPER_CLOSED)
                timings["grasp"] = gm
                if not g_ok:
                    failure_kind = "GRIP_OR_EXEC_FAIL"
                    return stages, timings, failure_kind
                self.attach_cylinder(obj_id)
                attached = True
                stages["grasp"] = True

            ok, m = self.move_pose_lin(lx, ly, lz, carrying=True, quat=quat)
            timings["lift"] = {k: m[k] for k in ("plan_s", "exec_wall_s", "exec_sim_s")}
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if m["has_traj"] else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["lift"] = True

            ok, t_total, t_last, t_tier = self.execute_transit(pre_bx, pre_by, pre_bz, drop_quat)
            timings["transit"] = t_total
            if t_tier != "direct":
                self.get_logger().info(f"Transit outcome for {obj_id}: {t_tier} (ok={ok})")
            if not ok:
                failure_kind = "GRIP_OR_EXEC_FAIL" if t_last.get("has_traj") else "PLAN_FAIL"
                return stages, timings, failure_kind
            stages["transit"] = True

            self.set_acm_entry(obj_id, True, [bin_id])
            ok, m1 = self.move_pose_lin(bx, by, z_place, carrying=True, quat=drop_quat)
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

            if not simulate_slip:
                self.detach_cylinder(obj_id, bx, by, 0.050)
            attached = False
            self.set_acm_entry(
                obj_id,
                False,
                ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
            )
            ok, m2 = self.move_pose_lin(pre_bx, pre_by, pre_bz, carrying=False, quat=drop_quat)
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
                if is_vision_mode:
                    self.remove_attached_cylinder(obj_id)
                else:
                    gzp = self.gz_poses.get(obj_id, (tx, ty, tz))
                    self.detach_cylinder(obj_id, gzp[0], gzp[1], gzp[2])
            if not stages["place"]:
                self.set_acm_entry(
                    obj_id,
                    False,
                    ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"],
                )
                self.command_gripper(self.GRIPPER_OPEN)
            if (not stages["place"]) and return_to_scan_on_abort:
                self.move_to_scan_pose()
            else:
                self.move_joints(self.READY_JOINTS)

        return stages, timings, failure_kind

    def move_to_scan_pose(self) -> bool:
        """Move arm to non-occluding SCAN_JOINTS pose; retry via READY_JOINTS if direct plan fails."""
        ok, _ = self.move_joints(self.SCAN_JOINTS)
        if not ok:
            self.get_logger().warning("Direct move to SCAN_JOINTS failed; retrying via READY_JOINTS.")
            self.move_joints(self.READY_JOINTS)
            ok, _ = self.move_joints(self.SCAN_JOINTS)
        if not ok:
            self.get_logger().error("Failed to reach SCAN_JOINTS pose! Camera view may be occluded.")
        return ok

    def reset_bin_baseline(self, timeout_sec: float = 8.0):
        """Reset empty-bin visual baseline in arm_vision while arm is parked at SCAN_JOINTS; returns (ok, epoch)."""
        if not self.reset_baseline_cli.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().warning("/arm_vision/reset_bin_baseline service unavailable.")
            return False, 0
        self._sleep_sim(0.35)
        req = Trigger.Request()
        fut = self.reset_baseline_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
        res = fut.result()
        ok = bool(res and res.success)
        epoch = 0
        if ok and res.message and "epoch=" in res.message:
            try:
                epoch = int(res.message.split("epoch=")[1].split()[0])
            except ValueError:
                epoch = 0
        if ok:
            self._active_baseline_epoch = epoch
        self.get_logger().info(f"reset_bin_baseline -> ok={ok} msg={res.message if res else 'timeout'}")
        return ok, epoch

    @staticmethod
    def _cluster_detections(collected_frames):
        clusters = []
        for frame in collected_frames:
            for d in frame:
                c = d["color"]
                dx, dy = float(d["x"]), float(d["y"])
                rx = float(d.get("raw_homography_x", dx))
                ry = float(d.get("raw_homography_y", dy))
                matched = None
                best_dist = 0.025
                for cl in clusters:
                    if cl["color"] != c:
                        continue
                    mx = statistics.median(cl["xs"])
                    my = statistics.median(cl["ys"])
                    dist = math.hypot(dx - mx, dy - my)
                    if dist < best_dist:
                        best_dist = dist
                        matched = cl
                if matched is not None:
                    matched["xs"].append(dx)
                    matched["ys"].append(dy)
                    matched["rxs"].append(rx)
                    matched["rys"].append(ry)
                    matched["areas"].append(float(d.get("area_px", 0.0)))
                    matched["aspects"].append(float(d.get("aspect_ratio", 1.0)))
                    matched["tipped"].append(bool(d.get("likely_tipped", False)))
                    matched["reproj"].append(float(d.get("reproj_err_px") or 0.0))
                else:
                    clusters.append({
                        "color": c,
                        "xs": [dx],
                        "ys": [dy],
                        "rxs": [rx],
                        "rys": [ry],
                        "areas": [float(d.get("area_px", 0.0))],
                        "aspects": [float(d.get("aspect_ratio", 1.0))],
                        "tipped": [bool(d.get("likely_tipped", False))],
                        "reproj": [float(d.get("reproj_err_px") or 0.0)],
                    })

        min_hits = max(2, len(collected_frames) // 2)
        color_idx = {}
        targets = []
        for cl in clusters:
            if len(cl["xs"]) < min_hits:
                continue
            c = cl["color"]
            idx = color_idx.get(c, 0)
            color_idx[c] = idx + 1
            mx = float(statistics.median(cl["xs"]))
            my = float(statistics.median(cl["ys"]))
            mrx = float(statistics.median(cl["rxs"]))
            mry = float(statistics.median(cl["rys"]))
            tipped_votes = sum(1 for v in cl["tipped"] if v)
            targets.append({
                "color": c,
                "name": f"vision_{c}_{idx}",
                "x": mx,
                "y": my,
                "z": CYL_Z_CENTER,
                "raw_homography_x": mrx,
                "raw_homography_y": mry,
                "area_px": float(statistics.median(cl["areas"])),
                "aspect_ratio": float(statistics.median(cl["aspects"])),
                "likely_tipped": bool(tipped_votes >= min_hits),
                "frames_used": len(cl["xs"]),
                "reproj_err_px": float(statistics.median(cl["reproj"])),
            })

        targets.sort(key=lambda item: math.hypot(item["x"], item["y"]))
        return targets

    def capture_verification_snapshot(self, num_frames: int = 5, expected_count=None, timeout_sec: float = 18.0, move_to_scan: bool = True, min_epoch: int = 0):
        """Move arm to SCAN_JOINTS and collect multi-frame median /workcell_verification snapshot (no GT used)."""
        if move_to_scan:
            self.move_to_scan_pose()
            self._sleep_sim(0.55)

        frames = []
        last_seq = self.verif_seq
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline and len(frames) < num_frames:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.verif_seq == last_seq or self.latest_verification is None:
                continue
            last_seq = self.verif_seq
            v = self.latest_verification
            if not v.get("calibration_locked", False):
                continue
            if int(v.get("baseline_epoch", 0)) < min_epoch:
                continue
            if expected_count is not None and int(v.get("pickup_count", -1)) != expected_count:
                continue
            frames.append(v)

        if not frames and expected_count is not None:
            self.get_logger().warning(
                f"Did not capture {num_frames} frames with exact count={expected_count}; retrying best-effort."
            )
            deadline = time.monotonic() + 8.0
            while rclpy.ok() and time.monotonic() < deadline and len(frames) < max(3, num_frames // 2):
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.verif_seq == last_seq or self.latest_verification is None:
                    continue
                last_seq = self.verif_seq
                if (
                    self.latest_verification.get("calibration_locked", False)
                    and int(self.latest_verification.get("baseline_epoch", 0)) >= min_epoch
                ):
                    frames.append(self.latest_verification)

        if not frames:
            lv = self.latest_verification or {}
            raise RuntimeError(f"No calibrated /workcell_verification frames received! min_epoch={min_epoch} verif_seq={self.verif_seq} last_epoch={lv.get('baseline_epoch')} last_cnt={lv.get('pickup_count')} last_calib={lv.get('calibration_locked')}")

        det_frames = [f.get("remaining_objects", []) for f in frames]
        objects = self._cluster_detections(det_frames) if any(det_frames) else []
        bins_med = {}
        for col in ("red", "green", "blue"):
            cpx = [int(f.get("bins", {}).get(col, {}).get("changed_px", 0)) for f in frames]
            occ = [bool(f.get("bins", {}).get(col, {}).get("occupied", False)) for f in frames]
            slots = [int(f.get("bins", {}).get(col, {}).get("occupied_slots", 0)) for f in frames]
            bins_med[col] = {
                "changed_px": int(round(statistics.median(cpx))),
                "occupied": bool(sum(1 for x in occ if x) >= max(1, len(occ) // 2 + 1)),
                "occupied_slots": int(round(statistics.median(slots))),
            }
        return {
            "frames": len(frames),
            "baseline_ready": bool(frames[-1].get("baseline_ready", False)),
            "objects": objects,
            "bins": bins_med,
        }

    def scan_objects_from_vision(self, expected_count=None, num_frames: int = 6, timeout_sec: float = 20.0):
        """Move arm clear of pickup zone + bins and return multi-frame median vision detections (no GT used)."""
        snap = self.capture_verification_snapshot(
            num_frames=num_frames, expected_count=expected_count, timeout_sec=timeout_sec, move_to_scan=True
        )
        targets = snap["objects"]
        self.get_logger().info(
            f"Vision median locked {len(targets)} object(s) from {snap['frames']} frames: "
            + ", ".join(f"{t['name']}=({t['x']:.4f},{t['y']:.4f})" for t in targets)
        )
        return targets

    def verify_delivery(self, color: str, attempted_xy, pre_bins: dict, pre_color_count: int, transit_aborted: bool = False):
        """Closed-loop overhead vision verification using ZERO Gazebo ground truth."""
        snap = self.capture_verification_snapshot(num_frames=5, expected_count=None, move_to_scan=True, min_epoch=self._active_baseline_epoch)
        ax, ay = attempted_xy
        same_color = [o for o in snap["objects"] if o["color"] == color]
        post_color_count = len(same_color)

        nearest = None
        nearest_d = float("inf")
        for o in same_color:
            d = math.hypot(o["x"] - ax, o["y"] - ay)
            if d < nearest_d:
                nearest_d = d
                nearest = o

        still_near_pick = (nearest is not None and nearest_d <= 0.045)
        count_not_decreased = (post_color_count >= pre_color_count)
        pre_px = int(pre_bins.get(color, {}).get("changed_px", 0))
        post_px = int(snap["bins"].get(color, {}).get("changed_px", 0))
        delta_px = post_px - pre_px
        bin_delta_ok = (delta_px >= self.bin_delta_thresh_px)

        delivered = (not still_near_pick) and (not count_not_decreased) and bin_delta_ok
        reason = "OK"
        if not delivered:
            if transit_aborted:
                reason = "TRANSIT_DROP"
            elif still_near_pick:
                reason = "TRANSIT_DROP" if nearest_d >= 0.015 else "GRASP_MISS"
            elif count_not_decreased:
                reason = "TRANSIT_DROP"
            else:
                reason = "BIN_NOT_CONFIRMED"

        retry_candidate = None
        # Only retry if the attempted object is still near its pick spot OR same-color count did not drop.
        # Prevents falsely grabbing a DIFFERENT same-color cylinder in multi-object rounds.
        if not delivered and same_color and (still_near_pick or count_not_decreased):
            cand = nearest if (nearest is not None) else same_color[0]
            if not cand.get("likely_tipped", False):
                retry_candidate = cand

        return {
            "delivered": bool(delivered),
            "reason": reason,
            "pre_bin_px": pre_px,
            "post_bin_px": post_px,
            "delta_px": delta_px,
            "still_near_pick": bool(still_near_pick),
            "nearest_dist_mm": round(nearest_d * 1000.0, 2) if nearest is not None else None,
            "pre_color_count": pre_color_count,
            "post_color_count": post_color_count,
            "retry_candidate": retry_candidate,
            "snapshot": snap,
        }

    def teleport_and_populate(self, targets):
        active_names = {t.get("name", f"cylinder_{t['color']}") for t in targets}
        for t in targets:
            cname = t.get("name", f"cylinder_{t['color']}")
            ok = set_gazebo_pose(self.world_name, cname, t["x"], t["y"], t["z"])
            if not ok:
                self.get_logger().warning(f"Failed gz set_pose for {cname}")
        if not self.grid_world:
            for pname, px, py, pz in PARKED_SECONDARY:
                if pname not in active_names:
                    set_gazebo_pose(self.world_name, pname, px, py, pz)
        self._sleep_sim(0.4)
        self.populate_scene(targets)

    def _match_gt_model_for_eval(self, vt: dict, gt_snapshot: dict, used_gt=None):
        best_name = None
        best_d = 0.065
        for gname, (gcol, gx, gy, gz) in gt_snapshot.items():
            if used_gt is not None and gname in used_gt:
                continue
            if gcol != vt["color"]:
                continue
            d = math.hypot(vt["x"] - gx, vt["y"] - gy)
            if d < best_d:
                best_d = d
                best_name = gname
        return best_name

    def _inject_pre_pick_nudge(self, gz_key: str, tx: float, ty: float, shift_m: float = 0.022):
        """Shift the physical Gazebo cylinder laterally by 22 mm AFTER scan (for simulation fault evaluation)."""
        r = math.hypot(tx, ty)
        if r < 1e-4:
            return False, (tx, ty)
        lx, ly = -ty / r, tx / r
        nx, ny = tx + shift_m * lx, ty + shift_m * ly
        if not in_active_pickup_zone(nx, ny):
            nx, ny = tx - shift_m * lx, ty - shift_m * ly
        ok = set_gazebo_pose(self.world_name, gz_key, nx, ny, CYL_Z_CENTER)
        self._sleep_sim(0.25)
        self.get_logger().warning(
            f"FAULT_INJECT pre_pick_nudge: shifted {gz_key} by {shift_m*1000:.1f} mm "
            f"from ({tx:.4f}, {ty:.4f}) -> ({nx:.4f}, {ny:.4f}) (ok={ok})"
        )
        return ok, (nx, ny)

    def run_targets(
        self,
        targets,
        teleport_first: bool = False,
        use_vision: bool = None,
        verify_vision: bool = None,
        max_retries: int = None,
        inject_fault: str = None,
        fault_pick_index: int = None,
    ):
        if use_vision is None:
            use_vision = (self.perception == "vision")
        if verify_vision is None:
            verify_vision = self.verify_vision
        if max_retries is None:
            max_retries = self.max_retries
        if inject_fault is None:
            inject_fault = self.inject_fault
        if fault_pick_index is None:
            fault_pick_index = self.fault_pick_index

        if teleport_first:
            active_names = {t.get("name", f"cylinder_{t['color']}") for t in targets}
            for t in targets:
                cname = t.get("name", f"cylinder_{t['color']}")
                ok = set_gazebo_pose(self.world_name, cname, t["x"], t["y"], t["z"])
                if not ok:
                    self.get_logger().warning(f"Failed gz set_pose for {cname}")
            if not self.grid_world:
                for pname, px, py, pz in PARKED_SECONDARY:
                    if pname not in active_names:
                        set_gazebo_pose(self.world_name, pname, px, py, pz)
            self._sleep_sim(0.45)

        t_round_w0 = time.monotonic()
        t_round_s0 = self._now_sim()

        if use_vision:
            expected_n = len(targets) if targets else None
            gt_snapshot = {}
            for col_gt, name_gt in ALL_CYL_MODELS:
                if name_gt in self.gz_poses:
                    gx, gy, gz = self.gz_poses[name_gt]
                    if math.hypot(gx, gy) >= 0.115 and abs(math.degrees(math.atan2(gy, gx))) <= 55.0:
                        gt_snapshot[name_gt] = (col_gt, gx, gy, gz)

            self.move_to_scan_pose()
            self._sleep_sim(0.55)
            _, base_epoch = self.reset_bin_baseline()
            self._sleep_sim(0.35)
            init_snap = self.capture_verification_snapshot(
                num_frames=5, expected_count=expected_n, move_to_scan=False, min_epoch=base_epoch
            )
            self.get_logger().info(
                f"Initial baseline snapshot (epoch={base_epoch}): bins="
                + ", ".join(f"{c}={init_snap['bins'][c]['changed_px']}px" for c in ("red", "green", "blue"))
            )
            ordered_targets = list(init_snap["objects"])
            cur_bins = dict(init_snap["bins"])
            self.populate_scene(ordered_targets)

            eval_map = {}
            used_gt = set()
            for vt in ordered_targets:
                best_name = self._match_gt_model_for_eval(vt, gt_snapshot, used_gt=used_gt)
                if best_name is not None:
                    used_gt.add(best_name)
                    _, gx, gy, gz = gt_snapshot[best_name]
                    raw_err_mm = math.hypot(vt["raw_homography_x"] - gx, vt["raw_homography_y"] - gy) * 1000.0
                    par_err_mm = math.hypot(vt["x"] - gx, vt["y"] - gy) * 1000.0
                    eval_map[vt["name"]] = {
                        "gt_name": best_name,
                        "gt_x": gx,
                        "gt_y": gy,
                        "raw_err_mm": raw_err_mm,
                        "parallax_err_mm": par_err_mm,
                    }
                    self.get_logger().info(
                        f"Vision eval {vt['name']} <-> {best_name}: raw_err={raw_err_mm:.2f} mm, parallax_err={par_err_mm:.2f} mm"
                    )

            color_totals = {}
            for t in ordered_targets:
                color_totals[t["color"]] = color_totals.get(t["color"], 0) + 1
            color_placed = {}
            remaining_by_color = dict(color_totals)
            summary = []

            for pick_idx, orig_t in enumerate(ordered_targets):
                color = orig_t["color"]
                orig_name = orig_t["name"]
                slot_idx = color_placed.get(color, 0)
                slot_total = color_totals[color]
                bx_c, by_c = self.BINS[color]
                if slot_total > 1:
                    offsets = [(-0.015, -0.015), (0.015, 0.015)]
                    dx_off, dy_off = offsets[min(slot_idx, len(offsets) - 1)]
                    bx_slot, by_slot = bx_c + dx_off, by_c + dy_off
                else:
                    bx_slot, by_slot = bx_c, by_c

                ev = eval_map.get(orig_name)
                gz_key = ev["gt_name"] if ev else f"cylinder_{color}"

                cur_t = dict(orig_t)
                attempts_log = []
                final_st = None
                final_timings = {}
                final_failure = None
                recovery_reasons = []
                reloc_err_mm = None
                fault_applied = False
                fault_detected = False
                pick_wall_0 = time.monotonic()
                pick_sim_0 = self._now_sim()
                base_attempt_wall = 0.0
                pre_color_count = remaining_by_color.get(color, 1)

                for attempt in range(max_retries + 1):
                    do_slip = (inject_fault == "grasp_slip" and pick_idx == fault_pick_index and attempt == 0)
                    do_nudge = (inject_fault == "pre_pick_nudge" and pick_idx == fault_pick_index and attempt == 0)
                    if do_slip or do_nudge:
                        fault_applied = True
                    if do_nudge:
                        self._inject_pre_pick_nudge(gz_key, float(cur_t["x"]), float(cur_t["y"]), shift_m=0.022)

                    if attempt > 0:
                        gz_cur = self.gz_poses.get(gz_key)
                        if gz_cur is not None:
                            reloc_err_mm = math.hypot(cur_t["x"] - gz_cur[0], cur_t["y"] - gz_cur[1]) * 1000.0
                            self.get_logger().info(
                                f"Retry {attempt} re-localized {orig_name} ({gz_key}) at ({cur_t['x']:.4f},{cur_t['y']:.4f}) "
                                f"vs GT ({gz_cur[0]:.4f},{gz_cur[1]:.4f}) -> reloc_err={reloc_err_mm:.2f} mm"
                            )

                    self.get_logger().info(
                        f"=== Sorting {color} ({orig_name}, attempt={attempt + 1}/{max_retries + 1}, "
                        f"r={math.hypot(cur_t['x'], cur_t['y']):.3f}m, slot={slot_idx + 1}/{slot_total}) "
                        f"at ({cur_t['x']:.3f}, {cur_t['y']:.3f}, {cur_t['z']:.3f}) ==="
                    )
                    t_att_0 = time.monotonic()
                    st, timings, failure_kind = self.run_cycle(
                        cur_t,
                        bin_slot_idx=slot_idx,
                        bin_slot_total=slot_total,
                        simulate_slip=do_slip,
                        return_to_scan_on_abort=True,
                        is_vision_mode=True,
                    )
                    self._sleep_sim(self.sp["post_cycle_settle"])
                    att_wall = time.monotonic() - t_att_0
                    if attempt == 0:
                        base_attempt_wall = att_wall

                    final_st = st
                    final_timings = timings
                    final_failure = failure_kind

                    gzp = self.gz_poses.get(gz_key)
                    gt_in_bin = False
                    if gzp is not None:
                        gt_in_bin = (
                            abs(gzp[0] - bx_c) <= 0.032
                            and abs(gzp[1] - by_c) <= 0.032
                            and 0.028 <= gzp[2] < 0.090
                        )

                    if not verify_vision:
                        attempts_log.append({
                            "attempt": attempt + 1,
                            "reason": "OPEN_LOOP",
                            "verif_delivered": None,
                            "gt_in_bin": gt_in_bin,
                            "pre_bin_px": None,
                            "post_bin_px": None,
                            "delta_px": None,
                            "att_wall_s": round(att_wall, 2),
                        })
                        if all(st.values()):
                            color_placed[color] = slot_idx + 1
                            remaining_by_color[color] = max(0, pre_color_count - 1)
                        break

                    transit_aborted = (st["lift"] and not st["transit"])
                    verif = self.verify_delivery(
                        color=color,
                        attempted_xy=(float(cur_t["x"]), float(cur_t["y"])),
                        pre_bins=cur_bins,
                        pre_color_count=pre_color_count,
                        transit_aborted=transit_aborted,
                    )
                    self.get_logger().info(
                        f"VERIFY {orig_name} attempt={attempt + 1}: delivered={verif['delivered']} "
                        f"reason={verif['reason']} bin_px={verif['pre_bin_px']}->{verif['post_bin_px']} "
                        f"(delta={verif['delta_px']:+d}) cnt={verif['pre_color_count']}->{verif['post_color_count']} "
                        f"| GT_in_bin={gt_in_bin}"
                    )
                    attempts_log.append({
                        "attempt": attempt + 1,
                        "reason": verif["reason"],
                        "verif_delivered": bool(verif["delivered"]),
                        "gt_in_bin": bool(gt_in_bin),
                        "pre_bin_px": verif["pre_bin_px"],
                        "post_bin_px": verif["post_bin_px"],
                        "delta_px": verif["delta_px"],
                        "att_wall_s": round(att_wall, 2),
                    })

                    cur_bins = dict(verif["snapshot"]["bins"])
                    if verif["delivered"]:
                        color_placed[color] = slot_idx + 1
                        remaining_by_color[color] = max(0, verif["post_color_count"])
                        self.populate_scene(verif["snapshot"]["objects"])
                        break

                    if attempt == 0 and fault_applied:
                        fault_detected = True

                    self.populate_scene(verif["snapshot"]["objects"])
                    cand = verif["retry_candidate"]
                    if attempt < max_retries and cand is not None:
                        recovery_reasons.append(verif["reason"])
                        self.get_logger().warning(
                            f"RECOVERY_TRIGGERED {orig_name}: reason={verif['reason']} -> "
                            f"retrying from fresh vision ({cand['x']:.4f}, {cand['y']:.4f}) "
                            f"(retry {attempt + 1}/{max_retries})"
                        )
                        cur_t = dict(cand)
                        pre_color_count = verif["post_color_count"]
                    else:
                        if cand is None and verif["post_color_count"] > 0:
                            recovery_reasons.append(f"{verif['reason']}_TIPPED_OR_NO_CAND")
                        else:
                            recovery_reasons.append(verif["reason"])
                        if (not verif["still_near_pick"]) and (verif["post_color_count"] < verif["pre_color_count"]):
                            color_placed[color] = slot_idx + 1
                        remaining_by_color[color] = verif["post_color_count"]
                        break

                c_wall = time.monotonic() - pick_wall_0
                c_sim = max(0.0, self._now_sim() - pick_sim_0)
                gzp = self.gz_poses.get(gz_key)
                in_bin = False
                err_mm = None
                if gzp is not None:
                    in_bin = (
                        abs(gzp[0] - bx_c) <= 0.032
                        and abs(gzp[1] - by_c) <= 0.032
                        and 0.028 <= gzp[2] < 0.090
                    )
                    err_mm = math.hypot(gzp[0] - bx_slot, gzp[1] - by_slot) * 1000.0
                    self.get_logger().info(
                        f"Gazebo pose {orig_name} ({gz_key}): ({gzp[0]:.4f}, {gzp[1]:.4f}, {gzp[2]:.4f}) "
                        f"target=({bx_slot:.3f}, {by_slot:.3f}) err={err_mm:.2f} mm in_bin={in_bin}"
                    )

                all_stages_ok = all(final_st.values()) if final_st else False
                status = "SUCCESS" if in_bin else (final_failure or "GRIP_OR_EXEC_FAIL")
                summary.append({
                    "color": color,
                    "name": orig_name,
                    "x": float(orig_t["x"]),
                    "y": float(orig_t["y"]),
                    "ok": all_stages_ok,
                    "in_bin": in_bin,
                    "status": status,
                    "stages": final_st,
                    "timings": final_timings,
                    "gz_pose": gzp,
                    "bin": (bx_c, by_c),
                    "target_slot": (bx_slot, by_slot),
                    "err_mm": err_mm,
                    "vision_eval": ev,
                    "raw_homography_x": orig_t.get("raw_homography_x"),
                    "raw_homography_y": orig_t.get("raw_homography_y"),
                    "cycle_wall_s": c_wall,
                    "cycle_sim_s": c_sim,
                    "attempts": len(attempts_log),
                    "attempts_log": attempts_log,
                    "recovery_triggered": bool(len(attempts_log) > 1),
                    "recovery_reasons": recovery_reasons,
                    "reloc_err_mm": reloc_err_mm,
                    "recovery_overhead_s": max(0.0, c_wall - base_attempt_wall),
                    "fault_applied": fault_applied,
                    "fault_detected": fault_detected,
                })
                self.get_logger().info(
                    f"Result {color} ({orig_name}): status={status}, attempts={len(attempts_log)}, "
                    f"in_bin={in_bin}, wall={c_wall:.2f}s, sim={c_sim:.2f}s"
                )

            round_wall = time.monotonic() - t_round_w0
            round_sim = max(0.0, self._now_sim() - t_round_s0)
            return summary, round_wall, round_sim

        ordered_targets = sorted(
            targets,
            key=lambda item: math.hypot(float(item["x"]), float(item["y"])),
        )
        self.populate_scene(ordered_targets)
        self.move_joints(self.READY_JOINTS)

        color_totals = {}
        for t in ordered_targets:
            color_totals[t["color"]] = color_totals.get(t["color"], 0) + 1
        color_seen = {}

        summary = []
        for t in ordered_targets:
            color = t["color"]
            cname = t.get("name", f"cylinder_{color}")
            slot_idx = color_seen.get(color, 0)
            color_seen[color] = slot_idx + 1
            slot_total = color_totals[color]
            bx_c, by_c = self.BINS[color]
            if slot_total > 1:
                offsets = [(-0.015, -0.015), (0.015, 0.015)]
                dx_off, dy_off = offsets[min(slot_idx, len(offsets) - 1)]
                bx_slot, by_slot = bx_c + dx_off, by_c + dy_off
            else:
                bx_slot, by_slot = bx_c, by_c

            self.get_logger().info(
                f"=== Sorting {color} ({cname}, r={math.hypot(t['x'], t['y']):.3f}m, slot={slot_idx + 1}/{slot_total}) "
                f"at ({t['x']:.3f}, {t['y']:.3f}, {t['z']:.3f}) ==="
            )
            t_c_w0 = time.monotonic()
            t_c_s0 = self._now_sim()
            st, timings, failure_kind = self.run_cycle(t, bin_slot_idx=slot_idx, bin_slot_total=slot_total)
            self._sleep_sim(self.sp["post_cycle_settle"])
            c_wall = time.monotonic() - t_c_w0
            c_sim = max(0.0, self._now_sim() - t_c_s0)

            gzp = self.gz_poses.get(cname)
            in_bin = False
            err_mm = None
            if gzp is not None:
                in_bin = (
                    abs(gzp[0] - bx_c) <= 0.032
                    and abs(gzp[1] - by_c) <= 0.032
                    and 0.028 <= gzp[2] < 0.090
                )
                err_mm = math.hypot(gzp[0] - bx_slot, gzp[1] - by_slot) * 1000.0
                self.get_logger().info(
                    f"Gazebo pose {cname}: ({gzp[0]:.4f}, {gzp[1]:.4f}, {gzp[2]:.4f}) "
                    f"target=({bx_slot:.3f}, {by_slot:.3f}) err={err_mm:.2f} mm in_bin={in_bin}"
                )

            all_stages_ok = all(st.values())
            status = "SUCCESS" if (all_stages_ok and in_bin) else (failure_kind or "GRIP_OR_EXEC_FAIL")
            summary.append({
                "color": color,
                "name": cname,
                "x": float(t["x"]),
                "y": float(t["y"]),
                "ok": all_stages_ok,
                "in_bin": in_bin,
                "status": status,
                "stages": st,
                "timings": timings,
                "gz_pose": gzp,
                "bin": (bx_c, by_c),
                "target_slot": (bx_slot, by_slot),
                "err_mm": err_mm,
                "vision_eval": None,
                "raw_homography_x": None,
                "raw_homography_y": None,
                "cycle_wall_s": c_wall,
                "cycle_sim_s": c_sim,
                "attempts": 1,
                "attempts_log": [],
                "recovery_triggered": False,
                "recovery_reasons": [],
                "reloc_err_mm": None,
                "recovery_overhead_s": 0.0,
                "fault_applied": False,
                "fault_detected": False,
            })
            self.get_logger().info(
                f"Result {color} ({cname}): status={status}, wall={c_wall:.2f}s, sim={c_sim:.2f}s, stages={st}"
            )

        round_wall = time.monotonic() - t_round_w0
        round_sim = max(0.0, self._now_sim() - t_round_s0)
        return summary, round_wall, round_sim

    def evaluate_grid_point(self, x: float, y: float, z: float = CYL_Z_CENTER):
        cname = "cylinder_green"
        target = {"color": "green", "name": cname, "x": float(x), "y": float(y), "z": float(z)}

        self.populate_scene([])
        z_grasp, backoff_m = self._grasp_z_and_backoff(x, y, z)
        px, py, pz, quat, _ = self._pregrasp_for(x, y, z_grasp, backoff_m)
        ik_grasp = self.solve_topdown_ik(x, y, z_grasp, attempts=3, quat=quat)
        ik_pre = self.solve_topdown_ik(px, py, pz, attempts=3, quat=quat)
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
            f"\n--- Interactive Flat Workcell Pick & Place (count={self.count}) "
            f"(Active Pickup Zone: r=[{R_MIN:.3f}..{R_MAX:.3f}]m, theta=[{TH_MIN_DEG:+.0f}..{TH_MAX_DEG:+.0f}]deg, min spacing >= 0.075m) ---",
            flush=True,
        )
        print("Enter 'x y' for each cylinder, press Enter for random valid placement, 'r' for full random round, or 'q' to quit.", flush=True)
        models = ALL_CYL_MODELS[:self.count]
        chosen = []
        for idx, (color, cname) in enumerate(models):
            rem = len(models) - idx
            while True:
                raw = input(f"  {cname} (x y | Enter=auto | r=all random | q=quit): ").strip().lower()
                if raw in ("q", "quit"):
                    return None
                if raw in ("r", "rand", "random"):
                    chosen = sample_random_targets(count=self.count)
                    for t in chosen:
                        print(f"    -> {t['name']}: ({t['x']:.4f}, {t['y']:.4f})", flush=True)
                    return chosen
                if raw == "":
                    pt = sample_point_with_clearance(chosen, remaining_count=rem, min_dist=0.075)
                    if pt is None:
                        print("    Cannot place remaining cylinders with >=0.075m spacing around current picks; type 'r' for fresh random layout.", flush=True)
                        continue
                    x_val, y_val = pt
                    print(f"    -> {cname} random: ({x_val:.4f}, {y_val:.4f})", flush=True)
                    chosen.append({"color": color, "name": cname, "x": x_val, "y": y_val, "z": CYL_Z_CENTER})
                    break
                parts = raw.replace(",", " ").split()
                if len(parts) != 2:
                    print("    Please enter two numbers: x y (in meters), e.g., 0.195 -0.040", flush=True)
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
                    (c["name"], math.hypot(x_val - c["x"], y_val - c["y"]))
                    for c in chosen
                    if math.hypot(x_val - c["x"], y_val - c["y"]) < 0.075
                ]
                if too_close:
                    msg = ", ".join(f"{cn} ({d:.4f}m)" for cn, d in too_close)
                    print(f"    Collision clearance violation (<0.075m) with {msg}. Re-enter or press Enter.", flush=True)
                    continue
                cand = {"color": color, "name": cname, "x": x_val, "y": y_val, "z": CYL_Z_CENTER}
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
                targets = sample_random_targets(rng=rng, count=self.count)
                self.get_logger().info(f"=== RANDOM ROUND {r_idx}/{self.rounds} (count={self.count}) ===")
                res, rw, rs = self.run_targets(targets, teleport_first=True)
                passed = sum(1 for r in res if r["in_bin"] and r["ok"])
                self.get_logger().info(
                    f"RANDOM_ROUND_{r_idx}: phys_in_bin={passed}/{len(res)}, wall={rw:.2f}s, sim={rs:.2f}s"
                )
                all_summaries.extend(res)
            return all_summaries

        use_builtin = self.get_parameter("use_builtin_targets").value
        if use_builtin:
            targets = list(self.BUILTIN_TARGETS_6 if self.count == 6 else self.BUILTIN_TARGETS)
            teleport_first = (self.count == 6)
        else:
            self.get_logger().info("Waiting for /detected_objects message...")
            while rclpy.ok() and self.detected_targets is None:
                rclpy.spin_once(self, timeout_sec=0.2)
            targets = self.detected_targets or []
            teleport_first = False

        res, rw, rs = self.run_targets(targets, teleport_first=teleport_first)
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
    parser.add_argument("--count", type=int, choices=[3, 6], default=None)
    parser.add_argument("--perception", choices=["ground_truth", "vision"], default=None)
    parser.add_argument("--verify-vision", dest="verify_vision", action="store_true", default=None)
    parser.add_argument("--no-verify-vision", dest="verify_vision", action="store_false")
    parser.add_argument("--max-retries", type=int, default=None)
    parser.add_argument("--inject-fault", choices=["none", "grasp_slip", "pre_pick_nudge"], default=None)
    parser.add_argument("--fault-pick-index", type=int, default=None)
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
        cli_count=cli.count,
        cli_perception=cli.perception,
        cli_verify_vision=cli.verify_vision,
        cli_max_retries=cli.max_retries,
        cli_inject_fault=cli.inject_fault,
        cli_fault_pick_index=cli.fault_pick_index,
        grid_world=cli.grid_world,
    )
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
