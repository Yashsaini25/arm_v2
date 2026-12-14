#!/usr/bin/env python3
"""Controlled Baseline (KDL strict 6D + single-shot OMPL, fixed 0 deg pitch) vs Improved ablation."""
import argparse
import csv
import math
import os
import signal
import statistics
import subprocess
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.expanduser("~/arm_v2_ws/install/arm_pick_place/lib/arm_pick_place"))
import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
)
from moveit_msgs.srv import GetPositionIK
from shape_msgs.msg import SolidPrimitive

from pick_and_place_node import (
    CYL_Z_CENTER,
    PARKED_SECONDARY,
    REF_AZIMUTH,
    PickAndPlaceNode,
    make_pose,
    mat_to_quat,
    set_gazebo_pose,
)

REPORT_DIR = os.path.expanduser("~/arm_v2_ws/reports/phase1")
LOG_DIR = os.path.expanduser("~/arm_v2_ws/log")
LAUNCH_TMP = os.path.join(LOG_DIR, "baseline_kdl_sim.launch.py")


BASELINE_LAUNCH_SRC = '''import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _launch_setup(context, *args, **kwargs):
    arm_desc_share = get_package_share_directory("arm_description")
    moveit_pkg_share = get_package_share_directory("arm_moveit_config")
    pick_place_share = get_package_share_directory("arm_pick_place")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_path = os.path.join(pick_place_share, "worlds", LaunchConfiguration("world_file").perform(context).strip())
    urdf_path = os.path.join(arm_desc_share, "urdf", "arm.urdf.xacro")
    ros2_controllers_path = os.path.join(moveit_pkg_share, "config", "ros2_controllers.yaml")

    gz_resource_path = os.pathsep.join(
        filter(
            None,
            [
                os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
                os.path.dirname(arm_desc_share),
                os.path.dirname(pick_place_share),
                pick_place_share,
            ],
        )
    )

    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit_config")
        .robot_description(file_path=urdf_path, mappings={"hardware_mode": "gz"})
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits_fast.yaml")
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner"],
        )
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits_fast.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
        )
        .to_moveit_configs()
    )

    # Runtime override ONLY: KDL strict 6D solver (default timeout 0.05s, no pick_ik)
    kdl_override = {
        "robot_description_kinematics": {
            "arm": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_search_resolution": 0.005,
                "kinematics_solver_timeout": 0.05,
                "kinematics_solver_attempts": 1,
            }
        }
    }

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-s -r {world_path}"}.items(),
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/cylinder_red/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_red_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_green_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
            "/model/cylinder_blue_2/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
        ],
        output="screen",
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )

    gz_spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "robotic_arm_assembly", "-allow_renaming", "false"],
        output="screen",
    )

    spawners = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_spawn,
            on_exit=[
                Node(package="controller_manager", executable="spawner",
                     arguments=["joint_state_broadcaster", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
                Node(package="controller_manager", executable="spawner",
                     arguments=["arm_controller", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
                Node(package="controller_manager", executable="spawner",
                     arguments=["gripper_controller", "--param-file", ros2_controllers_path, "--controller-manager-timeout", "30"], output="screen"),
            ],
        )
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            kdl_override,
            {
                "use_sim_time": True,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "trajectory_execution.allowed_execution_duration_scaling": 2.5,
                "trajectory_execution.allowed_goal_duration_margin": 2.0,
                "monitor_dynamics": False,
            },
        ],
    )

    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        gz_sim_launch,
        bridge_node,
        rsp_node,
        gz_spawn,
        spawners,
        move_group_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world_file", default_value="pick_place_world.sdf"),
        OpaqueFunction(function=_launch_setup),
    ])
'''


class BaselineSession:
    def __init__(self, domain_id=58, gz_partition="arm_v2_baseline_kdl"):
        self.domain_id = domain_id
        self.gz_partition = gz_partition
        self.log_path = os.path.join(LOG_DIR, "baseline_kdl_ablation.log")
        self.proc = None
        self.log_fh = None

    def __enter__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        with open(LAUNCH_TMP, "w") as f:
            f.write(BASELINE_LAUNCH_SRC)
        os.environ["ROS_DOMAIN_ID"] = str(self.domain_id)
        os.environ["GZ_PARTITION"] = self.gz_partition
        os.environ["GZ_IP"] = "127.0.0.1"
        self.log_fh = open(self.log_path, "w")
        self.proc = subprocess.Popen(
            ["ros2", "launch", LAUNCH_TMP],
            stdout=self.log_fh,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=os.environ.copy(),
        )
        try:
            self._wait_ready()
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def _wait_ready(self, timeout_s=60.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Baseline launch exited early ({self.proc.returncode}); see {self.log_path}")
            try:
                c_res = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
                a_res = subprocess.run(["ros2", "action", "list"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
            except subprocess.TimeoutExpired:
                time.sleep(1.0)
                continue
            if "arm_controller" in (c_res.stdout or "") and "active" in (c_res.stdout or "") and "/move_action" in (a_res.stdout or ""):
                p_res = subprocess.run(
                    ["ros2", "param", "get", "/move_group", "robot_description_kinematics.arm.kinematics_solver"],
                    capture_output=True, text=True, timeout=8, env=os.environ.copy(),
                )
                print(f"Verified active solver: {(p_res.stdout or '').strip()}", flush=True)
                time.sleep(1.5)
                return
            time.sleep(1.0)
        raise TimeoutError(f"Timed out waiting for baseline stack ({self.log_path})")

    def __exit__(self, exc_type, exc, tb):
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
                self.proc.wait(timeout=8)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        if self.log_fh is not None:
            self.log_fh.close()
        if os.path.exists(LAUNCH_TMP):
            os.remove(LAUNCH_TMP)
        time.sleep(1.5)


class BaselineNode(PickAndPlaceNode):
    def _fixed_vertical_quat(self, x: float, y: float):
        """Fixed 0 deg pitch (no progressive pitch compensation)."""
        theta = math.atan2(y, x) - REF_AZIMUTH
        cz, sz = math.cos(theta), math.sin(theta)
        Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
        return mat_to_quat(Rz @ self.R_ref)

    def check_kdl_ik(self, x: float, y: float, z: float) -> bool:
        """Query move_group /compute_ik using baseline KDL strict 6D pose, default single seed, 0.05s timeout."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = "grasp_contact"
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 0
        req.ik_request.timeout.nanosec = int(0.05 * 1e9)
        req.ik_request.robot_state.joint_state.name = list(self.ARM_JOINTS)
        req.ik_request.robot_state.joint_state.position = [self.READY_JOINTS[j] for j in self.ARM_JOINTS]
        qx, qy, qz, qw = self._fixed_vertical_quat(x, y)
        ps = PoseStamped()
        ps.header.frame_id = "world"
        ps.pose = make_pose(x, y, z, qx, qy, qz, qw)
        req.ik_request.pose_stamped = ps
        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        res = fut.result()
        return bool(res and res.error_code.val == 1)

    def move_pose_ompl_direct(self, x: float, y: float, z: float):
        """Single-shot OMPL pose planning (RRTConnect + KDL inside move_group, no Pilz LIN)."""
        req = MotionPlanRequest()
        req.group_name = "arm"
        req.pipeline_id = "ompl"
        req.planner_id = "RRTConnectkConfigDefault"
        req.start_state.is_diff = True
        req.num_planning_attempts = 1
        req.allowed_planning_time = 2.0
        vel, acc = self.sp["ompl_empty"]
        req.max_velocity_scaling_factor = float(vel)
        req.max_acceleration_scaling_factor = float(acc)

        qx, qy, qz, qw = self._fixed_vertical_quat(x, y)
        target = make_pose(x, y, z, qx, qy, qz, qw)

        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = "grasp_contact"
        bv = BoundingVolume()
        bv.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005]))
        bv.primitive_poses.append(target)
        pc.constraint_region = bv
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = "grasp_contact"
        oc.orientation = target.orientation
        oc.absolute_x_axis_tolerance = 0.05
        oc.absolute_y_axis_tolerance = 0.05
        oc.absolute_z_axis_tolerance = 0.05
        oc.weight = 1.0
        c.orientation_constraints.append(oc)

        req.goal_constraints.append(c)
        return self._send_move_group(req)

    def run_baseline_trial(self, target: dict):
        color = target["color"]
        obj_id = target["name"]
        tx, ty, tz = float(target["x"]), float(target["y"]), float(target["z"])
        bx, by = self.BINS[color]

        t0 = time.monotonic()
        ik_grasp_ok = self.check_kdl_ik(tx, ty, tz + 0.005)
        ik_place_ok = self.check_kdl_ik(bx, by, 0.088)
        ik_both_ok = ik_grasp_ok and ik_place_ok

        plan_grasp_ok = False
        plan_place_ok = False
        attached = False
        failure_reason = ""

        try:
            self.command_gripper(self.GRIPPER_OPEN)
            # Single-shot OMPL directly to grasp pose (no pre-grasp, no Pilz LIN)
            self.set_acm_entry(obj_id, True, ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate"])
            ok_g, _ = self.move_pose_ompl_direct(tx, ty, tz + 0.005)
            plan_grasp_ok = ok_g
            if ok_g:
                g_ok, _ = self.command_gripper(self.GRIPPER_CLOSED)
                if g_ok:
                    self.attach_cylinder(obj_id)
                    attached = True
                    # Single-shot OMPL directly from grasp to bin drop pose (no vertical lift, no pre-place)
                    self.set_acm_entry(obj_id, True, [f"bin_{color}"])
                    ok_p, _ = self.move_pose_ompl_direct(bx, by, 0.088)
                    plan_place_ok = ok_p
                    if ok_p:
                        self.command_gripper(self.GRIPPER_OPEN)
                        self.detach_cylinder(obj_id, bx, by, 0.050)
                        attached = False
        finally:
            if attached:
                gzp = self.gz_poses.get(obj_id, (tx, ty, tz))
                self.detach_cylinder(obj_id, gzp[0], gzp[1], gzp[2])
            self.set_acm_entry(obj_id, False, ["finger_1", "finger_2", "link_5", "gripper_servo_fixed", "workcell_baseplate", f"bin_{color}"])
            self.command_gripper(self.GRIPPER_OPEN)
            self.move_joints(self.READY_JOINTS)

        self._sleep_sim(0.3)
        elapsed_s = time.monotonic() - t0
        gzp = self.gz_poses.get(obj_id)
        in_bin = False
        err_mm = ""
        if gzp is not None:
            in_bin = abs(gzp[0] - bx) <= 0.032 and abs(gzp[1] - by) <= 0.032 and 0.028 <= gzp[2] < 0.090
            err_mm = f"{math.hypot(gzp[0] - bx, gzp[1] - by) * 1000.0:.2f}"

        plan_both_ok = plan_grasp_ok and plan_place_ok
        if in_bin and plan_both_ok:
            status = "SUCCESS"
            failure_reason = "NONE"
        elif not ik_grasp_ok and not plan_grasp_ok:
            status = "IK_FAIL"
            failure_reason = "KDL_6D_IK_GRASP_FAIL"
        elif not plan_grasp_ok:
            status = "PLAN_FAIL"
            failure_reason = "OMPL_DIRECT_GRASP_PLAN_FAIL"
        elif not plan_place_ok:
            status = "PLAN_FAIL"
            failure_reason = "KDL_OR_OMPL_PLACE_PLAN_FAIL" if not ik_place_ok else "OMPL_DIRECT_PLACE_PLAN_FAIL"
        else:
            status = "GRIP_FAIL"
            failure_reason = "SIDEWAYS_SWEEP_KNOCKOVER_OR_MISS"

        return {
            "ik_grasp_ok": ik_grasp_ok,
            "ik_place_ok": ik_place_ok,
            "ik_solve_ok": ik_both_ok,
            "plan_grasp_ok": plan_grasp_ok,
            "plan_place_ok": plan_place_ok,
            "motion_plan_ok": plan_both_ok,
            "in_bin": in_bin,
            "err_mm": err_mm,
            "cycle_wall_s": f"{elapsed_s:.2f}",
            "status": status,
            "failure_reason": failure_reason,
            "landed_z_m": f"{gzp[2]:.4f}" if gzp is not None else "",
        }


def run_ablation():
    trials_csv = os.path.join(REPORT_DIR, "random_stress_trials.csv")
    out_csv = os.path.join(REPORT_DIR, "baseline_ablation.csv")
    with open(trials_csv, "r") as f:
        ref_rows = list(csv.DictReader(f))

    rounds = {}
    for r in ref_rows:
        rounds.setdefault(int(r["round"]), []).append(r)

    results = []
    print("=== Running Initial Baseline (KDL strict 6D + Single-Shot OMPL, pitch=0 deg) on exact 15 Exp-B coordinates ===")
    with BaselineSession():
        rclpy.init()
        node = BaselineNode(cli_mode="standard", cli_speed="fast", cli_count=3, grid_world=False)
        try:
            node.wait_ready()
            for rnd, items in sorted(rounds.items()):
                targets = [
                    {
                        "pick_id": int(it["pick_id"]),
                        "color": it["color"],
                        "name": it["name"],
                        "x": float(it["target_x_m"]),
                        "y": float(it["target_y_m"]),
                        "z": CYL_Z_CENTER,
                    }
                    for it in items
                ]
                node.teleport_and_populate(targets)
                node.move_joints(node.READY_JOINTS)
                for t in targets:
                    r_m = math.hypot(t["x"], t["y"])
                    th_d = math.degrees(math.atan2(t["y"], t["x"]))
                    m = node.run_baseline_trial(t)
                    row = {
                        "pick_id": t["pick_id"],
                        "round": rnd,
                        "color": t["color"],
                        "name": t["name"],
                        "target_x_m": f"{t['x']:.4f}",
                        "target_y_m": f"{t['y']:.4f}",
                        "r_m": f"{r_m:.4f}",
                        "theta_deg": f"{th_d:.1f}",
                        "ik_grasp_ok": str(m["ik_grasp_ok"]),
                        "ik_place_ok": str(m["ik_place_ok"]),
                        "ik_solve_ok": str(m["ik_solve_ok"]),
                        "plan_grasp_ok": str(m["plan_grasp_ok"]),
                        "plan_place_ok": str(m["plan_place_ok"]),
                        "motion_plan_ok": str(m["motion_plan_ok"]),
                        "in_bin": str(m["in_bin"]),
                        "err_mm": m["err_mm"],
                        "landed_z_m": m["landed_z_m"],
                        "cycle_wall_s": m["cycle_wall_s"],
                        "status": m["status"],
                        "failure_reason": m["failure_reason"],
                    }
                    results.append(row)
                    print(
                        f"  [{t['pick_id']:2d}/15] {t['color']:5s} ({t['x']:.3f},{t['y']:+.3f} r={r_m:.3f}) -> "
                        f"ik_g={m['ik_grasp_ok']} plan={m['motion_plan_ok']} in_bin={m['in_bin']} ({m['status']}: {m['failure_reason']}) [{m['cycle_wall_s']}s]",
                        flush=True,
                    )
        finally:
            node.destroy_node()
            rclpy.shutdown()

    with open(out_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    print(f"Saved {out_csv} ({len(results)} rows)")
    return results


def generate_comparison_figure():
    with open(os.path.join(REPORT_DIR, "baseline_ablation.csv"), "r") as f:
        base_rows = list(csv.DictReader(f))
    with open(os.path.join(REPORT_DIR, "random_stress_trials.csv"), "r") as f:
        opt2_rows = list(csv.DictReader(f))

    n_b = len(base_rows)
    base_ik_pct = 100.0 * sum(1 for r in base_rows if r["ik_grasp_ok"] == "True") / n_b
    base_plan_pct = 100.0 * sum(1 for r in base_rows if r["motion_plan_ok"] == "True") / n_b
    base_sort_pct = 100.0 * sum(1 for r in base_rows if r["in_bin"] == "True" and r["motion_plan_ok"] == "True") / n_b
    base_errs = [float(r["err_mm"]) for r in base_rows if r["in_bin"] == "True" and r["err_mm"]]
    base_err_mean = statistics.mean(base_errs) if base_errs else 0.0

    # Option 1 verified benchmark (commit d097b5b): 15/15 (100%), 127.6 cm^2, 11.30 +/- 7.33 mm, 31.95s fast vs 147.46s safe
    opt1_sort_pct = 100.0
    opt1_area = 127.6
    opt1_err_mean, opt1_err_sd = 11.30, 7.33

    opt2_sort_pct = 100.0 * sum(1 for r in opt2_rows if r["status"] == "SUCCESS") / len(opt2_rows)
    opt2_area = 453.6
    opt2_errs = [float(r["err_mm"]) for r in opt2_rows if r["err_mm"]]
    opt2_err_mean = statistics.mean(opt2_errs)
    opt2_err_sd = statistics.pstdev(opt2_errs)

    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 9.5,
        "axes.titlesize": 10.5,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.25,
    })

    fig, axes = plt.subplots(1, 3, figsize=(13.8, 4.4), dpi=300)

    # Panel (a): Sorting Success Rate (%) across configurations
    ax0 = axes[0]
    labels_a = ["Initial Baseline\n(KDL + OMPL)", "Option 1\n(Flat Vertical)", "Option 2\n(Prog-Pitch Hybrid)"]
    vals_a = [base_sort_pct, opt1_sort_pct, opt2_sort_pct]
    cols_a = ["#c44e52", "#4c72b0", "#00897b"]
    bars_a = ax0.bar(labels_a, vals_a, width=0.55, color=cols_a, edgecolor="black", linewidth=0.8)
    for b, v in zip(bars_a, vals_a):
        ax0.text(b.get_x() + b.get_width() / 2.0, v + 2.2, f"{v:.1f}%", ha="center", va="bottom", fontweight="bold", fontsize=9.5)
    base_grasp_plan_pct = 100.0 * sum(1 for r in base_rows if r["plan_grasp_ok"] == "True") / n_b
    ax0.annotate(
        f"KDL Strict 6D IK: {base_ik_pct:.0f}%\nOMPL Grasp: {base_grasp_plan_pct:.1f}% (0% Place)",
        xy=(0, base_sort_pct + 7.0), xytext=(-0.38, 34.0),
        fontsize=7.4, bbox=dict(boxstyle="round,pad=0.3", facecolor="#fff3e0", edgecolor="#c44e52"),
        arrowprops=dict(arrowstyle="->", color="#c44e52", lw=1.0),
    )
    ax0.set_ylim(0, 118)
    ax0.set_ylabel("Physical Sorting Success Rate [%]")
    ax0.set_title("(a) Sorting Success (N=15 Random Poses)")

    # Panel (b): Usable Workspace Area (cm^2)
    ax1 = axes[1]
    labels_b = ["Pedestal\n(Fixed 0 deg)", "Option 1\n(Flat Vertical)", "Option 2\n(Prog-Pitch + Bins)"]
    vals_b = [29.5, opt1_area, opt2_area]
    cols_b = ["#8d6e63", "#4c72b0", "#00897b"]
    bars_b = ax1.bar(labels_b, vals_b, width=0.55, color=cols_b, edgecolor="black", linewidth=0.8)
    gains = ["1.00x", "4.32x", "15.37x"]
    for b, v, g in zip(bars_b, vals_b, gains):
        ax1.text(b.get_x() + b.get_width() / 2.0, v + 10.0, f"{v:.1f} cm^2\n({g})", ha="center", va="bottom", fontweight="bold", fontsize=8.8)
    ax1.set_ylim(0, 540)
    ax1.set_ylabel("Verified Pickup Area [cm^2]")
    ax1.set_title("(b) Usable Workspace Evolution")

    # Panel (c): Placement Error (mm) + Cycle Speedup (Safe vs Fast)
    ax2 = axes[2]
    x_pos = np.arange(2)
    err_vals = [opt1_err_mean, opt2_err_mean]
    err_sds = [opt1_err_sd, opt2_err_sd]
    if base_errs:
        labels_c = ["Baseline\n(Valid)", "Option 1\n(90mm Bins)", "Option 2\n(76mm Bins)"]
        x_pos = np.arange(3)
        err_vals = [base_err_mean, opt1_err_mean, opt2_err_mean]
        err_sds = [statistics.pstdev(base_errs) if len(base_errs) > 1 else 0.0, opt1_err_sd, opt2_err_sd]
        cols_c = ["#c44e52", "#4c72b0", "#00897b"]
    else:
        labels_c = ["Option 1\n(90mm Bins)", "Option 2\n(76mm Bins)"]
        cols_c = ["#4c72b0", "#00897b"]
    bars_c = ax2.bar(x_pos, err_vals, yerr=err_sds, capsize=4, width=0.50, color=cols_c, edgecolor="black", linewidth=0.8)
    for b, v, sd in zip(bars_c, err_vals, err_sds):
        ax2.text(b.get_x() + b.get_width() / 2.0, v + sd + 0.6, f"{v:.2f} mm", ha="center", va="bottom", fontweight="bold", fontsize=8.8)
    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(labels_c)
    ax2.set_ylim(0, max(v + s for v, s in zip(err_vals, err_sds)) + 11.5)
    ax2.set_ylabel("Mean Bin Placement Error [mm]")
    ax2.set_title("(c) Bin Accuracy & Cycle Speedup")
    ax2.text(
        0.96, 0.96,
        "Standard 3-Cyl Cycle Time:\nSafe (0.001s): 147.46s\nOpt 2 Fast: 47.97s (3.07x)\nOpt 1 Fast: 31.95s (4.62x)",
        transform=ax2.transAxes, ha="right", va="top", fontsize=7.4,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#e0f2f1", edgecolor="#00695c"),
    )

    fig.suptitle("5-DOF Robotic Arm Architecture Ablation: Initial Baseline vs. Staged Hybrid Designs", fontsize=12, fontweight="bold", y=1.02)
    fig.tight_layout()
    out_png = os.path.join(REPORT_DIR, "baseline_vs_improved.png")
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(f"Generated {out_png}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plot-only", action="store_true")
    args = parser.parse_args()
    if not args.plot_only:
        run_ablation()
    generate_comparison_figure()


if __name__ == "__main__":
    main()
