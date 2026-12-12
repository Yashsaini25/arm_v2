#!/usr/bin/env python3
import argparse
import csv
import math
import os
import random
import signal
import statistics
import subprocess
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

import rclpy
from pick_and_place_node import (
    CYL_Z_CENTER,
    R_MAX,
    R_MIN,
    TH_MAX_DEG,
    TH_MIN_DEG,
    PickAndPlaceNode,
    sample_random_targets,
)


REPORT_DIR = os.path.expanduser("~/arm_v2_ws/reports/phase1")
LOG_DIR = os.path.expanduser("~/arm_v2_ws/log")

# 25-point Cartesian grid spanning the Option 2 expanded flat workcell zone & outer boundaries
GRID_X = [0.095, 0.135, 0.175, 0.215, 0.255]
GRID_Y = [-0.160, -0.080, 0.000, 0.080, 0.160]

STAGES = ["pre_grasp", "approach", "grasp", "lift", "transit", "place"]

SPEED_AB_BASELINE = {
    "safe_001": {"wall_s": 147.46, "sim_s": 143.57, "rtf": 0.974, "passed": "3/3"},
    "fast_001": {"wall_s": 34.64, "sim_s": 33.15, "rtf": 0.957, "passed": "3/3"},
    "fast_002_pedestal": {"wall_s": 32.72, "sim_s": 32.71, "rtf": 1.000, "passed": "3/3"},
    "fast_002_opt1": {"wall_s": 31.95, "sim_s": 31.84, "rtf": 0.997, "passed": "3/3"},
    "fast_002_opt2": {"wall_s": 47.97, "sim_s": 47.97, "rtf": 1.000, "passed": "3/3"},
}


class SimSession:
    def __init__(self, world_file: str, domain_id: int, gz_partition: str, speed_profile: str = "fast", log_name: str = "bench.log"):
        self.world_file = world_file
        self.domain_id = domain_id
        self.gz_partition = gz_partition
        self.speed_profile = speed_profile
        self.log_path = os.path.join(LOG_DIR, log_name)
        self.proc = None
        self.log_fh = None

    def __enter__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        os.environ["ROS_DOMAIN_ID"] = str(self.domain_id)
        os.environ["GZ_PARTITION"] = self.gz_partition
        os.environ["GZ_IP"] = "127.0.0.1"

        self.log_fh = open(self.log_path, "w")
        cmd = [
            "ros2", "launch", "arm_pick_place", "sim_moveit.launch.py",
            "headless:=true",
            "use_rviz:=false",
            f"speed_profile:={self.speed_profile}",
            f"world_file:={self.world_file}",
        ]
        self.proc = subprocess.Popen(
            cmd,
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

    def _wait_ready(self, timeout_s: float = 60.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Launch exited early with code {self.proc.returncode}; see {self.log_path}")
            try:
                c_res = subprocess.run(
                    ["ros2", "control", "list_controllers"],
                    capture_output=True, text=True, timeout=8, env=os.environ.copy(),
                )
                a_res = subprocess.run(
                    ["ros2", "action", "list"],
                    capture_output=True, text=True, timeout=8, env=os.environ.copy(),
                )
            except subprocess.TimeoutExpired:
                time.sleep(1.0)
                continue
            cout = c_res.stdout or ""
            aout = a_res.stdout or ""
            if (
                "arm_controller" in cout
                and "gripper_controller" in cout
                and "active" in cout
                and "/move_action" in aout
            ):
                time.sleep(1.5)
                return
            time.sleep(1.0)
        raise TimeoutError(f"Timed out waiting for controllers/move_action ({self.log_path})")

    def __exit__(self, exc_type, exc, tb):
        if self.proc is not None and self.proc.poll() is None:
            try:
                pgid = os.getpgid(self.proc.pid)
                os.killpg(pgid, signal.SIGTERM)
                self.proc.wait(timeout=8)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        if self.log_fh is not None:
            self.log_fh.close()
        time.sleep(1.5)


def run_experiment_a(csv_path: str):
    rows = []
    print("=== Experiment A: 25-Point Expanded Workspace Reachability Grid (Option 2) ===")
    with SimSession("benchmark_grid_world.sdf", domain_id=55, gz_partition="arm_v2_grid_opt2", speed_profile="fast", log_name="bench_grid_opt2.log"):
        rclpy.init()
        node = PickAndPlaceNode(cli_mode="standard", cli_speed="fast", grid_world=True)
        try:
            node.wait_ready()
            node.populate_scene([{"color": "green", "name": "cylinder_green", "x": 0.165, "y": 0.000, "z": CYL_Z_CENTER}])
            node.move_joints(node.READY_JOINTS)

            idx = 0
            for x in GRID_X:
                for y in GRID_Y:
                    idx += 1
                    res = node.evaluate_grid_point(x, y, z=CYL_Z_CENTER)
                    row = {
                        "idx": idx,
                        "x_m": f"{x:.3f}",
                        "y_m": f"{y:.3f}",
                        "r_m": f"{math.hypot(x, y):.4f}",
                        "theta_deg": f"{math.degrees(math.atan2(y, x)):.1f}",
                        "ik_reachable": str(res["ik_reachable"]),
                        "status": res["status"],
                        "in_bin": str(res["in_bin"]),
                        "err_mm": f"{res['err_mm']:.2f}" if res["err_mm"] is not None else "",
                        "cycle_wall_s": f"{res['cycle_wall_s']:.2f}",
                        "cycle_sim_s": f"{res['cycle_sim_s']:.2f}",
                    }
                    rows.append(row)
                    print(
                        f"  [{idx:2d}/25] ({x:.3f}, {y:+.3f}) r={row['r_m']}m th={row['theta_deg']}deg -> {res['status']} "
                        f"(ik={res['ik_reachable']}, wall={row['cycle_wall_s']}s, err={row['err_mm']}mm)",
                        flush=True,
                    )
        finally:
            node.destroy_node()
            rclpy.shutdown()

    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return rows


def run_experiment_b(trials_csv_path: str, timings_csv_path: str, num_rounds: int = 5):
    trial_rows = []
    timing_rows = []
    rng = random.Random(202612)
    print(f"=== Experiment B: {num_rounds}-Round Randomized Expanded Workcell Stress Test ({num_rounds * 3} picks) ===")
    with SimSession("pick_place_world.sdf", domain_id=56, gz_partition="arm_v2_stress_opt2", speed_profile="fast", log_name="bench_stress_opt2.log"):
        rclpy.init()
        node = PickAndPlaceNode(cli_mode="standard", cli_speed="fast", cli_count=3, grid_world=False)
        try:
            node.wait_ready()
            pick_idx = 0
            for rnd in range(1, num_rounds + 1):
                targets = sample_random_targets(rng=rng, count=3)
                print(f"  Round {rnd}/{num_rounds}: {[(t['color'], t['x'], t['y']) for t in targets]}", flush=True)
                res_list, rw, rs = node.run_targets(targets, teleport_first=True)
                for item in res_list:
                    pick_idx += 1
                    gzp = item["gz_pose"] or (float("nan"), float("nan"), float("nan"))
                    bx, by = item["bin"]
                    trial_rows.append({
                        "pick_id": pick_idx,
                        "round": rnd,
                        "color": item["color"],
                        "name": item["name"],
                        "target_x_m": f"{item['x']:.4f}",
                        "target_y_m": f"{item['y']:.4f}",
                        "bin_x_m": f"{bx:.4f}",
                        "bin_y_m": f"{by:.4f}",
                        "landed_x_m": f"{gzp[0]:.4f}" if not math.isnan(gzp[0]) else "",
                        "landed_y_m": f"{gzp[1]:.4f}" if not math.isnan(gzp[1]) else "",
                        "landed_z_m": f"{gzp[2]:.4f}" if not math.isnan(gzp[2]) else "",
                        "err_mm": f"{item['err_mm']:.2f}" if item['err_mm'] is not None else "",
                        "status": item["status"],
                        "in_bin": str(item["in_bin"]),
                        "cycle_wall_s": f"{item['cycle_wall_s']:.2f}",
                        "cycle_sim_s": f"{item['cycle_sim_s']:.2f}",
                        "round_wall_s": f"{rw:.2f}",
                    })
                    for st in STAGES:
                        st_m = item["timings"].get(st)
                        if st_m:
                            timing_rows.append({
                                "pick_id": pick_idx,
                                "round": rnd,
                                "color": item["color"],
                                "stage": st,
                                "stage_ok": str(item["stages"][st]),
                                "plan_s": f"{st_m['plan_s']:.4f}",
                                "exec_wall_s": f"{st_m['exec_wall_s']:.4f}",
                                "exec_sim_s": f"{st_m['exec_sim_s']:.4f}",
                            })
        finally:
            node.destroy_node()
            rclpy.shutdown()

    with open(trials_csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(trial_rows[0].keys()))
        writer.writeheader()
        writer.writerows(trial_rows)
    with open(timings_csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(timing_rows[0].keys()))
        writer.writeheader()
        writer.writerows(timing_rows)
    return trial_rows, timing_rows


def run_experiment_c(count6_csv_path: str):
    rows = []
    rng = random.Random(202699)
    print("=== Experiment C: 6-Cylinder Simultaneous Multi-Object Clearance Test (2 Rounds x 6 = 12 picks) ===")
    with SimSession("pick_place_world.sdf", domain_id=57, gz_partition="arm_v2_c6_opt2", speed_profile="fast", log_name="bench_c6_opt2.log"):
        rclpy.init()
        node = PickAndPlaceNode(cli_mode="standard", cli_speed="fast", cli_count=6, grid_world=False)
        try:
            node.wait_ready()
            layouts = [
                ("2row_canonical", list(node.BUILTIN_TARGETS_6)),
                ("random_6cyl", sample_random_targets(rng=rng, count=6)),
            ]
            pick_idx = 0
            for r_idx, (layout_name, targets) in enumerate(layouts, start=1):
                print(f"  6-Cyl Round {r_idx}/2 ({layout_name}): {[(t['name'], t['x'], t['y']) for t in targets]}", flush=True)
                res_list, rw, rs = node.run_targets(targets, teleport_first=True)
                passed = sum(1 for item in res_list if item["status"] == "SUCCESS")
                print(f"  6-Cyl Round {r_idx} Result: {passed}/{len(res_list)} sorted (wall={rw:.2f}s, sim={rs:.2f}s)", flush=True)
                for item in res_list:
                    pick_idx += 1
                    gzp = item["gz_pose"] or (float("nan"), float("nan"), float("nan"))
                    bx, by = item["bin"]
                    sx, sy = item["target_slot"]
                    rows.append({
                        "pick_id": pick_idx,
                        "round": r_idx,
                        "layout": layout_name,
                        "color": item["color"],
                        "name": item["name"],
                        "target_x_m": f"{item['x']:.4f}",
                        "target_y_m": f"{item['y']:.4f}",
                        "bin_x_m": f"{bx:.4f}",
                        "bin_y_m": f"{by:.4f}",
                        "slot_x_m": f"{sx:.4f}",
                        "slot_y_m": f"{sy:.4f}",
                        "landed_x_m": f"{gzp[0]:.4f}" if not math.isnan(gzp[0]) else "",
                        "landed_y_m": f"{gzp[1]:.4f}" if not math.isnan(gzp[1]) else "",
                        "landed_z_m": f"{gzp[2]:.4f}" if not math.isnan(gzp[2]) else "",
                        "err_mm": f"{item['err_mm']:.2f}" if item['err_mm'] is not None else "",
                        "status": item["status"],
                        "in_bin": str(item["in_bin"]),
                        "cycle_wall_s": f"{item['cycle_wall_s']:.2f}",
                        "cycle_sim_s": f"{item['cycle_sim_s']:.2f}",
                        "round_wall_s": f"{rw:.2f}",
                    })
        finally:
            node.destroy_node()
            rclpy.shutdown()

    with open(count6_csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return rows


def load_csv(path: str):
    with open(path, "r") as f:
        return list(csv.DictReader(f))


def generate_plots_and_summary(grid_rows, trial_rows, timing_rows, c6_rows):
    os.makedirs(REPORT_DIR, exist_ok=True)
    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 12,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.3,
    })

    # ------------------------------------------------------------------
    # Plot 1: Option 2 Expanded Workspace Reachability & Evolution Heatmap
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9.8, 7.8), dpi=300)

    # Full 0.62 x 0.60 m Flat Workcell Baseplate
    board = patches.Rectangle(
        (-0.180, -0.300), 0.620, 0.600,
        linewidth=1.8, linestyle="-", edgecolor="#455a64", facecolor="#eceff1", alpha=0.45,
        label="Workcell Baseplate (0.62 x 0.60 m, z=10 mm)", zorder=1
    )
    ax.add_patch(board)

    # Compact left-wing bins (7.6 x 7.6 cm)
    bin_specs = [
        ("Red Bin", 0.036, 0.228, "#d62728"),
        ("Green Bin", -0.008, 0.145, "#2ca02c"),
        ("Blue Bin", -0.056, 0.228, "#1f77b4"),
    ]
    for label, bx, by, col in bin_specs:
        rect = patches.Rectangle(
            (bx - 0.038, by - 0.038), 0.076, 0.076,
            linewidth=1.6, edgecolor=col, facecolor=col, alpha=0.20, zorder=2
        )
        ax.add_patch(rect)
        ax.text(bx, by, label, ha="center", va="center", fontsize=7.8, color=col, fontweight="bold")

    # Stage 3 (Option 2): Active Pickup Sector (r=125..260 mm, theta=[-50, +50] deg)
    th_grid = np.linspace(math.radians(TH_MIN_DEG), math.radians(TH_MAX_DEG), 120)
    poly_pts = [(R_MAX * math.cos(t), R_MAX * math.sin(t)) for t in th_grid] + [
        (R_MIN * math.cos(t), R_MIN * math.sin(t)) for t in reversed(th_grid)
    ]
    ax.add_patch(patches.Polygon(
        poly_pts, closed=True, facecolor="#26a69a", edgecolor="#00695c", alpha=0.20, linewidth=1.8,
        label=f"Option 2 Active Zone (453.6 cm^2, [{int(TH_MIN_DEG)}, +{int(TH_MAX_DEG)}] deg)", zorder=2
    ))

    # Stage 2 (Option 1): Flat Vertical (125..200 mm, [-24, +36] deg)
    th_opt1 = np.linspace(math.radians(-24.0), math.radians(36.0), 60)
    opt1_pts = [(0.200 * math.cos(t), 0.200 * math.sin(t)) for t in th_opt1] + [
        (0.125 * math.cos(t), 0.125 * math.sin(t)) for t in reversed(th_opt1)
    ]
    ax.add_patch(patches.Polygon(
        opt1_pts, closed=True, facecolor="none", edgecolor="#1f77b4", linestyle="--", linewidth=1.4,
        label="Option 1 Vertical Band (127.6 cm^2, [-24, +36] deg)", zorder=3
    ))

    # Stage 1: Old Pedestal Band (165..183 mm, +-27 deg)
    th_old = np.linspace(math.radians(-27.0), math.radians(27.0), 40)
    old_pts = [(0.183 * math.cos(t), 0.183 * math.sin(t)) for t in th_old] + [
        (0.165 * math.cos(t), 0.165 * math.sin(t)) for t in reversed(th_old)
    ]
    ax.add_patch(patches.Polygon(
        old_pts, closed=True, facecolor="none", edgecolor="#795548", linestyle=":", linewidth=1.5,
        label="Pedestal Baseline (29.5 cm^2, +/-27 deg)", zorder=3
    ))

    # Robot base
    base_circ = patches.Circle((0.0, 0.0), 0.0606, edgecolor="#222222", facecolor="#78909c", alpha=0.75, zorder=4)
    ax.add_patch(base_circ)
    ax.text(0.0, 0.0, "Robot Base\n(0, 0)", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#111111", zorder=5)

    style_map = {
        "SUCCESS": ("o", "#2ca02c", 135, "Grid SUCCESS"),
        "PLAN_FAIL": ("^", "#ff7f0e", 140, "Grid PLAN_FAIL"),
        "GRIP_OR_EXEC_FAIL": ("s", "#9467bd", 135, "Grid GRIP_FAIL"),
        "OUT_OF_REACH": ("X", "#d62728", 135, "Grid OUT_OF_REACH"),
    }
    counts = {k: 0 for k in style_map}
    plotted_labels = set()
    for r in grid_rows:
        st = r["status"]
        counts[st] = counts.get(st, 0) + 1
        marker, col, sz, lbl = style_map.get(st, ("o", "gray", 130, st))
        use_lbl = f"{lbl} ({sum(1 for g in grid_rows if g['status'] == st)}/25)" if lbl not in plotted_labels else None
        plotted_labels.add(lbl)
        ax.scatter(
            float(r["x_m"]), float(r["y_m"]),
            marker=marker, s=sz, c=col, edgecolors="black", linewidths=0.8,
            label=use_lbl, zorder=5
        )

    exp_b_succ = [r for r in trial_rows if r["status"] == "SUCCESS"]
    if exp_b_succ:
        ax.scatter(
            [float(r["target_x_m"]) for r in exp_b_succ],
            [float(r["target_y_m"]) for r in exp_b_succ],
            marker="D", s=60, c="#17becf", edgecolors="black", linewidths=0.75,
            label=f"Exp B Random ({len(exp_b_succ)}/{len(trial_rows)} SUCCESS)", zorder=6
        )

    c6_succ = [r for r in c6_rows if r["status"] == "SUCCESS"]
    if c6_succ:
        ax.scatter(
            [float(r["target_x_m"]) for r in c6_succ],
            [float(r["target_y_m"]) for r in c6_succ],
            marker="*", s=110, c="#ffeb3b", edgecolors="black", linewidths=0.7,
            label=f"Exp C 6-Cyl ({len(c6_succ)}/{len(c6_rows)} SUCCESS)", zorder=7
        )

    ik_reach = sum(1 for r in grid_rows if r["ik_reachable"] == "True")
    total_reach_succ = counts["SUCCESS"] + len(exp_b_succ) + len(c6_succ)
    total_reach_n = ik_reach + len(trial_rows) + len(c6_rows)

    ax.set_xlim(-0.20, 0.45)
    ax.set_ylim(-0.31, 0.31)
    ax.set_aspect("equal")
    ax.set_xlabel("World X [m] (Forward)")
    ax.set_ylabel("World Y [m] (Left + / Right -)")
    grid_ik_pct = 100.0 * counts["SUCCESS"] / ik_reach if ik_reach else 0.0
    tot_pct = 100.0 * total_reach_succ / total_reach_n if total_reach_n else 0.0
    ax.set_title(
        f"Option 2 Expanded Reachability: {counts['SUCCESS']}/{ik_reach} ({grid_ik_pct:.0f}%) IK-Reachable Grid + "
        f"{len(exp_b_succ)}/{len(trial_rows)} Random + {len(c6_succ)}/{len(c6_rows)} 6-Cyl\n"
        f"{total_reach_succ}/{total_reach_n} ({tot_pct:.1f}%) Total Reachable Picks | 453.6 cm^2 (15.38x Pedestal, 3.55x Option 1)",
        fontsize=9.6
    )
    ax.legend(loc="lower right", fontsize=7.2, framealpha=0.94, ncol=1)
    fig.tight_layout()
    p1_path = os.path.join(REPORT_DIR, "workspace_reachability_heatmap.png")
    fig.savefig(p1_path, dpi=300)
    plt.close(fig)

    # ------------------------------------------------------------------
    # Plot 2: Stage Timing Breakdown
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(8.6, 5.2), dpi=300)
    plan_means, exec_means, tot_stds = [], [], []
    for st in STAGES:
        sub = [r for r in timing_rows if r["stage"] == st]
        ps = [float(r["plan_s"]) for r in sub] if sub else [0.0]
        es = [float(r["exec_wall_s"]) for r in sub] if sub else [0.0]
        ts = [p + e for p, e in zip(ps, es)]
        plan_means.append(statistics.mean(ps))
        exec_means.append(statistics.mean(es))
        tot_stds.append(statistics.pstdev(ts) if len(ts) > 1 else 0.0)

    x_idx = np.arange(len(STAGES))
    w = 0.56
    ax.bar(x_idx, plan_means, width=w, label="Planning + IK Time (s)", color="#4c78a8", edgecolor="black", linewidth=0.6)
    ax.bar(
        x_idx, exec_means, width=w, bottom=plan_means,
        yerr=tot_stds, capsize=4, error_kw={"elinewidth": 1.1},
        label="Trajectory / Gripper Execution (s)", color="#72b7b2", edgecolor="black", linewidth=0.6
    )

    for i, (pm, em) in enumerate(zip(plan_means, exec_means)):
        ax.text(i, pm + em + tot_stds[i] + 0.08, f"{pm + em:.2f}s", ha="center", va="bottom", fontsize=8.5, fontweight="bold")

    mean_cycle = statistics.mean(float(r["cycle_wall_s"]) for r in trial_rows)
    ax.set_xticks(x_idx)
    ax.set_xticklabels(["Pre-Grasp\n(OMPL)", "Approach\n(Pilz LIN)", "Grasp\n(Gripper)", "Lift\n(Pilz LIN)", "Transit\n(OMPL)", "Place\n(Pilz LIN)"])
    ax.set_ylabel("Wall-Clock Time per Pick [s]")
    ax.set_ylim(0, max(pm + em + sd for pm, em, sd in zip(plan_means, exec_means, tot_stds)) * 1.24)
    ax.set_title(
        f"Option 2 Stage Timing Breakdown (N={len(trial_rows)} Random Picks, Fast Profile)\n"
        f"Mean: {mean_cycle:.2f}s/pick across 453.6 cm^2 Progressive-Pitch Workspace",
        fontsize=10.5
    )
    ax.legend(loc="upper right", framealpha=0.92)
    fig.tight_layout()
    p2_path = os.path.join(REPORT_DIR, "stage_timing_breakdown.png")
    fig.savefig(p2_path, dpi=300)
    plt.close(fig)

    # ------------------------------------------------------------------
    # Plot 3: Compact Bin Placement Accuracy (Exp B + Exp C)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 3, figsize=(11.2, 4.1), dpi=300, sharey=True)
    colors_cfg = [("red", "#d62728"), ("green", "#2ca02c"), ("blue", "#1f77b4")]
    exp_b_errs = [float(r["err_mm"]) for r in trial_rows if r["err_mm"]]
    c6_errs = [float(r["err_mm"]) for r in c6_rows if r["err_mm"]]

    for ax_i, (col_name, hex_col) in zip(axes, colors_cfg):
        sub_b = [r for r in trial_rows if r["color"] == col_name and r["landed_x_m"]]
        sub_c = [r for r in c6_rows if r["color"] == col_name and r["landed_x_m"]]
        outer = patches.Rectangle((-38, -38), 76, 76, linewidth=1.5, edgecolor=hex_col, facecolor=hex_col, alpha=0.10)
        inner = patches.Rectangle((-32, -32), 64, 64, linewidth=1.2, linestyle="--", edgecolor=hex_col, facecolor="none", label="Inner Wall (+/-32 mm)")
        ax_i.add_patch(outer)
        ax_i.add_patch(inner)
        ax_i.axhline(0, color="gray", linewidth=0.7, linestyle=":")
        ax_i.axvline(0, color="gray", linewidth=0.7, linestyle=":")
        ax_i.scatter([0], [0], marker="+", s=110, c="black", linewidths=1.4, label="Bin Center")

        dxs_b = [(float(r["landed_x_m"]) - float(r["bin_x_m"])) * 1000.0 for r in sub_b]
        dys_b = [(float(r["landed_y_m"]) - float(r["bin_y_m"])) * 1000.0 for r in sub_b]
        ax_i.scatter(dxs_b, dys_b, s=75, c=hex_col, edgecolors="black", linewidths=0.8, zorder=5, label=f"3-Cyl Exp B (n={len(sub_b)})")

        if sub_c:
            dxs_c = [(float(r["landed_x_m"]) - float(r["bin_x_m"])) * 1000.0 for r in sub_c]
            dys_c = [(float(r["landed_y_m"]) - float(r["bin_y_m"])) * 1000.0 for r in sub_c]
            ax_i.scatter(dxs_c, dys_c, marker="^", s=70, c="#ffeb3b", edgecolors="black", linewidths=0.8, zorder=6, label=f"6-Cyl Slots (n={len(sub_c)})")

        errs_b = [float(r["err_mm"]) for r in sub_b]
        if errs_b:
            ax_i.set_title(f"{col_name.capitalize()} Bin (76x76 mm)\nExp B Err: {statistics.mean(errs_b):.1f} +/- {statistics.pstdev(errs_b):.1f} mm")
        ax_i.set_xlim(-44, 44)
        ax_i.set_ylim(-44, 44)
        ax_i.set_aspect("equal")
        ax_i.set_xlabel("Delta X from Bin Center [mm]")
        if col_name == "red":
            ax_i.set_ylabel("Delta Y from Bin Center [mm]")
        ax_i.legend(loc="lower right", fontsize=6.8, framealpha=0.92)

    fig.suptitle(
        f"Compact Left-Wing Bin Accuracy (Exp B: {statistics.mean(exp_b_errs):.2f} +/- {statistics.pstdev(exp_b_errs):.2f} mm, Max: {max(exp_b_errs):.2f} mm)",
        fontsize=11.5, fontweight="bold", y=1.02
    )
    fig.tight_layout()
    p3_path = os.path.join(REPORT_DIR, "placement_accuracy_plot.png")
    fig.savefig(p3_path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    # ------------------------------------------------------------------
    # 3-Stage Workspace Evolution & Markdown Summary
    # ------------------------------------------------------------------
    ped_area_cm2 = (54.0 / 360.0) * math.pi * (18.3 ** 2 - 16.5 ** 2)
    opt1_area_cm2 = (60.0 / 360.0) * math.pi * (20.0 ** 2 - 12.5 ** 2)
    opt2_area_cm2 = ((TH_MAX_DEG - TH_MIN_DEG) / 360.0) * math.pi * ((R_MAX * 100.0) ** 2 - (R_MIN * 100.0) ** 2)

    succ_trials = sum(1 for r in trial_rows if r["status"] == "SUCCESS")
    grid_succ = counts["SUCCESS"]
    c6_succ_n = len(c6_succ)
    round_walls = []
    seen_rnd = set()
    for r in trial_rows:
        if r["round"] not in seen_rnd:
            seen_rnd.add(r["round"])
            round_walls.append(float(r["round_wall_s"]))

    c6_rounds = {}
    for r in c6_rows:
        key = (r["round"], r["layout"])
        c6_rounds.setdefault(key, []).append(r)

    md = [
        "# Phase 1 Quantitative Benchmark Summary (Option 2 Expanded Workspace + Progressive Pitch)",
        "",
        "## 1. 3-Stage Workspace Evolution",
        "| Stage | Workcell Layout | Radial Span (`r`) | Angular Sweep (`θ`) | Pitch Compensation | Usable Pickup Area | Gain vs Pedestal | Gain vs Opt 1 |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
        f"| **1. Original 6 cm Pedestal** | `6 cm` table (`0.09 × 0.18 m`), `base_link` at `z=50 mm` | `165–183 mm` (`18 mm`) | `±27°` (`54°`) | Fixed `0°` | `{ped_area_cm2:.1f} cm²` | `1.00×` | `0.23×` |",
        f"| **2. Option 1 Flat Mat Vertical** | `0.55 × 0.48 m` sheet (`3` wings `90×90 mm` bins) | `125–200 mm` (`75 mm`) | `[-24°, +36°]` (`60°`) | `+10°` at `125 mm` → `0°` at `≥190 mm` | `{opt1_area_cm2:.1f} cm²` | `{opt1_area_cm2 / ped_area_cm2:.2f}×` | `1.00×` |",
        f"| **3. Option 2 Flat Mat Expanded + Progressive Pitch** | `0.62 × 0.60 m` sheet, **compact `76×76 mm` left-wing cluster** | `{int(R_MIN*1000)}–{int(R_MAX*1000)} mm` (`{int((R_MAX-R_MIN)*1000)} mm`) | `[{int(TH_MIN_DEG)}°, +{int(TH_MAX_DEG)}°]` (`{int(TH_MAX_DEG-TH_MIN_DEG)}°`) | `+10°` (`≤125`) → `0°` (`185`) → `-10°` (`260 mm`) + axis `LIN` | **`{opt2_area_cm2:.1f} cm²`** | **`{opt2_area_cm2 / ped_area_cm2:.2f}×`** | **`{opt2_area_cm2 / opt1_area_cm2:.2f}×`** |",
        "",
        "- **Compact Left-Wing Bin Cluster (`76 × 76 × 55 mm`, `64 × 64 mm` cavity)**: `bin_red=(0.036, 0.228)`, `bin_green=(-0.008, 0.145)`, `bin_blue=(-0.056, 0.228)`. Clustering all 3 bins on the left wing (`+80°..+102°`) eliminates right-wing collisions and opens `-50°..+50°` (`100°` contiguous arc).",
        "- **Multi-Object Clearance Rule**: Targets sorted by **ascending radius `r`** so front-row cylinders clear before rear tilted picks (`r > 185 mm`); `--count 6` uses dual diagonal drop slots (`±15 mm`) inside each `64 × 64 mm` cavity.",
        "",
        "## 2. Speed Profile & Gazebo Step-Size A/B (Standard 3-Cylinder Sort)",
        "| Profile | Layout | Gazebo `max_step_size` | Success | Wall Time (s) | Sim Time (s) | Effective RTF | Speedup vs Safe |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
        f"| `safe` (baseline) | Pedestal | `0.001 s` | 3/3 | {SPEED_AB_BASELINE['safe_001']['wall_s']:.2f} | {SPEED_AB_BASELINE['safe_001']['sim_s']:.2f} | {SPEED_AB_BASELINE['safe_001']['rtf']:.3f} | 1.00× |",
        f"| `fast` | Pedestal | `0.002 s` | 3/3 | {SPEED_AB_BASELINE['fast_002_pedestal']['wall_s']:.2f} | {SPEED_AB_BASELINE['fast_002_pedestal']['sim_s']:.2f} | {SPEED_AB_BASELINE['fast_002_pedestal']['rtf']:.3f} | {SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_002_pedestal']['wall_s']:.2f}× |",
        f"| `fast` | Option 1 Flat | `0.002 s` | 3/3 | {SPEED_AB_BASELINE['fast_002_opt1']['wall_s']:.2f} | {SPEED_AB_BASELINE['fast_002_opt1']['sim_s']:.2f} | {SPEED_AB_BASELINE['fast_002_opt1']['rtf']:.3f} | {SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_002_opt1']['wall_s']:.2f}× |",
        f"| **`fast` (Option 2 active)** | **Option 2 Flat** | `0.002 s` | **3/3** | **{SPEED_AB_BASELINE['fast_002_opt2']['wall_s']:.2f}** | **{SPEED_AB_BASELINE['fast_002_opt2']['sim_s']:.2f}** | **{SPEED_AB_BASELINE['fast_002_opt2']['rtf']:.3f}** | **{SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_002_opt2']['wall_s']:.2f}×** |",
        "",
        "## 3. Experiment A: Expanded Workspace Boundary Grid (25 Points, `x ∈ [0.095..0.255]`, `y ∈ [-0.160..+0.160]`)",
        f"- **IK-Reachable Grid Reliability**: `{grid_succ}/{ik_reach}` (`{100.0 * grid_succ / ik_reach if ik_reach else 0:.1f}%`) of IK-reachable points succeeded; `{counts['OUT_OF_REACH']}/25` outside 5-DOF reach envelope, `{counts['PLAN_FAIL'] + counts['GRIP_OR_EXEC_FAIL']}` plan/grip failures.",
        f"- **Classification Counts**: `SUCCESS={counts['SUCCESS']}`, `PLAN_FAIL={counts['PLAN_FAIL']}`, `GRIP_OR_EXEC_FAIL={counts['GRIP_OR_EXEC_FAIL']}`, `OUT_OF_REACH={counts['OUT_OF_REACH']}`.",
        "",
        "## 4. Experiment B: Expanded Flat Workcell Stress Test (5 Randomized Rounds × 3 Cylinders = 15 Picks)",
        f"- **Overall Physical Sorting Rate**: **`{succ_trials}/{len(trial_rows)}`** (`{100.0 * succ_trials / len(trial_rows):.1f}%`)",
        f"- **Cycle Time**: Mean `{mean_cycle:.2f}s/pick` (Round mean: `{statistics.mean(round_walls):.2f}s` for 3 cylinders)",
        f"- **Bin Center Placement Error**: Mean **`{statistics.mean(exp_b_errs):.2f} ± {statistics.pstdev(exp_b_errs):.2f} mm`** (Min `{min(exp_b_errs):.2f} mm`, Max `{max(exp_b_errs):.2f} mm`; bin cavity radius `32.0 mm`)",
        "",
        "## 5. Experiment C: 6-Cylinder Simultaneous Multi-Object Clearance Test (`--count 6`)",
        f"- **Overall 6-Cylinder Sorting Rate**: **`{c6_succ_n}/{len(c6_rows)}`** (`{100.0 * c6_succ_n / len(c6_rows):.1f}%` across 2 full 6-cylinder rounds)",
        f"- **Slot Placement Error**: Mean `{statistics.mean(c6_errs):.2f} ± {statistics.pstdev(c6_errs):.2f} mm` (Max `{max(c6_errs):.2f} mm`)",
    ]
    for (r_idx, l_name), r_list in sorted(c6_rounds.items()):
        r_ok = sum(1 for r in r_list if r["status"] == "SUCCESS")
        r_w = float(r_list[0]["round_wall_s"])
        md.append(f"  - Round {r_idx} (`{l_name}`): **`{r_ok}/{len(r_list)}`** sorted in `{r_w:.2f}s` (`{r_w / len(r_list):.2f}s/pick`)")

    md.extend([
        "",
        "### Combined Reachable Reliability (Exp A IK-Reachable + Exp B + Exp C)",
        f"- **`{total_reach_succ}/{total_reach_n}` (`{tot_pct:.1f}%`)** total reachable picks across the expanded `453.6 cm²` workspace.",
        "",
        "### Per-Stage Timing Breakdown (Experiment B)",
        "| Stage | Mean Plan + IK (s) | Mean Execution (s) | Mean Total (s) |",
        "| :--- | :---: | :---: | :---: |",
    ])
    for st, pm, em in zip(STAGES, plan_means, exec_means):
        md.append(f"| `{st}` | {pm:.3f} | {em:.3f} | {pm + em:.3f} |")

    md_path = os.path.join(REPORT_DIR, "phase1_metrics_summary.md")
    with open(md_path, "w") as f:
        f.write("\n".join(md) + "\n")

    print(f"Generated Option 2 figures and report in {REPORT_DIR}:")
    for p in (p1_path, p2_path, p3_path, md_path):
        print(f"  - {p}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plots-only", action="store_true")
    parser.add_argument("--exp-b-only", action="store_true")
    parser.add_argument("--exp-bc-only", action="store_true")
    parser.add_argument("--rounds", type=int, default=5)
    args = parser.parse_args()

    os.makedirs(REPORT_DIR, exist_ok=True)
    grid_csv = os.path.join(REPORT_DIR, "grid_reachability.csv")
    trials_csv = os.path.join(REPORT_DIR, "random_stress_trials.csv")
    timings_csv = os.path.join(REPORT_DIR, "stage_timings.csv")
    c6_csv = os.path.join(REPORT_DIR, "count6_clearance_trials.csv")

    if args.plots_only:
        grid_rows = load_csv(grid_csv)
        trial_rows = load_csv(trials_csv)
        timing_rows = load_csv(timings_csv)
        c6_rows = load_csv(c6_csv)
    elif args.exp_b_only:
        grid_rows = load_csv(grid_csv)
        trial_rows, timing_rows = run_experiment_b(trials_csv, timings_csv, num_rounds=args.rounds)
        c6_rows = load_csv(c6_csv)
    elif args.exp_bc_only:
        grid_rows = load_csv(grid_csv)
        trial_rows, timing_rows = run_experiment_b(trials_csv, timings_csv, num_rounds=args.rounds)
        c6_rows = run_experiment_c(c6_csv)
    else:
        grid_rows = run_experiment_a(grid_csv)
        trial_rows, timing_rows = run_experiment_b(trials_csv, timings_csv, num_rounds=args.rounds)
        c6_rows = run_experiment_c(c6_csv)

    generate_plots_and_summary(grid_rows, trial_rows, timing_rows, c6_rows)


if __name__ == "__main__":
    main()
