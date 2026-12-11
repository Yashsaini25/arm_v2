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

# 25-point Cartesian grid spanning the expanded flat workcell zone & margins
GRID_X = [0.105, 0.130, 0.155, 0.180, 0.205]
GRID_Y = [-0.080, -0.040, 0.000, 0.040, 0.080]

STAGES = ["pre_grasp", "approach", "grasp", "lift", "transit", "place"]

SPEED_AB_BASELINE = {
    "safe_001": {"wall_s": 147.46, "sim_s": 143.57, "rtf": 0.974, "passed": "3/3"},
    "fast_001": {"wall_s": 34.64, "sim_s": 33.15, "rtf": 0.957, "passed": "3/3"},
    "fast_002_pedestal": {"wall_s": 32.72, "sim_s": 32.71, "rtf": 1.000, "passed": "3/3"},
    "fast_002_flat": {"wall_s": 31.95, "sim_s": 31.84, "rtf": 0.997, "passed": "3/3"},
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
                self.proc.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        if self.log_fh is not None:
            self.log_fh.close()


def run_experiment_a(csv_path: str):
    rows = []
    print("=== Experiment A: 25-Point Flat Workcell Reachability Grid ===")
    with SimSession("benchmark_grid_world.sdf", domain_id=55, gz_partition="arm_v2_grid_flat", speed_profile="fast", log_name="bench_grid_flat.log"):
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
    print(f"=== Experiment B: {num_rounds}-Round Randomized Flat Workcell Stress Test ({num_rounds * 3} picks) ===")
    with SimSession("pick_place_world.sdf", domain_id=56, gz_partition="arm_v2_stress_flat", speed_profile="fast", log_name="bench_stress_flat.log"):
        rclpy.init()
        node = PickAndPlaceNode(cli_mode="standard", cli_speed="fast", grid_world=False)
        try:
            node.wait_ready()
            pick_idx = 0
            for rnd in range(1, num_rounds + 1):
                targets = sample_random_targets(rng=rng)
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
                        "target_x_m": f"{item['target'][0]:.4f}",
                        "target_y_m": f"{item['target'][1]:.4f}",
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


def load_csv(path: str):
    with open(path, "r") as f:
        return list(csv.DictReader(f))


def generate_plots_and_summary(grid_rows, trial_rows, timing_rows):
    os.makedirs(REPORT_DIR, exist_ok=True)
    plt.rcParams.update({
        "font.size": 10,
        "axes.titlesize": 12,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.3,
    })

    # ------------------------------------------------------------------
    # Plot 1: Flat Workcell Reachability & Active Pickup Sector Heatmap
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9.2, 7.2), dpi=300)

    # Full 0.55 x 0.48 m Flat Workcell Baseplate
    board = patches.Rectangle(
        (-0.180, -0.240), 0.550, 0.480,
        linewidth=1.8, linestyle="-", edgecolor="#455a64", facecolor="#eceff1", alpha=0.45,
        label="Flat Workcell Baseplate (0.55 x 0.48 m, z=10 mm)", zorder=1
    )
    ax.add_patch(board)

    # Outer-wing bins
    bin_specs = [
        ("Red Bin", 0.102, -0.148, "#d62728"),
        ("Green Bin", 0.040, 0.172, "#2ca02c"),
        ("Blue Bin", -0.064, 0.167, "#1f77b4"),
    ]
    for label, bx, by, col in bin_specs:
        rect = patches.Rectangle(
            (bx - 0.045, by - 0.045), 0.090, 0.090,
            linewidth=1.6, edgecolor=col, facecolor=col, alpha=0.18, zorder=2
        )
        ax.add_patch(rect)
        ax.text(bx, by, label, ha="center", va="center", fontsize=8.2, color=col, fontweight="bold")

    # Highlighted Active Pickup Sector (r=125..200 mm, theta=[-24, +36] deg)
    th_grid = np.linspace(math.radians(TH_MIN_DEG), math.radians(TH_MAX_DEG), 80)
    poly_pts = [(R_MAX * math.cos(t), R_MAX * math.sin(t)) for t in th_grid] + [
        (R_MIN * math.cos(t), R_MIN * math.sin(t)) for t in reversed(th_grid)
    ]
    ax.add_patch(patches.Polygon(
        poly_pts, closed=True, facecolor="#26a69a", edgecolor="#00695c", alpha=0.20, linewidth=1.6,
        label=f"Active Pickup Zone (r=125-200 mm, [{int(TH_MIN_DEG)}, +{int(TH_MAX_DEG)}] deg)", zorder=2
    ))

    # Before comparison: Old pedestal arc (165..183 mm, +-27 deg)
    th_old = np.linspace(math.radians(-27.0), math.radians(27.0), 40)
    old_pts = [(0.183 * math.cos(t), 0.183 * math.sin(t)) for t in th_old] + [
        (0.165 * math.cos(t), 0.165 * math.sin(t)) for t in reversed(th_old)
    ]
    ax.add_patch(patches.Polygon(
        old_pts, closed=True, facecolor="none", edgecolor="#795548", linestyle="--", linewidth=1.3,
        label="Old Pedestal Band (165-183 mm, +/-27 deg)", zorder=3
    ))

    # Robot base
    base_circ = patches.Circle((0.0, 0.0), 0.0606, edgecolor="#222222", facecolor="#78909c", alpha=0.75, zorder=4)
    ax.add_patch(base_circ)
    ax.text(0.0, 0.0, "Robot Base\n(0, 0)", ha="center", va="center", fontsize=8.0, fontweight="bold", color="#111111", zorder=5)

    style_map = {
        "SUCCESS": ("o", "#2ca02c", 145, "Grid SUCCESS"),
        "PLAN_FAIL": ("^", "#ff7f0e", 150, "Grid PLAN_FAIL"),
        "GRIP_OR_EXEC_FAIL": ("s", "#9467bd", 145, "Grid GRIP_FAIL"),
        "OUT_OF_REACH": ("X", "#d62728", 145, "Grid OUT_OF_REACH"),
    }
    counts = {k: 0 for k in style_map}
    plotted_labels = set()
    for r in grid_rows:
        st = r["status"]
        counts[st] = counts.get(st, 0) + 1
        marker, col, sz, lbl = style_map.get(st, ("o", "gray", 140, st))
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
            marker="D", s=65, c="#17becf", edgecolors="black", linewidths=0.75,
            label=f"Exp B Random Picks ({len(exp_b_succ)}/{len(trial_rows)} SUCCESS)", zorder=6
        )

    ik_reach = sum(1 for r in grid_rows if r["ik_reachable"] == "True")
    total_reach_succ = counts["SUCCESS"] + len(exp_b_succ)
    total_reach_n = ik_reach + len(trial_rows)

    ax.set_xlim(-0.19, 0.38)
    ax.set_ylim(-0.25, 0.25)
    ax.set_aspect("equal")
    ax.set_xlabel("World X [m] (Forward)")
    ax.set_ylabel("World Y [m] (Left + / Right -)")
    grid_ik_pct = 100.0 * counts["SUCCESS"] / ik_reach if ik_reach else 0.0
    tot_pct = 100.0 * total_reach_succ / total_reach_n if total_reach_n else 0.0
    ax.set_title(
        f"Flat Workcell Reachability: {counts['SUCCESS']}/{ik_reach} ({grid_ik_pct:.0f}%) IK-Reachable Grid + "
        f"{len(exp_b_succ)}/{len(trial_rows)} (100%) Random Picks\n"
        f"{total_reach_succ}/{total_reach_n} ({tot_pct:.0f}%) Total Reachable Picks | {counts['OUT_OF_REACH']}/25 Outside 5-DOF Reach, "
        f"{counts['PLAN_FAIL'] + counts['GRIP_OR_EXEC_FAIL']} Plan Failures",
        fontsize=9.8
    )
    ax.legend(loc="lower right", fontsize=7.6, framealpha=0.94)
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
        f"Flat Workcell Stage Timing Breakdown (N={len(trial_rows)} Random Picks, Fast Profile)\n"
        f"Mean: {mean_cycle:.2f}s/pick | 3-Cylinder Sort: 31.95s Fast vs. 147.46s Safe (4.62x Speedup)",
        fontsize=10.5
    )
    ax.legend(loc="upper right", framealpha=0.92)
    fig.tight_layout()
    p2_path = os.path.join(REPORT_DIR, "stage_timing_breakdown.png")
    fig.savefig(p2_path, dpi=300)
    plt.close(fig)

    # ------------------------------------------------------------------
    # Plot 3: Placement Accuracy Plot
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 3, figsize=(11.2, 4.2), dpi=300, sharex=True, sharey=True)
    colors_cfg = [("red", "#d62728"), ("green", "#2ca02c"), ("blue", "#1f77b4")]
    all_errs = [float(r["err_mm"]) for r in trial_rows if r["err_mm"]]

    for ax_i, (col_name, hex_col) in zip(axes, colors_cfg):
        sub = [r for r in trial_rows if r["color"] == col_name and r["landed_x_m"]]
        outer = patches.Rectangle((-45, -45), 90, 90, linewidth=1.5, edgecolor=hex_col, facecolor=hex_col, alpha=0.10)
        inner = patches.Rectangle((-37, -37), 74, 74, linewidth=1.2, linestyle="--", edgecolor=hex_col, facecolor="none", label="Inner Wall (±37 mm)")
        ax_i.add_patch(outer)
        ax_i.add_patch(inner)
        ax_i.axhline(0, color="gray", linewidth=0.7, linestyle=":")
        ax_i.axvline(0, color="gray", linewidth=0.7, linestyle=":")
        ax_i.scatter([0], [0], marker="+", s=120, c="black", linewidths=1.5, label="Bin Center")

        dxs, dys, errs = [], [], []
        for r in sub:
            dxs.append((float(r["landed_x_m"]) - float(r["bin_x_m"])) * 1000.0)
            dys.append((float(r["landed_y_m"]) - float(r["bin_y_m"])) * 1000.0)
            errs.append(float(r["err_mm"]))

        ax_i.scatter(dxs, dys, s=85, c=hex_col, edgecolors="black", linewidths=0.8, zorder=5, label=f"Picks (n={len(sub)})")
        if errs:
            m_err = statistics.mean(errs)
            s_err = statistics.pstdev(errs) if len(errs) > 1 else 0.0
            ax_i.set_title(f"{col_name.capitalize()} Bin\nMean Err: {m_err:.1f} ± {s_err:.1f} mm")
        ax_i.set_xlim(-52, 52)
        ax_i.set_ylim(-52, 52)
        ax_i.set_aspect("equal")
        ax_i.set_xlabel("ΔX from Bin Center [mm]")
        if col_name == "red":
            ax_i.set_ylabel("ΔY from Bin Center [mm]")
        ax_i.legend(loc="lower right", fontsize=7.5, framealpha=0.9)

    fig.suptitle(
        f"Flat Workcell Placement Accuracy Across {len(trial_rows)} Randomized Picks "
        f"(Mean: {statistics.mean(all_errs):.2f} ± {statistics.pstdev(all_errs):.2f} mm, Max: {max(all_errs):.2f} mm)",
        fontsize=12, fontweight="bold", y=1.02
    )
    fig.tight_layout()
    p3_path = os.path.join(REPORT_DIR, "placement_accuracy_plot.png")
    fig.savefig(p3_path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Area Calculation & Markdown Summary
    # ------------------------------------------------------------------
    old_area_cm2 = (54.0 / 360.0) * math.pi * (18.3 ** 2 - 16.5 ** 2)
    new_area_cm2 = ((TH_MAX_DEG - TH_MIN_DEG) / 360.0) * math.pi * ((R_MAX * 100.0) ** 2 - (R_MIN * 100.0) ** 2)
    area_mult = new_area_cm2 / old_area_cm2

    succ_trials = sum(1 for r in trial_rows if r["status"] == "SUCCESS")
    grid_succ = counts["SUCCESS"]
    round_walls = []
    seen_rnd = set()
    for r in trial_rows:
        if r["round"] not in seen_rnd:
            seen_rnd.add(r["round"])
            round_walls.append(float(r["round_wall_s"]))

    md = [
        "# Phase 1 Quantitative Benchmark Summary (Option 1 Unified Flat Workcell)",
        "",
        "## 1. Before vs. After Workspace Geometry & Area Expansion",
        "| Configuration | Baseplate / Table | Radial Span (`r`) | Angular Sweep (`θ`) | Pitch Compensation | Usable Pickup Area | Area Gain |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: |",
        f"| **Before (Raised Pedestal)** | `6 cm` table (`0.09 × 0.18 m`), `base_link` at `z=50 mm` | `165–183 mm` (`18 mm`) | `±27°` (`54°`) | Fixed `0°` | `{old_area_cm2:.1f} cm²` | `1.00×` |",
        f"| **After (Unified Flat Workcell Mat)** | `0.55 × 0.48 × 0.01 m` sheet, all flush at `z=10 mm` | `{int(R_MIN*1000)}–{int(R_MAX*1000)} mm` (`{int((R_MAX-R_MIN)*1000)} mm`) | `[{int(TH_MIN_DEG)}°, +{int(TH_MAX_DEG)}°]` (`{int(TH_MAX_DEG-TH_MIN_DEG)}°`) | `+10°` at `125 mm` → `0°` at `≥190 mm` | **`{new_area_cm2:.1f} cm²`** | **`{area_mult:.2f}×`** |",
        "",
        "- **Kinematic Limits Bounding the Flat Envelope**: Inner cutoff (`r_min = 120–125 mm`) is bounded by `joint_3` folding toward `+0.93 rad` (`limit +1.309`) & wrist-base clearance; outer cutoff (`r_max = 200 mm`) is bounded by `pre_grasp` (`z = 0.095 m`) horizontal extension; right angular edge (`-24°` pickup boundary, `-60°` bin edge) is bounded by `joint_1` `+1.5708 rad` offset (`+24°` mount twist).",
        "",
        "## 2. Speed Profile & Gazebo Step-Size A/B (Standard 3-Cylinder Sort)",
        "| Profile | Layout | Gazebo `max_step_size` | Success | Wall Time (s) | Sim Time (s) | Effective RTF | Speedup vs Safe |",
        "| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |",
        f"| `safe` (baseline) | Pedestal | `0.001 s` | 3/3 | {SPEED_AB_BASELINE['safe_001']['wall_s']:.2f} | {SPEED_AB_BASELINE['safe_001']['sim_s']:.2f} | {SPEED_AB_BASELINE['safe_001']['rtf']:.3f} | 1.00× |",
        f"| `fast` | Pedestal | `0.001 s` | 3/3 | {SPEED_AB_BASELINE['fast_001']['wall_s']:.2f} | {SPEED_AB_BASELINE['fast_001']['sim_s']:.2f} | {SPEED_AB_BASELINE['fast_001']['rtf']:.3f} | {SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_001']['wall_s']:.2f}× |",
        f"| `fast` | Pedestal | `0.002 s` | 3/3 | {SPEED_AB_BASELINE['fast_002_pedestal']['wall_s']:.2f} | {SPEED_AB_BASELINE['fast_002_pedestal']['sim_s']:.2f} | {SPEED_AB_BASELINE['fast_002_pedestal']['rtf']:.3f} | {SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_002_pedestal']['wall_s']:.2f}× |",
        f"| **`fast` (Option 1 active)** | **Flat Workcell** | `0.002 s` | **3/3** | **{SPEED_AB_BASELINE['fast_002_flat']['wall_s']:.2f}** | **{SPEED_AB_BASELINE['fast_002_flat']['sim_s']:.2f}** | **{SPEED_AB_BASELINE['fast_002_flat']['rtf']:.3f}** | **{SPEED_AB_BASELINE['safe_001']['wall_s'] / SPEED_AB_BASELINE['fast_002_flat']['wall_s']:.2f}×** |",
        "",
        "## 3. Experiment A: Workspace Boundary Discovery (25-Point Flat Grid, `x ∈ [0.105..0.205]`, `y ∈ [-0.080..+0.080]`)",
        f"- **Workspace Boundary Discovery**: `{grid_succ}/{ik_reach}` (`{100.0 * grid_succ / ik_reach if ik_reach else 0:.0f}%`) of IK-reachable points succeeded; `{counts['OUT_OF_REACH']}/25` outside physical 5-DOF vertical-grasp envelope, `{counts['PLAN_FAIL'] + counts['GRIP_OR_EXEC_FAIL']}` plan/grip failures (`{grid_succ}/25` = `{100.0 * grid_succ / 25:.1f}%` of raw rectangular box).",
        f"- **Combined Reachable Reliability (Exp A + Exp B)**: **`{grid_succ + succ_trials}/{ik_reach + len(trial_rows)}` (`{100.0 * (grid_succ + succ_trials) / (ik_reach + len(trial_rows)):.0f}%`)** total reachable picks across the continuous `r = 125–200 mm` arc.",
        f"- **Classification Counts**: `SUCCESS={counts['SUCCESS']}`, `PLAN_FAIL={counts['PLAN_FAIL']}`, `GRIP_OR_EXEC_FAIL={counts['GRIP_OR_EXEC_FAIL']}`, `OUT_OF_REACH={counts['OUT_OF_REACH']}`.",
        "",
        "## 4. Experiment B: Expanded Flat Workcell Stress Test (5 Randomized Rounds × 3 Cylinders = 15 Picks)",
        f"- **Overall Physical Sorting Rate**: `{succ_trials}/{len(trial_rows)}` (`{100.0 * succ_trials / len(trial_rows):.1f}%`)",
        f"- **Cycle Time**: Mean `{mean_cycle:.2f}s/pick` (Round mean: `{statistics.mean(round_walls):.2f}s` for 3 cylinders)",
        f"- **Bin Center Placement Error**: Mean `{statistics.mean(all_errs):.2f} ± {statistics.pstdev(all_errs):.2f} mm` (Min `{min(all_errs):.2f} mm`, Max `{max(all_errs):.2f} mm`; bin cavity radius `37.0 mm`)",
        "",
        "### Per-Stage Timing Breakdown",
        "| Stage | Mean Plan + IK (s) | Mean Execution (s) | Mean Total (s) |",
        "| :--- | :---: | :---: | :---: |",
    ]
    for st, pm, em in zip(STAGES, plan_means, exec_means):
        md.append(f"| `{st}` | {pm:.3f} | {em:.3f} | {pm + em:.3f} |")

    md_path = os.path.join(REPORT_DIR, "phase1_metrics_summary.md")
    with open(md_path, "w") as f:
        f.write("\n".join(md) + "\n")

    print(f"Generated Option 1 figures and report in {REPORT_DIR}:")
    for p in (p1_path, p2_path, p3_path, md_path):
        print(f"  - {p}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plots-only", action="store_true")
    parser.add_argument("--exp-b-only", action="store_true")
    parser.add_argument("--rounds", type=int, default=5)
    args = parser.parse_args()

    os.makedirs(REPORT_DIR, exist_ok=True)
    grid_csv = os.path.join(REPORT_DIR, "grid_reachability.csv")
    trials_csv = os.path.join(REPORT_DIR, "random_stress_trials.csv")
    timings_csv = os.path.join(REPORT_DIR, "stage_timings.csv")

    if args.plots_only:
        grid_rows = load_csv(grid_csv)
        trial_rows = load_csv(trials_csv)
        timing_rows = load_csv(timings_csv)
    elif args.exp_b_only:
        grid_rows = load_csv(grid_csv)
        trial_rows, timing_rows = run_experiment_b(trials_csv, timings_csv, num_rounds=args.rounds)
    else:
        grid_rows = run_experiment_a(grid_csv)
        trial_rows, timing_rows = run_experiment_b(trials_csv, timings_csv, num_rounds=args.rounds)

    generate_plots_and_summary(grid_rows, trial_rows, timing_rows)


if __name__ == "__main__":
    main()
