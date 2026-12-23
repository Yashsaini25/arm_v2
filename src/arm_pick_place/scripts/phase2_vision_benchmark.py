#!/usr/bin/env python3
"""Phase 2 Milestone 5 Benchmark: Overhead ArUco + Parallax-Corrected Vision Localization & Sorting."""
import argparse
import csv
import math
import os
import random
import signal
import statistics
import subprocess
import sys
import time

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.expanduser("~/arm_v2_ws/install/arm_pick_place/lib/arm_pick_place"))
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from pick_and_place_node import (
    CYL_Z_CENTER,
    PickAndPlaceNode,
    sample_random_targets,
)


REPORT_DIR = os.path.expanduser("~/arm_v2_ws/reports/phase2_vision")
LOG_DIR = os.path.expanduser("~/arm_v2_ws/log")


class VisionSimSession:
    def __init__(self, domain_id=69, gz_partition="arm_v2_p2_vision_bench"):
        self.domain_id = domain_id
        self.gz_partition = gz_partition
        self.log_path = os.path.join(LOG_DIR, "phase2_vision_bench.log")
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
            "speed_profile:=fast",
            "enable_camera:=true",
            "launch_vision:=true",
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

    def _wait_ready(self, timeout_s=75.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Launch exited early ({self.proc.returncode}); see {self.log_path}")
            try:
                c_res = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
                a_res = subprocess.run(["ros2", "action", "list"], capture_output=True, text=True, timeout=8, env=os.environ.copy())
            except subprocess.TimeoutExpired:
                time.sleep(1.0)
                continue
            cout = c_res.stdout or ""
            aout = a_res.stdout or ""
            log_txt = open(self.log_path).read() if os.path.exists(self.log_path) else ""
            if (
                "arm_controller" in cout
                and "gripper_controller" in cout
                and "active" in cout
                and "/move_action" in aout
                and "LOCKED" in log_txt
            ):
                time.sleep(2.0)
                return
            time.sleep(1.0)
        raise TimeoutError(f"Timed out waiting for controllers + ArUco lock ({self.log_path})")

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
        time.sleep(1.5)


class BenchmarkVisionNode(PickAndPlaceNode):
    def __init__(self):
        super().__init__(cli_mode="standard", cli_speed="fast", cli_count=6, cli_perception="vision", grid_world=False)
        self.bridge = CvBridge()
        self.latest_raw = None
        self.latest_dbg = None
        cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/overhead_camera/image_raw", self._raw_cb, cam_qos)
        self.create_subscription(Image, "/overhead_camera/debug_image", self._dbg_cb, 10)

    def _raw_cb(self, msg: Image):
        self.latest_raw = msg

    def _dbg_cb(self, msg: Image):
        self.latest_dbg = msg

    def save_scan_snapshots(self):
        os.makedirs(REPORT_DIR, exist_ok=True)
        ok = self.move_to_scan_pose()
        if not ok:
            raise RuntimeError("Could not move arm to SCAN_JOINTS before saving snapshots!")
        self._sleep_sim(0.8)
        deadline = time.monotonic() + 8.0
        self.latest_raw = None
        self.latest_dbg = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_raw is not None and self.latest_dbg is not None:
                break
        if self.latest_raw is not None:
            cv2.imwrite(
                os.path.join(REPORT_DIR, "raw_camera_frame.png"),
                self.bridge.imgmsg_to_cv2(self.latest_raw, "bgr8"),
            )
        if self.latest_dbg is not None:
            cv2.imwrite(
                os.path.join(REPORT_DIR, "debug_overlay.png"),
                self.bridge.imgmsg_to_cv2(self.latest_dbg, "bgr8"),
            )
        print("Saved clean scan-pose raw_camera_frame.png and debug_overlay.png", flush=True)


def run_benchmark(csv_path: str, num_3cyl_rounds: int = 5):
    rows = []
    rng_3 = random.Random(20261222)
    rng_6 = random.Random(202699)

    print(f"=== Phase 2 Vision Benchmark: {num_3cyl_rounds}x3 + 1x6 simultaneous picks (--perception vision) ===", flush=True)
    with VisionSimSession():
        rclpy.init()
        node = BenchmarkVisionNode()
        try:
            node.wait_ready()
            # Capture crisp reference frames with arm tucked cleanly in SCAN_JOINTS
            node.save_scan_snapshots()

            pick_id = 0
            # 1) 5 randomized 3-cylinder rounds (15 picks)
            for rnd in range(1, num_3cyl_rounds + 1):
                targets = sample_random_targets(rng=rng_3, count=3)
                print(f"  3-Cyl Vision Round {rnd}/{num_3cyl_rounds}: {[(t['color'], t['x'], t['y']) for t in targets]}", flush=True)
                res_list, rw, rs = node.run_targets(targets, teleport_first=True, use_vision=True)
                passed = sum(1 for r in res_list if r["status"] == "SUCCESS")
                print(f"    -> {passed}/{len(res_list)} sorted (wall={rw:.2f}s, sim={rs:.2f}s)", flush=True)
                for item in res_list:
                    pick_id += 1
                    ev = item.get("vision_eval") or {}
                    gzp = item["gz_pose"] or (float("nan"), float("nan"), float("nan"))
                    bx, by = item["bin"]
                    rows.append({
                        "pick_id": pick_id,
                        "suite": "3cyl_random",
                        "round": rnd,
                        "color": item["color"],
                        "vision_id": item["name"],
                        "gt_name": ev.get("gt_name", ""),
                        "gt_x_m": f"{ev['gt_x']:.5f}" if "gt_x" in ev else "",
                        "gt_y_m": f"{ev['gt_y']:.5f}" if "gt_y" in ev else "",
                        "raw_hom_x_m": f"{item['raw_homography_x']:.5f}" if item.get("raw_homography_x") is not None else "",
                        "raw_hom_y_m": f"{item['raw_homography_y']:.5f}" if item.get("raw_homography_y") is not None else "",
                        "vis_corr_x_m": f"{item['x']:.5f}",
                        "vis_corr_y_m": f"{item['y']:.5f}",
                        "r_m": f"{math.hypot(item['x'], item['y']):.4f}",
                        "raw_err_mm": f"{ev['raw_err_mm']:.2f}" if "raw_err_mm" in ev else "",
                        "parallax_err_mm": f"{ev['parallax_err_mm']:.2f}" if "parallax_err_mm" in ev else "",
                        "bin_x_m": f"{bx:.4f}",
                        "bin_y_m": f"{by:.4f}",
                        "landed_x_m": f"{gzp[0]:.4f}" if not math.isnan(gzp[0]) else "",
                        "landed_y_m": f"{gzp[1]:.4f}" if not math.isnan(gzp[1]) else "",
                        "landed_z_m": f"{gzp[2]:.4f}" if not math.isnan(gzp[2]) else "",
                        "bin_err_mm": f"{item['err_mm']:.2f}" if item["err_mm"] is not None else "",
                        "in_bin": str(item["in_bin"]),
                        "status": item["status"],
                        "cycle_wall_s": f"{item['cycle_wall_s']:.2f}",
                        "round_wall_s": f"{rw:.2f}",
                    })

            # 2) 1 randomized 6-cylinder simultaneous sort (6 picks)
            targets_6 = sample_random_targets(rng=rng_6, count=6)
            print(f"  6-Cyl Vision Round 1/1: {[(t['name'], t['x'], t['y']) for t in targets_6]}", flush=True)
            res_6, rw6, rs6 = node.run_targets(targets_6, teleport_first=True, use_vision=True)
            passed_6 = sum(1 for r in res_6 if r["status"] == "SUCCESS")
            print(f"    -> {passed_6}/{len(res_6)} sorted (wall={rw6:.2f}s, sim={rs6:.2f}s)", flush=True)
            for item in res_6:
                pick_id += 1
                ev = item.get("vision_eval") or {}
                gzp = item["gz_pose"] or (float("nan"), float("nan"), float("nan"))
                bx, by = item["bin"]
                rows.append({
                    "pick_id": pick_id,
                    "suite": "6cyl_random",
                    "round": 1,
                    "color": item["color"],
                    "vision_id": item["name"],
                    "gt_name": ev.get("gt_name", ""),
                    "gt_x_m": f"{ev['gt_x']:.5f}" if "gt_x" in ev else "",
                    "gt_y_m": f"{ev['gt_y']:.5f}" if "gt_y" in ev else "",
                    "raw_hom_x_m": f"{item['raw_homography_x']:.5f}" if item.get("raw_homography_x") is not None else "",
                    "raw_hom_y_m": f"{item['raw_homography_y']:.5f}" if item.get("raw_homography_y") is not None else "",
                    "vis_corr_x_m": f"{item['x']:.5f}",
                    "vis_corr_y_m": f"{item['y']:.5f}",
                    "r_m": f"{math.hypot(item['x'], item['y']):.4f}",
                    "raw_err_mm": f"{ev['raw_err_mm']:.2f}" if "raw_err_mm" in ev else "",
                    "parallax_err_mm": f"{ev['parallax_err_mm']:.2f}" if "parallax_err_mm" in ev else "",
                    "bin_x_m": f"{bx:.4f}",
                    "bin_y_m": f"{by:.4f}",
                    "landed_x_m": f"{gzp[0]:.4f}" if not math.isnan(gzp[0]) else "",
                    "landed_y_m": f"{gzp[1]:.4f}" if not math.isnan(gzp[1]) else "",
                    "landed_z_m": f"{gzp[2]:.4f}" if not math.isnan(gzp[2]) else "",
                    "bin_err_mm": f"{item['err_mm']:.2f}" if item["err_mm"] is not None else "",
                    "in_bin": str(item["in_bin"]),
                    "status": item["status"],
                    "cycle_wall_s": f"{item['cycle_wall_s']:.2f}",
                    "round_wall_s": f"{rw6:.2f}",
                })

            # Grab camera log summary line for calibration record
            log_txt = open(os.path.join(LOG_DIR, "phase2_vision_bench.log")).read()
            for line in log_txt.splitlines():
                if "LOCKED" in line:
                    print("CALIB_LOG:", line, flush=True)
                    break
        finally:
            node.destroy_node()
            rclpy.shutdown()

    os.makedirs(REPORT_DIR, exist_ok=True)
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {csv_path} ({len(rows)} rows)", flush=True)
    return rows


def generate_report(csv_path: str):
    with open(csv_path, "r") as f:
        rows = list(csv.DictReader(f))

    raw_errs = [float(r["raw_err_mm"]) for r in rows if r["raw_err_mm"]]
    par_errs = [float(r["parallax_err_mm"]) for r in rows if r["parallax_err_mm"]]
    s3 = [r for r in rows if r["suite"] == "3cyl_random"]
    s6 = [r for r in rows if r["suite"] == "6cyl_random"]

    s3_ok = sum(1 for r in s3 if r["status"] == "SUCCESS")
    s6_ok = sum(1 for r in s6 if r["status"] == "SUCCESS")
    s3_bin = [float(r["bin_err_mm"]) for r in s3 if r["bin_err_mm"] and r["in_bin"] == "True"]
    s6_bin = [float(r["bin_err_mm"]) for r in s6 if r["bin_err_mm"] and r["in_bin"] == "True"]

    # Camera nadir offset vs error scatter
    cam_xy = (0.075, 0.180)
    cam_dists = [math.hypot(float(r["gt_x_m"]) - cam_xy[0], float(r["gt_y_m"]) - cam_xy[1]) * 1000.0 for r in rows if r["gt_x_m"]]
    raw_matched = [float(r["raw_err_mm"]) for r in rows if r["gt_x_m"] and r["raw_err_mm"]]
    par_matched = [float(r["parallax_err_mm"]) for r in rows if r["gt_x_m"] and r["parallax_err_mm"]]

    plt.rcParams.update({
        "font.size": 9.8,
        "axes.titlesize": 11.0,
        "axes.titleweight": "bold",
        "axes.grid": True,
        "grid.alpha": 0.28,
    })

    fig, axes = plt.subplots(1, 2, figsize=(11.2, 4.5), dpi=300)

    # Panel (a): Localization error vs radial distance from camera nadir
    ax0 = axes[0]
    ax0.scatter(cam_dists, raw_matched, s=62, c="#d95f02", edgecolors="black", linewidths=0.7, label="Raw Planar Homography (z=10 mm)")
    ax0.scatter(cam_dists, par_matched, s=62, c="#00897b", marker="D", edgecolors="black", linewidths=0.7, label="3D Ray-Plane Parallax-Corrected (z_eff=44 mm)")
    # Trend line for raw homography showing linear parallax growth
    if len(cam_dists) > 2:
        coeff = np.polyfit(cam_dists, raw_matched, 1)
        xs = np.linspace(min(cam_dists), max(cam_dists), 50)
        ax0.plot(xs, np.polyval(coeff, xs), "--", color="#d95f02", alpha=0.75, linewidth=1.4)
    ax0.set_xlabel("Distance from Camera Nadir [mm]")
    ax0.set_ylabel("2D Localization Error vs. Ground Truth [mm]")
    ax0.set_title("(a) Radial Perspective Parallax Growth")
    ax0.legend(loc="upper left", fontsize=8.0, framealpha=0.94)

    # Panel (b): Bar comparison (Mean +/- SD + Max)
    ax1 = axes[1]
    labels = ["Raw Planar\nHomography", "3D Ray-Plane\n(z_eff = 44 mm)"]
    means = [statistics.mean(raw_errs), statistics.mean(par_errs)]
    stds = [statistics.pstdev(raw_errs), statistics.pstdev(par_errs)]
    maxs = [max(raw_errs), max(par_errs)]
    bars = ax1.bar(labels, means, yerr=stds, capsize=5, width=0.50, color=["#d95f02", "#00897b"], edgecolor="black", linewidth=0.8)
    for b, m, sd, mx in zip(bars, means, stds, maxs):
        ax1.text(b.get_x() + b.get_width() / 2.0, m + sd + 0.6, f"{m:.2f} +/- {sd:.2f} mm\n(max {mx:.2f} mm)",
                 ha="center", va="bottom", fontweight="bold", fontsize=8.8)
    ax1.set_ylim(0, max(means[0] + stds[0], means[1] + stds[1]) + 5.0)
    ax1.set_ylabel("Mean Localization Error [mm]")
    red_factor = means[0] / means[1] if means[1] > 0 else 0.0
    ax1.set_title(f"(b) Overall Error Reduction ({red_factor:.1f}x Lower, N={len(rows)})")

    fig.suptitle(
        f"Overhead ArUco Vision Localization (N={len(rows)} Picks) | Vision-Guided Sort: {s3_ok}/{len(s3)} (3-Cyl) & {s6_ok}/{len(s6)} (6-Cyl)",
        fontsize=11.5, fontweight="bold", y=1.02,
    )
    fig.tight_layout()
    out_png = os.path.join(REPORT_DIR, "vision_error_comparison.png")
    fig.savefig(out_png, dpi=300, bbox_inches="tight")
    plt.close(fig)

    md = [
        "# Phase 2 Milestone 5: Overhead Vision Localization & Sorting Summary",
        "",
        "## 1. Camera & ArUco Calibration",
        "- **Workcell Format**: Exact **1:1 printable ISO A2** (`420 × 594 × 10 mm`, center `(+0.075, +0.027, 0.005)`, `z_top = 0.010 m`) with 4 `DICT_4X4_50` corner markers (`36 × 36 mm` + `6 mm` white quiet zone).",
        "- **Camera Mount**: Simulated top-down RGB camera (`1280 × 720`, `hfov = 1.12 rad`, `15 Hz`) at `(0.075, 0.180, 0.860)` looking straight down (`y_cam` offset clears `bin_blue`'s `55 mm` wall parallax off ArUco `ID 3`'s quiet zone without moving any bin or marker).",
        "- **Bridged Topics**: `/overhead_camera/image_raw` (`sensor_msgs/msg/Image`), `/overhead_camera/camera_info` (`sensor_msgs/msg/CameraInfo`).",
        "- **Parallax Plane**: `solvePnP` (`SQPNP` + `ITERATIVE` refinement) 3D ray-plane intersection at `z_eff = 0.044 m` (visible centroid of `60 mm` tall cylinders resting on `z = 0.010 m`).",
        "",
        "## 2. Localization Accuracy (`N = " + str(len(rows)) + "` Detected Cylinders vs. Gazebo Ground Truth)",
        "| Method | Mean Error (mm) | Std Dev (mm) | Min (mm) | Max (mm) | Error Reduction |",
        "| :--- | :---: | :---: | :---: | :---: | :---: |",
        f"| **Raw Planar Homography (`z = 0.010 m`)** | `{statistics.mean(raw_errs):.2f}` | `{statistics.pstdev(raw_errs):.2f}` | `{min(raw_errs):.2f}` | `{max(raw_errs):.2f}` | `1.00×` |",
        f"| **3D Ray-Plane Parallax-Corrected (`z_eff = 0.044 m`)** | **`{statistics.mean(par_errs):.2f}`** | **`{statistics.pstdev(par_errs):.2f}`** | **`{min(par_errs):.2f}`** | **`{max(par_errs):.2f}`** | **`{red_factor:.1f}×`** |",
        "",
        "## 3. End-to-End Vision-Guided Pick-and-Place (`--perception vision`, `fast` mode)",
        "| Suite | Physical Sorting (`in_bin`) | Mean Bin Placement Error (mm) | Max Error (mm) |",
        "| :--- | :---: | :---: | :---: |",
        f"| **5 Randomized Rounds × 3 Cylinders** | **`{s3_ok}/{len(s3)}` (`{100.0 * s3_ok / max(1, len(s3)):.1f}%`)** | `{statistics.mean(s3_bin):.2f} ± {statistics.pstdev(s3_bin):.2f}` | `{max(s3_bin):.2f}` |" if s3_bin else f"| **5 Randomized Rounds × 3 Cylinders** | `{s3_ok}/{len(s3)}` | — | — |",
        f"| **1 Randomized 6-Cylinder Simultaneous Sort** | **`{s6_ok}/{len(s6)}` (`{100.0 * s6_ok / max(1, len(s6)):.1f}%`)** | `{statistics.mean(s6_bin):.2f} ± {statistics.pstdev(s6_bin):.2f}` | `{max(s6_bin):.2f}` |" if s6_bin else f"| **1 Randomized 6-Cylinder Simultaneous Sort** | `{s6_ok}/{len(s6)}` | — | — |",
        f"| **Combined Vision-Guided Sorting** | **`{s3_ok + s6_ok}/{len(rows)}` (`{100.0 * (s3_ok + s6_ok) / max(1, len(rows)):.1f}%`)** | — | — |",
        "",
        "## 4. Artifacts",
        "- `reports/phase2_vision/workcell_mat_A2_1to1.pdf` — Exact 1:1 printable `420 × 594 mm` ISO A2 mat with 10 cm scale bar & 4 ArUco markers",
        "- `reports/phase2_vision/raw_camera_frame.png` — Unannotated `1280 × 720` overhead frame at `SCAN_JOINTS`",
        "- `reports/phase2_vision/debug_overlay.png` — ArUco IDs, green pickup zone outline, bounding boxes, and mm coordinates",
        "- `reports/phase2_vision/vision_benchmark.csv` — Raw per-pick ground-truth vs. raw homography vs. parallax-corrected logs",
        "- `reports/phase2_vision/vision_error_comparison.png` — 300 DPI parallax error growth & reduction plot",
    ]
    md_path = os.path.join(REPORT_DIR, "phase2_vision_summary.md")
    with open(md_path, "w") as f:
        f.write("\n".join(md) + "\n")
    print(f"Generated {out_png} and {md_path}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plot-only", action="store_true")
    parser.add_argument("--rounds", type=int, default=5)
    args = parser.parse_args()
    os.makedirs(REPORT_DIR, exist_ok=True)
    csv_path = os.path.join(REPORT_DIR, "vision_benchmark.csv")
    if not args.plot_only:
        run_benchmark(csv_path, num_3cyl_rounds=args.rounds)
    generate_report(csv_path)


if __name__ == "__main__":
    main()
