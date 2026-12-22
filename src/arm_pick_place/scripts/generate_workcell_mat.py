#!/usr/bin/env python3
"""Generate ISO A2 1:1 printable workcell mat PDF and matching Gazebo PBR PNG texture from workcell_aruco_layout.yaml."""
import math
import os
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np
import yaml


DEFAULT_LAYOUT = os.path.expanduser("~/arm_v2_ws/src/arm_vision/config/workcell_aruco_layout.yaml")
DEFAULT_PNG = os.path.expanduser("~/arm_v2_ws/src/arm_pick_place/materials/textures/workcell_mat.png")
DEFAULT_PDF = os.path.expanduser("~/arm_v2_ws/reports/phase2_vision/workcell_mat_A2_1to1.pdf")

BIN_STYLES = {
    "red": ("RED BIN", "#c62828", "#ffcdd2", (0.036, 0.271), "center", "bottom"),
    "green": ("GREEN BIN", "#2e7d32", "#c8e6c9", (-0.055, 0.145), "right", "center"),
    "blue": ("BLUE BIN", "#1565c0", "#bbdefb", (-0.056, 0.271), "center", "bottom"),
}


def make_aruco_image(dict_name: str, marker_id: int, size_px: int = 360) -> np.ndarray:
    dict_id = getattr(cv2.aruco, dict_name)
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px)
    return cv2.aruco.drawMarker(aruco_dict, marker_id, size_px)


def generate_mat(layout_path: str = DEFAULT_LAYOUT, out_png: str = DEFAULT_PNG, out_pdf: str = DEFAULT_PDF):
    with open(layout_path, "r") as f:
        cfg = yaml.safe_load(f)

    wc = cfg["workcell"]
    x_min, x_max = float(wc["x_min_m"]), float(wc["x_max_m"])
    y_min, y_max = float(wc["y_min_m"]), float(wc["y_max_m"])
    width_m = float(wc["width_x_m"])
    height_m = float(wc["height_y_m"])

    pz = cfg["pickup_zone"]
    r_min, r_max = float(pz["r_min_m"]), float(pz["r_max_m"])
    r_mid = float(pz["r_tilt_transition_m"])
    th_min_deg, th_max_deg = float(pz["theta_min_deg"]), float(pz["theta_max_deg"])

    aruco_cfg = cfg["aruco"]
    dict_name = aruco_cfg["dictionary"]
    m_size = float(aruco_cfg["marker_size_m"])
    q_zone = float(aruco_cfg["quiet_zone_m"])
    markers = aruco_cfg["markers"]

    # Exact physical ISO A2 dimensions in inches (1 inch = 0.0254 m): 16.535433 x 23.385827 in
    fig_w_in = width_m / 0.0254
    fig_h_in = height_m / 0.0254

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    os.makedirs(os.path.dirname(out_pdf), exist_ok=True)

    fig = plt.figure(figsize=(fig_w_in, fig_h_in), dpi=100, facecolor="#f5f7f9")
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor="#f5f7f9")
    ax.set_xlim(x_min, x_max)
    ax.set_ylim(y_min, y_max)
    ax.set_axis_off()

    # 2 cm minor and 10 cm major coordinate grid aligned to world origin (0, 0)
    gx_start = math.ceil(x_min / 0.02) * 0.02
    for gx in np.arange(gx_start, x_max + 1e-6, 0.02):
        gx_cm = int(round(gx * 100))
        is_major = (gx_cm % 10 == 0)
        ax.axvline(gx, color="#b8c4cf" if is_major else "#dfe5ec", linewidth=1.5 if is_major else 0.8, zorder=1)
    gy_start = math.ceil(y_min / 0.02) * 0.02
    for gy in np.arange(gy_start, y_max + 1e-6, 0.02):
        gy_cm = int(round(gy * 100))
        is_major = (gy_cm % 10 == 0)
        ax.axhline(gy, color="#b8c4cf" if is_major else "#dfe5ec", linewidth=1.5 if is_major else 0.8, zorder=1)

    # Outer ISO A2 border
    border = patches.Rectangle(
        (x_min + 0.0015, y_min + 0.0015), width_m - 0.003, height_m - 0.003,
        linewidth=3.0, edgecolor="#37474f", facecolor="none", zorder=2,
    )
    ax.add_patch(border)

    # Subtle axis tick labels along outer margins (avoiding ArUco quiet zones)
    for gx in np.arange(-0.05, 0.21, 0.05):
        ax.text(gx, y_min + 0.005, f"X={int(round(gx * 100))}cm", ha="center", va="bottom",
                fontsize=8.5, color="#546e7a", fontweight="bold", zorder=3)
    for gy in np.arange(-0.15, 0.26, 0.05):
        ax.text(x_min + 0.004, gy, f"Y={int(round(gy * 100)):+d}cm", ha="left", va="center",
                fontsize=8.0, color="#546e7a", fontweight="bold", zorder=3)

    # Pale low-saturation teal Active Pickup Zone (safe against saturated HSV cylinder thresholds)
    thetas = np.linspace(math.radians(th_min_deg), math.radians(th_max_deg), 180)
    outer_pts = [(r_max * math.cos(t), r_max * math.sin(t)) for t in thetas]
    inner_pts = [(r_min * math.cos(t), r_min * math.sin(t)) for t in reversed(thetas)]
    ax.add_patch(patches.Polygon(
        outer_pts + inner_pts, closed=True,
        facecolor="#b2dfdb", edgecolor="none", alpha=0.32, zorder=4,
    ))
    ax.add_patch(patches.Polygon(
        outer_pts + inner_pts, closed=True,
        facecolor="none", edgecolor="#00695c", linewidth=2.8, zorder=5,
    ))
    mid_pts = [(r_mid * math.cos(t), r_mid * math.sin(t)) for t in thetas]
    ax.plot([p[0] for p in mid_pts], [p[1] for p in mid_pts],
            linestyle="--", color="#00796b", linewidth=1.8, alpha=0.85, zorder=5)

    # Header callout centered between ArUco ID 3 and ID 0 above bins
    ax.text(
        0.075, 0.300,
        f"ISO A2 WORKCELL (420 x 594 mm)  |  ACTIVE PICKUP ZONE: r={int(r_min*1000)}-{int(r_max*1000)} mm, theta=[{int(th_min_deg):+d}, {int(th_max_deg):+d}] deg (453.6 cm^2)",
        ha="center", va="center", fontsize=8.8, color="#004d40", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#e0f2f1", edgecolor="#00695c", linewidth=1.5),
        zorder=6,
    )

    # 10 cm (100 mm) physical calibration scale bar along bottom border between ID 2 and ID 1
    sb_x0, sb_y0 = 0.025, -0.244
    ax.add_patch(patches.Rectangle((sb_x0, sb_y0 - 0.005), 0.100, 0.010, facecolor="#ffffff", edgecolor="#263238", linewidth=1.6, zorder=6))
    for i in range(10):
        if i % 2 == 0:
            ax.add_patch(patches.Rectangle((sb_x0 + i * 0.010, sb_y0 - 0.005), 0.010, 0.010, facecolor="#263238", edgecolor="none", zorder=7))
    ax.text(sb_x0 + 0.050, sb_y0 + 0.010, "10 cm (100 mm) 1:1 PRINT SCALE BAR", ha="center", va="bottom",
            fontsize=8.2, color="#263238", fontweight="bold", zorder=7)
    ax.text(sb_x0, sb_y0 - 0.010, "0", ha="center", va="top", fontsize=7.5, color="#263238", zorder=7)
    ax.text(sb_x0 + 0.050, sb_y0 - 0.010, "5 cm", ha="center", va="top", fontsize=7.5, color="#263238", zorder=7)
    ax.text(sb_x0 + 0.100, sb_y0 - 0.010, "10 cm", ha="center", va="top", fontsize=7.5, color="#263238", zorder=7)

    # Robot base mounting footprint at (0, 0)
    rb = cfg["robot_base"]
    ax.add_patch(patches.Circle(
        tuple(rb["center_m"]), float(rb["radius_m"]),
        facecolor="#cfd8dc", edgecolor="#37474f", linewidth=2.8, zorder=5,
    ))
    ax.plot([-0.03, 0.045], [0.0, 0.0], color="#263238", linewidth=2.0, zorder=6)
    ax.plot([0.0, 0.0], [-0.03, 0.03], color="#263238", linewidth=2.0, zorder=6)
    ax.text(0.0, -0.070, "ROBOT BASE (0, 0)", ha="center", va="top", fontsize=9.0, color="#263238", fontweight="bold", zorder=6)

    # Compact 76 x 76 mm left-wing bin footprints
    bin_half = float(cfg["bins"]["size_m"]) / 2.0
    for cname, (bx, by) in cfg["bins"]["centers"].items():
        label, edge_c, fill_c, (lx, ly), ha, va = BIN_STYLES[cname]
        ax.add_patch(patches.Rectangle(
            (bx - bin_half, by - bin_half), 2.0 * bin_half, 2.0 * bin_half,
            facecolor=fill_c, edgecolor=edge_c, linewidth=3.0, alpha=0.68, zorder=4,
        ))
        ax.scatter([bx], [by], marker="+", s=110, c=edge_c, linewidths=2.0, zorder=5)
        ax.text(lx, ly, label, ha=ha, va=va, fontsize=9.2, color=edge_c, fontweight="bold", zorder=6)

    # 4 corner DICT_4X4_50 ArUco markers with >= 6 mm white quiet zones
    # NOTE: matplotlib imshow with origin="upper" places row 0 at ymax, matching standard upright marker printing.
    half_m = m_size / 2.0
    for raw_id, m_info in sorted(markers.items(), key=lambda kv: int(kv[0])):
        mid = int(raw_id)
        cx, cy = float(m_info["center_xy_m"][0]), float(m_info["center_xy_m"][1])
        # Pure white quiet zone
        ax.add_patch(patches.Rectangle(
            (cx - half_m - q_zone, cy - half_m - q_zone),
            m_size + 2.0 * q_zone, m_size + 2.0 * q_zone,
            facecolor="#ffffff", edgecolor="#b0bec5", linewidth=0.8, zorder=7,
        ))
        m_img = make_aruco_image(dict_name, mid, size_px=360)
        ax.imshow(
            m_img,
            cmap="gray",
            vmin=0,
            vmax=255,
            interpolation="nearest",
            origin="upper",
            extent=[cx - half_m, cx + half_m, cy - half_m, cy + half_m],
            zorder=8,
        )
        # Small label placed toward the interior edge so it never enters quiet zone or gets clipped
        lbl_y = cy - half_m - q_zone - 0.002 if cy > 0 else cy + half_m + q_zone + 0.002
        va_lbl = "top" if cy > 0 else "bottom"
        ax.text(cx, lbl_y, f"ID {mid} ({int(cx*1000):+d},{int(cy*1000):+d}mm)",
                ha="center", va=va_lbl, fontsize=7.0, color="#263238", fontweight="bold", zorder=8)

    # Exact 1:1 ISO A2 PDF export (420 x 594 mm)
    fig.savefig(out_pdf, format="pdf", dpi=300)
    # High-res Gazebo PBR texture PNG (exact 420:594 aspect ratio -> 2100 x 2970 px, 50 px/cm)
    dpi_png = 2100.0 / fig_w_in
    fig.savefig(out_png, format="png", dpi=dpi_png)
    plt.close(fig)
    print(f"Generated PNG: {out_png} ({os.path.getsize(out_png)} bytes)")
    print(f"Generated PDF: {out_pdf} ({os.path.getsize(out_pdf)} bytes, {width_m*1000:.1f}x{height_m*1000:.1f} mm)")


if __name__ == "__main__":
    layout_arg = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_LAYOUT
    generate_mat(layout_arg, DEFAULT_PNG, DEFAULT_PDF)
