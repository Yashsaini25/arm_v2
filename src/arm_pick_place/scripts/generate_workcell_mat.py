#!/usr/bin/env python3
import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np


# Exact flat workcell board bounds: 0.62 m (X) x 0.60 m (Y) centered at (0.130, 0.0)
BOARD_X_MIN, BOARD_X_MAX = -0.180, 0.440
BOARD_Y_MIN, BOARD_Y_MAX = -0.300, 0.300

R_MIN, R_MAX = 0.125, 0.260
TH_MIN_DEG, TH_MAX_DEG = -50.0, 50.0

BINS = {
    "RED BIN": (0.036, 0.228, "#c62828", "#ffcdd2", (0.036, 0.271), "center", "bottom"),
    "GREEN BIN": (-0.008, 0.145, "#2e7d32", "#c8e6c9", (-0.055, 0.145), "right", "center"),
    "BLUE BIN": (-0.056, 0.228, "#1565c0", "#bbdefb", (-0.056, 0.271), "center", "bottom"),
}


def generate_mat(out_path: str):
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    # 2480 x 2400 px -> 24.8 x 24.0 inches at 100 dpi (40 px/cm)
    fig = plt.figure(figsize=(24.8, 24.0), dpi=100, facecolor="#f4f6f8")
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor="#f4f6f8")
    ax.set_xlim(BOARD_X_MIN, BOARD_X_MAX)
    ax.set_ylim(BOARD_Y_MIN, BOARD_Y_MAX)
    ax.set_axis_off()

    # Subtle 2 cm minor coordinate grid
    for gx in np.arange(BOARD_X_MIN, BOARD_X_MAX + 0.001, 0.02):
        is_major = abs((round(gx * 100) % 10)) < 1e-6 or abs(gx) < 1e-6
        ax.axvline(gx, color="#c2cbd4" if is_major else "#e1e6ec", linewidth=1.6 if is_major else 0.9, zorder=1)
    for gy in np.arange(BOARD_Y_MIN, BOARD_Y_MAX + 0.001, 0.02):
        is_major = abs((round(gy * 100) % 10)) < 1e-6 or abs(gy) < 1e-6
        ax.axhline(gy, color="#c2cbd4" if is_major else "#e1e6ec", linewidth=1.6 if is_major else 0.9, zorder=1)

    # Outer board border
    border = patches.Rectangle(
        (BOARD_X_MIN + 0.002, BOARD_Y_MIN + 0.002), 0.616, 0.596,
        linewidth=4.0, edgecolor="#455a64", facecolor="none", zorder=2
    )
    ax.add_patch(border)

    # 5 cm / 10 cm axis labels along left/bottom margins
    for gx in np.arange(-0.15, 0.41, 0.05):
        ax.text(gx, BOARD_Y_MIN + 0.008, f"X={int(round(gx*100))}cm", ha="center", va="bottom",
                fontsize=11, color="#546e7a", fontweight="bold", zorder=3)
    for gy in np.arange(-0.25, 0.26, 0.05):
        if abs(gy) < 0.26:
            ax.text(BOARD_X_MIN + 0.008, gy, f"Y={int(round(gy*100)):+d}cm", ha="left", va="center",
                    fontsize=11, color="#546e7a", fontweight="bold", zorder=3)

    # Highlighted Active Pickup Zone annular sector (r in [0.125, 0.260], theta in [-50, +50] deg)
    thetas = np.linspace(math.radians(TH_MIN_DEG), math.radians(TH_MAX_DEG), 160)
    outer_pts = [(R_MAX * math.cos(t), R_MAX * math.sin(t)) for t in thetas]
    inner_pts = [(R_MIN * math.cos(t), R_MIN * math.sin(t)) for t in reversed(thetas)]
    sector_poly = patches.Polygon(
        outer_pts + inner_pts,
        closed=True,
        facecolor="#26a69a",
        edgecolor="#00695c",
        alpha=0.22,
        linewidth=0.0,
        zorder=4,
    )
    ax.add_patch(sector_poly)
    sector_border = patches.Polygon(
        outer_pts + inner_pts,
        closed=True,
        facecolor="none",
        edgecolor="#00695c",
        linewidth=3.5,
        zorder=5,
    )
    ax.add_patch(sector_border)
    # Dashed boundary at r=0.185 m separating near-vertical vs progressive tilt
    mid_pts = [(0.185 * math.cos(t), 0.185 * math.sin(t)) for t in thetas]
    ax.plot([p[0] for p in mid_pts], [p[1] for p in mid_pts],
            linestyle="--", color="#00796b", linewidth=2.0, alpha=0.8, zorder=5)

    ax.text(
        0.272, 0.0,
        f"ACTIVE PICKUP ZONE (453.6 cm^2)\nr = {int(R_MIN*1000)}-{int(R_MAX*1000)} mm | theta = [{int(TH_MIN_DEG):+d}, {int(TH_MAX_DEG):+d}] deg",
        ha="left", va="center", fontsize=13, color="#004d40", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#e0f2f1", edgecolor="#00695c", linewidth=2.0),
        zorder=6,
    )

    # Robot base mounting footprint at (0, 0)
    base_ring = patches.Circle((0.0, 0.0), 0.0606, facecolor="#cfd8dc", edgecolor="#37474f", linewidth=3.5, zorder=5)
    ax.add_patch(base_ring)
    ax.plot([-0.03, 0.045], [0.0, 0.0], color="#263238", linewidth=2.5, zorder=6)
    ax.plot([0.0, 0.0], [-0.03, 0.03], color="#263238", linewidth=2.5, zorder=6)
    ax.text(0.0, -0.075, "ROBOT BASE (0, 0)", ha="center", va="top", fontsize=12, color="#263238", fontweight="bold", zorder=6)

    # Compact 7.6 x 7.6 cm left-wing bin footprints & labels
    for label, (bx, by, edge_c, fill_c, (lx, ly), ha, va) in BINS.items():
        box = patches.Rectangle(
            (bx - 0.038, by - 0.038), 0.076, 0.076,
            facecolor=fill_c, edgecolor=edge_c, linewidth=3.8, alpha=0.72, zorder=4
        )
        ax.add_patch(box)
        ax.scatter([bx], [by], marker="+", s=140, c=edge_c, linewidths=2.5, zorder=5)
        ax.text(lx, ly, label, ha=ha, va=va, fontsize=13, color=edge_c, fontweight="bold", zorder=6)

    fig.savefig(out_path, dpi=100)
    plt.close(fig)
    print(f"Generated {out_path} ({os.path.getsize(out_path)} bytes)")


if __name__ == "__main__":
    default_out = os.path.expanduser("~/arm_v2_ws/src/arm_pick_place/materials/textures/workcell_mat.png")
    generate_mat(default_out)
