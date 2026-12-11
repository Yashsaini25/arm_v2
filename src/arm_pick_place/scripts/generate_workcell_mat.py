#!/usr/bin/env python3
import math
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np


# Exact flat workcell board bounds: 0.55 m (X) x 0.48 m (Y) centered at (0.095, 0.0)
BOARD_X_MIN, BOARD_X_MAX = -0.180, 0.370
BOARD_Y_MIN, BOARD_Y_MAX = -0.240, 0.240

R_MIN, R_MAX = 0.125, 0.200
TH_MIN_DEG, TH_MAX_DEG = -24.0, 36.0

BINS = {
    "RED BIN": (0.102, -0.148, "#c62828", "#ffcdd2"),
    "GREEN BIN": (0.040, 0.172, "#2e7d32", "#c8e6c9"),
    "BLUE BIN": (-0.064, 0.167, "#1565c0", "#bbdefb"),
}


def generate_mat(out_path: str):
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    # 2200 x 1920 px -> 22.0 x 19.2 inches at 100 dpi (40 px/cm)
    fig = plt.figure(figsize=(22.0, 19.2), dpi=100, facecolor="#f4f6f8")
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor="#f4f6f8")
    ax.set_xlim(BOARD_X_MIN, BOARD_X_MAX)
    ax.set_ylim(BOARD_Y_MIN, BOARD_Y_MAX)
    ax.set_axis_off()

    # Subtle 2 cm minor coordinate grid
    for gx in np.arange(-0.18, 0.371, 0.02):
        is_major = abs((round(gx * 100) % 10)) < 1e-6 or abs(gx) < 1e-6
        ax.axvline(gx, color="#c2cbd4" if is_major else "#e1e6ec", linewidth=1.6 if is_major else 0.9, zorder=1)
    for gy in np.arange(-0.24, 0.241, 0.02):
        is_major = abs((round(gy * 100) % 10)) < 1e-6 or abs(gy) < 1e-6
        ax.axhline(gy, color="#c2cbd4" if is_major else "#e1e6ec", linewidth=1.6 if is_major else 0.9, zorder=1)

    # Outer board border
    border = patches.Rectangle(
        (BOARD_X_MIN + 0.002, BOARD_Y_MIN + 0.002), 0.546, 0.476,
        linewidth=4.0, edgecolor="#455a64", facecolor="none", zorder=2
    )
    ax.add_patch(border)

    # 5 cm / 10 cm axis labels along left/bottom margins
    for gx in np.arange(-0.15, 0.36, 0.05):
        ax.text(gx, BOARD_Y_MIN + 0.008, f"X={int(round(gx*100))}cm", ha="center", va="bottom",
                fontsize=11, color="#546e7a", fontweight="bold", zorder=3)
    for gy in np.arange(-0.20, 0.21, 0.05):
        if abs(gy) < 0.19:
            ax.text(BOARD_X_MIN + 0.008, gy, f"Y={int(round(gy*100)):+d}cm", ha="left", va="center",
                    fontsize=11, color="#546e7a", fontweight="bold", zorder=3)

    # Highlighted Active Pickup Zone annular sector (r in [0.125, 0.200], theta in [-36, +36] deg)
    thetas = np.linspace(math.radians(TH_MIN_DEG), math.radians(TH_MAX_DEG), 120)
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
    ax.text(
        0.212, 0.0,
        f"ACTIVE PICKUP ZONE\nr = {int(R_MIN*1000)}-{int(R_MAX*1000)} mm | theta = [{int(TH_MIN_DEG):+d}, {int(TH_MAX_DEG):+d}] deg",
        ha="left", va="center", fontsize=14, color="#004d40", fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#e0f2f1", edgecolor="#00695c", linewidth=2.0),
        zorder=6,
    )

    # Robot base mounting footprint at (0, 0)
    base_ring = patches.Circle((0.0, 0.0), 0.0606, facecolor="#cfd8dc", edgecolor="#37474f", linewidth=3.5, zorder=5)
    ax.add_patch(base_ring)
    ax.plot([-0.03, 0.045], [0.0, 0.0], color="#263238", linewidth=2.5, zorder=6)
    ax.plot([0.0, 0.0], [-0.03, 0.03], color="#263238", linewidth=2.5, zorder=6)
    ax.text(0.0, -0.075, "ROBOT BASE (0, 0)", ha="center", va="top", fontsize=13, color="#263238", fontweight="bold", zorder=6)

    # Outer-wing bin footprints & labels
    for label, (bx, by, edge_c, fill_c) in BINS.items():
        box = patches.Rectangle(
            (bx - 0.045, by - 0.045), 0.090, 0.090,
            facecolor=fill_c, edgecolor=edge_c, linewidth=4.0, alpha=0.65, zorder=4
        )
        ax.add_patch(box)
        ax.scatter([bx], [by], marker="+", s=160, c=edge_c, linewidths=2.5, zorder=5)
        ax.text(bx, by + (0.056 if by > 0 else -0.056), label,
                ha="center", va="bottom" if by > 0 else "top",
                fontsize=14, color=edge_c, fontweight="bold", zorder=6)

    fig.savefig(out_path, dpi=100)
    plt.close(fig)
    print(f"Generated {out_path} ({os.path.getsize(out_path)} bytes)")


if __name__ == "__main__":
    default_out = os.path.expanduser("~/arm_v2_ws/src/arm_pick_place/materials/textures/workcell_mat.png")
    generate_mat(default_out)
