# Session Handoff (`arm_v2_ws`)

## Last Updated
2026-12-11 10:36 IST

## Current Milestone
**Milestone 3 + Phase 1 Demo Upgrades & Benchmark Suite — DONE** (`fast` profile achieves **4.51x** wall speedup at **1.000 RTF**, **15/15 (100%)** randomized sorting with **`7.63 ± 0.69 mm`** bin placement error, and publication-ready CSV/PNG plots saved under `reports/phase1/`).

## Last Commit
`22dfb41` — `feat(bench): add Phase 1 fast speed profile, random/interactive demos, and benchmark suite` (followed by `docs:` update to `PROJECT_STATUS.md` and `HANDOFF.md` on `main`).

## Files Changed
- `src/arm_moveit_config/config/joint_limits_fast.yaml` & `pilz_cartesian_limits_fast.yaml` — Fast simulation speed limits (`0.85/0.70` scaling, `0.18 m/s`, `0.30 m/s^2`, `0.80 rad/s`), preserving Milestone 3 `safe` defaults untouched
- `src/arm_pick_place/launch/sim_moveit.launch.py` — Added `speed_profile` (`fast` default | `safe`) and `world_file` launch arguments
- `src/arm_pick_place/worlds/pick_place_world.sdf` & `benchmark_grid_world.sdf` — Verified `<max_step_size>0.002</max_step_size>` (`1.000 RTF`, 3/3 stable physical grip) and dedicated `0.14 x 0.24 m` flat pedestal for 25-point grid margins
- `src/arm_pick_place/scripts/pick_and_place_node.py` — Added `speed_profile` (`fast`/`safe`), stage timing telemetry, `/world/pick_place_world/set_pose` teleportation, `--mode standard|random|interactive`, and `evaluate_grid_point()`
- `src/arm_pick_place/scripts/phase1_benchmark.py` & `CMakeLists.txt` — Automated 25-point reachability grid + 5-round (15-pick) random stress test + 3 `300 DPI` matplotlib PNG plots (`--plots-only` supported)
- `reports/phase1/` — `grid_reachability.csv`, `random_stress_trials.csv`, `stage_timings.csv`, `phase1_metrics_summary.md`, `workspace_reachability_heatmap.png`, `stage_timing_breakdown.png`, `placement_accuracy_plot.png`

## Verified Behavior
- `grep -rn "robot_ws" src/` -> 0 matches; `colcon build --packages-select arm_description arm_moveit_config arm_pick_place` passed cleanly (`0.66s` / `0.20s`).
- **Speed A/B (Standard 3-Cylinder Sort)**:
  - `safe (0.001 s)`: **3/3**, `147.46s` wall / `143.57s` sim (`0.974` RTF)
  - `fast (0.001 s)`: **3/3**, `34.64s` wall / `33.15s` sim (`0.957` RTF, `4.26x` speedup)
  - `fast (0.002 s)`: **3/3**, `32.72s` wall / `32.71s` sim (`1.000` RTF, **`4.51x` wall speedup**)
- **Experiment A (25-Point Workspace Grid, `x in [0.110..0.210]`, `y in [-0.100..+0.100]`)**:
  - `4/25` (`16.0%`) physical `SUCCESS`, `4/25` IK-reachable (`OUT_OF_REACH=21`, `PLAN_FAIL=0`, `GRIP_OR_EXEC_FAIL=0`), empirically isolating the 5-DOF fixed-pitch top-down grasp annulus **`r in [0.165, 0.183] m`**. Demo table subset: `2/9` (`22.2%`).
- **Experiment B (5 Randomized Rounds = 15 Picks, `fast` `0.002 s`)**:
  - **15/15 (`100.0%`)** physical sorting accuracy across all 6 stages.
  - Mean pick cycle: **`11.55s/pick`** (`34.65s` round mean); planning + IK `< 0.13s/pick` total (`1.1%` of cycle).
  - Placement error vs. bin center: Mean **`7.63 ± 0.69 mm`** (min `6.56 mm`, max `9.12 mm`; bin inner cavity radius `37.0 mm`).
- **CLI `--mode random` Smoke Check**: `3/3` physical bin placement in `32.74s` wall / `32.58s` sim.

## Known Issues / Blockers
- Because the arm has 5 DOFs with a fixed top-down wrist orientation for vertical cylinder picking, top-down grasp + pre-grasp IK is kinematically restricted to the radial annulus **`r in [0.165, 0.183] m`**. All `--mode random` sampling and Milestone 5 camera placement targets must stay within this arc (`|y| <= 0.080 m`, `r in [0.167, 0.179] m`).

## Exact Next Step
1. Try the fast live interactive demo on the VM desktop:
   ```bash
   source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
   ros2 launch arm_pick_place sim_moveit.launch.py
   # Terminal 2:
   source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
   ros2 run arm_pick_place pick_and_place_node.py --mode interactive --ros-args -p use_sim_time:=true
   ```
2. Proceed to **Milestone 4**: ESP32 hardware bridge (`hardware_mode:=esp32`, using `speed_profile:=safe`) & servo angle calibration.
