# Session Handoff (`arm_v2_ws`)

## Last Updated
2026-12-14 16:30 IST

## Current Milestone
**Milestone 3 + Phase 1 Option 2 + IEEE Paper Experimental Artifacts — DONE on `main`** (all Option 2 production configs untouched; added controlled Baseline KDL + single-shot OMPL ablation + `baseline_vs_improved.png` + 6 crisp `1280×720` Gazebo stage screenshots).

## Last Commit
Pending commit on `main` (see `git log -1`).

## Files Changed
- `src/arm_pick_place/scripts/baseline_ablation.py` — Standalone controlled ablation runner (`kdl_kinematics_plugin/KDLKinematicsPlugin`, strict 6D, `0.05 s` timeout, fixed `0°` pitch, single-shot OMPL `RRTConnect`) over exact 15 Exp-B poses + `baseline_vs_improved.png` generator
- `src/arm_pick_place/scripts/capture_stages.py` — Standalone headless Ogre2 isometric camera capture script (`1280×720` RGB frames without altering production SDFs)
- `reports/phase1/baseline_ablation.csv` — 15-trial Baseline vs. Option 2 ablation CSV (`0/15` KDL 6D IK, `1/15` [`6.7%`] OMPL direct grasp with sideways knockover `z=0.0230 m`, `0/15` [`0.0%`] physical sorting)
- `reports/phase1/baseline_vs_improved.png` — 300 DPI 3-panel IEEE comparison figure (Sorting Success %, Workspace Area `cm²`, Bin Accuracy + Cycle Speedup)
- `reports/phase1/stages/{01_workcell_ready,02_pre_grasp,03_grasp,04_lift,05_transit,06_place_in_bin}.png` — 6 `1280×720` Gazebo isometric stage screenshots

## Verified Behavior
- Confirmed zero modifications to `src/arm_description/`, `src/arm_moveit_config/`, `worlds/*.sdf`, `sim_moveit.launch.py`, or `pick_and_place_node.py`; `grep -rn "robot_ws" src/` -> 0 matches; `colcon build --packages-select arm_description arm_moveit_config arm_pick_place` passed cleanly.
- Verified runtime active `/move_group` solver during ablation via `ros2 param get`: `kdl_kinematics_plugin/KDLKinematicsPlugin`.
- **Initial Baseline (`N=15` Exp-B poses)**: KDL strict 6D IK (`0.05 s`) = `0/15 (0.0%)`; Direct OMPL Grasp = `1/15 (6.7%)` (pick #2 knocked cylinder flat to `z=0.0230 m` before place fail); Place = `0/15 (0.0%)`; End-to-End Physical Sort = `0/15 (0.0%)` (vs. Option 2 `15/15 = 100.0%`).
- Visually inspected `baseline_vs_improved.png` and all 6 `1280×720` Gazebo stage PNGs cleanly.

## Known Issues / Blockers
- None for Phase 1 simulation or IEEE paper figures. Ready to begin **Milestone 4** (ESP32 hardware bridge & servo calibration).

## Exact Next Step
1. Proceed to **Milestone 4**: Implement `hardware_mode:=esp32` ros2_control / serial bridge and calibrate real MG996R/SG90 servo pulse-width mappings using `speed_profile:=safe`.
