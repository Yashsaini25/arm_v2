# Session Handoff (`arm_v2_ws`)

## Last Updated
2026-12-23 17:45 IST

## Current Milestone
**Milestone 5 (Priority 2): Two-Tier Transit Recovery, Closed-Loop Overhead Vision Verification & Fault-Injection Self-Recovery — DONE on branch `feat/phase2-vision`** (`main` @ `e5c8913` and tag `v1.0-phase1-sim` remain untouched).

## Last Commit
Pending commit on `feat/phase2-vision` (see `git log -1`).

## Files Changed
- `src/arm_vision/arm_vision/vision_detector_node.py` — Added `z=0.015..0.055 m` bin inner-cavity ROIs, combined BGR/Lab empty-bin baseline differencing (`bin_diff_thresh=16.0`, `bin_occupied_px_thresh=220`, `bin_slot_px=1200`), `/arm_vision/reset_bin_baseline` (`std_srvs/srv/Trigger` returning `baseline_epoch`), `/workcell_verification` JSON publisher, calibrated `likely_tipped` heuristic (`aspect>2.25` or `area>2050 px`), ArUco `ID` + dark-pill bin debug annotations
- `src/arm_vision/package.xml`, `src/arm_vision/config/hsv_thresholds.yaml`, `src/arm_vision/launch/vision.launch.py` — Added `std_srvs` dep, widened `max_aspect_ratio` to `3.2` for tipped detection, exposed `verification_topic` & `baseline_service`
- `src/arm_pick_place/scripts/pick_and_place_node.py` — Fixed `SCAN_JOINTS` to `[1.55, -0.30, 0.40, -1.20, 0.40]` (`-Y` right wing clearing both pickup zone and all 3 bins), added `execute_transit()` two-tier OMPL fallback + clean `remove_attached_cylinder()` on abort, closed-loop `verify_delivery()` (`baseline_epoch`-safe, `bin_delta_thresh_px=220`, same-color `retry_candidate` guard), `--verify-vision` / `--no-verify-vision` / `--max-retries` / `--inject-fault {none,grasp_slip,pre_pick_nudge}` / `--fault-pick-index`
- `src/arm_pick_place/scripts/phase2_recovery_benchmark.py` — Automated Experiment 1 (nominal `5×3 + 1×6`) & Experiment 2 (`12` Open-Loop vs. Closed-Loop fault-injection trials) benchmark & IEEE plot/report generator
- `reports/phase2_vision/` — `closed_loop_nominal_benchmark.csv` (`21` rows), `fault_injection_benchmark.csv` (`24` rows), `closed_loop_recovery_results.png`, `debug_overlay_verified.png`, `phase2_recovery_summary.md`
- `PROJECT_STATUS.md`, `HANDOFF.md` — Updated with Priority 2 verified results

## Verified Behavior
- `colcon build --packages-select arm_description arm_moveit_config arm_pick_place arm_vision` passed cleanly (`/opt/ros/lyrical` underlay only; `0` matches for `robot_ws`).
- **Unobstructed Scan Pose & Empty-Bin Calibration**: `SCAN_JOINTS=[1.55, -0.30, 0.40, -1.20, 0.40]` leaves pickup zone, all 3 bins, parked cylinders, and all 4 ArUco markers 100% clear (`0 px` empty baseline vs. `1190–1335 px` 1 cyl vs. `2321 px` 2 cyls; far-corner upright `area=1805 px, aspect=2.05` vs. tipped `area=2304.5 px, aspect=2.60`).
- **Experiment 1 — Nominal Closed-Loop (`N=21`)**: `3cyl_random` **`15/15 (100.0%)`** (`4.23±2.08 mm` bin error, `0` retries), `6cyl_random` **`6/6 (100.0%)`** (`3.68±1.57 mm` bin error, `1` real un-injected `GRASP_MISS` on `vision_green_1` auto-recovered in 2 attempts @ `0.16 mm` reloc error), combined **`21/21 (100.0%)`** (vs. `20/21 = 95.2%` open-loop prior).
- **Experiment 2 — Open-Loop vs. Closed-Loop Fault-Injection (`N=12` faults)**:
  - `grasp_slip` (`N=6`): Open-Loop **`0/6 (0.0%)`** vs. Closed-Loop **`6/6 (100.0%)`** (`6/6` detected)
  - `pre_pick_nudge` (`22 mm`, `N=6`): Open-Loop **`0/6 (0.0%)`** vs. Closed-Loop **`6/6 (100.0%)`** (`6/6` detected)
  - Combined: **`0/12 (0.0%)`** → **`12/12 (100.0%)`**; retry re-localization error **`0.19±0.10 mm`** (max `0.44 mm`); recovery overhead **`52.12±5.80 s`** wall-clock per recovered pick.
- **Vision Verifier Accuracy vs. Gazebo GT**: `TP=33, TN=13, FP=0, FN=0` → **`46/46 (100.0%)`** across all nominal and closed-loop fault verification steps.

## Known Issues / Blockers
- Round 5 → 6-cylinder transition reset the baseline ~0.35 s after `set_gazebo_pose` while software-rendered frames lagged slightly (non-zero initial diffs `999/1456/1245 px`), though all 6/6 deliveries still produced positive `delta_px` (`+284` to `+1207 px`) and `46/46 (100%)` agreement. For real hardware/future runs, wait 1–2 frames after teleport/scene reset before calling `/arm_vision/reset_bin_baseline`.
- `feat/phase2-vision` remains unmerged on purpose (`main` @ `e5c8913` and `v1.0-phase1-sim` untouched).

## Exact Next Step
1. Review/merge `feat/phase2-vision` into `main` when ready.
2. Proceed to **Milestone 4**: implement `hardware_mode:=esp32` `ros2_control` / serial bridge and calibrate real MG996R/SG90 servo pulse mappings with `speed_profile:=safe`.
3. Print `reports/phase2_vision/workcell_mat_A2_1to1.pdf` at 100% scale (verify 10 cm scale bar), mount USB webcam, and pass `image_topic`/`camera_info_topic` into `arm_vision/launch/vision.launch.py`.
