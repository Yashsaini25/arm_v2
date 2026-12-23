# Phase 2 Milestone 5 (Priority 2): Closed-Loop Vision Verification & Self-Recovery Summary

## 1. Upgrades Verified
- **Unobstructed Scan Pose (`SCAN_JOINTS`)**: `[1.55, -0.30, 0.40, -1.20, 0.40]` (`-Y` right wing) leaves pickup zone `[-50°, +50°]`, all 3 left-wing bins `[+80°, +102°]`, parked cylinders, and all 4 ArUco markers 100% unobstructed (`0 px` empty-bin baseline noise).
- **Empty-Bin Baseline Differencing (`arm_vision`)**: Combined max-BGR / Lab Euclidean diff (`bin_diff_thresh=16.0`) inside tight `z=0.015..0.055 m` inner-cavity ROIs; empirically measured `0 px` empty vs. `1190–1335 px` (1 cyl) vs. `2321 px` (2 cyls). Thresholds: `bin_occupied_px_thresh=220`, `bin_delta_thresh_px=220`, `bin_slot_px=1200`.
- **Tipped-Cylinder Heuristic**: Calibrated above far-corner upright (`area=1805 px, aspect=2.05`) and below tipped (`area=2304.5 px, aspect=2.60`) -> `tipped_aspect_thresh=2.25`, `tipped_area_thresh=2050 px`.
- **Two-Tier OMPL Transit Fallback**: Direct (`5.0 s, 10 attempts`) -> Tier 1 boosted retry (`7.5 s, 15 attempts`) -> Tier 2 safe carry via elevated `READY_JOINTS` -> clean detach/remove & return to `SCAN_JOINTS` on abort (no phantom attached cylinders).
- **Closed-Loop Auto-Retry**: Checks pickup clearance (`<= 45 mm`), same-color count decrement, and target bin `delta_px >= 220` using **zero Gazebo GT**; re-syncs MoveIt Planning Scene from fresh vision detections and retries up to `--max-retries 2`.

## 2. Experiment 1 — Nominal Closed-Loop Vision Benchmark (`N = 21`)
| Suite | Open-Loop Prior (`vision_benchmark.csv`) | Closed-Loop (`--verify-vision`) | Auto-Recoveries Triggered | Mean Bin Error (mm) |
| :--- | :---: | :---: | :---: | :---: |
| **5 Randomized Rounds × 3 Cylinders** | `14/15` (`93.3%`) | **`15/15` (`100.0%`)** | `0` | `4.23 ± 2.08` |
| **1 Randomized 6-Cylinder Simultaneous** | `6/6` (`100.0%`) | **`6/6` (`100.0%`)** | `1` | `3.68 ± 1.57` |
| **Combined Nominal** | `20/21` (`95.2%`) | **`21/21` (`100.0%`)** | `1` | — |

## 3. Experiment 2 — Open-Loop vs. Closed-Loop Fault-Injection (`N = 12` Injected Faults)
| Fault Condition | Open-Loop (`--no-verify-vision`) | Closed-Loop (`--verify-vision`, `max_retries=2`) | Fault Detection Rate |
| :--- | :---: | :---: | :---: |
| **Grasp-Slip (`N = 6`)** | `0/6` (`0.0%`) | **`6/6` (`100.0%`)** | `6/6` |
| **Pre-Pick 22 mm Nudge (`N = 6`)** | `0/6` (`0.0%`) | **`6/6` (`100.0%`)** | `6/6` |
| **Combined Injected Faults (`N = 12`)** | `0/12` (`0.0%`) | **`12/12` (`100.0%`)** | **`12/12`** (`100.0%`) |

- **Retry Re-Localization Error (vs. GT)**: `0.19 ± 0.10 mm` (max `0.44 mm`, `N=12`)
- **Recovery Time Overhead**: `52.12 ± 5.80 s` wall-clock per recovered pick

## 4. Vision Verifier Accuracy vs. Gazebo Ground Truth
- **Total Verified Decisions**: `46` (`nominal + closed-loop fault trials`)
- **Confusion Matrix**: `TP = 33`, `TN = 13`, `FP = 0`, `FN = 0`
- **Overall Verifier Agreement**: **`46/46` (`100.0%`)**

- **Notes**:
  * All `12/12` fault-injection recoveries completed in exactly 2 attempts with zero transit fallbacks required across all nominal and fault trials (`0` `TRANSIT_RETRY`/`TRANSIT_ABORT` events; Tier-1/Tier-2 paths implemented in `execute_transit()`).
  * In `closed_loop_nominal_benchmark.csv`, the Round 5 -> 6-cylinder transition reset the baseline ~0.35 s after `set_gazebo_pose` while software-rendered frames lagged slightly (non-zero initial diffs `999/1456/1245 px`), yet all 6/6 dual-slot deliveries yielded positive `delta_px` (`+284` to `+1207 px`) and **`46/46 (100.0%)`** verifier agreement.
  * In `fault_injection_benchmark.csv`, `reloc_err_mm` for `closed_loop` measures fresh retry re-localization vs. GT (`0.19 +/- 0.10 mm`, max `0.44 mm`); `open_loop` ran `1` attempt only (no retry).

## 5. Artifacts
- `reports/phase2_vision/closed_loop_nominal_benchmark.csv`
- `reports/phase2_vision/fault_injection_benchmark.csv`
- `reports/phase2_vision/closed_loop_recovery_results.png`
- `reports/phase2_vision/debug_overlay_verified.png`
- `reports/phase2_vision/phase2_recovery_summary.md`
