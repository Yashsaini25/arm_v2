# Phase 2 Milestone 5: Overhead Vision Localization & Sorting Summary

## 1. Camera & ArUco Calibration
- **Workcell Format**: Exact **1:1 printable ISO A2** (`420 × 594 × 10 mm`, center `(+0.075, +0.027, 0.005)`, `z_top = 0.010 m`) with 4 `DICT_4X4_50` corner markers (`36 × 36 mm` + `6 mm` white quiet zone).
- **Camera Mount**: Simulated top-down RGB camera (`1280 × 720`, `hfov = 1.12 rad`, `15 Hz`) at `(0.075, 0.180, 0.860)` looking straight down (`y_cam` offset clears `bin_blue`'s `55 mm` wall parallax off ArUco `ID 3`'s quiet zone without moving any bin or marker).
- **Bridged Topics**: `/overhead_camera/image_raw` (`sensor_msgs/msg/Image`), `/overhead_camera/camera_info` (`sensor_msgs/msg/CameraInfo`).
- **Locked Calibration Readout**: `ArUco calibration LOCKED (4/4 IDs): C_w=(0.0742, 0.1788, 0.8601) m, mean_reproj=0.783 px`.
- **Non-Occluding Scan Pose (`SCAN_JOINTS`)**: `joint_1=-1.48, joint_2=-0.30, joint_3=0.40, joint_4=-1.20, joint_5=0.40` (replaced self-colliding `link_1`–`link_5` pose so **21/21 = 100.0%** of staged cylinders are unobstructed with 0 false positives).
- **Parallax Plane**: `solvePnP` (`SQPNP` + `ITERATIVE` refinement) 3D ray-plane intersection at `z_eff = 0.044 m` (visible centroid of `60 mm` tall cylinders resting on `z = 0.010 m`).

## 2. Localization Accuracy (`N = 21` Detected Cylinders vs. Gazebo Ground Truth)
| Method | Mean Error (mm) | Std Dev (mm) | Min (mm) | Max (mm) | Error Reduction |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Raw Planar Homography (`z = 0.010 m`)** | `9.05` | `3.08` | `4.36` | `14.23` | `1.00×` |
| **3D Ray-Plane Parallax-Corrected (`z_eff = 0.044 m`)** | **`0.23`** | **`0.10`** | **`0.09`** | **`0.47`** | **`39.8×`** |

## 3. End-to-End Vision-Guided Pick-and-Place (`--perception vision`, `fast` mode)
| Suite | Physical Sorting (`in_bin`) | Mean Bin Placement Error (mm) | Max Error (mm) |
| :--- | :---: | :---: | :---: |
| **5 Randomized Rounds × 3 Cylinders** | **`14/15` (`93.3%`)** | `4.11 ± 1.25` | `5.73` |
| **1 Randomized 6-Cylinder Simultaneous Sort** | **`6/6` (`100.0%`)** | `9.27 ± 5.95` | `20.05` |
| **Combined Vision-Guided Sorting** | **`20/21` (`95.2%`)** | — | — |

- **Detection Rate**: **`21/21` (`100.0%`)** across all 5×3 + 1×6 rounds (zero occlusions, zero false positives from mat, bins, arm, or parked cylinders).
- **Single Failure Note**: `pick_id 5` (`3cyl_random` Round 2 `red` at `(0.2225, -0.0912)`, `r=0.2402 m`) localized cleanly (`parallax_err = 0.26 mm`, vs. raw `12.56 mm`) and completed `pre_grasp`, `approach`, `grasp`, and `lift`, but encountered an OMPL `PLAN_FAIL` during `transit` (`landed_z = 0.0400 m`).
- **6-Cylinder Slot Note**: Mean bin placement error for `6cyl_random` is measured against per-slot `±15 mm` diagonal offsets inside the `64 × 64 mm` bin cavity; all 6/6 landed inside their color-matching bins (`in_bin=True`).

## 4. Artifacts
- `reports/phase2_vision/workcell_mat_A2_1to1.pdf` — Exact 1:1 printable `420 × 594 mm` ISO A2 mat with 10 cm scale bar & 4 ArUco markers
- `reports/phase2_vision/raw_camera_frame.png` — Unannotated `1280 × 720` overhead frame at `SCAN_JOINTS`
- `reports/phase2_vision/debug_overlay.png` — ArUco IDs, green pickup zone outline, bounding boxes, and mm coordinates
- `reports/phase2_vision/vision_benchmark.csv` — Raw per-pick ground-truth vs. raw homography vs. parallax-corrected logs
- `reports/phase2_vision/vision_error_comparison.png` — 300 DPI parallax error growth & reduction plot
