# Project Status: Autonomous 5-DOF + 1-Gripper Pick-and-Place Arm (`arm_v2_ws`)

## Project Goal
Build an autonomous 5-DOF + 1-gripper robotic arm system that sorts 2–6 colored cylinders into color-matching bins using the pipeline:
**Overhead Camera → MoveIt 2 → ESP32 → Servos**

## Hardware Stack
- **Manipulator**: 3D-printed PLA 5-DOF robotic arm + geared 4-bar parallel-style gripper
- **Actuators**:
  - 3× **MG996R** hobby servos (`joint_1` base, `joint_2` shoulder, `joint_3` elbow — 10.0 N·m rated URDF effort)
  - 3× **SG90** micro servos (`joint_4` wrist pitch, `joint_5` wrist roll, `gripper_joint_1` geared 4-bar gripper — 3.0 N·m rated URDF effort)
- **Controller**: **ESP32** microcontroller (serial/micro-ROS bridge to ROS 2)
- **Power**: External **5V–6V** DC power supply dedicated to the servo rail

## VM Software Environment
Detected on `yash@yash-QEMU-Virtual-Machine` (`192.168.64.5`):
- **OS**: Ubuntu 26.04.1 LTS (Resolute Raccoon)
- **ROS 2 Distro**: `lyrical` (`ROS_DISTRO=lyrical`)
- **MoveIt 2**: `2.15.2` (`ros-lyrical-moveit` `2.15.2-1resolute`)
- **IK Plugin**: `pick_ik/PickIkPlugin` (`ros-lyrical-pick-ik` `1.1.3-1resolute`, `arm64`)
- **Gazebo**: Modern Gazebo (`gz sim` **10.5.0** via `ros-lyrical-gz-sim-vendor` `0.4.6`, `ros-lyrical-ros-gz` `3.0.10`, `ros-lyrical-gz-ros2-control` `3.0.9`; Gazebo Classic is not installed)
- **Workspace**: `~/arm_v2_ws` (remote: `git@github.com:Yashsaini25/arm_v2.git`, branches: `main` [tag `v1.0-phase1-sim`], `feat/phase2-vision`)

## Architecture Decisions (Current)
- **Description Package**: `src/arm_description` (`ament_cmake`) with modular Xacro (`urdf/arm.urdf.xacro` -> `common_properties.xacro`, `arm_chain.xacro`, `gripper.xacro`, `ros2_control.xacro`).
- **Swappable Hardware Mode**: `hardware_mode` Xacro arg (`mock` | `gz` | `esp32`) defaults to `mock` (`mock_components/GenericSystem`), with `gz` (`gz_ros2_control/GazeboSimSystem` + `gz_ros2_control-system` plugin + `mu1=mu2=1.5` on `finger_1`/`finger_2`) active for Milestone 3 and `esp32` placeholder ready for Milestone 4.
- **Collision Model**: Tight STL-measured `<cylinder>` (`base_link`, `link_1`) and `<box>` (`link_2`–`link_5`, `gripper_servo_fixed`) primitives; original `<box>` collisions retained on `finger_1`/`finger_2`; collision geometry removed from `gear_1`, `gear_2`, `guide_right`, `guide_left`.
- **Inertial Model**: Realistic PLA + servo masses totaling `0.475 kg` moving arm (`base_link=0.250 kg` fixed) with positive-definite diagonal inertias.
- **Gripper Kinematics**: 1-DOF actuation via `gripper_joint_1` (`[-1.2, 0.0]` rad) with `<mimic>` tags in both URDF and `ros2_control.xacro` (`mimic` + `multiplier` params) on the 5 follower joints.
- **MoveIt 2 Config (`src/arm_moveit_config`)**:
  - `arm` group (`base_link` -> `grasp_contact`), `gripper` group (`gripper_joint_1`), `hand` end effector (`ready`: `[0.42, -0.30, 0.40, -1.20, 0.40]`; node `GRIPPER_OPEN = 0.00`, `GRIPPER_CLOSED = -0.80`).
  - `pick_ik/PickIkPlugin` (`mode: global`, `position_scale: 1.0`, `rotation_scale: 0.25`, `position_threshold: 0.004`, `orientation_threshold: 0.30`, `gd_step_size: 0.001`, `memetic_gd_max_time: 0.03`, `stop_optimization_on_valid_solution: true`, `kinematics_solver_timeout: 0.3`) with 3 multi-seed IK starts.
  - Dual planning pipelines: `ompl` (`RRTConnectkConfigDefault`) + `pilz_industrial_motion_planner` (`PTP` / `LIN`) with `pilz_cartesian_limits_fast.yaml` (`max_trans_vel: 0.18`, `max_trans_acc: 0.30`, `max_rot_vel: 0.80`) and `joint_limits_fast.yaml` for simulation (`fast` default), keeping conservative `joint_limits.yaml` / `pilz_cartesian_limits.yaml` (`safe` profile) for hardware.
- **Gazebo Pick-and-Place (`src/arm_pick_place`, Option 2 Expanded Workspace + Progressive Pitch)**:
  - `gz sim 10.5.0` with `dartsim` (`gz-physics-dartsim-plugin`, `2 ms` step at `1.000` RTF) and `gz_ros2_control` software mimic actuation + physical friction gripping (`mu=1.5`).
  - Unified flat `0.62 × 0.60 × 0.010 m` `workcell_baseplate` centered at `(0.130, 0.0, 0.005)` (`z_top = 0.010 m`); `world_joint` seated flush at `z = 0.010 m`; gridded `2480 × 2400 px` `workcell_mat.png` + `/workcell_markers` RViz `MarkerArray`.
  - **Compact Left-Wing Bin Cluster** (`76 × 76 × 55 mm`, `64 × 64 mm` inner cavity): `bin_red=(0.036, 0.228)`, `bin_green=(-0.008, 0.145)`, `bin_blue=(-0.056, 0.228)`. Clustering all 3 bins on the left wing (`+80°..+102°`) clears the right side completely.
  - **Progressive Radial Pitch + Axis-Aligned `Pilz LIN`**: `+10°` at `r <= 0.125 m` → `0°` at `0.185 m` → `-10°` at `r >= 0.260 m` (vertical backoff `0.055 m` at `z_grasp=0.045 m` for `r <= 0.185 m`; wrist-axis `R_target @ [0, +1, 0]` backoff `0.062 m` at `z_grasp=0.047 m` for `r > 0.185 m`). Multi-object sorting orders picks by **ascending `r`**, with dual `±15 mm` diagonal bin slots for `--count 6`.
  - **Expanded Active Pickup Zone**: **`r ∈ [0.125, 0.260] m`**, **`theta ∈ [-50°, +50°]`** (`100°` sweep -> **`453.6 cm²`**, **`15.37×`** vs `29.5 cm²` Pedestal / **`3.55×`** vs `127.6 cm²` Option 1).
  - **Modes**: `--mode standard`, `--mode random`, `--mode interactive` (`--count 3|6`, `>= 0.075 m` spacing), `/detected_objects` (Milestone 5), and Phase 1 CSV/PNG reports (`reports/phase1/`: Exp A `21/21` IK-reachable [`100%`], Exp B **`15/15` (`100%`, `5.77 ± 2.70 mm`)**, Exp C 6-cylinder **`12/12` (`100%`, `6.15 ± 3.92 mm`)**; **`48/48 = 100%`** combined).

- **Overhead Vision Pipeline (`src/arm_vision`, Milestone 5 on branch `feat/phase2-vision`)**:
  - **ISO A2 Printable Workcell Mat**: Resized flat baseplate to exact **ISO A2 (`0.420 × 0.594 × 0.010 m`, center `(+0.075, +0.027, 0.005)`, `z_top = 0.010 m`)** keeping `base_link=(0,0)`, Option 2 pickup zone (`r ∈ [0.125, 0.260] m, θ ∈ [-50°, +50°]`), and left-wing bins (`red=(0.036,0.228)`, `green=(-0.008,0.145)`, `blue=(-0.056,0.228)`) unchanged. Single source-of-truth `src/arm_vision/config/workcell_aruco_layout.yaml` embeds 4 `DICT_4X4_50` markers (`36×36 mm` + `6 mm` white quiet zone): ID 0 `(+0.257,+0.296)`, ID 1 `(+0.257,-0.240)`, ID 2 `(-0.107,-0.240)`, ID 3 `(-0.107,+0.296)`. Exports `workcell_mat.png` (`2100×2970 px`) and 1:1 printable `reports/phase2_vision/workcell_mat_A2_1to1.pdf` (`420.00 × 594.00 mm` with 10 cm scale bar).
  - **Simulated Top-Down RGB Camera**: Static `overhead_camera` (`1280×720`, `hfov=1.12 rad`, `15 Hz`) at `(0.075, 0.180, 0.860)` (offset in `+Y` to clear `bin_blue`'s `55 mm` wall parallax off ArUco `ID 3`), bridged to `/overhead_camera/image_raw` and `/overhead_camera/camera_info` with `--headless-rendering` (ogre2) via `enable_camera:=true`.
  - **Camera-Agnostic Detector (`vision_detector_node.py`)**: Configurable `image_topic`/`camera_info_topic`, OpenCV `ArucoDetector` w/ fallback, locked planar homography `H` + `solvePnP` 3D ray-plane intersection at `z_eff = 0.044 m` (`C_w=(0.0742, 0.1788, 0.8601) m, mean_reproj=0.783 px`), pickup-zone masked HSV segmentation (`config/hsv_thresholds.yaml`), publishes `/detected_objects` JSON and `/overhead_camera/debug_image`.
  - **Vision-Guided Pick-and-Place (`--perception vision`)**: Non-occluding `SCAN_JOINTS` (`[-1.48, -0.30, 0.40, -1.20, 0.40]`), multi-frame median clustering, ascending-`r` sorting, zero GT fed into planning (Gazebo poses read-only for evaluation). Keeps `--perception ground_truth` default.
  - **Benchmark (`reports/phase2_vision/`, `N=21`)**: `21/21 (100.0%)` detected; raw homography `9.05 ± 3.08 mm` (max `14.23`) vs. parallax-corrected **`0.23 ± 0.10 mm` (max `0.47`, `39.8×` reduction)**; vision-guided sorting **`14/15 (93.3%)`** 3-cyl random + **`6/6 (100.0%)`** 6-cyl simultaneous = **`20/21 (95.2%)`**.
  - **Priority 2 Closed-Loop Self-Recovery (`feat/phase2-vision`)**:
    * Unobstructed right-wing `SCAN_JOINTS` (`[1.55, -0.30, 0.40, -1.20, 0.40]`, `-Y` side) leaves pickup zone, all 3 left-wing bins, parked cylinders, and all 4 ArUco markers 100% clear (`0 px` empty-bin baseline noise).
    * Empty-bin baseline differencing (`bin_diff_thresh=16.0`, `bin_occupied_px_thresh=220`, `bin_delta_thresh_px=220`, `bin_slot_px=1200`) + `/arm_vision/reset_bin_baseline` (`baseline_epoch`) + `/workcell_verification` JSON + `likely_tipped` (`aspect>2.25` or `area>2050 px`).
    * Two-tier OMPL transit fallback (`5.0s/10` -> `7.5s/15` -> `READY_JOINTS` carry waypoint -> clean detach/remove & return to `SCAN_JOINTS`) + closed-loop auto-retry (`--verify-vision` default, `--no-verify-vision`, `--max-retries 2`, `--inject-fault {none,grasp_slip,pre_pick_nudge}`).
    * Verified (`reports/phase2_vision/`): Nominal **`21/21 (100.0%)`** (`15/15` 3-cyl `4.23±2.08 mm` + `6/6` 6-cyl `3.68±1.57 mm`, incl. 1 real un-injected `GRASP_MISS` auto-recovery @ `0.16 mm` reloc error); Fault-Injection (`N=12`: 6 `grasp_slip` + 6 `pre_pick_nudge` 22 mm): Open-Loop **`0/12 (0.0%)`** vs. Closed-Loop **`12/12 (100.0%)`** (`12/12` detected, `0.19±0.10 mm` reloc error, `52.12±5.80 s` recovery overhead); Verifier Confusion Matrix **`TP=33, TN=13, FP=0, FN=0`** (**`46/46 = 100.0%`**).

## Milestone Tracker
| Milestone | Scope | Status |
| :--- | :--- | :--- |
| **Milestone 1** | `arm_description` modular Xacro, primitive collisions, 1-DOF mimic gripper, RViz verification | **DONE** |
| **Milestone 2** | MoveIt 2 5-DOF configuration (`arm_moveit_config`, SRDF, `pick_ik`, OMPL + Pilz, `ros2_control`) | **DONE** (5/5 OMPL & 5/5 Pilz `LIN` verified headless; interactive RViz marker test ready for GUI) |
| **Milestone 3** | Gazebo (`gz sim 10.5.0`) staged pick-and-place simulation & `ros2_control` | **DONE** (Option 2 expanded workcell: `453.6 cm²` [`15.37×`], `48/48 = 100%` across grid/random/6-cyl, `47.97s` standard) |
| **Milestone 4** | ESP32 hardware bridge & joint-to-servo calibration | **PENDING** |
| **Milestone 5** | Overhead camera homography & colored cylinder pose detection | **DONE** (`feat/phase2-vision`, Priority 1+2 sim: `0.23±0.10 mm`, nominal `21/21`, faults `0/12→12/12`, verifier `46/46`) |
| **Milestone 6** | Full end-to-end integration (Camera → MoveIt 2 → ESP32/Gazebo sorting) | **PENDING** |
