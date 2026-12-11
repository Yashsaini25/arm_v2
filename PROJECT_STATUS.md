# Project Status: Autonomous 5-DOF + 1-Gripper Pick-and-Place Arm (`arm_v2_ws`)

## Project Goal
Build an autonomous 5-DOF + 1-gripper robotic arm system that sorts 2–3 colored cylinders into color-matching bins using the pipeline:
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
- **Workspace**: `~/arm_v2_ws` (remote: `git@github.com:Yashsaini25/arm_v2.git`, branch: `main`)

## Architecture Decisions (Current)
- **Description Package**: `src/arm_description` (`ament_cmake`) with modular Xacro (`urdf/arm.urdf.xacro` -> `common_properties.xacro`, `arm_chain.xacro`, `gripper.xacro`, `ros2_control.xacro`).
- **Swappable Hardware Mode**: `hardware_mode` Xacro arg (`mock` | `gz` | `esp32`) defaults to `mock` (`mock_components/GenericSystem`), with `gz` (`gz_ros2_control/GazeboSimSystem` + `gz_ros2_control-system` plugin + `mu1=mu2=1.5` on `finger_1`/`finger_2`) active for Milestone 3 and `esp32` placeholder ready for Milestone 4.
- **Collision Model**: Tight STL-measured `<cylinder>` (`base_link`, `link_1`) and `<box>` (`link_2`–`link_5`, `gripper_servo_fixed`) primitives; original `<box>` collisions retained on `finger_1`/`finger_2`; collision geometry removed from `gear_1`, `gear_2`, `guide_right`, `guide_left`.
- **Inertial Model**: Realistic PLA + servo masses totaling `0.475 kg` moving arm (`base_link=0.250 kg` fixed) with positive-definite diagonal inertias.
- **Gripper Kinematics**: 1-DOF actuation via `gripper_joint_1` (`[-1.2, 0.0]` rad) with `<mimic>` tags in both URDF and `ros2_control.xacro` (`mimic` + `multiplier` params) on the 5 follower joints.
- **MoveIt 2 Config (`src/arm_moveit_config`)**:
  - `arm` group (`base_link` -> `grasp_contact`), `gripper` group (`gripper_joint_1`), `hand` end effector (`ready`: `[0.42, -0.30, 0.40, -1.20, 0.40]`; gripper `open: -0.05` [`~54 mm` gap], `closed: -0.80` [`~23 mm` gap]).
  - `pick_ik/PickIkPlugin` (`mode: global`, `position_scale: 1.0`, `rotation_scale: 0.25`, `position_threshold: 0.004`, `orientation_threshold: 0.30`, `gd_step_size: 0.001`, `memetic_gd_max_time: 0.03`, `stop_optimization_on_valid_solution: true`, `kinematics_solver_timeout: 0.3`).
  - Dual planning pipelines: `ompl` (`RRTConnectkConfigDefault`) + `pilz_industrial_motion_planner` (`PTP` / `LIN`) with `pilz_cartesian_limits.yaml` (`max_trans_vel: 0.05`, `max_trans_acc: 0.05`, `max_rot_vel: 0.25`) and `joint_limits.yaml` (`max_velocity: 1.2`, `max_acceleration: 6.0`, scaling `0.30`/`0.25`).
- **Gazebo Pick-and-Place (`src/arm_pick_place`, Option 1 Unified Flat Workcell)**:
  - `gz sim 10.5.0` with `dartsim` (`gz-physics-dartsim-plugin`, `2 ms` step at `0.997-1.000` RTF) and `gz_ros2_control` software mimic actuation + physical friction gripping (`mu=1.5`).
  - Unified flat `0.55 x 0.48 x 0.010 m` `workcell_baseplate` centered at `(0.095, 0.0, 0.005)` (`z_top = 0.010 m`); `world_joint` lowered to `z = 0.010 m` so `base_link`, all 3 cylinders (`z_center = 0.040 m`), and all 3 outer-wing bins (`z_base = 0.010 m`) sit flush on one gridded mat (`workcell_mat.png` + `/workcell_markers` RViz `MarkerArray`).
  - Selectable `speed_profile` (`fast` simulation default -> **31.95s** 3-cylinder flat sort vs **147.46s** `safe`, **4.62x speedup**).
  - Expanded Active Pickup Zone via smooth radial pitch (`+10°` at `125 mm` -> `0°` at `>=190 mm`): **`r in [0.125, 0.200] m`**, **`theta in [-24°, +36°]`** (**`127.6 cm²`**, **`4.32x`** vs old `29.5 cm²` pedestal); outer-wing bins: `red (0.102, -0.148)`, `green (0.040, +0.172)`, `blue (-0.064, +0.167)`.
  - Modes: `--mode standard`, `--mode random`, `--mode interactive` (`>= 0.075 m` spacing + arc bounds), `/detected_objects` (Milestone 5), and Phase 1 CSV/PNG reports (`reports/phase1/`: Exp A `17/25` [`89%` IK-reachable], Exp B **`15/15 = 100%`** in `10.34s/pick`, **`11.30 ± 7.33 mm`** bin error).

## Milestone Tracker
| Milestone | Scope | Status |
| :--- | :--- | :--- |
| **Milestone 1** | `arm_description` modular Xacro, primitive collisions, 1-DOF mimic gripper, RViz verification | **DONE** |
| **Milestone 2** | MoveIt 2 5-DOF configuration (`arm_moveit_config`, SRDF, `pick_ik`, OMPL + Pilz, `ros2_control`) | **DONE** (5/5 OMPL & 5/5 Pilz `LIN` verified headless; interactive RViz marker test ready for GUI) |
| **Milestone 3** | Gazebo (`gz sim 10.5.0`) staged pick-and-place simulation & `ros2_control` | **DONE** (Option 1 flush flat workcell: `4.32x` area [`127.6 cm²`], `4.62x` speed [`31.95s`], `15/15` random stress) |
| **Milestone 4** | ESP32 hardware bridge & joint-to-servo calibration | **PENDING** |
| **Milestone 5** | Overhead camera homography & colored cylinder pose detection | **PENDING** |
| **Milestone 6** | Full end-to-end integration (Camera → MoveIt 2 → ESP32/Gazebo sorting) | **PENDING** |
