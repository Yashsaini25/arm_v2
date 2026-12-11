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
- **Gazebo Pick-and-Place (`src/arm_pick_place`)**:
  - `gz sim 10.5.0` with `dartsim` (`gz-physics-dartsim-plugin`, `2 ms` step validated at `1.000` RTF without grip slip; `bullet-featherstone` rejected due to cylinder instability on spawn) and `gz_ros2_control` software mimic actuation + physical friction gripping (`mu=1.5`).
  - Selectable `speed_profile` (`fast` simulation default: `0.85/0.70` empty, `0.60/0.50` carrying, `0.50` Pilz `LIN` with `0.18 m/s` Cartesian limits -> **32.72s** 3-cylinder sort vs **147.46s** `safe`, **4.51x speedup**).
  - Table (`0.09 x 0.180 x 0.06 m` at `(0.162, 0.0, 0.030)`), cylinders (`red (0.155, 0.075, 0.090)`, `green (0.170, 0.000, 0.090)`, `blue (0.155, -0.075, 0.090)`), bins (`red (0.080, 0.155)`, `green (-0.020, 0.175)`, `blue (0.108, -0.142)`).
  - 5-DOF top-down grasp IK envelope empirically mapped via `phase1_benchmark.py`: radial annulus **`r in [0.165, 0.183] m`**.
  - Modes: `--mode standard`, `--mode random`, `--mode interactive`, plus `/detected_objects` JSON topic (Milestone 5) and automated CSV/PNG benchmark reports under `reports/phase1/` (**19/19 = 100%** combined reachable arc sorting [Exp A 4/4 + Exp B 15/15], **`7.63 ± 0.69 mm`** bin error).

## Milestone Tracker
| Milestone | Scope | Status |
| :--- | :--- | :--- |
| **Milestone 1** | `arm_description` modular Xacro, primitive collisions, 1-DOF mimic gripper, RViz verification | **DONE** |
| **Milestone 2** | MoveIt 2 5-DOF configuration (`arm_moveit_config`, SRDF, `pick_ik`, OMPL + Pilz, `ros2_control`) | **DONE** (5/5 OMPL & 5/5 Pilz `LIN` verified headless; interactive RViz marker test ready for GUI) |
| **Milestone 3** | Gazebo (`gz sim 10.5.0`) staged pick-and-place simulation & `ros2_control` | **DONE** (9/9 Milestone 3 `safe` baseline + Phase 1 `fast` 4.51x speedup, 15/15 random stress & 25-pt grid plots in `reports/phase1/`) |
| **Milestone 4** | ESP32 hardware bridge & joint-to-servo calibration | **PENDING** |
| **Milestone 5** | Overhead camera homography & colored cylinder pose detection | **PENDING** |
| **Milestone 6** | Full end-to-end integration (Camera → MoveIt 2 → ESP32/Gazebo sorting) | **PENDING** |
