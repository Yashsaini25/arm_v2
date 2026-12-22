# Autonomous 5-DOF + 1-Gripper Pick-and-Place Robotic Arm (`arm_v2_ws`)

> **Phase 1 Simulation Complete (Gazebo Sim 10.5.0) | Phase 2 Physical Hardware & Vision In Progress**

[![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-22314E?logo=ros&logoColor=white)](https://docs.ros.org/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt_2-2.15.2-1F6FEB)](https://moveit.picknik.ai/)
[![Gazebo Sim](https://img.shields.io/badge/Gazebo_Sim-10.5.0-F58220?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![IK Solver](https://img.shields.io/badge/IK-pick__ik-00897B)](https://github.com/PickNikRobotics/pick_ik)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-26.04.1_LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)

A complete ROS 2 workspace for a 3D-printed **5-DOF + 1-gripper robotic arm** designed to autonomously sort colored cylinders (`red`, `green`, `blue`) into color-matching bins. Phase 1 delivers a verified CAD-to-MoveIt-to-Gazebo digital twin achieving **100.0% physical sorting reliability (`48/48` benchmark picks)** across a **`453.6 cm²`** expanded flat workcell mat (**`15.37×`** larger than the initial pedestal baseline), including **simultaneous 6-cylinder sorting (`12/12`)** and a **Baseline KDL/OMPL ablation (`0/15` vs. `15/15`)**.

---

> [!IMPORTANT]
> **Phase 1 Scope Note**: All metrics, timings, and placement accuracies reported in this README are **simulation-based** (`gz sim 10.5.0` using `dartsim` physics and physical friction grasping with `mu = 1.5`). Cylinder coordinates in Phase 1 are obtained from **Gazebo ground-truth poses** (`gz service /world/pick_place_world/set_pose` bridged over `ros_gz_bridge` `/model/<name>/pose`), built-in presets, or interactive CLI inputs — **not** from a physical camera. Physical ESP32 actuation (`hardware_mode:=esp32`) and overhead camera homography (`/detected_objects`) are scoped to Phase 2.

---

## Architecture Overview

```mermaid
flowchart LR
    T["Task Orchestrator<br/>(pick_and_place_node.py)<br/>Ascending-r Sort & 6-Stage FSM"] --> M["MoveIt 2.15.2<br/>Weighted 5-DOF pick_ik<br/>OMPL RRTConnect + Pilz LIN"]
    M --> C["ros2_control<br/>arm_controller (5-DOF)<br/>gripper_controller (1-DOF + 5 mimic)"]
    C --> G["Gazebo Sim 10.5.0<br/>gz_ros2_control + dartsim<br/>(0.002 s step, 1.000 RTF)"]
    G -.->|"Phase 1 Ground Truth<br/>/model/*/pose"| T

    P2C["Phase 2: Overhead Camera<br/>Homography -> /detected_objects"] -.->|"Swappable Interface"| T
    C -.->|"Phase 2: hardware_mode:=esp32"| P2H["MG996R (3x) + SG90 (3x)<br/>External 5V-6V Servo Rail"]
```

### Key Engineering Innovations (Phase 1)
1. **Weighted 5-DOF Global IK (`pick_ik/PickIkPlugin`)**: Replaces MoveIt's default strict 6D KDL solver (`0/15` on the 5-DOF arm) with memetic + gradient-descent IK (`position_scale: 1.0`, `rotation_scale: 0.25`) plus 3 joint-space seed starts, aligned radially to `atan2(y, x)`.
2. **Progressive Radial Pitch + Axis-Aligned `Pilz LIN`**: Extends outer reach from `200 mm` to **`260 mm`** without altering physical URDF joint stops by compensating wrist pitch smoothly with target radius (`+10°` at `r <= 0.125 m` -> `0°` at `0.185 m` -> `-10°` at `r >= 0.260 m`) and backing off along the tilted wrist axis (`R_target @ [0, +1, 0]`) for `r > 0.185 m`.
3. **6-Stage Staged Hybrid Motion State Machine**: Replaces collision-prone single-shot OMPL with:
   `Open Gripper` -> `Pre-Grasp (OMPL)` -> `Approach (Pilz LIN)` -> `Grasp (Close + Attach)` -> `Lift (Pilz LIN)` -> `Transit (OMPL)` -> `Lower / Release / Retreat (Pilz LIN)`.
4. **Compact Left-Wing Bin Cluster & Ascending-`r` Multi-Object Ordering**: Clusters `76 × 76 × 55 mm` (`64 × 64 mm` cavity) bins on the left wing (`red: (0.036, 0.228)`, `green: (-0.008, 0.145)`, `blue: (-0.056, 0.228)`), reclaiming **`θ ∈ [-50°, +50°]` (`100°`)** unobstructed sweep. Multi-cylinder sorting picks by **ascending radius `r`** (front row first) and uses dual diagonal `±15 mm` drop slots per bin for `--count 6`.
5. **Swappable Hardware Abstraction (`hardware_mode`)**: Controlled via Xacro argument (`mock` | `gz` | `esp32`) in [ros2_control.xacro](src/arm_description/urdf/ros2_control.xacro), alongside `speed_profile` (`fast` for simulation, `safe` preserved for real hobby servos).

---

## Workspace Evolution & Benchmark Results

All raw CSV logs and Markdown metrics are archived in [reports/phase1/](reports/phase1/phase1_metrics_summary.md).

### 1. Three-Stage Workspace Evolution

| Stage | Workcell Layout | Radial Span (`r`) | Angular Sweep (`θ`) | Pitch Compensation | Usable Pickup Area | Gain vs. Pedestal |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **1. Original 6 cm Pedestal** | Raised `0.09 × 0.18 m` table (`base_link` at `z = 50 mm`) | `165–183 mm` (`18 mm`) | `±27°` (`54°`) | Fixed `0°` | `29.5 cm²` | `1.00×` |
| **2. Option 1 Flat Mat Vertical** | `0.55 × 0.48 m` flush sheet (`3`-wing `90 × 90 mm` bins) | `125–200 mm` (`75 mm`) | `[-24°, +36°]` (`60°`) | `+10°` (`<=125`) -> `0°` (`>=190 mm`) | `127.6 cm²` | `4.32×` |
| **3. Option 2 Expanded + Progressive Pitch** | `0.62 × 0.60 m` flush sheet, **compact `76 × 76 mm` left-wing bins** | **`125–260 mm` (`135 mm`)** | **`[-50°, +50°]` (`100°`)** | `+10°` (`<=125`) -> `0°` (`185`) -> `-10°` (`260 mm`) | **`453.6 cm²`** | **`15.37×`** (`3.55×` vs. Opt 1) |

### 2. Baseline Ablation vs. Improved Architecture (`N = 15` Identical Random Targets)

Evaluated in headless Gazebo on the exact 15 randomized poses from [random_stress_trials.csv](reports/phase1/random_stress_trials.csv) using [baseline_ablation.py](src/arm_pick_place/scripts/baseline_ablation.py) (runtime `/move_group` override, zero modifications to production configs):

| Configuration | IK Solver | Motion Strategy | KDL / IK Solve | Grasp Plan Rate | Physical Sort (`in_bin`) | Mean Bin Error |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| **Initial Baseline** | `KDLKinematicsPlugin` (strict 6D, `0.05 s`) | Single-shot OMPL (`RRTConnect`), fixed `0°` pitch | `0/15` (`0.0%`) | `1/15` (`6.7%`, knocked over) | **`0/15` (`0.0%`)** | — |
| **Option 1 (Flat Vertical)** | `pick_ik/PickIkPlugin` (`rot_scale: 0.25`) | 6-stage `OMPL` + `Pilz LIN`, vertical pitch | — | `15/15` (`100.0%`) | **`15/15` (`100.0%`)** | `11.30 ± 7.33 mm` |
| **Option 2 (Expanded Hybrid)** | `pick_ik/PickIkPlugin` + 3-seed IK | Progressive pitch + axis-aligned `Pilz LIN` | — | `15/15` (`100.0%`) | **`15/15` (`100.0%`)** | **`5.77 ± 2.70 mm`** |

> Baseline failure breakdown ([baseline_ablation.csv](reports/phase1/baseline_ablation.csv)): `14/15` (`93.3%`) `KDL_6D_IK_GRASP_FAIL` and `1/15` (`6.7%`) `KDL_OR_OMPL_PLACE_PLAN_FAIL` (the sole OMPL grasp swept sideways and knocked `cylinder_green` flat onto the baseplate at `z = 0.0230 m`).

### 3. Option 2 Full Benchmark Suite (`48/48 = 100.0%`) & Speedup

| Experiment | Scope | Result | Mean Cycle Time | Accuracy / Notes |
| :--- | :--- | :---: | :---: | :--- |
| **Experiment A (Boundary Grid)** | 25-pt grid (`x ∈ [0.095..0.255]`, `y ∈ [-0.160..+0.160]`) | **`21/21` (`100.0%`)** IK-reachable | `15.05 s/pick` | `4/25` `OUT_OF_REACH`, `0` plan/grip fails |
| **Experiment B (3-Cyl Stress)** | 5 randomized rounds × 3 cylinders (`15` picks) | **`15/15` (`100.0%`)** | `20.51 s/pick` | **`5.77 ± 2.70 mm`** (`2.75–10.94 mm`) |
| **Experiment C (6-Cyl Clearance)** | 2 rounds × 6 simultaneous cylinders (`12` picks) | **`12/12` (`100.0%`)** | `19.58 s/pick` | **`6.15 ± 3.92 mm`** (`6/6` canonical + `6/6` random) |
| **Standard Speedup A/B** | 3-cyl canonical (`safe` `0.001 s` vs. Option 2 `fast` `0.002 s`) | **`3/3` (`100.0%`)** | **`47.97 s`** vs. `147.46 s` | **`3.07×` speedup** (`1.000` RTF; Opt 1 `31.95 s` = `4.62×`) |

---

## Visual Gallery

### Pick-and-Place Execution Sequence (Gazebo Sim 10.5.0 Isometric View)

Captured autonomously via headless Ogre2 rendering ([capture_stages.py](src/arm_pick_place/scripts/capture_stages.py)):

| 1. Workcell Ready (`READY_JOINTS`) | 2. Pre-Grasp (`OMPL RRTConnect`) | 3. Grasp (`Pilz LIN` + Gripper Close) |
| :---: | :---: | :---: |
| ![Workcell Ready](reports/phase1/stages/01_workcell_ready.png) | ![Pre-Grasp](reports/phase1/stages/02_pre_grasp.png) | ![Grasp](reports/phase1/stages/03_grasp.png) |
| **4. Lift (`Pilz LIN`)** | **5. Transit Over Bin (`OMPL`)** | **6. Placed Upright in Matching Bin** |
| ![Lift](reports/phase1/stages/04_lift.png) | ![Transit](reports/phase1/stages/05_transit.png) | ![Place in Bin](reports/phase1/stages/06_place_in_bin.png) |

### Quantitative Analysis & Workcell Mat

| Baseline vs. Improved Ablation | Expanded Workspace Reachability Map |
| :---: | :---: |
| ![Baseline vs Improved](reports/phase1/baseline_vs_improved.png) | ![Workspace Reachability Heatmap](reports/phase1/workspace_reachability_heatmap.png) |
| **Per-Stage Planning vs. Execution Breakdown** | **Compact Left-Wing Bin Placement Accuracy** |
| ![Stage Timing Breakdown](reports/phase1/stage_timing_breakdown.png) | ![Placement Accuracy Plot](reports/phase1/placement_accuracy_plot.png) |

<details>
<summary>View High-Resolution Gridded Workcell Mat Texture (2480 × 2400 px)</summary>

Generated via [generate_workcell_mat.py](src/arm_pick_place/scripts/generate_workcell_mat.py) covering the `0.62 × 0.60 m` flat workcell plane (`2 cm` minor / `10 cm` major grid, dashed `r = 185 mm` pitch transition line, and `76 × 76 mm` left-wing bin footprints):

![Workcell Mat Texture](src/arm_pick_place/materials/textures/workcell_mat.png)

</details>

---

## Prerequisites & Build Instructions

### Tested Environment
- **OS**: Ubuntu 26.04.1 LTS (Resolute Raccoon)
- **ROS 2**: Lyrical (`ROS_DISTRO=lyrical`)
- **MoveIt 2**: `2.15.2` (`ros-lyrical-moveit`)
- **Gazebo**: Modern Gazebo (`gz sim 10.5.0`, `ros-lyrical-ros-gz`, `ros-lyrical-gz-ros2-control`)
- **IK Plugin**: `ros-lyrical-pick-ik` (`1.1.3`)

### Install ROS 2 Package Dependencies
Derived from `package.xml` across `arm_description`, `arm_moveit_config`, and `arm_pick_place`:

```bash
sudo apt update && sudo apt install -y \
  ros-lyrical-moveit \
  ros-lyrical-pick-ik \
  ros-lyrical-pilz-industrial-motion-planner \
  ros-lyrical-ros-gz \
  ros-lyrical-gz-ros2-control \
  ros-lyrical-controller-manager \
  ros-lyrical-joint-state-broadcaster \
  ros-lyrical-joint-trajectory-controller \
  ros-lyrical-robot-state-publisher \
  ros-lyrical-joint-state-publisher-gui \
  ros-lyrical-xacro \
  ros-lyrical-rviz2 \
  python3-matplotlib python3-numpy python3-pil
```

### Build Workspace
Use only `/opt/ros/lyrical` as the underlay before running `colcon build`:

```bash
cd ~/arm_v2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select arm_description arm_moveit_config arm_pick_place
source ~/arm_v2_ws/install/setup.bash
```

> **Note on `GZ_SIM_RESOURCE_PATH`**: [sim_moveit.launch.py](src/arm_pick_place/launch/sim_moveit.launch.py) automatically exports `GZ_SIM_RESOURCE_PATH` with the `arm_description` and `arm_pick_place` share directories so Gazebo resolves STL meshes and `workcell_mat.png` without manual environment edits.

---

## How to Run & Demo Modes

If launching headless or restarting after a crash in a VM, clear any stale FastDDS shared-memory locks first (harmless if none exist):

```bash
rm -f /dev/shm/fastrtps* /dev/shm/fastdds*
```

### 1. Launch Gazebo + `ros2_control` + MoveIt 2

- **GUI Mode (Gazebo + RViz2)**:
  ```bash
  source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
  ros2 launch arm_pick_place sim_moveit.launch.py
  ```
- **Headless Mode (for automated benchmarks / SSH sessions)**:
  ```bash
  source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
  ros2 launch arm_pick_place sim_moveit.launch.py headless:=true use_rviz:=false speed_profile:=fast
  ```
- Available launch arguments in [sim_moveit.launch.py](src/arm_pick_place/launch/sim_moveit.launch.py):
  - `headless`: `false` (default) | `true`
  - `use_rviz`: `true` (default) | `false`
  - `speed_profile`: `fast` (default for sim) | `safe` (conservative servo limits)
  - `world_file`: `pick_place_world.sdf` (default) | `benchmark_grid_world.sdf`

### 2. Run Pick-and-Place Demo Modes (Terminal 2)

Always source ROS 2 and the workspace overlay in the second terminal, and pass `-p use_sim_time:=true` (or run directly via `python3` after sourcing):

```bash
source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
```

- **Standard Built-in 3-Cylinder Sort (`--mode standard`)**:
  ```bash
  ros2 run arm_pick_place pick_and_place_node.py --mode standard --speed-profile fast --ros-args -p use_sim_time:=true
  ```
- **Randomized Sorting (`--mode random`, `--count 3` or `--count 6`)**:
  ```bash
  # 3 randomized cylinders across 3 rounds:
  ros2 run arm_pick_place pick_and_place_node.py --mode random --count 3 --rounds 3 --speed-profile fast --ros-args -p use_sim_time:=true

  # 6 simultaneous cylinders (2 per color) sorted in ascending-r order into dual bin slots:
  ros2 run arm_pick_place pick_and_place_node.py --mode random --count 6 --rounds 1 --speed-profile fast --ros-args -p use_sim_time:=true
  ```
- **Interactive Demo (`--mode interactive`)**:
  ```bash
  ros2 run arm_pick_place pick_and_place_node.py --mode interactive --count 3 --speed-profile fast --ros-args -p use_sim_time:=true
  ```
  Prompt controls:
  - Type `x y` (meters) inside `r ∈ [0.125, 0.260] m`, `θ ∈ [-50°, +50°]` with `>= 0.075 m` spacing (e.g., `0.165 -0.090`, `0.235 0.000`, `0.175 0.095`).
  - Press **`Enter`** to auto-sample a collision-free coordinate for that cylinder.
  - Type **`r`** to generate a complete random layout for the round.
  - Type **`q`** to quit cleanly.

### 3. Standalone Visualization & Benchmark Utilities
- **URDF + Joint Sliders in RViz2**: `ros2 launch arm_description display.launch.py`
- **Mock-Hardware MoveIt 2 Interactive Demo**: `ros2 launch arm_moveit_config demo.launch.py`
- **Full Option 2 Benchmark Suite (`Exp A + B + C`)**: `python3 -u src/arm_pick_place/scripts/phase1_benchmark.py --rounds 5`
- **Baseline KDL/OMPL Ablation**: `python3 -u src/arm_pick_place/scripts/baseline_ablation.py`
- **Isometric Stage Capture**: `python3 -u src/arm_pick_place/scripts/capture_stages.py`

### Troubleshooting (VM & Gazebo)
- **FastDDS SHM warnings (`open_and_lock_file failed`)**: Caused by leftover lock files or cross-user SHM segments; clear `/dev/shm/fastrtps*` or isolate runs with `export ROS_DOMAIN_ID=66 GZ_PARTITION=arm_v2_demo`.
- **Previous Gazebo processes still alive**: Kill lingering sessions before relaunching (`pkill -f "gz sim"; pkill -f move_group; pkill -f robot_state_publisher`).
- **Software rendering lag in VM**: Use `headless:=true use_rviz:=false` for batch benchmarks; `--headless-rendering` requires Mesa `llvmpipe` / `renderD128` (tested on Ubuntu 26.04 aarch64 QEMU).

---

## Repository Structure

```text
arm_v2_ws/
├── PROJECT_STATUS.md                          # Architecture ledger & milestone tracker
├── HANDOFF.md                                 # Session-to-session verified state handoff
├── AGENTS.md                                  # Workspace safety & checkpoint guidelines
├── README.md                                  # Project documentation (this file)
├── reports/
│   └── phase1/
│       ├── phase1_metrics_summary.md          # Complete Phase 1 quantitative report
│       ├── baseline_ablation.csv              # 15-trial KDL + OMPL baseline logs
│       ├── grid_reachability.csv              # 25-pt workspace grid results
│       ├── random_stress_trials.csv           # 15 randomized pick trials & errors
│       ├── stage_timings.csv                  # Per-stage planning/execution latency
│       ├── count6_clearance_trials.csv        # 12-pick (2x6) multi-object clearance logs
│       ├── baseline_vs_improved.png           # Ablation 3-panel comparison plot
│       ├── workspace_reachability_heatmap.png # 3-stage workspace evolution map
│       ├── stage_timing_breakdown.png         # Stage planning vs. execution bar chart
│       ├── placement_accuracy_plot.png        # Compact bin scatter accuracy plot
│       └── stages/                            # 6 isometric Gazebo sequence frames (1280x720)
└── src/
    ├── arm_description/                       # URDF/Xacro robot model, STL meshes, ros2_control tags
    │   ├── launch/display.launch.py
    │   ├── meshes/                            # 17 STL CAD parts (visual geometry)
    │   ├── rviz/view_arm.rviz
    │   └── urdf/                              # arm.urdf.xacro, arm_chain, gripper, ros2_control, common
    ├── arm_moveit_config/                     # MoveIt 2.15.2 setup (SRDF, pick_ik, OMPL, Pilz, controllers)
    │   ├── config/                            # arm.srdf, kinematics.yaml, joint_limits[_fast].yaml, pilz_*, ompl_*
    │   └── launch/demo.launch.py
    └── arm_pick_place/                        # Gazebo Sim 10.5.0 worlds, nodes, mat, & benchmarks
        ├── launch/sim_moveit.launch.py
        ├── materials/textures/workcell_mat.png
        ├── scripts/                           # pick_and_place_node, phase1_benchmark, baseline_ablation, capture_stages, ...
        └── worlds/                            # pick_place_world.sdf, benchmark_grid_world.sdf
```

---

## Phase 2 Roadmap (Physical Hardware & Vision)

- [ ] **Milestone 4 — ESP32 Hardware Bridge (`hardware_mode:=esp32`)**: Implement `ros2_control` `SystemInterface` / micro-ROS serial bridge streaming `joint_1`–`joint_5` and `gripper_joint_1` commands at `speed_profile:=safe`.
- [ ] **Servo Pulse-Width Calibration**: Calibrate real PWM-to-radian curves, deadbands, and physical end-stops for the 3× **MG996R** (base/shoulder/elbow) and 3× **SG90** (wrist pitch/roll + gripper) servos on an external 5V–6V supply.
- [ ] **1:1 Printable ArUco Workcell Mat**: Export `workcell_mat.png` at physical `1:1` scale (`620 × 600 mm`) with corner ArUco fiducial markers aligning camera coordinates directly to the `world` frame.
- [ ] **Overhead Camera Homography & Color Detection**: Compute planar homography (`cv2.findHomography`), segment colored cylinders (`HSV` / contour centroiding), and publish target poses to `/detected_objects` (already subscribed by `pick_and_place_node.py`).
- [ ] **Sim-to-Real Validation**: Benchmark real-world grasp reliability, bin placement error (`mm`), and end-to-end sort time against Phase 1 simulation baselines.

---

## Authors & Academic Context

- **Authors**: Yash Saini, Mansi Bhandhari
- **Supervisor**: Dr. Upma Jain
- **Institution**: Graphic Era Deemed to be University, Dehradun
