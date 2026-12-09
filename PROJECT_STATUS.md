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
- **Gazebo**: Modern Gazebo (`gz sim` **10.5.0** via `ros-lyrical-gz-sim-vendor` `0.4.6`, `ros-lyrical-ros-gz` `3.0.10`, `ros-lyrical-gz-ros2-control` `3.0.9`; Gazebo Classic is not installed)
- **Workspace**: `~/arm_v2_ws` (remote: `git@github.com:Yashsaini25/arm_v2.git`, branch: `main`)

## Architecture Decisions (Current)
- **Description Package**: `src/arm_description` (`ament_cmake`) with modular Xacro (`urdf/arm.urdf.xacro` -> `common_properties.xacro`, `arm_chain.xacro`, `gripper.xacro`).
- **Collision Model**: Tight STL-measured `<cylinder>` (`base_link`, `link_1`) and `<box>` (`link_2`–`link_5`, `gripper_servo_fixed`) primitives; original `<box>` collisions retained on `finger_1`/`finger_2`; collision geometry removed from `gear_1`, `gear_2`, `guide_right`, `guide_left` to prevent gear-tooth self-collisions.
- **Inertial Model**: Realistic PLA + servo masses totaling `0.475 kg` moving arm (`base_link=0.250 kg` fixed) with positive-definite diagonal inertias.
- **Gripper Kinematics**: 1-DOF actuation via `gripper_joint_1` (`[-1.2, 0.0]` rad) with `<mimic>` tags on the 5 follower joints.
- **Tool Frames**: Fixed `grasp_midpoint` and `grasp_contact` frames on `link_5`.

## Milestone Tracker
| Milestone | Scope | Status |
| :--- | :--- | :--- |
| **Milestone 1** | `arm_description` modular Xacro, primitive collisions, 1-DOF mimic gripper, RViz verification | **DONE** (automated build & `check_urdf` verified; RViz visual inspection pending user GUI check) |
| **Milestone 2** | MoveIt 2 5-DOF configuration (`arm_moveit_config`, SRDF, IK, OMPL, ACM) | **PENDING** |
| **Milestone 3** | Gazebo (`gz sim 10.5.0`) staged pick-and-place simulation & `ros2_control` | **PENDING** |
| **Milestone 4** | ESP32 hardware bridge & joint-to-servo calibration | **PENDING** |
| **Milestone 5** | Overhead camera homography & colored cylinder pose detection | **PENDING** |
| **Milestone 6** | Full end-to-end integration (Camera → MoveIt 2 → ESP32/Gazebo sorting) | **PENDING** |
