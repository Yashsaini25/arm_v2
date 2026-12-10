# Session Handoff (`arm_v2_ws`)

## Last Updated
2026-12-10 09:20 IST

## Current Milestone
**Milestone 3 (`arm_pick_place` Gazebo Sim 10.5.0 Pick-and-Place) — DONE** (3-round x 3-cylinder headless Gazebo sorting test passed **9/9 = 100%** across all 6 motion stages and physical bin placement).

## Last Commit
`a155806` — `feat(sim): add Milestone 3 Gazebo pick-and-place simulation` (followed by `docs:` update to `PROJECT_STATUS.md` and `HANDOFF.md` on `main`).

## Files Changed
- `src/arm_description/package.xml` — Added `<gazebo_ros gazebo_model_path="${prefix}/.." />` export
- `src/arm_description/urdf/gripper.xacro` — Added `<mu1>1.5</mu1><mu2>1.5</mu2>` Gazebo surface friction on `finger_1` & `finger_2`
- `src/arm_description/urdf/ros2_control.xacro` — Enabled `gz_ros2_control/GazeboSimSystem` + `GazeboSimROS2ControlPlugin` (`gz_ros2_control-system`) and set spawn `initial_value` to top-down `ready` pose
- `src/arm_moveit_config/config/arm.srdf` — Updated `ready` state (`[0.42, -0.30, 0.40, -1.20, 0.40]`) and 4-bar gripper states (`open: -0.05`, `closed: -0.80`)
- `src/arm_moveit_config/config/kinematics.yaml` — Tuned `pick_ik/PickIkPlugin` (`position_threshold: 0.004`, `orientation_threshold: 0.30`, `kinematics_solver_timeout: 0.3`)
- `src/arm_moveit_config/config/joint_limits.yaml` — Set `max_acceleration: 6.0` and `default_acceleration_scaling_factor: 0.25` for smooth Pilz `LIN` execution
- `src/arm_pick_place/` — Added `CMakeLists.txt`, `package.xml`, `worlds/pick_place_world.sdf`, `launch/sim_moveit.launch.py`, and `scripts/pick_and_place_node.py`
- `PROJECT_STATUS.md` — Marked Milestone 3 **DONE** and recorded `dartsim` + workspace layout
- `HANDOFF.md` — Updated to Milestone 3 verified state

## Verified Behavior
- `grep -rn "robot_ws" src/` returned 0 matches (clean `/opt/ros/lyrical` underlay only).
- `colcon build --packages-select arm_description arm_moveit_config arm_pick_place` succeeded cleanly (`0.36s`).
- Headless Gazebo test (`ROS_DOMAIN_ID=46`, `GZ_PARTITION=arm_v2_run9`, `ros2 launch arm_pick_place sim_moveit.launch.py headless:=true use_rviz:=false`):
  - `ros2 control list_controllers`: `joint_state_broadcaster`, `arm_controller`, `gripper_controller` all `active`.
  - 3-round x 3-cylinder sorting run (`red` -> `green` -> `blue`, reset via `/world/pick_place_world/set_pose` between rounds):
    - Per-stage rates: `pre_grasp: 9/9`, `approach: 9/9`, `grasp: 9/9`, `lift: 9/9`, `transit: 9/9`, `place: 9/9` (**9/9 = 100%**).
    - Physical Gazebo pose verification (`phys_in_bin`): **9/9 (100%)** landed upright inside matching bins:
      - Round 1: `red (0.0744, 0.1616, 0.0450)`, `green (-0.0287, 0.1735, 0.0450)`, `blue (0.1251, -0.1231, 0.0475)`
      - Round 2: `red (0.0740, 0.1613, 0.0450)`, `green (-0.0284, 0.1743, 0.0450)`, `blue (0.1154, -0.1372, 0.0450)`
      - Round 3: `red (0.0745, 0.1612, 0.0450)`, `green (-0.0285, 0.1736, 0.0450)`, `blue (0.1147, -0.1369, 0.0450)`

## Known Issues / Blockers
- Interactive GUI run (`ros2 launch arm_pick_place sim_moveit.launch.py`) has not been visually launched on the VM desktop yet (headless `-s -r` verified).
- Leftover `demo.launch.py` / `display.launch.py` processes in user's VM terminal (PIDs `92017`, `224753` on `ROS_DOMAIN_ID=0`) were left untouched.
- Ensure sufficient radial cylinder spacing (`>= 7.5 cm`) on the pickup table so adjacent cylinders stay clear of `finger_2` during `Pilz LIN` vertical approach.

## Exact Next Step
1. (Optional) Watch the live 3D simulation in the VM desktop:
   ```bash
   source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
   ros2 launch arm_pick_place sim_moveit.launch.py
   # in a second terminal:
   source /opt/ros/lyrical/setup.bash && source ~/arm_v2_ws/install/setup.bash
   ros2 run arm_pick_place pick_and_place_node.py --ros-args -p use_sim_time:=true
   ```
2. Proceed to **Milestone 4**: ESP32 hardware bridge (`hardware_mode:=esp32`) & joint-to-servo calibration.
