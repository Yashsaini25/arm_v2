---
name: checkpoint
description: Log manual RViz/Gazebo/hardware test results, update PROJECT_STATUS.md and HANDOFF.md, commit and push to Git if clean, and output a brief or detailed PASTE TO MENTOR summary.
---

# Checkpoint Workflow

Follow this procedure whenever the user runs `/checkpoint` or asks to checkpoint progress or test results inside `~/arm_v2_ws`:

1. **Load Context**:
   - Read `~/arm_v2_ws/PROJECT_STATUS.md` and `~/arm_v2_ws/HANDOFF.md`.
   - Confirm all work remains strictly inside `~/arm_v2_ws`.

2. **Gather & Verify State**:
   - Record any manual RViz, Gazebo, camera, or ESP32 hardware test results reported by the user.
   - Run relevant automated checks for modified packages (e.g., `source /opt/ros/lyrical/setup.bash && colcon build --packages-select <pkg>` and `check_urdf` for URDF/Xacro changes).

3. **Update Memory Docs**:
   - Overwrite `~/arm_v2_ws/HANDOFF.md` with:
     - `Last Updated` (timestamp)
     - `Current Milestone`
     - `Last Commit`
     - `Files Changed`
     - `Verified Behavior`
     - `Known Issues / Blockers`
     - `Exact Next Step`
   - Update `~/arm_v2_ws/PROJECT_STATUS.md` if milestone status, hardware/software environment, or architecture decisions changed.

4. **Git Gate (Verify Before Push)**:
   - Check `git status` to verify `build/`, `install/`, `log/`, `__pycache__/`, `*.pyc`, `.DS_Store`, and `.env`/key files are ignored and untracked.
   - If verification **passed**: stage changes (`git add`), commit with a conventional message (`feat:`, `fix:`, `docs:`, `test:`), and run `git push`.
   - If verification **failed**: do **NOT** run `git push`. Log the exact failing command and full error/traceback under `Known Issues / Blockers` in `HANDOFF.md`.

5. **Output `PASTE TO MENTOR` Summary**:
   - End the response with a copy-pasteable fenced code block titled `PASTE TO MENTOR`.
   - Use **BRIEF** mode (5–8 bullet lines) for routine clean tasks unless the user asks for `"detailed"`.
   - Use **DETAILED** mode whenever there are errors, major architecture changes, simulation/hardware test results, or when `"detailed"` is requested (include exact config snippets, joint/kinematics parameters, full tracebacks if any, and build/test metrics).
