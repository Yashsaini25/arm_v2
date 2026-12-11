# Phase 1 Quantitative Benchmark Summary

## 1. Speed Profile & Physics Step A/B (Standard 3-Cylinder Sort)
| Profile | Gazebo `max_step_size` | Success | Wall Time (s) | Sim Time (s) | Effective RTF | Speedup vs Safe |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `safe` (baseline) | `0.001 s` | 3/3 | 147.46 | 143.57 | 0.974 | 1.00× |
| `fast` | `0.001 s` | 3/3 | 34.64 | 33.15 | 0.957 | 4.26× |
| `fast` (active) | `0.002 s` | 3/3 | 32.72 | 32.71 | 1.000 | 4.51× |

## 2. Experiment A: 25-Point Workspace Reachability Grid (`x ∈ [0.110..0.210]`, `y ∈ [-0.100..+0.100]`)
- **Full 25-Point Grid**: `4/25` (`16.0%`) full physical pick-and-place success; `4/25` (`16.0%`) IK-reachable.
- **Demo Table Subset (`x ∈ [0.117..0.207]`, `y ∈ [-0.090..+0.090]`)**: `2/9` (`22.2%`) success.
- **Classification Counts**: `SUCCESS=4`, `PLAN_FAIL=0`, `GRIP_OR_EXEC_FAIL=0`, `OUT_OF_REACH=21`.

## 3. Experiment B: Randomized Stress Test (5 Rounds × 3 Cylinders = 15 Picks)
- **Overall Physical Sorting Rate**: `15/15` (`100.0%`)
- **Cycle Time**: Mean `11.55s/pick` (Round mean: `34.65s` for 3 cylinders)
- **Bin Center Placement Error**: Mean `7.63 ± 0.69 mm` (Min `6.56 mm`, Max `9.12 mm`; bin cavity radius `37.0 mm`)

### Per-Stage Timing Breakdown
| Stage | Mean Plan + IK (s) | Mean Execution (s) | Mean Total (s) |
| :--- | :---: | :---: | :---: |
| `pre_grasp` | 0.021 | 1.240 | 1.260 |
| `approach` | 0.022 | 1.284 | 1.306 |
| `grasp` | 0.000 | 0.573 | 0.573 |
| `lift` | 0.021 | 1.316 | 1.337 |
| `transit` | 0.019 | 2.234 | 2.253 |
| `place` | 0.041 | 3.199 | 3.239 |
