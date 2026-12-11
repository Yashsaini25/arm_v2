# Phase 1 Quantitative Benchmark Summary (Option 1 Unified Flat Workcell)

## 1. Before vs. After Workspace Geometry & Area Expansion
| Configuration | Baseplate / Table | Radial Span (`r`) | Angular Sweep (`θ`) | Pitch Compensation | Usable Pickup Area | Area Gain |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Before (Raised Pedestal)** | `6 cm` table (`0.09 × 0.18 m`), `base_link` at `z=50 mm` | `165–183 mm` (`18 mm`) | `±27°` (`54°`) | Fixed `0°` | `29.5 cm²` | `1.00×` |
| **After (Unified Flat Workcell Mat)** | `0.55 × 0.48 × 0.01 m` sheet, all flush at `z=10 mm` | `125–200 mm` (`75 mm`) | `[-24°, +36°]` (`60°`) | `+10°` at `125 mm` → `0°` at `≥190 mm` | **`127.6 cm²`** | **`4.32×`** |

- **Kinematic Limits Bounding the Flat Envelope**: Inner cutoff (`r_min = 120–125 mm`) is bounded by `joint_3` folding toward `+0.93 rad` (`limit +1.309`) & wrist-base clearance; outer cutoff (`r_max = 200 mm`) is bounded by `pre_grasp` (`z = 0.095 m`) horizontal extension; right angular edge (`-24°` pickup boundary, `-60°` bin edge) is bounded by `joint_1` `+1.5708 rad` offset (`+24°` mount twist).

## 2. Speed Profile & Gazebo Step-Size A/B (Standard 3-Cylinder Sort)
| Profile | Layout | Gazebo `max_step_size` | Success | Wall Time (s) | Sim Time (s) | Effective RTF | Speedup vs Safe |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `safe` (baseline) | Pedestal | `0.001 s` | 3/3 | 147.46 | 143.57 | 0.974 | 1.00× |
| `fast` | Pedestal | `0.001 s` | 3/3 | 34.64 | 33.15 | 0.957 | 4.26× |
| `fast` | Pedestal | `0.002 s` | 3/3 | 32.72 | 32.71 | 1.000 | 4.51× |
| **`fast` (Option 1 active)** | **Flat Workcell** | `0.002 s` | **3/3** | **31.95** | **31.84** | **0.997** | **4.62×** |

## 3. Experiment A: Workspace Boundary Discovery (25-Point Flat Grid, `x ∈ [0.105..0.205]`, `y ∈ [-0.080..+0.080]`)
- **Workspace Boundary Discovery**: `17/19` (`89%`) of IK-reachable points succeeded; `6/25` outside physical 5-DOF vertical-grasp envelope, `2` plan/grip failures (`17/25` = `68.0%` of raw rectangular box).
- **Combined Reachable Reliability (Exp A + Exp B)**: **`32/34` (`94%`)** total reachable picks across the continuous `r = 125–200 mm` arc.
- **Classification Counts**: `SUCCESS=17`, `PLAN_FAIL=2`, `GRIP_OR_EXEC_FAIL=0`, `OUT_OF_REACH=6`.

## 4. Experiment B: Expanded Flat Workcell Stress Test (5 Randomized Rounds × 3 Cylinders = 15 Picks)
- **Overall Physical Sorting Rate**: `15/15` (`100.0%`)
- **Cycle Time**: Mean `10.34s/pick` (Round mean: `31.03s` for 3 cylinders)
- **Bin Center Placement Error**: Mean `11.30 ± 7.33 mm` (Min `3.38 mm`, Max `25.03 mm`; bin cavity radius `37.0 mm`)

### Per-Stage Timing Breakdown
| Stage | Mean Plan + IK (s) | Mean Execution (s) | Mean Total (s) |
| :--- | :---: | :---: | :---: |
| `pre_grasp` | 0.024 | 1.211 | 1.236 |
| `approach` | 0.022 | 1.218 | 1.240 |
| `grasp` | 0.000 | 0.586 | 0.586 |
| `lift` | 0.020 | 1.215 | 1.235 |
| `transit` | 0.024 | 2.214 | 2.238 |
| `place` | 0.028 | 2.016 | 2.044 |
