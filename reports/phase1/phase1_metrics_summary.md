# Phase 1 Quantitative Benchmark Summary (Option 2 Expanded Workspace + Progressive Pitch)

## 1. 3-Stage Workspace Evolution
| Stage | Workcell Layout | Radial Span (`r`) | Angular Sweep (`θ`) | Pitch Compensation | Usable Pickup Area | Gain vs Pedestal | Gain vs Opt 1 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **1. Original 6 cm Pedestal** | `6 cm` table (`0.09 × 0.18 m`), `base_link` at `z=50 mm` | `165–183 mm` (`18 mm`) | `±27°` (`54°`) | Fixed `0°` | `29.5 cm²` | `1.00×` | `0.23×` |
| **2. Option 1 Flat Mat Vertical** | `0.55 × 0.48 m` sheet (`3` wings `90×90 mm` bins) | `125–200 mm` (`75 mm`) | `[-24°, +36°]` (`60°`) | `+10°` at `125 mm` → `0°` at `≥190 mm` | `127.6 cm²` | `4.32×` | `1.00×` |
| **3. Option 2 Flat Mat Expanded + Progressive Pitch** | `0.62 × 0.60 m` sheet, **compact `76×76 mm` left-wing cluster** | `125–260 mm` (`135 mm`) | `[-50°, +50°]` (`100°`) | `+10°` (`≤125`) → `0°` (`185`) → `-10°` (`260 mm`) + axis `LIN` | **`453.6 cm²`** | **`15.37×`** | **`3.55×`** |

- **Compact Left-Wing Bin Cluster (`76 × 76 × 55 mm`, `64 × 64 mm` cavity)**: `bin_red=(0.036, 0.228)`, `bin_green=(-0.008, 0.145)`, `bin_blue=(-0.056, 0.228)`. Clustering all 3 bins on the left wing (`+80°..+102°`) eliminates right-wing collisions and opens `-50°..+50°` (`100°` contiguous arc).
- **Multi-Object Clearance Rule**: Targets sorted by **ascending radius `r`** so front-row cylinders clear before rear tilted picks (`r > 185 mm`); `--count 6` uses dual diagonal drop slots (`±15 mm`) inside each `64 × 64 mm` cavity.

## 2. Speed Profile & Gazebo Step-Size A/B (Standard 3-Cylinder Sort)
| Profile | Layout | Gazebo `max_step_size` | Success | Wall Time (s) | Sim Time (s) | Effective RTF | Speedup vs Safe |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `safe` (baseline) | Pedestal | `0.001 s` | 3/3 | 147.46 | 143.57 | 0.974 | 1.00× |
| `fast` | Pedestal | `0.002 s` | 3/3 | 32.72 | 32.71 | 1.000 | 4.51× |
| `fast` | Option 1 Flat | `0.002 s` | 3/3 | 31.95 | 31.84 | 0.997 | 4.62× |
| **`fast` (Option 2 active)** | **Option 2 Flat** | `0.002 s` | **3/3** | **47.97** | **47.97** | **1.000** | **3.07×** |

## 3. Experiment A: Expanded Workspace Boundary Grid (25 Points, `x ∈ [0.095..0.255]`, `y ∈ [-0.160..+0.160]`)
- **IK-Reachable Grid Reliability**: `21/21` (`100.0%`) of IK-reachable points succeeded; `4/25` outside 5-DOF reach envelope, `0` plan/grip failures.
- **Classification Counts**: `SUCCESS=21`, `PLAN_FAIL=0`, `GRIP_OR_EXEC_FAIL=0`, `OUT_OF_REACH=4`.

## 4. Experiment B: Expanded Flat Workcell Stress Test (5 Randomized Rounds × 3 Cylinders = 15 Picks)
- **Overall Physical Sorting Rate**: **`15/15`** (`100.0%`)
- **Cycle Time**: Mean `20.51s/pick` (Round mean: `61.59s` for 3 cylinders)
- **Bin Center Placement Error**: Mean **`5.77 ± 2.70 mm`** (Min `2.75 mm`, Max `10.94 mm`; bin cavity radius `32.0 mm`)

## 5. Experiment C: 6-Cylinder Simultaneous Multi-Object Clearance Test (`--count 6`)
- **Overall 6-Cylinder Sorting Rate**: **`12/12`** (`100.0%` across 2 full 6-cylinder rounds)
- **Slot Placement Error**: Mean `6.15 ± 3.92 mm` (Max `18.49 mm`)
  - Round 1 (`2row_canonical`): **`6/6`** sorted in `119.05s` (`19.84s/pick`)
  - Round 2 (`random_6cyl`): **`6/6`** sorted in `116.20s` (`19.37s/pick`)

### Combined Reachable Reliability (Exp A IK-Reachable + Exp B + Exp C)
- **`48/48` (`100.0%`)** total reachable picks across the expanded `453.6 cm²` workspace.

### Per-Stage Timing Breakdown (Experiment B)
| Stage | Mean Plan + IK (s) | Mean Execution (s) | Mean Total (s) |
| :--- | :---: | :---: | :---: |
| `pre_grasp` | 0.101 | 2.082 | 2.182 |
| `approach` | 0.139 | 3.817 | 3.956 |
| `grasp` | 0.000 | 0.751 | 0.751 |
| `lift` | 0.098 | 3.071 | 3.169 |
| `transit` | 0.097 | 3.257 | 3.354 |
| `place` | 0.107 | 3.464 | 3.571 |
