# M7-3 DSP Profiling Report

root: `results/runs` | names: `^m7_idle_(ceres|f32|f32c)$` | SRAM budget: `512 KB` | DSP budget: `1 GOPS` (`1000 MOPS` @ 20 Hz frame / 5 Hz KF)

## Timing & Kernel Stats (per run, seq)

| run | seq | n_frames | n_ba | total p50/p90 (ms) | track p50/p90 (ms) | ba p50/p90/max (ms) | ba_iters mean/p90 | ba_dim p50/max | ba_arena p50/p90/max (KB) | pose_iters mean/p90 |
|---|---|---:|---:|---|---|---|---|---|---|---|
| `m7_idle_ceres` | V1_01_easy | 2912 | 332 | 9.51 / 196.42 | 0.00 / 3.88 | 155.50 / 195.63 / 298.70 | - | - | - | - |
| `m7_idle_f32` | V1_01_easy | 2912 | 338 | 8.84 / 121.73 | 0.00 / 2.13 | 52.69 / 62.87 / 112.90 | 6.4 / 7.0 | 186 / 240 | 1374.0 / 1479.0 / 1599.0 | 15.2 / 29.0 |
| `m7_idle_f32c` | V1_01_easy | 2912 | 338 | 8.91 / 127.36 | 0.00 / 2.12 | 58.44 / 69.14 / 95.33 | 6.4 / 7.0 | 186 / 240 | 1374.0 / 1479.0 / 1599.0 | 15.2 / 29.0 |
| `m7_idle_f32c` | V1_03_difficult | 2149 | 942 | 31.31 / 747.54 | 0.48 / 6.96 | 71.98 / 116.40 / 220.30 | 7.0 / 8.0 | 240 / 240 | 1352.0 / 1593.9 / 1694.0 | 29.7 / 66.0 |

## Timing & Kernel Aggregate (by run)

| run | seq | n_frames | n_ba | total p50/p90 (ms) | track p50/p90 (ms) | ba p50/p90/max (ms) | ba_iters mean/p90 | ba_dim p50/max | ba_arena p50/p90/max (KB) | pose_iters mean/p90 |
|---|---|---:|---:|---|---|---|---|---|---|---|
| `m7_idle_ceres` | ALL | 2912 | 332 | 9.51 / 196.42 | 0.00 / 3.88 | 155.50 / 195.63 / 298.70 | - | - | - | - |
| `m7_idle_f32` | ALL | 2912 | 338 | 8.84 / 121.73 | 0.00 / 2.13 | 52.69 / 62.87 / 112.90 | 6.4 / 7.0 | 186 / 240 | 1374.0 / 1479.0 / 1599.0 | 15.2 / 29.0 |
| `m7_idle_f32c` | ALL | 5061 | 1280 | 9.66 / 354.40 | 0.00 / 3.81 | 64.80 / 108.04 / 220.30 | 6.9 / 8.0 | 240 / 240 | 1363.0 / 1575.0 / 1694.0 | 21.4 / 52.0 |

## Phase Opcounts

### Per (run, seq)

| run | seq | ops_pose p50/p90 (Mops) | ops_ba_total p50/p90/max (Mops) | lin (%) | schur (%) | solve (%) | backsub (%) | eval (%) | imu (%) |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| `m7_idle_ceres` | V1_01_easy | - | - | - | - | - | - | - | - |
| `m7_idle_f32` | V1_01_easy | - | - | - | - | - | - | - | - |
| `m7_idle_f32c` | V1_01_easy | 0.482 / 1.112 | 84.77 / 99.08 / 121.22 | 10.9 | 74.7 | 5.4 | 3.0 | 3.8 | 2.2 |
| `m7_idle_f32c` | V1_03_difficult | 0.525 / 1.654 | 83.00 / 106.07 / 126.69 | 10.0 | 71.4 | 8.8 | 2.8 | 3.5 | 3.5 |

### Aggregate by run

| run | seq | ops_pose p50/p90 (Mops) | ops_ba_total p50/p90/max (Mops) | lin (%) | schur (%) | solve (%) | backsub (%) | eval (%) | imu (%) |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| `m7_idle_ceres` | ALL | - | - | - | - | - | - | - | - |
| `m7_idle_f32` | ALL | - | - | - | - | - | - | - | - |
| `m7_idle_f32c` | ALL | 0.490 / 1.468 | 83.61 / 104.84 / 126.69 | 10.3 | 72.3 | 7.9 | 2.8 | 3.6 | 3.1 |

## DSP Headroom Summary

### Per (run, seq)

| run | seq | arena_peak (KB) | sram_headroom (%) | sram | est_ba p50/p90 (ms) | pose_20Hz p50/p90 (MOPS) | ba_5Hz p50/p90 (MOPS) | total p50/p90 (MOPS) | dsp_util p90 (%) | dsp |
|---|---|---:|---:|---|---|---|---|---|---:|---|
| `m7_idle_ceres` | V1_01_easy | - | - | - | - | - | - | - | - | - |
| `m7_idle_f32` | V1_01_easy | 1599.0 | -212.3 | WARN | - | - | - | - | - | - |
| `m7_idle_f32c` | V1_01_easy | 1599.0 | -212.3 | WARN | 84.77 / 99.08 | 9.64 / 22.24 | 423.83 / 495.38 | 433.47 / 517.62 | 51.8 | PASS |
| `m7_idle_f32c` | V1_03_difficult | 1694.0 | -230.9 | WARN | 83.00 / 106.07 | 10.50 / 33.08 | 415.00 / 530.34 | 425.50 / 563.42 | 56.3 | PASS |

### Aggregate by run

| run | seq | arena_peak (KB) | sram_headroom (%) | sram | est_ba p50/p90 (ms) | pose_20Hz p50/p90 (MOPS) | ba_5Hz p50/p90 (MOPS) | total p50/p90 (MOPS) | dsp_util p90 (%) | dsp |
|---|---|---:|---:|---|---|---|---|---|---:|---|
| `m7_idle_ceres` | ALL | - | - | - | - | - | - | - | - | - |
| `m7_idle_f32` | ALL | 1599.0 | -212.3 | WARN | - | - | - | - | - | - |
| `m7_idle_f32c` | ALL | 1694.0 | -230.9 | WARN | 83.61 / 104.84 | 9.80 / 29.36 | 418.05 / 524.21 | 427.84 / 553.57 | 55.4 | PASS |
