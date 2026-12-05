# M0 harness self-check (GT passthrough)

reference: `m0_gt`; change = x / ref - 1; geo. mean over sequences both runs have

### ate6

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.043 |
| MH_02_easy | 0.000 | 0.046 |
| MH_03_medium | 0.000 | 0.036 |
| MH_04_difficult | 0.000 | 0.068 |
| MH_05_difficult | 0.000 | 0.069 |
| V1_01_easy | 0.000 | 0.019 |
| V1_02_medium | 0.000 | 0.018 |
| V1_03_difficult | 0.000 | 0.016 |
| V2_01_easy | 0.000 | 0.023 |
| V2_02_medium | 0.000 | 0.021 |
| V2_03_difficult | 0.000 | 0.020 |
| geo. mean change | - | - |

### rpe1_t50

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.909 |
| MH_02_easy | 0.000 | 0.924 |
| MH_03_medium | 0.000 | 0.976 (+9756500%) |
| MH_04_difficult | 0.000 | 0.986 |
| MH_05_difficult | 0.000 | 0.988 |
| V1_01_easy | 0.000 | 0.883 |
| V1_02_medium | 0.000 | 0.960 |
| V1_03_difficult | 0.000 | 0.852 |
| V2_01_easy | 0.000 | 0.843 |
| V2_02_medium | 0.000 | 0.878 |
| V2_03_difficult | 0.000 | 0.866 |
| geo. mean change | - | +9756500.0% (1) |

### rpe5_t50

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.758 |
| MH_02_easy | 0.000 | 0.841 |
| MH_03_medium | 0.000 | 0.795 |
| MH_04_difficult | 0.000 | 0.915 |
| MH_05_difficult | 0.000 | 0.904 |
| V1_01_easy | 0.000 | 0.496 |
| V1_02_medium | 0.000 | 0.519 |
| V1_03_difficult | 0.000 | 0.312 |
| V2_01_easy | 0.000 | 0.482 |
| V2_02_medium | 0.000 | 0.508 |
| V2_03_difficult | 0.000 | 0.511 |
| geo. mean change | - | - |

### rpe10_t50

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.435 |
| MH_02_easy | 0.000 | 0.543 |
| MH_03_medium | 0.000 | 0.599 |
| MH_04_difficult | 0.000 | 0.877 |
| MH_05_difficult | 0.000 | 0.840 |
| V1_01_easy | 0.000 | 0.232 |
| V1_02_medium | 0.000 | 0.278 |
| V1_03_difficult | 0.000 | 0.182 |
| V2_01_easy | 0.000 | 0.325 |
| V2_02_medium | 0.000 | 0.262 |
| V2_03_difficult | 0.000 | 0.227 |
| geo. mean change | - | - |

### rpe5_r50

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.000 |
| MH_02_easy | 0.000 | 0.000 |
| MH_03_medium | 0.000 | 0.000 |
| MH_04_difficult | 0.000 | 0.000 |
| MH_05_difficult | 0.000 | 0.000 |
| V1_01_easy | 0.000 | 0.000 |
| V1_02_medium | 0.000 | 0.000 |
| V1_03_difficult | 0.000 | 0.000 |
| V2_01_easy | 0.000 | 0.000 |
| V2_02_medium | 0.000 | 0.000 |
| V2_03_difficult | 0.000 | 0.000 |
| geo. mean change | - | - |

### rev_t50

| seq | `m0_gt` | `m0_gt_s101` |
|---|---|---|
| MH_01_easy | 0.000 | 0.002 |
| MH_02_easy | 0.000 | 0.002 |
| MH_03_medium | 0.000 | 0.005 |
| MH_04_difficult | 0.000 | 0.004 |
| MH_05_difficult | 0.000 | 0.004 |
| V1_01_easy | 0.000 | 0.006 |
| V1_02_medium | 0.000 | 0.004 |
| V1_03_difficult | 0.000 | 0.005 |
| V2_01_easy | 0.000 | 0.006 |
| V2_02_medium | 0.000 | 0.006 |
| V2_03_difficult | 0.000 | 0.005 |
| geo. mean change | - | - |

### stability (all run groups in the CSVs)

| group | runs | runs with reset | resets | coverage min / mean |
|---|---|---|---|---|
| `m0_gt` | 11 | 0 | 0 | 1.00 / 1.00 |
| `m0_gt.p` | 110 | 0 | 0 | 0.96 / 0.99 |
| `m0_gt_lo` | 14 | 0 | 0 | 0.99 / 1.00 |
| `m0_gt_s101` | 11 | 0 | 0 | 1.00 / 1.00 |

### timing (algorithm ms without image I/O, per frame p50 / p90 / max; keyframe p50; n_kf)

| run | seq | frame p50 | p90 | max | kf p50 | n_kf |
|---|---|---|---|---|---|---|
| `m0_gt` | MH_01_easy | 0.01 | 0.02 | 0.12 | 0.01 | 369 |
| `m0_gt` | MH_02_easy | 0.01 | 0.02 | 0.45 | 0.01 | 304 |
| `m0_gt` | MH_03_medium | 0.01 | 0.02 | 0.46 | 0.01 | 270 |
| `m0_gt` | MH_04_difficult | 0.01 | 0.02 | 1.49 | 0.01 | 204 |
| `m0_gt` | MH_05_difficult | 0.01 | 0.02 | 0.13 | 0.01 | 228 |
| `m0_gt` | V1_01_easy | 0.01 | 0.02 | 0.36 | 0.01 | 292 |
| `m0_gt` | V1_02_medium | 0.01 | 0.02 | 0.12 | 0.01 | 171 |
| `m0_gt` | V1_03_difficult | 0.01 | 0.02 | 1.54 | 0.01 | 215 |
| `m0_gt` | V2_01_easy | 0.01 | 0.01 | 1.46 | 0.01 | 228 |
| `m0_gt` | V2_02_medium | 0.01 | 0.01 | 0.36 | 0.01 | 235 |
| `m0_gt` | V2_03_difficult | 0.01 | 0.02 | 0.16 | 0.01 | 193 |
| `m0_gt_lo` | cafe1-1 | 0.01 | 0.01 | 0.12 | 0.01 | 171 |
| `m0_gt_lo` | cafe1-2 | 0.01 | 0.02 | 0.26 | 0.01 | 270 |
| `m0_gt_lo` | home1-1 | 0.01 | 0.01 | 0.48 | 0.01 | 459 |
| `m0_gt_lo` | home1-2 | 0.01 | 0.01 | 1.11 | 0.01 | 301 |
| `m0_gt_lo` | home1-3 | 0.01 | 0.01 | 9.94 | 0.01 | 265 |
| `m0_gt_lo` | home1-4 | 0.01 | 0.01 | 0.32 | 0.01 | 213 |
| `m0_gt_lo` | home1-5 | 0.01 | 0.01 | 1.07 | 0.01 | 78 |
| `m0_gt_lo` | office1-1 | 0.01 | 0.02 | 0.13 | 0.01 | 81 |
| `m0_gt_lo` | office1-2 | 0.01 | 0.01 | 0.07 | 0.01 | 90 |
| `m0_gt_lo` | office1-3 | 0.01 | 0.02 | 0.18 | 0.01 | 36 |
| `m0_gt_lo` | office1-4 | 0.01 | 0.02 | 0.08 | 0.01 | 87 |
| `m0_gt_lo` | office1-5 | 0.01 | 0.02 | 0.15 | 0.01 | 160 |
| `m0_gt_lo` | office1-6 | 0.01 | 0.02 | 1.46 | 0.01 | 108 |
| `m0_gt_lo` | office1-7 | 0.01 | 0.02 | 3.39 | 0.01 | 114 |
