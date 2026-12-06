# M2 perturbation set (offsets 0-4 x drop seeds 1,2, 5% frame drops; collapse = sdrift90 > 30%)

Runs: `d_base` M1 ORB; `p_gL3` GFTT 3 levels (c_gL3 config); `p_gL3ng` same without gyro prediction; `p_gs0` p_gL3 + `tri.starve_points=0`; `d_o3t` M1 + ORB-SLAM3 triangulation parameters (neighbours 30, ratio 0.6, baseline 0.01, no starved mode).

| config | seq | runs | resets (runs w/ reset) | collapse sdrift90>30% | sdrift90 p50 / max | ATE p50 | RPE1 p50 | RPE10 p50 | rev p50 | cov min |
|---|---|---|---|---|---|---|---|---|---|---|
| `d_base.p` | MH_03_medium | 10 | 1 (1) | 0 | 3.7 / 14.5 | 0.289 | 4.09 | 2.70 | 0.195 | 0.86 |
| `p_gL3.p` | MH_03_medium | 10 | 8 (4) | 0 | 2.2 / 2.9 | 0.101 | 3.47 | 2.11 | 0.051 | 0.98 |
| `p_gs0.p` | MH_03_medium | 10 | 12 (6) | 0 | 2.1 / 3.1 | 0.102 | 3.32 | 2.12 | 0.054 | 0.98 |
| `d_base.p` | MH_05_difficult | 10 | 0 (0) | 0 | 6.1 / 7.4 | 0.187 | 4.56 | 2.38 | 0.138 | 0.98 |
| `p_gL3.p` | MH_05_difficult | 10 | 10 (10) | 0 | 3.4 / 4.7 | 0.144 | 2.65 | 1.33 | 0.064 | 0.97 |
| `p_gs0.p` | MH_05_difficult | 10 | 10 (10) | 0 | 4.1 / 6.0 | 0.141 | 2.73 | 1.48 | 0.066 | 0.97 |
| `d_base.p` | V1_02_medium | 10 | 10 (9) | 6 | 34.7 / 76.9 | 0.857 | 22.31 | 6.01 | 0.914 | 0.84 |
| `d_o3t.p` | V1_02_medium | 10 | 9 (6) | 7 | 73.6 / 82.2 | 1.341 | 40.99 | 12.00 | 0.922 | 0.86 |
| `p_gL3.p` | V1_02_medium | 10 | 5 (5) | 0 | 5.4 / 14.4 | 0.146 | 4.48 | 1.47 | 0.130 | 0.94 |
| `p_gL3ng.p` | V1_02_medium | 10 | 8 (7) | 0 | 4.5 / 8.5 | 0.101 | 4.05 | 1.38 | 0.067 | 0.94 |
| `p_gs0.p` | V1_02_medium | 10 | 4 (4) | 0 | 5.8 / 8.6 | 0.124 | 4.54 | 1.49 | 0.114 | 0.94 |
| `d_base.p` | V1_03_difficult | 10 | 23 (10) | 2 | 13.0 / 64.7 | 0.381 | 9.97 | 3.48 | 0.656 | 0.81 |
| `d_o3t.p` | V1_03_difficult | 10 | 22 (10) | 5 | 43.8 / 94.3 | 0.446 | 14.05 | 5.45 | 0.505 | 0.83 |
| `p_gL3.p` | V1_03_difficult | 10 | 33 (10) | 8 | 73.2 / 92.6 | 1.020 | 38.98 | 12.13 | 0.816 | 0.85 |
| `p_gL3ng.p` | V1_03_difficult | 10 | 41 (10) | 9 | 78.1 / 92.3 | 0.628 | 19.73 | 7.99 | 0.837 | 0.82 |
| `p_gs0.p` | V1_03_difficult | 10 | 40 (10) | 0 | 5.2 / 14.2 | 0.182 | 5.99 | 2.85 | 0.079 | 0.79 |
