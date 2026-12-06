# Per-frame cost on an idle machine (2026-12-07 06:00, one run at a time, i5-6500)

`t_m1` M1 defaults, `t_m2` config/m2_gftt.cfg. total = algorithm ms without image I/O; front = orb (ORB or GFTT+BRIEF) + KLT pyramid + KLT + tracking; local mapping averaged over all frames and per keyframe.

| run | seq | frames | KF | mean total ms | p50 | p90 | max | front mean (orb+klt+pyr+track) | local mapping mean per frame | lm per KF p50 |
|---|---|---|---|---|---|---|---|---|---|---|
| t_m1 | V1_02 | 1710 | 573 | 93.5 | 18.5 | 292.6 | 491 | 17.1 | 76.3 | 230 |
| t_m2 | V1_02 | 1710 | 481 | 64.3 | 9.4 | 218.1 | 476 | 15.2 | 49.1 | 150 |
| t_m1 | MH_03 | 2700 | 630 | 99.5 | 20.5 | 358.4 | 771 | 19.3 | 80.1 | 323 |
| t_m2 | MH_03 | 2700 | 450 | 77.5 | 9.2 | 321.0 | 1325 | 13.2 | 64.2 | 331 |
| t_m1 | V2_02 | 2348 | 1142 | 283.3 | 23.5 | 1016.0 | 1534 | 18.2 | 265.0 | 374 |
| t_m2 | V2_02 | 2348 | 744 | 181.2 | 9.4 | 742.3 | 2305 | 16.4 | 164.7 | 306 |
