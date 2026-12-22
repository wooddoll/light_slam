# Parameter Sweep Report (`sweep_20261222_ab`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UAV Sweep Results (8 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 16 | 0 | 5 | 0.953 | 0.1026 | 0.0550 | 3.57 | 2.57 | 0.069 | 0/399 | 14.8 | 1.000 | `(baseline)` |
| klt_obs | `klt_obs2` | 16 | 0 | 5 | 0.949 | 0.1143 | 0.0763 | 3.75 | 2.81 | 0.077 | 0/380 | 15.1 | 1.080 | `--set klt.obs_prefer=2` |
| local_kf | `lkf50` | 16 | 0 | 6 | 0.954 | 0.1069 | 0.0533 | 3.61 | 2.71 | 0.078 | 0/502 | 15.2 | 1.084 | `--set track.local_kf_cap=50` |
| local_kf | `lkf30` | 16 | 0 | 7 | 0.947 | 0.1068 | 0.0596 | 3.60 | 2.58 | 0.072 | 0/541 | 14.6 | 1.117 | `--set track.local_kf_cap=30` |
| local_kf | `lkf80` | 16 | 0 | 7 | 0.953 | 0.1041 | 0.0499 | 3.59 | 2.78 | 0.067 | 0/420 | 16.5 | 1.140 | `--set track.local_kf_cap=80` |
| combo | `lkf50_f2` | 16 | 0 | 7 | 0.949 | 0.1149 | 0.0726 | 3.83 | 2.77 | 0.110 | 0/490 | 14.9 | 1.183 | `--set track.local_kf_cap=50 --set fuse.second_nbrs=2` |
| fuse | `fuse2` | 16 | 0 | 8 | 0.948 | 0.1015 | 0.0621 | 3.89 | 2.81 | 0.070 | 0/458 | 15.5 | 1.194 | `--set fuse.second_nbrs=2` |
| klt_obs | `klt_obs4` | 16 | 0 | 9 | 0.953 | 0.1136 | 0.0519 | 4.18 | 2.85 | 0.064 | 0/441 | 15.7 | 1.316 | `--set klt.obs_prefer=4` |

### UAV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

## UGV Sweep Results (7 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 16 | 0 | 40 | 0.876 | 0.0635 | 0.0380 | 7.64 | 5.11 | 0.110 | 10/261 | 7.5 | 1.000 | `(baseline)` |
| klt_obs | `klt_obs4` | 16 | 0 | 43 | 0.873 | 0.0625 | 0.0362 | 7.51 | 5.07 | 0.361 | 19/294 | 7.0 | 1.128 | `--set klt.obs_prefer=4` |
| floor_reval | `floor_fix` | 16 | 0 | 46 | 0.874 | 0.0673 | 0.0441 | 9.14 | 5.32 | 0.439 | 15/261 | 9.1 | 1.413 | `--set floor.filter=1 --set kfcull.cell_protect=1` |
| local_kf | `lkf30` | 16 | 0 | 51 | 0.871 | 0.0649 | 0.0441 | 7.42 | 5.33 | 0.375 | 6/353 | 7.8 | 1.567 | `--set track.local_kf_cap=30` |
| combo | `floor_wsp2` | 16 | 0 | 51 | 0.869 | 0.0689 | 0.0341 | 8.28 | 4.49 | 0.390 | 17/401 | 9.6 | 1.623 | `--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2` |
| klt_obs | `klt_obs2` | 16 | 1 | 47 | 0.888 | 0.0758 | 0.0496 | 8.38 | 5.50 | 0.238 | 14/254 | 7.0 | 1.457 | `--set klt.obs_prefer=2` |
| wheel_reval | `wrel_sp2` | 16 | 1 | 48 | 0.873 | 0.0732 | 0.0508 | 8.36 | 5.22 | 0.217 | 4/296 | 7.7 | 1.494 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2` |

### UGV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

