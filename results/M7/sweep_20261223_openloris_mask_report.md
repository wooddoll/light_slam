# Parameter Sweep Report (`sweep_20261223_openloris_mask`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UGV Sweep Results (20 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 14 | 0 | 6 | 0.876 | 0.0544 | 0.0314 | 7.64 | 5.42 | - | 0/19 | 7.5 | 1.000 | `(baseline)` |
| kb4_mask | `m128` | 14 | 1 | 4 | 0.896 | 0.0676 | 0.0475 | 8.53 | 5.55 | - | 0/18 | 10.0 | 1.082 | `--set cam.kb4_max_r=1.28` |
| klt_revive | `m122_rev1_r05` | 14 | 1 | 9 | 0.852 | 0.0672 | 0.0390 | 7.30 | 4.83 | - | 0/15 | 15.3 | 1.367 | `--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.5` |
| klt_revive | `m122_rev1` | 14 | 1 | 7 | 0.846 | 0.0779 | 0.0427 | 7.62 | 5.57 | - | 0/15 | 15.7 | 1.391 | `--set cam.kb4_max_r=1.22 --set klt.revive=1` |
| desc_reloc | `m122_dd18_rq8` | 14 | 2 | 7 | 0.853 | 0.0639 | 0.0405 | 8.08 | 5.12 | - | 0/14 | 7.9 | 1.131 | `--set cam.kb4_max_r=1.22 --set map.desc_dist_ratio=1.8 --set reloc.query_levels=8` |
| cell_protect | `m122_cprot` | 14 | 2 | 7 | 0.843 | 0.0644 | 0.0453 | 8.40 | 5.01 | - | 0/13 | 7.6 | 1.135 | `--set cam.kb4_max_r=1.22 --set kfcull.cell_protect=1` |
| bearing_only | `m122_bo` | 14 | 2 | 7 | 0.837 | 0.0599 | 0.0552 | 8.36 | 5.52 | - | 0/11 | 9.2 | 1.152 | `--set cam.kb4_max_r=1.22 --set tri.bearing_only=1` |
| svo_align | `m122_svo` | 14 | 2 | 8 | 0.847 | 0.0628 | 0.0371 | 7.82 | 5.47 | - | 0/17 | 7.7 | 1.174 | `--set cam.kb4_max_r=1.22 --set track.svo_align=2` |
| klt_pred | `m122_pred_dist` | 14 | 2 | 7 | 0.841 | 0.0706 | 0.0455 | 8.08 | 5.31 | - | 0/8 | 7.3 | 1.176 | `--set cam.kb4_max_r=1.22 --set klt.pred_distort=1` |
| kf_decouple | `m122_kfdc` | 14 | 2 | 6 | 0.848 | 0.0769 | 0.0477 | 8.23 | 5.39 | - | 0/12 | 7.2 | 1.178 | `--set cam.kb4_max_r=1.22 --set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20` |
| combo | `m122_combo_b` | 14 | 2 | 7 | 0.855 | 0.0702 | 0.0462 | 9.33 | 4.77 | - | 0/11 | 7.7 | 1.201 | `--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4 --set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1` |
| klt_obs | `m122_kobs2` | 14 | 2 | 7 | 0.866 | 0.0811 | 0.0403 | 7.18 | 4.88 | - | 0/6 | 7.4 | 1.209 | `--set cam.kb4_max_r=1.22 --set klt.obs_prefer=2` |
| wheel_rel | `m122_wsp3` | 14 | 2 | 7 | 0.856 | 0.0735 | 0.0404 | 7.37 | 5.25 | - | 0/13 | 9.6 | 1.216 | `--set cam.kb4_max_r=1.22 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=3` |
| floor | `m122_floor` | 14 | 2 | 6 | 0.852 | 0.0706 | 0.0378 | 7.93 | 5.62 | - | 0/11 | 13.5 | 1.255 | `--set cam.kb4_max_r=1.22 --set floor.filter=1 --set kfcull.cell_protect=1` |
| wheel_rel | `m122_wsp2` | 14 | 2 | 7 | 0.852 | 0.0738 | 0.0421 | 8.27 | 5.83 | - | 0/14 | 9.6 | 1.270 | `--set cam.kb4_max_r=1.22 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2` |
| kb4_mask | `m115` | 14 | 2 | 7 | 0.874 | 0.0710 | 0.0473 | 7.49 | 5.41 | - | 0/17 | 15.0 | 1.316 | `--set cam.kb4_max_r=1.15` |
| combo | `m122_combo_a` | 14 | 2 | 7 | 0.856 | 0.0859 | 0.0557 | 9.57 | 5.69 | - | 0/5 | 7.6 | 1.356 | `--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4 --set floor.filter=1 --set kfcull.cell_protect=1` |
| kb4_mask | `m122` | 14 | 2 | 8 | 0.853 | 0.0674 | 0.0411 | 8.47 | 5.47 | - | 0/16 | 14.2 | 1.357 | `--set cam.kb4_max_r=1.22` |
| klt_revive | `m122_rev1_r04` | 14 | 2 | 8 | 0.853 | 0.0700 | 0.0434 | 7.57 | 5.28 | - | 0/7 | 15.8 | 1.374 | `--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4` |
| two_tier | `m122_tier` | 14 | 2 | 11 | 0.867 | 0.0844 | 0.0331 | 7.84 | 5.63 | - | 0/9 | 5.2 | 1.438 | `--set cam.kb4_max_r=1.22 --set map.two_tier=1` |

### UGV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

