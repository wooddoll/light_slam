# Parameter Sweep Report (`sweep_20261221`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UAV Sweep Results (12 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| combo | `combo_b` | 16 | 0 | 5 | 0.953 | 0.1026 | 0.0550 | 3.57 | 2.57 | 0.069 | 0/264 | 14.3 | 0.770 | `--set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1` |
| desc_dist | `dd15` | 16 | 0 | 6 | 0.949 | 0.0880 | 0.0581 | 3.99 | 2.45 | 0.064 | 0/305 | 14.7 | 0.797 | `--set map.desc_dist_ratio=1.5` |
| combo | `combo_a` | 16 | 0 | 6 | 0.949 | 0.0880 | 0.0581 | 3.99 | 2.45 | 0.064 | 0/305 | 15.2 | 0.801 | `--set map.desc_dist_ratio=1.5 --set reloc.query_levels=8` |
| desc_dist | `dd22` | 16 | 0 | 8 | 0.945 | 0.0909 | 0.0569 | 3.47 | 2.17 | 0.073 | 0/256 | 14.9 | 0.856 | `--set map.desc_dist_ratio=2.2` |
| desc_dist | `dd18` | 16 | 0 | 7 | 0.951 | 0.1053 | 0.0644 | 4.11 | 2.75 | 0.064 | 0/233 | 16.4 | 0.940 | `--set map.desc_dist_ratio=1.8` |
| combo | `combo_c` | 16 | 0 | 8 | 0.946 | 0.1088 | 0.0598 | 3.44 | 2.69 | 0.076 | 2/155 | 14.7 | 0.942 | `--set map.desc_dist_ratio=1.5 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1 --set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20` |
| kf_decouple | `kfdc1` | 16 | 0 | 7 | 0.944 | 0.1274 | 0.0784 | 3.70 | 2.45 | 0.083 | 0/176 | 14.5 | 0.949 | `--set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20` |
| reloc_query | `rq6` | 16 | 0 | 6 | 0.953 | 0.1295 | 0.0677 | 3.92 | 3.09 | 0.081 | 0/290 | 15.1 | 0.964 | `--set reloc.query_levels=6` |
| reloc_query | `rq8` | 16 | 0 | 6 | 0.953 | 0.1295 | 0.0677 | 3.92 | 3.09 | 0.081 | 0/290 | 15.1 | 0.965 | `--set reloc.query_levels=8` |
| baseline | `base` | 16 | 0 | 6 | 0.953 | 0.1295 | 0.0677 | 3.92 | 3.09 | 0.081 | 0/290 | 19.7 | 1.000 | `(baseline)` |
| merge_sim3 | `sim3m` | 16 | 0 | 7 | 0.951 | 0.1326 | 0.0663 | 3.95 | 3.18 | 0.077 | 1/255 | 16.2 | 1.041 | `--set submap.merge_sim3=1` |
| cell_protect | `cprot` | 16 | 0 | 6 | 0.955 | 0.1370 | 0.0701 | 4.36 | 3.47 | 0.078 | 0/294 | 15.4 | 1.044 | `--set kfcull.cell_protect=1` |

### UAV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- **combo** → `combo_b` (`--set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1`): rst `6→5`, ate6 `0.1295→0.1026`, rpe1 `3.92→3.57%`, ms `19.7→14.3` (score 0.770)
- **desc_dist** → `dd15` (`--set map.desc_dist_ratio=1.5`): rst `6→6`, ate6 `0.1295→0.0880`, rpe1 `3.92→3.99%`, ms `19.7→14.7` (score 0.797)
- **reloc_query** → `rq6` (`--set reloc.query_levels=6`): rst `6→6`, ate6 `0.1295→0.1295`, rpe1 `3.92→3.92%`, ms `19.7→15.1` (score 0.964)

**후보 결합 테스트 명령 (UAV):**
```bash
docker/run.sh "scripts/run_set.sh uav_combo --seqs uav -j 4 -- --config /light_slam/config/uav_imu_mono.cfg --set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1 --set map.desc_dist_ratio=1.5 --set reloc.query_levels=6"
```

## UGV Sweep Results (18 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| merge_sim3 | `rl2_sim3m` | 16 | 0 | 40 | 0.876 | 0.0635 | 0.0380 | 7.64 | 5.11 | 0.110 | 10/261 | 7.8 | 0.853 | `--set reloc.lost=2 --set submap.merge_sim3=1` |
| merge_sim3 | `sim3m` | 16 | 0 | 41 | 0.876 | 0.0640 | 0.0394 | 7.61 | 5.24 | 0.269 | 14/208 | 7.0 | 0.894 | `--set submap.merge_sim3=1` |
| reloc_lost | `rl2` | 16 | 0 | 42 | 0.872 | 0.0624 | 0.0381 | 7.53 | 4.94 | 0.110 | 4/284 | 7.3 | 0.926 | `--set reloc.lost=2` |
| baseline | `base` | 16 | 0 | 43 | 0.872 | 0.0635 | 0.0399 | 7.53 | 5.24 | 0.269 | 14/327 | 7.6 | 1.000 | `(baseline)` |
| reloc_query | `rq8` | 16 | 0 | 45 | 0.871 | 0.0626 | 0.0381 | 7.64 | 4.94 | 0.084 | 12/234 | 6.9 | 1.074 | `--set reloc.query_levels=8` |
| floor_cprot | `floor_cprot` | 16 | 0 | 45 | 0.874 | 0.0739 | 0.0554 | 7.71 | 5.27 | 0.391 | 7/225 | 7.0 | 1.161 | `--set floor.filter=1 --set kfcull.cell_protect=1` |
| floor_filter | `floor` | 16 | 0 | 45 | 0.870 | 0.0708 | 0.0581 | 9.53 | 5.41 | 0.706 | 5/210 | 6.9 | 1.206 | `--set floor.filter=1` |
| wheel_rel | `wrel_ad` | 16 | 0 | 47 | 0.868 | 0.0748 | 0.0454 | 9.19 | 5.34 | 0.697 | 2/173 | 7.6 | 1.332 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02` |
| cell_protect | `cprot` | 16 | 0 | 54 | 0.869 | 0.0641 | 0.0411 | 7.67 | 5.22 | 0.272 | 7/352 | 7.3 | 1.552 | `--set kfcull.cell_protect=1` |
| combo | `combo_1` | 16 | 0 | 53 | 0.872 | 0.0735 | 0.0554 | 7.71 | 5.27 | 0.256 | 8/254 | 7.1 | 1.560 | `--set floor.filter=1 --set kfcull.cell_protect=1 --set reloc.query_levels=8 --set submap.merge_sim3=1` |
| combo | `combo_3` | 16 | 1 | 42 | 0.874 | 0.0639 | 0.0415 | 8.01 | 5.07 | 0.097 | 3/304 | 7.2 | 0.954 | `--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.02 --set wheel.rel_sigma_k=0.025 --set wheel.rel_span=4 --set reloc.lost=2 --set reloc.query_levels=8 --set submap.merge_sim3=1` |
| desc_dist | `dd18` | 16 | 1 | 44 | 0.868 | 0.0620 | 0.0377 | 7.16 | 4.64 | 0.129 | 8/388 | 7.0 | 0.994 | `--set map.desc_dist_ratio=1.8` |
| combo | `combo_2` | 16 | 1 | 44 | 0.874 | 0.0752 | 0.0502 | 9.04 | 5.60 | 0.226 | 12/249 | 6.9 | 1.175 | `--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2 --set reloc.query_levels=8 --set submap.merge_sim3=1` |
| wheel_rel | `wrel_sp3` | 16 | 1 | 47 | 0.865 | 0.0671 | 0.0462 | 8.03 | 4.74 | 0.634 | 0/183 | 6.9 | 1.206 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=3` |
| wheel_rel | `wrel_sp4_s15` | 16 | 1 | 52 | 0.870 | 0.0662 | 0.0445 | 7.53 | 4.70 | 0.298 | 0/334 | 7.2 | 1.439 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=4` |
| floor_filter | `floor_m10_t08` | 16 | 1 | 52 | 0.870 | 0.0645 | 0.0388 | 8.55 | 5.18 | 0.382 | 2/129 | 6.8 | 1.473 | `--set floor.filter=1 --set floor.margin=0.10 --set floor.tol=0.08` |
| wheel_rel | `wrel_sp4_s20` | 16 | 1 | 54 | 0.871 | 0.0693 | 0.0458 | 7.63 | 5.02 | 0.280 | 8/288 | 7.3 | 1.576 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.02 --set wheel.rel_sigma_k=0.025 --set wheel.rel_span=4` |
| wheel_rel | `wrel_sp2` | 16 | 1 | 54 | 0.872 | 0.0714 | 0.0489 | 8.36 | 5.22 | 0.087 | 2/403 | 6.8 | 1.611 | `--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2` |

### UGV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- **merge_sim3** → `rl2_sim3m` (`--set reloc.lost=2 --set submap.merge_sim3=1`): rst `43→40`, ate6 `0.0635→0.0635`, rpe1 `7.53→7.64%`, ms `7.6→7.8` (score 0.853)
- **reloc_lost** → `rl2` (`--set reloc.lost=2`): rst `43→42`, ate6 `0.0635→0.0624`, rpe1 `7.53→7.53%`, ms `7.6→7.3` (score 0.926)

**후보 결합 테스트 명령 (UGV):**
```bash
docker/run.sh "scripts/run_set.sh ugv_combo --seqs ugv -j 4 -- --config /light_slam/config/ugv_wheel_imu_mono.cfg --set reloc.lost=2 --set submap.merge_sim3=1 --set reloc.lost=2"
```

