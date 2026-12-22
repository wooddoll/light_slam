# Parameter Sweep Report (`sweep_20261222_revive`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UGV Sweep Results (6 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 16 | 0 | 40 | 0.876 | 0.0635 | 0.0380 | 7.64 | 5.11 | 0.110 | 10/261 | 7.5 | 1.000 | `(baseline)` |
| klt_revive | `rev1_r05` | 16 | 0 | 48 | 0.887 | 0.0760 | 0.0506 | 6.90 | 4.88 | 0.490 | 3/230 | 8.9 | 1.473 | `--set klt.revive=1 --set map.close_ratio=0.5` |
| klt_revive | `rev1_r04_m06` | 16 | 0 | 50 | 0.887 | 0.0656 | 0.0437 | 8.01 | 4.83 | 0.170 | 18/260 | 7.0 | 1.505 | `--set klt.revive=1 --set map.close_ratio=0.4 --set map.close_m=0.6` |
| klt_revive | `rev1_r04` | 16 | 1 | 39 | 0.898 | 0.0781 | 0.0620 | 7.38 | 5.42 | 0.598 | 10/210 | 12.0 | 1.137 | `--set klt.revive=1 --set map.close_ratio=0.4` |
| klt_revive | `rev1` | 16 | 1 | 41 | 0.880 | 0.0741 | 0.0527 | 7.32 | 5.19 | 0.335 | 9/161 | 10.3 | 1.165 | `--set klt.revive=1` |
| klt_revive | `rev1_r03` | 16 | 1 | 42 | 0.883 | 0.0799 | 0.0438 | 7.15 | 4.88 | 0.393 | 18/179 | 13.3 | 1.295 | `--set klt.revive=1 --set map.close_ratio=0.3` |

### UGV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

