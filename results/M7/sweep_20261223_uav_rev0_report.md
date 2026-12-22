# Parameter Sweep Report (`sweep_20261223_uav_rev0`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UAV Sweep Results (2 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 16 | 0 | 5 | 0.953 | 0.1026 | 0.0550 | 3.57 | 2.57 | 0.069 | 0/399 | 14.8 | 1.000 | `(baseline)` |
| klt_revive | `rev0` | 16 | 0 | 6 | 0.955 | 0.1124 | 0.0588 | 3.98 | 2.79 | 0.072 | 5/585 | 23.9 | 1.227 | `--set klt.revive=0` |

### UAV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

