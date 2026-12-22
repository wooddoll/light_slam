# Parameter Sweep Report (`sweep_20261223_fov`)

채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.

## UGV Sweep Results (4 variants)

| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| baseline | `base` | 14 | 0 | 6 | 0.876 | 0.0544 | 0.0314 | 7.64 | 5.42 | - | 0/19 | 7.5 | 1.000 | `(baseline)` |
| kb4_fov | `fov165` | 14 | 0 | 9 | 0.880 | 0.0656 | 0.0380 | 8.05 | 5.36 | - | 0/24 | 12.8 | 1.350 | `--set cam.kb4_max_fov_deg=165` |
| kb4_fov | `fov160` | 14 | 1 | 7 | 0.872 | 0.0683 | 0.0383 | 7.93 | 4.73 | - | 0/25 | 7.8 | 1.142 | `--set cam.kb4_max_fov_deg=160` |
| kb4_fov | `fov170` | 14 | 1 | 6 | 0.879 | 0.0747 | 0.0417 | 7.64 | 5.20 | - | 0/16 | 12.2 | 1.234 | `--set cam.kb4_max_fov_deg=170` |

### UGV 추천 최적 파라미터 (그룹별 기준선 개선 항목)

- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.

