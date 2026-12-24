# Tracking Loss와 IMU Reset Recovery

이 문서는 VI 초기화 이후 tracking loss, IMU chain break, reset, 재위치, reset 후 새 지도 generation, gap recovery의 IMU 상태 연속성을 정리한다. 최초 실행의 시각 지도 생성과 VI 정렬은 [`cold_start.md`](cold_start.md)를 따른다.

**운영 결론:** UAV는 gap·Lost 재위치 후 고정 15초 동안만 Local BA 경계의 가속도 bias 제약을 완화한다. 상시 완화와 조기 종료는 모두 기각했다. 15초는 실험으로 선택한 운영 시간이지 bias·속도 수렴 판정이 아니다.

## 1. 사건 구분

| 사건 | 의미 | IMU 상태 |
|---|---|---|
| 약한 프레임 | 시각 inlier가 부족하지만 Lost로 확정되지 않음 | weak prior / IMU 예측 사용 가능 |
| coast | 짧은 Lost 구간을 IMU로 투영해 기존 지도에 복구 시도 | 기존 KF의 속도·bias 계승 |
| lost relocalization | 현재 또는 이전 지도에 추적 상태를 다시 연결 | 속도/bias 이음 후 health/gate 감시 |
| VI gap | KF 또는 IMU 체인 간격이 `vi.ba_max_dt`에 접근/초과 | 해당 IMU factor를 끊고 제한적 전파 |
| `reset` | 현재 추적/지도 generation 종료 | 새 지도 또는 기존 서브맵 복구 흐름으로 전환 |
| reset 후 `vi_init` | 새 지도를 metric 정렬 | 새 generation에서 scale/velocity/bias 재추정 |

현재 런타임에서 타이머를 시작·갱신하는 이벤트는 `gap`, `post_gap`, Lost 재위치와 `vi.ba_gap_rec_reloc=1`일 때의 `reloc_prev`다. `reset`은 기존 타이머를 지우지만, 새 지도 `vi_init` 자체가 타이머를 다시 시작하지는 않는다. §9의 오프라인 분석은 실제 reset 뒤 재정렬을 별도로 평가하기 위해 `vi_init`도 에피소드 기준점으로 사용한다.

## 2. 기본 recovery 흐름

```mermaid
flowchart TD
    A[Tracking OK] --> B{Weak frame?}
    B -->|No| A
    B -->|Yes| C[Weak visual prior + IMU prediction]
    C --> D{Recovered?}
    D -->|Yes| A
    D -->|No| E[Lost / coast]
    E --> F{Current-map / previous-map reloc?}
    F -->|Yes| G[Restore pose, velocity, bias]
    F -->|No| H[Reset and freeze submap]
    H --> I{Create new map and VI init}
    I -->|Success| J[Cross-map check / merge]
    I -->|Fail| E
    G --> A
    J --> A
```

## 3. 약한 프레임 prior

초기 구현은 시각 해에 강한 IMU prior를 곧바로 섞어 붕괴를 가라앉혔지만 pose gate의 독립성을 깨뜨렸다. 최종 우선순위는 다음과 같다.

1. 시각 해가 충분히 강하면 prior를 쓰지 않는다.
2. 약한 프레임에만 weak prior를 사용한다.
3. IMU 예측은 운동 모델의 진실값이 아니라 prior 생성에만 사용한다.

## 4. IMU coast-through

M3 채택 실험은 `track.vi_coast_s=0.5`였다. Lost 구간에서 IMU 포즈로 최근 KF와 국소 지도를 다시 투영한다.

- 깨끗한 EuRoC reset 12→9
- V1_03/V2_03 섭동 reset 110→88
- 침묵 붕괴 0
- 로봇은 제자리 회전 일부만 복구되고 전체 reset은 중립

약한 프레임 prior와 coast를 함께 사용하면:

- 섭동 reset 263→189
- 붕괴 0
- 깨끗한 EuRoC reset 12→7
- 로봇 ATE 0.169→0.144 m

최종 M7 프리셋은 20 Hz의 `0.5 s` 암전 후 프레임 간격이 `0.55 s`까지 벌어질 수 있어 `track.vi_coast_s=0.6`으로 확장했다. coast는 reset 전 복구이며, 실패해야 reset 후 새 지도 재초기화로 넘어간다.

## 5. 기존 지도 재위치와 새 지도 generation

M4/M6의 reset 이후 흐름은 다음 두 단계다.

1. reset 직전 현재 지도와 동결 서브맵에 재위치
2. 실패하면 새 시각 지도를 만들고 그 지도에서 `vi_init` 수행

새 지도는 원시 가속도 평균으로 중력 방향을 카메라 좌표계에 맞추고, VI 정렬 후 이전 서브맵과 교차 재방문을 검증해 병합한다.

암전/kidnap 결과:

- 0.5 s 암전 복구 성공
- 3.0 s 암전 5/5 복구
- 8 s / 15 s kidnapped 12/12 침묵 붕괴 0
- 기존 서브맵 병합 사례 확인

M7의 `reloc.lost=2`는 reset 후 새 지도를 만드는 것이 아니라 추적 중 Lost 상태에서 VI 정렬되지 않은 기존 지도 재위치를 제한한다.

## 6. 재위치/병합 후 스케일 이음

EuRoC에서는 reset 후 재위치/병합이 clean 정확도와 RPE/ATE를 유지하면서 섭동 reset 약 199→172로 줄었다.

로봇에서는 이전 서브맵과 새 활성 지도의 스케일이 혼재될 수 있었다.

- `cid_apartment1_3`에서 병합 대상 초기 스케일이 1.558로 틀린 뒤 병합 SE3가 이를 맞추지 못했다.
- 이후 `vi realign`이 병합된 옛 KF까지 한 번에 보정해 계보 사이 스케일이 섞였다.
- `submap.merge_scale_ok`는 최근 check scale/gravity로 병합을 가드했지만 check scale이 1.05~1.31배를 오가 게이트가 실효성 있게 닫히지 않았다.
- 결과적으로 EuRoC 이득 없이 `cid_apartment1_3` RPE/ATE가 악화되어 `submap.merge_scale_ok=0`을 유지한다.

후보 과제는 `vi realign`을 현재 지도 계보 KF로 제한하는 것이다.

## 7. IMU gap 전파와 복구 게이트

### 7.1 상시 완화 대신 이벤트 뒤에만 적용

12월 23일 동일 입력 Shadow BA에서 미수렴 `ba`는 `MH_03`의 거리 과대 추정을 키웠고, 경계 가중치 완화는 일부 파일럿에서 이를 줄였다. 그러나 상시 `vi.ba_acc_w_k=10` 또는 `vi.ba_bnd_wa_k=20`을 적용하면 저여기 UAV·UGV 클린 주행에서 reset·붕괴·루프 오수락이 늘었다. [클린 32종 판정](../results/M7/judge_ba_accw_20261223_report.md)과 [가중치 구분 및 Shadow 대조](cold_start.md#73-m7-초기-ba-수렴을-위해-상시-완화하지-않는다)를 참고한다.

KF 간격이 `vi.ba_max_dt`를 넘으면 gap을 가로지르는 IMU 인자를 쓰지 않는다. `vi.gap_propagate=3`은 gap KF의 속도를 두 KF의 위치 차이로 초기화하고 bias를 계승한다. 첫 정상 사전적분이 들어온 `post_gap`에서는 가능할 때 양쪽 속도를 다시 계산하고 타이머를 갱신한다.

UAV에서 채택한 고정 타이머 구성:

- `vi.gap_propagate=3`
- `vi.ba_bnd_wa_k=20`: 게이트가 열린 동안 고정 선행 KF 경계의 `wa`만 `wa / 20`으로 완화
- `vi.ba_gap_rec_s=15`: 마지막 런타임 트리거 뒤 15초간 유지. 코드 기본값 `0`은 가중치 조정을 타이머로 제한하지 않는다는 뜻이며, 기본 가중치 배율은 `1.0`이다.
- `vi.ba_acc_w_k=1`: 전 구간 Local BA의 기본 `acc_w=3e-3`은 그대로 유지

### 7.2 UAV 채택 근거: 섭동과 클린을 분리

12월 24일 본 판정은 5% 프레임 드롭(5 시퀀스 × 5 offset × 4 seed, `sys.async=0`)에서 `GP0` 기준선과 `GP3 + b20 + 15 s`를 각각 100회 비교했다. 따라서 아래 효과는 타이머 단독이 아닌 조합 전체의 결과다.

| 지표 | 기준선 → 복구 게이트 |
|---|---:|
| 붕괴 (`sdrift90 > 30%`) | 3 → 0 |
| reset (발생 run) | 74 (36) → 72 (33) |
| `rpe1` p50 / p90 | 4.32% / 8.39% → 4.22% / 7.71% |
| `ate6_se3` p50 | 0.152 → 0.144 m |
| 루프 오수락 | 68/3,756 (1.81%) → 69/3,914 (1.76%) |

`V1_02` 최악 `sdrift90`는 41.8% → 5.5%, `MH_05`는 23.6% → 6.1%로 개선됐다. 반면 `MH_05` reset은 5 → 7, `ate6_se3` 중앙값은 0.209 → 0.233 m로 악화해 개별 지표가 모두 개선된 것은 아니다.

별도 UAV 클린 16종(EuRoC 11 + UZH-FPV 5, 총 32회)은 **16/16 바이트 동일**했다. `config/uav_imu_mono.cfg`에 채택했고 `uav_imu_stereo.cfg`와 `uav_imu_mono_tof.cfg`는 이를 상속한다. 이 평가로 UGV 또는 두 상속 프리셋을 별도 검증한 것은 아니다.

## 8. 조기 종료 후보와 rejection

15 s 고정 타이머를 수렴 감지로 대체하려 한 후보는 세 가지였다.

### 8.1 직전 KF 대비 `ba` 변화량

이동 중(`|v| > 0.3 m/s`) 직전 KF 대비 `ba` 변화량이 기준 미만이면 종료하는 첫 파일럿에서 0.005 m/s²는 4종 모두 발동하지 않았다. 0.015 / 0.025 m/s², `K=5`에서는 `MH_03/o0_s3`의 `rpe1`이 3.03%에서 4.79 / 4.89%로 악화했다. 저가속 이륙·직진에서 작은 변화량은 수렴이 아니라 여기 부족이었다.

### 8.2 시각-IMU 사후 일관성

관측성 `rot ≥ 15°`, 속도 변화 `dv ≥ 1.0 m/s` 뒤 pose IMU 예측과 속도 잔차로 종료하는 방식이다.

그러나 BA 직후 pose/velocity가 이미 IMU factor에 맞춰 최적화되어 사후 잔차가 즉시 0에 가까워 `MH_03`은 +6 s, `V1_02`는 +1.3 s에 끝났다. 5개 문제 시드 모두 timer15보다 악화해 기각했다.

### 8.3 `ba_std + dba_3s`

후보:

- `ba_std < 0.015 m/s²`
- `dba_3s < 0.06 m/s²`
- `K=3/4/5` 연속 BA
- 최소 age 5 s, 상한 25 s

8개 복구 에피소드의 탐색 분석에서 실행별 유효 bias 추정값에 접근하기까지 여러 에피소드에서 10.9~17.8 s가 걸렸다. 완화 활성 구간에서 `ba_std`의 AUROC는 0.872, `dba_3s`는 0.762였지만, 이는 사후 분리도이며 §9의 GT 직접 비교와는 다른 기준이다. 실제 실행에서는 수렴 전 종료가 발생했다.

| 시드 | 종료 시점 | 성능 영향 |
|---|---:|---|
| MH_03/o0_s3 | 6.15 / 6.35 / 6.50 s | 실제 BA 수렴 전 종료 |
| MH_03/o3_s2, K3 | 5.60 / 7.00 s | RPE5 1.96→3.15%, ATE 0.037→0.057 m |
| MH_05/o0_s1, K3/4 | 6.75 s | ATE +8.6~24.0% |
| MH_05/o0_s1, K5 | 20.40 s | ATE +14.2% |

`timer25`는 V1_02 ATE 0.118→0.082 m를 개선했지만 MH_05 ATE 0.216→0.291 m로 악화했다. 결론은 **조기 종료 기각, timer15 유지**다.

## 9. 2026-12-24 GT shadow 검증

### 9.1 수집

동일 5개 문제 시드에 대해 총 10회 shadow telemetry를 수집했다.

- timer15 5회
- K3 + 25 s cap 5회

각 BA에서 다음을 기록·비교했다.

- 최신 KF 최적화 상태 `ba_hat`, `bg_hat`, `v_hat`
- 자유 KF 창 `ba`
- 동일 시각 EuRoC GT `ba_GT`, `bg_GT`, `v_GT`
- reset/frame-change 구간별 SE3/Sim3 정렬 pose/rotation
- GT body/estimated body 자세 기반 effective bias

분석 스크립트: `tools/gap_gt_check.py`

### 9.2 GT 비교식

속도:

```text
dv_GT = ||s R v_hat - v_GT||
```

단순 segment position alignment의 roll/pitch가 bias residual에 반복 유입되는 것을 피하기 위해 effective bias는 각 KF의 실제 body attitude를 직접 사용한다.

```text
g_up   = (0, 0, 9.81)
ba_eff = ba_GT + R_GT^T g_up - R_hat^T g_up
dba_eff = ||ba_hat - ba_eff||
```

GT 기반 오프라인 수렴 라벨:

```text
연속 3 BA:
  dba_eff < 0.05 m/s²
  AND
  dv_GT   < 0.08 m/s
```

이 라벨은 분석용 충분조건이며 런타임에서 GT를 직접 사용하는 옵션은 아니다. 두 임계치를 0.10 m/s²와 0.10 m/s로 완화하면 아래 K3 종료 5건을 모두 수렴으로 잘못 분류한다.

### 9.3 K3 종료는 GT 수렴이 아님

| 종료 | age | `dba_eff` | `dv_GT` | `ba_std` | `dba3` | strict GT K=3 |
|---|---:|---:|---:|---:|---:|---|
| MH_03/o0_s3 | 6.15 s | 0.089 | 0.038 | 0.007 | 0.039 | fail |
| MH_03/o3_s2 #1 | 5.60 s | 0.063 | 0.045 | 0.001 | 0.059 | fail |
| MH_03/o3_s2 #2 | 7.00 s | 0.086 | 0.038 | 0.004 | 0.055 | fail |
| MH_05/o0_s1 #1 | 15.00 s | 0.060 | 0.034 | 0.009 | 0.054 | fail |
| MH_05/o0_s1 #2 | 6.75 s | 0.032 | 0.097 | 0.004 | 0.057 | fail |

실제 종료 5/5가 strict GT 조건을 실패했다.

- MH_03은 bias residual 0.063~0.089 m/s²가 남았다.
- MH_05는 velocity residual 0.097 m/s를 놓쳤다.
- `ba_std`와 `dba3`가 작다는 사실은 window 내 안정성만 의미하며 GT convergence를 증명하지 않는다.

따라서 §8의 trajectory 성능 악화는 사후 통계의 우연이 아니라 종료 시점에 bias/velocity가 아직 충분히 수렴하지 않은 상태라는 증거와 일치한다.

### 9.4 15초 타이머의 의미

timer15 실행의 마지막 복구 에피소드 9개에서, 각 분석 기준점 기준 +15 s 직전 3 BA를 검사하면 `3 pass / 6 fail`이다. 여기에는 런타임 게이트 동작이 아닌 reset 후 `vi_init`을 기준으로 측정한 에피소드도 포함된다.

| 경우 | episode | `dba_eff` | `dv_GT` | strict GT K=3 |
|---|---:|---|---|---|
| MH_03 | 5 | 0.021~0.049 | 0.015~0.042 | 3 pass / 2 fail |
| MH_05 | 2 | 0.060 / 0.104 | 0.032 / 0.037 | 2 fail |
| V1_02 | 1 | 0.057 | 0.029 | fail |
| V2_03 reset 후 vi_init | 1 | 0.751 | 0.267 | fail |

15초도 GT 수렴 증명이 아니다. 다만:

- 5~7초 종료는 MH_03/MH_05에서 조기 false positive와 trajectory 회귀를 만들고
- 25초 연장은 MH_05 over-fitting을 만들므로

고정 15초는 **검증된 dwell/cap**이며 가장 안전한 운영점이다.

특히 `V2_03/o0_s1`의 reset 시각 4954.756/4956.206 이후 4960.606 `vi_init`에서 +15초에도 bias/velocity가 수렴하지 않았다. 안정된 `ba_std`만 보고 "수렴"이라고 해석하면 안 된다.

## 10. 최종 운영 조건

### 런타임

- `vi.ba_gap_rec_stop_k=0`: 조기 종료 비활성. `stop_mode`와 임계치 옵션은 실험용이다.
- UAV는 `vi.gap_propagate=3`, `vi.ba_bnd_wa_k=20`, `vi.ba_gap_rec_s=15`를 적용하고 마지막 실제 런타임 트리거부터 15초가 지나면 완화를 종료한다.
- `vi.ba_gap_rec_reloc=0` 기본 유지: Lost 재위치와 달리 `reloc_prev`에서의 재무장은 opt-in이다.
- `ba_std`, `dba3`, 시각-IMU 사후 잔차만으로 조기 종료 금지

### 오프라인 판정

GT가 있는 회귀 실험에서만 다음을 수렴의 충분조건으로 기록한다.

- 연속 3 BA
- `dba_eff < 0.05 m/s²`
- `dv_GT < 0.08 m/s`

이 조건을 런타임에서 관측할 수 있는 proxy가 검증되기 전까지 공식 프리셋의 early stop은 채택하지 않는다.

## 11. 남은 과제

1. KF gap이 중복도 culling에서 자주 생기는 근본 원인과 recovery 비용을 함께 줄여야 한다.
2. 재위치 직후 velocity/bias를 새 지도 scale에 더 정확히 이을 필요가 있다.
3. 서브맵 병합 후 realign을 현재 계보 KF로 제한하는 검증이 필요하다.
4. GT 없는 환경에서 `ba_std/dba3`보다 나은 convergence proxy를 찾으려면 동역학적 여기 또는 최소 시간 조건을 결합해야 한다.
5. cold start, actual reset, relocalization episode를 실행 집계에서 분리해야 한다.

## 12. 재현 자료

| 구분 | 자료 |
|---|---|
| M3 coast/prior | `reports/M3.md` |
| M6 recovery/merge | `reports/M6.md` |
| M7 상시 완화 기각 | [12-23 Shadow 대조 및 클린 32종 판정](../results/M7/judge_ba_accw_20261223_report.md) |
| M7 gap/recovery 판정 | [12-24 UAV 섭동·클린 회귀 및 GT 검증](../results/M7/judge_gap_rec_20261224_report.md) |
| timer15 GT join | `results/runs/gap_gt_telemetry_20261224/gt_join` |
| K3 GT join | `results/runs/gap_gt_candidate_20261224/k3/gt_join` |
| GT 분석기 | [`tools/gap_gt_check.py`](../tools/gap_gt_check.py) |
