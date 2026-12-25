# Tracking Loss와 IMU Reset Recovery

이 문서는 VI 초기화 이후 tracking loss, IMU chain break, reset, 재위치, reset 후 새 지도 generation, gap recovery의 IMU 상태 연속성을 정리한다. 최초 실행의 시각 지도 생성과 VI 정렬은 [`cold_start.md`](cold_start.md)를 따른다.

**운영 결론:** UAV는 gap·Lost 재위치 후 고정 15초 동안만 Local BA 경계의 가속도 bias 제약을 완화하고, reset 후 새 지도 `vi_init`에는 직전 VI 정렬 세대의 `bg`를 soft prior(`σ=0.005 rad/s`)로 이월하며 `vi realign`은 활성 계보 KF에만 적용한다(§18). 검증한 상시 완화·조기 종료·키프레임 삭제 후 전체/회전 관성 인자 복원·끊긴 링크 bias 제약(P1)·열화 전 KF/중력 이월(P2.2)·공분산 경계 가중치(P3)·국소 culling gap 보호(P4)는 채택하지 않았다. 15초는 실험으로 선택한 운영 시간이지 bias·속도 수렴 판정이 아니다.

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

후보 과제는 `vi realign`을 현재 지도 계보 KF로 제한하는 것이다. *(2026-12-25 업데이트: `submap.merge_sim3=1`·`P2.1` soft `bg` 이월과 결합한 `vi.realign_lineage=1`을 UAV `uav_imu_mono.cfg`에 채택 완료, §18. UGV는 미검증.)*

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
- UAV reset 복구는 `vi.reset_carry=1`, `vi.reset_carry_bg_sigma=0.005`, `vi.realign_lineage=1`을 적용한다(§18).
- `vi.ba_gap_rec_reloc=1` (`config/uav_imu_mono.cfg` 채택, §18.4): `reloc_prev`/`reloc_submap` 복원 직후에도 15 s 경계 완화를 무장한다. 코드 기본값은 `0`이다.
- `ba_std`, `dba3`, 시각-IMU 사후 잔차만으로 조기 종료 금지

### 오프라인 판정

GT가 있는 회귀 실험에서만 다음을 수렴의 충분조건으로 기록한다.

- 연속 3 BA
- `dba_eff < 0.05 m/s²`
- `dv_GT < 0.08 m/s`

이 조건을 런타임에서 관측할 수 있는 proxy가 검증되기 전까지 공식 프리셋의 early stop은 채택하지 않는다.

## 11. 남은 과제

1. KF gap이 중복도 culling에서 자주 생기는 근본 원인과 recovery 비용을 함께 줄여야 한다(`P4` 국소 보호는 기각, §18.1).
2. 재위치 직후 velocity/bias를 새 지도 scale에 더 정확히 이을 필요가 있다(reset 후 `vi_init`의 `bg`는 `P2.1` soft 이월로 채택 완료, §18.3).
3. 서브맵 병합 후 realign을 현재 계보 KF로 제한하는 검증: UAV는 `vi.realign_lineage=1` 채택 완료(§18.3), UGV(`submap.merge_sim3=1` 포함)는 미검증.
4. GT 없는 환경에서 관측 가능성과 정상 가중치 복귀를 분리해 판정한다. 현재 후보와 재현은 §13을 참고한다(`P3` `Σ_ba` 경계 가중치는 보류·덤프만 유지, §18.1).
5. `events.log` 런타임 트리거 태그 분리(`gap`, `post_gap`, `reloc_lost`, `reloc_prev`) 및 `strict+scale K=3` 보완은 완료(§18.2). `cold start` / `actual reset`의 실행 집계 자동 분리가 남아 있다.
6. `bed1fde` 미검증 범위: UAV 섭동 seed 3·4(추가 50회), UGV 프리셋, `uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg`.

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

§13~17의 코드·스크립트와 요약 CSV는 저장소에 포함한다. 데이터셋과 `results/runs/`의 원본 궤적·로그는 포함하지 않는다. 새 환경에서는 [데이터셋 경로](datasets.md)를 준비한 뒤 아래 재생 명령으로 원본을 다시 생성한다. 이미 실행한 수치만 확인하려면 [`results/M7/imu_recovery_20261224/`](../results/M7/imu_recovery_20261224/)를 참고한다.

## 13. 정상 가중치 복귀를 검증하는 Shadow 파일럿

`LS_BA_RECOVERY_SHADOW`는 실제 복구 트리거와 만료 시각, 현재 BA의 자세·속도·bias, 동일 입력을 정상 `acc_w`와 경계 가중치로 다시 푼 상태, 관성·오도메트리 인자를 뺀 시각 BA의 자세와 관측 수를 기록한다. 시각 BA는 기존 지도와 고정 KF를 공유하므로 완전히 독립적인 센서 기준은 아니지만, 평가 구간의 IMU 인자를 직접 맞춘 결과는 아니다. 수집은 `sys.async=0`에서 진행하며 shadow 결과를 지도나 런타임 게이트에 반영하지 않는다.

후보는 이전 KF의 상태를 고정하고 그 뒤 0.5~1.25 s IMU로 상대 이동·회전을 예측한 뒤, 같은 구간의 시각 BA와 비교한다. 양 끝 KF의 시각 관측과 이동량이 충분하고, 중력을 제거한 가속도 공분산의 두 번째 고유값이 충분할 때만 판정한다. 이는 여러 방향의 가속 변화에 대한 휴리스틱이지 `ba`–중력–스케일 분리 가능성의 공식 검증은 아니다. 정상 가중치 예측이 허용 오차 이내이고 적용 중 가중치보다 크게 나쁘지 않은 구간이 연속 두 번 나올 때만 복귀 후보를 기록한다. 결측·저여기·프레임 변경은 연속 판정을 끊는다.

비교에는 임계치 설정에 사용하지 않은 EuRoC `V1_02`·`V2_03`과 UZH-FPV `forward_6`·`forward_9`를 사용한다. UZH에는 카메라·IMU 동시 gap과 이미지 암전을 별도로 주입한다. 복귀 후보와 15초 만료는 판정에 사용하지 않은 다음 구간에서 GT 이동 거리로 감사한다. 이 감사는 단거리 스케일 오차를 확인할 뿐, bias·속도 수렴이나 실제 조기 종료 후 장기 궤적을 검증하지 않는다.

```bash
docker/run.sh 'cmake --build build --target run_seq -j 4'
docker/run.sh 'LS_REC_BASELINE=1 bash scripts/run_recovery_shadow.sh results/runs/recovery_probe_replay'
python3 tools/gap_recovery_probe.py results/runs/recovery_probe_replay
```

`LS_REC_BASELINE=1`은 shadow를 끈 재실행과 `traj.txt`·`kf_traj.txt`를 비교한다. 분석기는 `cases.csv`, `probes.csv`, `episodes.csv`를 생성하며 판정 불가·감사 불가를 실패나 통과와 별도로 남긴다.

2026-12-24 수집([shadow 에피소드 CSV](../results/M7/imu_recovery_20261224/shadow/episodes.csv)): 8개 시나리오를 shadow on/off로 각각 실행했으며 궤적과 KF 궤적 모두 8/8 바이트 동일했다. 실제 트리거별로 집계했고, 새 트리거·reset 등으로 15초에 도달하지 않은 구간은 타이머 비교에서 제외했다.

| 구분 | 시나리오 / 기록된 구간 | 조기 후보의 다음 GT 구간 | 15초 만료 뒤 다음 GT 구간 |
|---|---:|---|---|
| EuRoC 개발용 `MH_03`·`MH_05` | 2 / 12 | 통과 5, 실패 1 | 통과 3, 감사 불가 1 |
| EuRoC holdout `V1_02`·`V2_03` | 2 / 3 | 실패 1, 감사 불가 1 | 통과 1 |
| UZH-FPV holdout `forward_6`·`forward_9` | 4 / 2 | 통과 2 | 통과 1, 실패 1 |

UZH의 암전 두 건에서는 실제 게이트가 발동하지 않았으므로 복구 종료를 검증한 사례가 아니다. 동시 gap에서는 각각 +6.27 s, +1.36 s의 후보가 GT 감사를 통과했지만, `forward_6`은 15초 만료 뒤 감사에서 실패했다. 이 결과는 타이머도 안전 복귀의 증거는 아님을 보여준다. 두 방식이 선택한 시점이 서로 다르고 감사 가능 수도 작으므로 통과율을 직접 비교하거나 장기 개선으로 해석하지 않는다.

**파일럿 판정: 런타임 조기 종료로 채택하지 않는다.** EuRoC holdout `V2_03/o0_s1`에서 연속 두 번 통과해 +1.10 s에 복귀 후보를 냈지만, 다음 구간의 GT 이동 거리는 0.204 m이고 정상 가중치 예측 오차는 0.060 m로 절대 허용 범위를 벗어났다. 이 구간은 완화 상태도 오차가 0.065 m였으므로, 두 가중치의 예측이 비슷하다는 사실만으로 안전을 보장하지 못한다. 먼저 `ba`를 속도·중력·스케일과 분리할 수 있는지 측정하고, 같은 국소 지도를 공유하지 않는 시각 기준으로 예측을 교차 검증하는 편이 두 번째 타이머나 연속 횟수를 다시 맞추는 것보다 유용하다.

## 14. 지도 독립 스테레오와 bias 정보량

`--independent`는 같은 shadow의 정상 가중치 상태를 쓰되 운영 지도, MapPoint, GT 없이 스테레오 이미지로 상대 이동을 추정한다. 시작 좌·우 영상의 ORB 교차 매칭으로 삼각측량하고, 끝 왼쪽 영상에 PnP를 적용한다. 직접 매칭이 부족하면 실제 전달된 중간 영상으로 짧은 스테레오 이동을 합성한다. 탈락 기준은 재투영 오차, 시차, 인라이어 수·화면 분포와 합성 구간 길이다. UZH는 GT로 보정한 운영 캘리브레이션 대신 원본 `calib_kalibr.yaml`을 사용한다. 단안만 있거나 metric 스테레오 추정을 만들 수 없으면 이 기준으로 스케일 복귀를 판정하지 않는다.

판정 시작 시점 이전 최대 4초에 연속된 스테레오 이동이 5개 이상 있으면, IMU 사전적분의 가속도 bias Jacobian에서 초기 속도·중력 방향 두 축·공통 스케일이 설명하는 방향을 SVD로 제거한다. random-walk prior와 LM damping은 사용하지 않는다. 남은 가장 약한 방향의 `bias_sigma`가 `0.10 m/s²` 이하인 경우만 충분한 정보로 본다. 이는 단순한 스테레오 오차 모델을 평가에 사용한 **파일럿 지표**로, 보정된 신뢰구간이 아니며 회전·자이로 bias 불확실도와 연속 관측 간 상관을 완전히 모델링하지 않는다.

그다음 별도 구간에서 동결한 정상 가중치 상태의 IMU 예측을 스테레오와 대조한다. 위치·회전의 절대 오차와 완화 대비 악화 허용치를 모두 만족해야 한다. 신뢰할 만한 스테레오와 불일치하면 bias 정보 부족과 별도로 `prediction_disagrees`를 기록한다. GT는 별도 감사에만 쓰며, 스테레오 이동 거리 자체의 GT 오차도 `stereo_gt_error`에 기록한다. 이 단계까지 통과해도 현재 도구는 후보 시점부터 장기간 정상 BA를 적용하는 폐루프 검증은 하지 않는다.

```bash
python3 tools/gap_recovery_probe.py results/runs/recovery_probe_replay --independent
python3 -m unittest discover -s tests -p 'test_gap_recovery*.py'
```

분석 환경은 NumPy, SciPy, OpenCV, PyYAML을 사용한다. 기존 결과는 덮어쓰지 않고 `independent_cases.csv`, `independent_probes.csv`, [`independent_episodes.csv`](../results/M7/imu_recovery_20261224/shadow/independent_episodes.csv)를 생성한다.

**재판정: 17개 복구 에피소드에서 조기 복귀 0건.** 기존 `MH_03`의 오판은 bias 정보 부족으로, `V2_03`의 오판은 독립 스테레오 추정 불가로 보류했다. 하지만 이전에 맞았던 판정까지 모두 보류했으므로 새 기준이 더 정확하다고 결론 내릴 수는 없다.

| 구분 | 검사 구간 | 스테레오 없음 / 정밀도 부족 | 예측 불일치 / bias 정보 부족 | 스테레오 이동 거리 GT 오차 p50 (N) |
|---|---:|---:|---:|---:|
| EuRoC 개발용 | 156 | 33 / 52 | 41 / 30 | 0.031 m (71) |
| EuRoC holdout | 40 | 7 / 19 | 2 / 12 | 0.023 m (14) |
| UZH-FPV holdout | 65 | 50 / 10 | 5 / 0 | 1.357 m (5) |

GT 오차는 스테레오가 자체 정밀도 검사를 통과한 구간만 집계했다. UZH에서는 이 검사조차 큰 오차를 걸러내지 못했으므로, 해당 불일치를 IMU 실패로 확정할 수 없다. 이 스테레오 기준을 이용한 자동 복귀를 검토하려면 먼저 시차·PnP 기하에서 추정한 이동 불확실도를 실제 GT 오차와 대조해야 한다. 이 기준을 채택하지 않고, 실제 가중치 변경의 영향은 아래 A/B에서 직접 비교한다.

## 15. 실제 Local BA 가중치를 바꾸는 폐루프 A/B

두 분기는 같은 프레임 드롭·IMU gap 조건으로 시퀀스 처음부터 각각 동기 재생한다. A(`keep`)는 기존 recovery 타이머로 가중치를 제어하고, B(`normal`)는 지정한 트리거에서만 정상 가중치로 복귀한다. 다른 트리거가 생기면 B에도 기존 게이트가 다시 적용된다. 복귀 시점은 §13의 후보를 재사용한 실험 처치이지 런타임 판정 조건이 아니다. 설정값은 바뀌어도 해당 solve에 경계 IMU factor가 없으면 공식 프리셋의 가중치에는 차이가 없다. 두 분기의 첫 유효 가중치 변경 KF를 찾아 그 전의 스트리밍 궤적·tracking 상태와 전달 프레임 타임스탬프를 대조한다. 이후 BA·tracking·지도 갱신은 분기별 상태를 그대로 사용한다.

개입 후에는 두 분기 모두 현재 KF의 관측 중 인덱스가 10의 배수이고 BA 창에 유효한 이전 관측이 2개 이상인 점을 Local BA의 두 pass에서 제외한다. 이 관측으로 재투영 RMSE(50 px 상한)와 3 px 이내 비중을 계산하며, reject된 solve는 시각 통계에서 제외한다. 이 관측은 **해당 solve의 residual에만** 미사용이다. tracking·연관 생성에 사용될 수 있고, 이후 BA에서는 다시 사용할 수 있다. 분기가 진행되면 지도·매칭이 달라져 시각 표본도 달라질 수 있다. 따라서 시각 지표는 지도 독립 검증이나 편향 없는 절대 정답이 아니다. 또한 A는 **타이머 가중치 대조군**이지 개입 후에도 홀드아웃 없는 운영 궤적을 그대로 재생하는 대조군은 아니다.

공통 4초·10초 구간의 tracking 성공 프레임, BA reject, reset을 비교한다. GT는 양쪽에 모두 출력된 포즈로만 평가하며 한쪽이라도 reset 또는 좌표계 변경이 발생하면 그 직전까지만 RPE·스케일을 비교한다. RPE는 GT 이동 경로상 0.5 m 이상인 상대 이동의 translation error p50/p90으로, 스케일을 맞추지 않는다. 스케일은 별도 Sim(3)의 GT→추정 값으로 1이 목표다. pose 누락이나 짧게 끝난 비교는 `summary.csv`의 `shared_gt`, `common_pose_span_s`, `segment`로 구분한다.

```bash
docker/run.sh 'cmake --build build -j 6 && bash scripts/run_recovery_ab.sh results/runs/recovery_ab_replay'
python3 tools/gap_recovery_ab.py results/runs/recovery_ab_replay \
  --baseline results/runs/recovery_probe_replay/baseline
```

`--baseline`은 §13에서 저장한 무계측 운영 재생과 개입 전 궤적을 비교하는 옵션이다. 실험 경로는 `LS_RECOVERY_REPLAY`를 쓰는 동기 단안 XYZ kernel BA에서만 활성화된다. 운영 프리셋은 변경하지 않는다.

**2026-12-24 결과** ([폐루프 A/B 요약 CSV](../results/M7/imu_recovery_20261224/recovery_ab/summary.csv)): 6쌍 모두 가중치가 실제로 달라지기 전까지 두 분기의 스트리밍 궤적과 tracking 상태가 일치했다. 홀드아웃을 시작하기 전 궤적도 기존 무계측 재생과 일치했다. `MH_05`와 `forward_9`에서는 후보 KF에 경계 factor가 없어서, 실제 변경은 각각 4.25 → 6.90초, 1.36 → 2.36초로 늦었다. `V1_02`에서 실험 옵션을 끈 재생은 기존 운영 재생과 프레임·KF 궤적 모두 바이트 단위로 일치했다.

| 시나리오 | 첫 유효 복귀 (트리거 후) | GT RPE p90 (%) A → B | GT→추정 스케일 A → B | 홀드아웃 RMSE (px) A → B |
|---|---:|---:|---:|---:|
| EuRoC 개발 `MH_03` | 3.45초 | 7.27 → 8.13 | 1.016 → 1.029 | 4.41 → 4.26 |
| EuRoC 개발 `MH_05` | 6.90초 | 8.48 → 4.67 | 0.956 → 0.980 | 3.22 → 3.01 |
| EuRoC holdout `V1_02` | 1.20초 | 6.09 → 6.96 | 0.973 → 0.978 | 3.43 → 4.11 |
| EuRoC holdout `V2_03` | 1.10초 | 41.08 → 20.56 | 0.843 → 0.892 | 9.24 → 10.75 |
| UZH-FPV holdout `forward_6` gap | 6.27초 | 8.59 → 3.34 | 0.954 → 0.980 | 4.98 → 5.21 |
| UZH-FPV holdout `forward_9` gap | 2.36초 | 5.65 → 4.42 | 0.987 → 0.993 | 4.76 → 4.70 |

표는 10초 창 기준이다. `V2_03`의 GT 수치는 첫 reset 전 양쪽 공통 포즈가 있는 3.0초만 반영한 값이다. 10초 동안 tracking 성공은 58/118 → 66/118로 늘었지만 reset은 양쪽 모두 2회였다. 나머지 5쌍은 10초 동안 양쪽 모두 모든 전달 프레임을 추적했고 reset은 없었다. BA reject는 6쌍 모두 0회였다.

**판정:** 동일한 가중치 복귀가 `MH_05`와 UZH 두 구간에서는 GT 오차를 줄였지만 `MH_03`과 `V1_02`에서는 늘렸다. `V2_03`은 상대적으로 개선됐어도 추적 붕괴를 막지 못했다. `MH_03`과 `forward_6`처럼 시각 오차와 metric 오차가 반대로 움직인 사례도 있어 홀드아웃 재투영 오차만으로 복귀를 결정할 수 없다. 다음 후보 평가는 에피소드마다 여러 복귀 시점을 재생해 **추적·reset·metric RPE를 함께 만족하는 시점**을 찾고, 홀드아웃 없는 운영 조건에서도 재현되는지 별도로 확인하는 것이다. 이번 결과로 새 런타임 기준이나 더 짧은 타이머를 채택하지 않는다.

## 16. 키프레임 삭제 뒤 관성 인자 보존

이번 실험은 복귀 시점 대신 **시각 키프레임 삭제가 만든 Local BA 단절**을 다룬다. 삭제 전 양쪽 IMU 연결의 계보가 확인되는 경우에만 삭제 후 연결을 후보로 기록한다. 실제 BA에서는 전체 구간이 버퍼의 원본 IMU 샘플로 덮이고 샘플 간격 상한을 만족할 때, 남은 두 키프레임 사이의 관성 인자 하나를 현재 bias에서 다시 사전적분한다. 중간 KF는 지도나 BA에 남기지 않는다. 원래부터 긴 KF 간격, 재위치의 `imu_break`, 서로 다른 지도 계보, 샘플 누락, 최신 샘플의 복제(hold)에는 이 예외를 적용하지 않는다.

`vi.ba_cull_bridge_s`는 이 예외에만 적용되는 최대 KF 간격이다. 기본값 `0`은 비활성이다. 켜려면 `vi.ba`가 필요하고 `vi.ba_max_dt`보다 큰 구간 상한과 양의 `vi.ba_cull_bridge_imu_dt`(연속 원본 샘플 사이 최대 간격)를 함께 설정해야 한다. 재생은 2초 KF 상한과 센서의 명목 주기 1.5배(200 Hz EuRoC: 7.5 ms, 500 Hz UZH: 3 ms)를 쓴다. 샘플 주기를 기준으로 한 실험 조건이지 보편적인 허용치가 아니다. 프레임 전파, 자연 gap 처리, 15초 가중치 게이트는 바꾸지 않는다.

```bash
docker/run.sh 'cmake --build build -j 8 && bash scripts/run_imu_cull_bridge.sh results/runs/imu_cull_bridge_replay'
python3 tools/eval.py --root results/runs/imu_cull_bridge_replay --dist 1,5 \
  --csv results/runs/imu_cull_bridge_replay/metrics.csv
```

`events.log`의 `vi BA cull bridges`는 복원된 인자 수와 원본 IMU 커버리지 부족으로 건너뛴 수를 기록한다. 하나의 인자가 여러 Local BA에서 다시 쓰일 수 있으므로, 이 값은 고유 KF 간격이나 복구 에피소드 수가 아니다.

**2026-12-24 결과** ([전체 관성 인자 비교 CSV](../results/M7/imu_recovery_20261224/full_bridge/metrics.csv)): 8쌍 모두 같은 프레임을 입력했고, bridge 분기에서 관성 인자가 총 762회 추가됐으며 178회는 원본 IMU 커버리지 검사에서 제외됐다. 옵션을 끈 섭동·gap 6건의 프레임 및 KF 궤적은 이전 무계측 재생과 바이트 단위로 일치했다. UZH 두 동시 센서 gap은 옵션을 켜도 같은 프레임에서 기존 gap 처리로 들어갔다.

| 시나리오 | 추가 인자 | 1 m RPE p50 (%) 대조 → bridge | SE(3) ATE (m) 대조 → bridge | reset 대조 → bridge |
|---|---:|---:|---:|---:|
| `MH_03` 드롭 | 43 | 3.03 → 2.96 | 0.072 → 0.061 | 0 → 0 |
| `MH_05` 드롭 | 200 | 3.73 → 4.62 | 0.217 → 0.306 | 0 → 0 |
| `V1_02` 드롭 | 43 | 3.84 → 4.06 | 0.119 → 0.158 | 0 → 0 |
| `V2_03` 드롭 | 38 | 4.51 → 4.62 | 0.164 → 0.216 | 3 → 4 |
| `forward_6` 동시 gap | 16 | 7.92 → 8.86 | 0.746 → 0.970 | 0 → 0 |
| `forward_9` 동시 gap | 28 | 1.88 → 3.49 | 0.069 → 0.225 | 0 → 0 |
| `MH_05` 클린 | 348 | 4.35 → 4.45 | 0.305 → 0.368 | 0 → 0 |
| `forward_9` 클린 | 46 | 4.12 → 1.68 | 0.272 → 0.067 | 0 → 0 |

**판정: 운영 미채택.** 두 오차 지표는 2건에서 개선되고 6건에서 악화됐다. 특히 `V2_03`은 GT 커버리지도 84.7% → 78.4%로 줄었다. `forward_9`는 클린에서 좋아졌지만 실제 센서 gap이 있으면 반대로 나빠졌다. 전체 재생의 폐루프 결과이므로, 악화가 삽입된 센서 gap을 새 인자가 가로질렀다는 뜻은 아니다. **연속 샘플과 KF 계보는 연결의 필요조건이지, 그 긴 인자를 현재 지도에 신뢰할 충분조건은 아니다.** 프리셋은 그대로 두고, 추가 비교를 한다면 같은 replay에서 인자별 가중치나 적합성을 따로 검증해야 한다.

## 17. 회전만 복원하는 인자

§16은 회전·속도·위치·bias random walk를 함께 복원했다. 다음 비교에서는 같은 샘플 검사와 KF 계보 기준을 쓰되, 회전 정보만 남겼을 때 어떤 차이가 생기는지 확인한다.

`vi.ba_cull_bridge_rot_only=1`은 bridge 옵션을 켠 자체 BA 커널에서만 동작한다. 사전적분의 회전 잔차와 회전 주변 공분산을 쓰며, 속도·위치 잔차나 bias random-walk 연결은 추가하지 않는다. 선행 KF의 자이로 bias 블록이 기존 단거리 인자에 있으면 이를 사용하고, 없으면 사전적분에 사용한 bias를 고정한다. Ceres와 기본 UAV 프리셋은 변경하지 않는다.

`V2_03` 드롭과 `forward_9` 클린·동시 gap에서 bridge 없음 / 회전만 / 전체 인자를 각각 폐루프로 재생한다. 전체 인자 분기의 **첫 유효 bridge BA**는 별도로 복제해 동일한 초기 상태·시각 인자·단거리 IMU 인자로 세 방식의 2-pass solve를 비교한다. 스냅샷의 시각 RMSE는 최적화에도 쓰인 같은 관측의 오차(개별 50 px 상한)이지 독립 검증 지표가 아니다. GT 상대 자세와 폐루프 궤적을 따로 본다.

```bash
docker/run.sh 'cmake --build build --target run_seq -j 6 && bash scripts/run_imu_cull_bridge.sh results/runs/imu_cull_rotation_replay rotation'
python3 tools/imu_cull_rotation.py results/runs/imu_cull_rotation_replay
python3 tools/eval.py --root results/runs/imu_cull_rotation_replay --dist 1,5 \
  --csv results/runs/imu_cull_rotation_replay/metrics.csv
```

2026-12-24 [첫 BA 비교](../results/M7/imu_recovery_20261224/rotation_bridge/snapshot_metrics.csv): `V2_03`의 세 solve는 모두 수락됐고, bridge 양 끝의 GT 상대 이동 오차는 **42.7 / 41.8 / 40.8 mm**, 회전 오차는 **0.170 / 0.168 / 0.162°**였다(없음 / 회전만 / 전체). `forward_9`의 클린·gap 재생은 gap 주입 전 동일한 첫 BA를 공유한다. 이 BA의 시각 RMSE는 세 방식 모두 약 1.09 px였지만, 양 끝이 GT 기록 시작 전이어서 상대 자세의 정확도는 판단할 수 없다.

[폐루프 9회](../results/M7/imu_recovery_20261224/rotation_bridge/metrics.csv)에서 각 시나리오의 입력 프레임과 첫 bridge 이전 스트리밍 궤적은 세 분기가 일치했다. Bridge 없음·전체 인자의 프레임/KF 궤적도 §16과 바이트 단위로 일치했다. 아래 [1 m 이동 RPE](../results/M7/imu_recovery_20261224/rotation_bridge/shared_rpe.csv)는 첫 bridge 이후 **세 분기 모두에 존재하는 같은 GT 포즈 쌍**만 사용한다. 어느 한 분기에서라도 reset·좌표계 변경 또는 0.3초를 넘는 공통 포즈 공백이 있으면 그 경계를 가로지르는 쌍은 제외했다. Reset은 GT 구간 밖을 포함한 전체 재생 집계다.

| 시나리오 | 공통 포즈 쌍 | 이동 RPE p50 / p90 (%) 없음 → 회전 → 전체 | reset 없음 → 회전 → 전체 |
|---|---:|---|---|
| `V2_03` 드롭 | 1,196 | 4.59 / 17.02 → 4.18 / 20.32 → 5.30 / 26.69 | 3 → 4 → 4 |
| `forward_9` 클린 | 764 | 4.12 / 6.06 → 4.34 / 7.05 → 1.68 / 5.84 | 0 → 1 → 0 |
| `forward_9` 동시 gap | 673 | 1.80 / 3.13 → 1.72 / 3.10 → 3.37 / 4.74 | 0 → 0 → 0 |

**판정: 운영 미채택.** 회전만 복원하면 `forward_9` 동시 gap에서 전체 인자의 악화는 피했지만 bridge 없음 대비 개선은 작았다. 클린에서는 오차가 늘고 GT 기록이 끝난 뒤 reset이 1회 생겼다. `V2_03`은 중앙값이 낮아졌어도 p90이 높아지고 reset도 1회 늘었다. 동시 gap은 세 분기 모두 같은 프레임에서 기존 전파 경로로 들어갔으므로 이 결과는 실제 IMU 샘플 단절을 bridge로 복구한 것이 아니다. 15초 게이트와 운영 프리셋을 유지하며, 이 후보를 추가 시드로 확대할 근거는 부족하다.

## 18. 2026-12-25 구조적 개선안 실험 및 채택 (`P1`~`P5`)

§9.4·§11의 미해결 항목을 겨냥해 제안된 5가지(`P1` 끊긴 링크 bias random walk, `P2` reset 후 IMU 상태 이월, `P3` reduced Hessian `Σ_ba` 기반 경계 가중치, `P4` Local BA 창 내부 culling gap 보호, `P5` 트리거 태그 분리 및 스케일 맹점 보완)를 순차 검증했다. 모든 비교는 `config/uav_imu_mono.cfg`, `sys.async=0`에서 수행했다.

### 18.1 기각·보류 항목

| 후보 | 실험 조건 | 주요 결과 | 판정 |
|---|---|---|---|
| **P1 단항 `KBiasPrior`** | 5개 문제 시드, `floor ∈ {0.02, 0.05, 0.10}`, `0.05 + b20 off` | `MH03_o3_s2` `rpe1 2.76→6.14%`(`b20 off`: `7.12%`, `scale 0.923`), `V102` `3.84→4.22~4.47%`, `V203` reset `3→4` | 기각 |
| **P1 이항 `KBiasRW {vi, vj}`** | 5개 문제 시드, `floor=0.05` | `MH03_o3_s2` `rpe1 2.76→6.30%`(`scale 0.921`), `V102` `3.84→4.16%`, `V203` reset `3→5` (`cov 0.85→0.76`) | 기각 |
| **P2.2 `bg+ba+중력` 이월** | `V203` `o0/o3/o4_s1`, 마지막 KF 및 3 s 이전 KF | `ba_prior`가 정규화되지 않은 `cond`를 `26→131`로 올려 `vi_init` 지연. 보정 후에도 열화 KF(tilt `4.46°`) 이월로 `post+0..2s` tilt `7.39°`, `3 s` 이전 KF는 `age 7~9 s`로 reset `3→4` 증가. 이월 직후 `b20` timer15 재가동은 `ba_gt 1.58~1.91` 폭주 | 기각 |
| **P3 `Σ_ba` 경계 가중치** | 5개 문제 시드 `k ∈ {3, 6.25, 12, 28}` (`cap15`), 이방성 `wa3`, `notimer` (`indoor_forward_6` 포함) | `Σ_ba` 캘리브레이션(N=1,872): `rms(σ_ba)` 중앙값 `0.0068 m/s²`, `axis ≤2σ` 커버리지 **34.1%**(강한 과신), `b20` 중앙값 대응 `k=6.25`, 95% 대응 `k=28.1`. `notimer`는 `indoor_forward_6` 클린에서 `rpe1 2.96→4.52~6.21%`로 악화. `cap15 + k=12`는 `MH03_o3_s2` `2.76→2.26%` 등 4/5 `rpe1` 개선했으나 `V102` `3.84→4.37%`, `V203`에서 `P2.1` 단독 대비 열세. 이방성은 `MH05` reset `0→1` | 보류 (덤프만 유지) |
| **P4 `kfcull.local_keep_dt=1.0`** | 5개 문제 시드 | `MH05` redundancy cull gap `51→7`, dropped IMU factor `782→289`로 줄였으나 `MH03_o0_s3` **reset `0→2`, `rpe1 3.03→7.01%`, `scale 0.938`** | 기각 |

### 18.2 오프라인 판정 보완 (`P5` + `strict+scale K=3`)

- `p1_005_nob20 / MH03_o3_s2`가 **`scale=0.923`(-7.7% 오차), `rpe1=7.12%`** 임에도 기존 `strict GT K=3`를 3/3 pass하는 맹점을 확인했다(`ba_eff`가 기울기를 흡수하고 `dv_GT`가 Sim3 scale을 곱하기 때문).
- [`tools/gap_gt_check.py`](../tools/gap_gt_check.py)에 **`|log(s)| < 0.03`** 을 결합한 `strict+scale K=3` 컬럼을 추가했다. 재채점 결과 `p1_005_nob20`은 `4/9 → 2/9`, `base`는 `3/9 → 3/9`로 교정됐다.
- `trigger_vi_gap_rec`에 이벤트 태그(`gap`, `post_gap`, `reloc_lost`, `reloc_prev`)를 붙여 `events.log`에 `vi gap rec trigger at <t>: <tag>`로 기록한다.
- `LS_BA_IMU_SHADOW`의 `ba_shadow.csv` / `.kf.csv`는 기존 envelope `LDL^T`에서 추출한 `sig_ba_x/y/z/norm` 컬럼을 함께 출력한다(off 시 무오버헤드, 5/5 바이트 동일).

### 18.3 채택: `P2.1` `bg` soft prior 이월 + `vi.realign_lineage=1`

`V2_03` reset 후 `vi_init`의 4초 창에서 `base`는 `bg_y`를 `-0.009 ~ -0.020 rad/s`로 잘못 재추정한 반면(이전 세대 `+0.022 ~ +0.026`), `vi.reset_carry=1`은 직전 VI 정렬 세대의 `bg`만 이월한다. 하드 고정(`bg_sigma=0`)의 `V203` 10회 결과는 발동 8건 `reset 24→22`, `ate6_se3` 6승 1무 1패(`o1_s2`만 `0.187→0.262 m`, 35초 뒤 `vi realign 1.1681` 유발)였다. 이를 **soft prior `vi.reset_carry_bg_sigma=0.005 rad/s`** 로 완화하자 `o1_s2` 회귀가 사라졌다(`0.262→0.160 m`, `base 0.187 m` 초과).

`V2_03/o0_s1` reset 후 `vi_init` (`1413394960.606`) 수렴 궤적 (`LS_BA_IMU_SHADOW`):

| 지표 | `base` | `P2.1` 하드 고정 (`bg`-only) | `P2.1` + `P3(k=12, cap15)` |
|---|---:|---:|---:|
| 최초 `strict GT K=3` | 미달성 (`>25 s`) | **`23.40 s`** | `24.40 s` |
| +15 s `dba_eff` / `dv_GT` / `dbg` | `0.751 / 0.267 / 0.0110` | **`0.235 / 0.048 / 0.0027`** | `0.259 / 0.057 / 0.0036` |
| +15 s `scale` (est→GT) | `1.058` | **`1.015`** | `1.049` |
| +20 s `dba_eff` | `0.371` | **`0.134`** | `0.218` |
| `gate` `dba_eff p90` / `dbg p50` | `0.781 / 0.0452` | **`0.264 / 0.0058`** | `0.345 / 0.0058` |

`P2.1 soft 0.005`는 `timer15`를 끄면 `V203_o0_s1`에서 `reset 3→4`, `cov 0.85→0.79`, `rev t90 0.135→0.457 m`로 악화하므로 **15초 타이머는 반드시 유지**한다.

**권장 조합(`vi.reset_carry=1`, `vi.reset_carry_bg_sigma=0.005`, `vi.realign_lineage=1`) 본판정:**

- **UAV 클린 16종** (EuRoC 11 + UZH-FPV 5): **16/16 `carry=0, merge=0`**, 기존 `base`와 소수점 4자리까지 완전 일치(`rst=6`, `cov=0.950`, `rpe1 gm=3.49%`, `rpe5 gm=2.37%`, `ate6 gm=0.1037 m`, `ate6_se3 gm=0.1675 m`, `rev90 gm=0.101 m`; `V2_03_difficult`·`indoor_forward_6` 바이트 동일).
- **UAV 섭동 50회** (5 시퀀스 × 5 offset × seed 1,2, 5% drop):
  - 비발동 42/50 런: `carry=0, merge=0` (`V203_o1_s1`·`o2_s1` 바이트 동일 확인).
  - 발동 8/50 런(전부 `V2_03_difficult`):

| 지표 (`base → 권장 조합`) | 중앙값 | 평균 | 승 / 무 / 패 |
|---|---:|---:|---|
| `ate6` (m) | `0.1520 → 0.1066` (**-29.8%**) | `-27.1%` | **7 / 1 / 0** |
| `ate6_se3` (m) | `0.1823 → 0.1464` (**-19.7%**) | `-20.0%` | **7 / 1 / 0** |
| `rev_t90` (m) | `0.3254 → 0.1685` (**-48.2%**) | `-57.5%` | **7 / 1 / 0** |
| `rpe1_t50` (%) | `4.70 → 4.13` (**-12.1%**) | `-11.7%` | **5 / 1 / 2** |
| `rpe1_t90` (%) | `10.13 → 8.69` (**-14.3%**) | `-21.3%` | — |
| `rpe5_t50` (%) | `2.93 → 2.34` (**-20.1%**) | `-16.1%` | **5 / 1 / 2** |
| `reset` | 합계 `24 → 24` (`o3_s1: 3→4`, `o3_s2: 5→4`) | — | — |

- **전체 50회 합산:** 붕괴(`sdrift90 > 30%`) `0 → 0`, 총 reset `38 (17) → 38 (17)`, `rpe1 p50/p90` `3.90/15.07 → 3.87/13.50%`, `ate6_se3 p50` `0.143 → 0.137 m`, `rev90 p50` `0.190 → 0.170 m`.
- `config/uav_imu_mono.cfg`에 반영했다(`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 자동 상속). 실험용 플래그(`vi.ba_bias_link*`, `vi.reset_carry_min_age_s`, `vi.reset_carry_rec`, `vi.ba_bnd_cov*`, `kfcull.local_keep_dt`)는 제거했다.
- **미검증 범위:** 섭동 seed 3·4(추가 50회), `UGV` 프리셋, `stereo`/`mono_tof` 상속 프리셋은 별도 검증이 필요하다.

### 18.4 채택: `vi.ba_gap_rec_reloc=1` (`reloc_submap` 후 `dba_eff` 개선)

`V2_03` `reloc_submap` 직후(`ep=4`, `gate=0`)는 복원 0.05 s 뒤부터 `dba_eff 0.26~0.38`, `+5~15 s`에도 `0.30~0.43`으로 높게 남았다. `config/uav_imu_mono.cfg`에서 `vi.ba_gap_rec_reloc=1`을 켜면 `reloc_prev`/`reloc_submap` 복원 KF에서도 `vi.ba_gap_rec_s=15`(`b20`) 타이머가 무장된다.

- **클린 `V2_03_difficult` (`LS_BA_IMU_SHADOW`):** `ep=4` `dba_eff`가 `@5 s 0.306→0.168`, `@10 s 0.431→0.107`, `@15 s 0.303→0.100`, `@20 s 0.182→0.043`(**-45~-76%**)으로 감소했다. 단 `88a2ce9` 대비 후반 `reset`이 1회 늘었다(`3→4`, `ate6 0.110→0.131`, `rpe5 2.91→2.50%`).
- **섭동 50회 중 실제 발동 5건(전부 `V2_03_difficult`: `o0_s1`, `o1_s1`, `o2_s1`, `o2_s2`, `o3_s2`):**

| 지표 (`0 → 1`) | 결과 |
|---|---|
| `ate6` (m) | **`0.122 → 0.110` (`5W/0T/0L`, -10.1%)** |
| `ate6_se3` (m) | **`4W/1T/0L` (-6.3%)** |
| `rpe1` (%) | **`3.56 → 3.28` (`4W/0T/1L`, -8.0%)** |
| `reset` / `cov` | `17 → 17` (`5T`) / `5T` 동일 |

- 클린 15/16·섭동 45/50은 `reloc_submap`/`reloc_prev` 미발동으로 동일하다. `config/uav_imu_mono.cfg`에 반영했다(`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 상속).
