# Visual-Inertial Cold Start

이 문서는 프로세스 시작 직후 활성 지도가 없는 상태에서 첫 시각 지도를 만들고 VI를 정렬하는 cold-start 흐름을 정리한다. 추적 손실, reset, 재위치, 새 지도 generation 이후의 IMU recovery는 [`reset_imu.md`](reset_imu.md)를 따른다.

## 1. 결론

Cold start는 다음 두 단계로 분리한다.

1. **시각 지도 생성:** 단안 초기 포즈와 MapPoint를 만들고 첫 KF 지도를 안정화
2. **VI 정렬:** 최소 4 s / 10 KF 이상에서 자이로 bias, 중력, 속도, 스케일을 추정해 metric world로 변환

두 단계가 같은 옵션 이름으로 묶여 보이지 않도록, `init.*`는 시각 지도 생성, `vi.init_*`는 해당 지도에 VI 정렬을 적용하는 시점·조건으로 해석한다.

| 항목 | 최종 상태 |
|---|---|
| 기본 VI 정렬 | `vi.init=1`, 기본 4 s, `vi.min_kfs=10`, `b_a=0` |
| 자이로 bias | 처음 4 s 이상의 KF 회전 쌍으로 추정 |
| 가속도 bias | 초기 정렬에서는 추정하지 않음 |
| 주기 check | `vi.check_s=5`, 최근 10 s |
| health gate | `vi.gate=1`, 스케일 급변·누적 드리프트 감시 |
| Local VI BA | `vi.ba=1`, `vi.ba_acc_k=5` |
| 가속도 bias random walk | `vi.ba_acc_w_k=1`, 상시 완화 기각. UAV는 gap·재위치 뒤에만 경계 가중치 완화 |
| 지연 재정렬 | `vi.realign=1` |
| 정지 시작 | EuRoC 기본 off, 지상 로봇/ZUPT 계열은 별도 opt-in |
| 휠 스케일 | 휠 로봇은 속도 약결합과 초기 스케일 보정 |

## 2. 단안 시각 초기화

M1은 Essential 행렬과 기준 깊이 1로 첫 단안 지도를 만들었다. 절대 스케일이 없고 빠른 회전·짧은 기선에서 삼각측량 편향이 누적되므로 다음 제한이 확인됐다.

- 키프레임 기선 상한 완화와 시차 문턱 상향은 스케일 수축을 줄이지만 빠른 회전에서 새 점 고갈을 만든다.
- `tri.min_baseline=0.03`이 스케일 유지에 유효했고, 지도 고갈 때만 0.01로 낮추는 `tri.starve_points=150`을 채택했다.
- 새 점이 추적 점보다 2~7% 가깝게 삼각측량되는 절단 편향이 복리로 누적할 수 있다.
- `1/d` inverse-depth는 일부 EuRoC에서 이득이 있었지만 로봇과 짧은 기선에서는 불안정하고 비용이 높아 XYZ를 유지했다.
- M1은 BA 발산과 inverse-depth NaN 거부를 수정했지만 단안 스케일 붕괴와 재설정 문제를 완전히 제거하지 못했다.

M2는 GFTT + upright BRIEF와 KLT bridge를 도입했다.

- 깨끗한 EuRoC 11개에서 M1 대비 ATE/RPE가 크게 개선됐다.
- 남은 reset의 절반은 VI 정렬 실패가 아니라 지도 생성 직후 시각 추적 손실이었다.
- 자이로 예측은 약한 추적을 버티는 대신 일부 구간을 침묵 붕괴로 바꿔 시퀀스별 효과가 달랐다.
- V1_03의 reset은 빠른 움직임에서 추적 점과 KLT 트랙이 부족해 발생했다.

상세 근거: `reports/M1.md`, `reports/M2.md`, `results/M1/`

## 3. 오프라인 VI 정렬

초기 VI 정렬은 VINS-Mono 구조를 따른다.

1. KF 회전 쌍으로 자이로 bias 최소제곱 추정
2. 속도·중력·스케일 선형해
3. `|G|=9.81`을 고정하고 중력 방향 2자유도 정밀화

EuRoC 9개 시퀀스별 중앙값은 다음과 같다.

| 창 길이 | 스케일 오차 p50/p90 | 중력 오차 p50/p90 |
|---|---:|---:|
| 2 s | 약 5.9% / 19.8% | 약 0.91° / 2.7° |
| 4 s | 약 4.5% / 19.0% | 약 0.83° / 1.8° |
| 10 s | 약 3.4% / 10.5% | 약 0.87° / 1.6° |

관찰:

- 자이로 bias 오차는 약 0.001~0.002 rad/s였다.
- 10 s에서는 가속도 bias 추정으로 스케일 오차가 약 1.7%까지 줄었다.
- 2~4 s에서는 가속도 bias가 중력·스케일과 강하게 교환되어 중력 오차가 수십 도까지 커졌다.
- 사전적분 공분산 가중은 짧은 `dt` 구간의 `dt³` 공분산에 해가 지배되어 시각 자세 오차가 빠지고 스케일이 악화됐다.

따라서 초기 정렬은 4 s 이상에서 `b_a=0`, 행 가중 off를 유지한다. 긴 창의 BA/check에서만 가속도 bias를 갱신한다.

원본: `results/M3/vi_init.md`, `reports/M3.md`

## 4. 온라인 cold-start 정렬

활성 지도가 아직 VI 정렬되지 않았고 첫 KF 이후 `vi.init_s` 이상이며 KF가 `vi.min_kfs=10`개 이상이면 `vi_init_align`을 실행한다.

성공 시 전체 초기 지도를 다음과 같이 변환한다.

- KF 자세와 MapPoint
- 시야 통계와 descriptor 시점
- 현재 추적 프레임과 운동 모델
- KF 속도, 가속도 bias, 자이로 bias

궤적은 `frame change at` 이벤트에서 절단되며 `reset`으로 집계하지 않는다. 따라서 평가할 때 first-frame cold start와 reset 후 새 지도 정렬을 분리해야 한다.

깨끗한 EuRoC 11개에서:

- 정렬 직후 구간 Sim3 스케일은 다수 시퀀스에서 0.91~1.09배였다.
- 중력 오차는 대체로 1~2°였다.
- check 스케일과 정렬 후 구간 Sim3 스케일 차이는 약 0.02 이내였다.
- 일부 초기 스케일은 1.27~1.43배까지 틀렸고, 주기 check가 뒤늦게 보정했다.

V2_03처럼 여러 지도 generation이 있는 실행은 전체 요약을 cold-start 한 번의 성능으로 해석하면 안 된다.

## 5. 정지 시작 초기화

M3/M5는 실행 시작 프레임의 흐름이 0.5 s 이상 2 px 미만일 때 정지 후보로 잡았다. 정지 IMU 평균으로 초기 중력과 자이로 bias를 고정한다.

- EuRoC는 개선과 악화가 혼재되어 드론 기본값 off다.
- 지상 로봇은 정지 출발에서 안정성 이득이 있어 채택했다.
- 중력을 고정하면 짧은 창에서 시각 자세 오차를 흡수할 자유도가 줄어 스케일이 흔들릴 수 있다.
- 이 실험은 cold-start 조건이며, reset 후 새 지도의 성능을 별도로 증명하지 않았다.

## 6. 정렬 후 감시

### 6.1 주기 check

`vi.check_s=5`에서 최근 10 s KF로 정렬을 재평가한다.

- `|log(check/GT)|` 중앙값 약 -0.005, p90 약 0.054, p99 약 0.165
- 스케일은 건강 판정에 사용 가능하다.
- 중력은 저여기에서 가속도 bias와 맞바뀌어 25~52°까지 흔들리므로 신뢰도 필터에만 사용한다.

### 6.2 health gate

다음 조건에서 현재 지도를 종료한다.

- 스케일 비 `|log scale| > 0.3`이고 check 중력 오차가 10° 미만
- 이전 정상 check가 있고 새 스케일이 0 이하
- M6 보강: 신뢰 중력에서 누적 `|log scale| > health.scale_hard`
- 속도, 가속도/자이로 bias, 위치 점프, 연속 BA reject 이상

섭동 100회에서 붕괴는 게이트 전 1~2회에서 게이트 후 0회로 줄었다. 이 리셋은 정렬 실패를 즉시 고치는 동작이 아니라 현재 지도 generation 종료와 recovery 흐름 진입을 의미한다.

## 7. Local BA와 지연 스케일 재정렬

### 7.1 Local VI BA

`vi.ba=1`은 KF 간 15차원 IMU 상태 잔차를 Local BA에 넣고, 속도·bias를 자유 변수로 둔다. 사전적분은 BA마다 현재 bias로 다시 계산하며 창 밖 선행 KF는 고정 블록으로 처리한다.

섭동 100회에서:

- reset 366→271
- V1_03 75→18
- V1_02 19→13
- V2_03 241→209
- 깨끗한 V1_03 reset 3→0

### 7.2 가속도 잡음 배율

EuRoC 데이터시트 배율 15→5 실험에서:

- 섭동 reset 279→263
- MH_05 metric ATE 최악 1.23→0.49 m
- 로봇 16개 평균 ATE 약 0.199→0.169 m

플랫폼별 센서 잡음보다 시각-IMU 가중 균형 문제로 판단했고, 최종 프리셋은 `vi.ba_acc_k=5`다.

### 7.3 M7: 초기 `ba` 수렴을 위해 상시 완화하지 않는다

`vi.ba_acc_k`는 가속도 측정 잡음 배율이고, 2026-12-23에 검증한 `vi.ba_acc_w_k`는 가속도 bias random walk `acc_w`의 배율이다. `vi.ba_bnd_wa_k`는 Local BA의 고정 선행 KF와 첫 자유 KF를 잇는 IMU 인자에서만 bias 가중치 `wa`를 낮춘다.

동일한 Local BA 입력에서 IMU 인자 유무만 바꾼 `LS_BA_IMU_SHADOW` 대조는 실제 지도에 영향을 주지 않았다. 첫 gap 후 15~30 s 구간에서 IMU 인자는 `MH_03` 두 시드의 최신 KF 스텝 거리 과대 추정을 1.38~1.60%p 키웠지만, `V1_02/o2_s3`에서는 거리 과소 추정을 -5.17%에서 -2.87%로 줄였다. `MH_03`에서 `vi_init`은 `ba=0`으로 시작했고, 첫 gap 후 15~20 s에도 GT 대비 약 0.15 m/s²의 오차가 남았다. 원시 IMU 적분에서도 GT `ba` 사용 시 거리 편향 -0.16%, 추정 `ba` 사용 시 +1.42%로 같은 방향이었다. 기본 `acc_w=3e-3`과 고정 선행 KF 경계에서 `ba` 갱신이 느려져, 해당 분석에서는 수렴에 15~40 s가 걸린 것으로 해석했다. 이 시간은 모든 cold start의 수렴 시간으로 일반화할 수 없다.

파일럿 30회에서는 `vi.ba_acc_w_k=10`(1.a)과 `vi.ba_bnd_wa_k=20`(1.b) 모두 일부 시드를 개선했다. 그러나 클린 32종(3개 구성, 총 96회)에서는 저여기 주행 중 `ba`가 시각 스케일·중력 오차를 흡수해 회귀했다.

| 플랫폼 | 기준선 → 1.a → 1.b |
|---|---|
| UAV 16종 | 붕괴 0 → 1 → 0, reset 5 → 8 → 7, `rpe1` 기하평균 3.44% → 3.74% → 3.66% |
| UGV 16종 | 붕괴 0 → 1 → 1, reset 40 → 53 → 45, 루프 오수락 10/261 → 45/380 → 19/264 |

`indoor_forward_6`의 `ate6_se3`는 기준 0.185 m에서 1.a 1.237 m, 1.b 1.554 m로 악화했다. **두 상시 완화 후보는 기각**했고, `vi.ba_acc_w_k`와 `vi.ba_bnd_wa_k`의 코드 기본값은 `1.0`으로 유지했다. `vi.ba_acc_w_s`로 `vi_init` 직후만 완화하는 구성도 cold-start 기본값으로 채택하지 않았다.

12월 24일에 채택한 것은 별도 정책이다. **UAV에서 gap·Lost 재위치 후 15초간 고정 선행 KF 경계만 완화**했고, UAV 클린 16종 결과는 기준선과 16/16 바이트 동일했다. 이는 해당 프리셋의 클린 회귀 확인이지, 첫 VI 정렬에서 `ba`가 수렴했다는 증거가 아니다. 이벤트·섭동 결과·GT 분석은 [IMU gap 전파와 복구 게이트](reset_imu.md#7-imu-gap-전파와-복구-게이트)를 참고한다.

### 7.4 지연 재정렬

다음 조건을 모두 만족하는 안정 check에서 지도 전체에 스케일 정렬을 적용한다.

- check 중력 오차 5° 미만
- 직전 check와 스케일 차이 `|log| ≤ 0.05`
- check 스케일과 기존 스케일 차이 `|log| > 0.08`

깨끗한 ATE:

- MH_01 0.508→0.095 m
- MH_04 0.522→0.306 m
- V1_03 0.389→0.224 m

섭동에서 붕괴 0을 유지했고 MH_05 metric ATE p50은 약 1.33→0.26 m로 줄었다. 잘못된 짧은 check를 반복하면 지도가 쪼개지거나 두 realign이 상쇄될 수 있어 계보별 제한은 남은 과제다.

## 8. ZUPT와 휠 오도메트리

초기 ZUPT는 KLT 흐름만으로 정지를 판단해 로봇 저속 이동을 정지로 오분류했다. `cid_office_3` ATE가 0.224→0.731 m로 악화되어 기각했다.

재설계 ZUPT는 시각 흐름과 IMU 가속도 분산을 함께 사용했다.

- 로봇 16개 metric ATE 기하평균 약 -2.6%
- `office1-7` ATE 0.065→0.024 m
- reset 41→41, 루프 FA는 `cid_office_3` 4건만 잔존

휠 속도와 비홀로노믹 제약은 BA의 소프트 factor로 넣었다.

- 로봇 reset 41→40
- loop FA 0/275
- metric Sim3 ATE 기하평균 약 -6.0%
- `cid_office_3` ATE 0.237→0.163 m

최종 상태는 로봇 ZUPT 재설계와 휠 프리셋에 반영했다.

## 9. M7 초기화 옵션 판정

### 9.1 다중 프레임 `init.multi`

- `init.multi=3, keep=0, par=0` 시간 균등 중간 프레임 샘플이 최적 후보였다.
- EuRoC 5종 metric ATE 0.153→0.140 m, RPE1 약 -12.5%, reset 8→4, quick fail 4→1
- `init.multi_parallax=1`은 정지 구간의 0.5 s 퇴화 정렬과 루프 FA 때문에 기각했다.
- 기본은 `init.multi=0`, 고동적 드론에서 opt-in 후보다.

### 9.2 `init.sfm` + `vi.init_guard`

- `init.sfm=1`은 최대 10 프레임 KLT 슬라이딩 창에서 시차 앵커를 찾아 P3P·삼각측량·global BA를 수행하는 시각 초기화다.
- `vi.init_guard=1`은 실제 IMU 커버 스팬, 최소 이동, 조건수 `≤80`, 회전 rms `≤1°`를 정렬 수락 조건으로 둔다.
- EuRoC 5종 ATE 0.153→0.118 m, reset 8→6, loop FA 0
- `cid_office_3` sdrift90 18.44→4.76%
- 로봇 `office1-4`는 저가속 평면 시작에서 ATE 0.041→0.180 m

EuRoC/UZH 고동적 opt-in 조합으로만 채택했다.

### 9.3 초기 움직임과 스케일 표준편차

`vi.init_excite`는 최소 1.5 s 창과 스케일 상대 표준편차 5%를 추가했지만, 섭동 RPE와 로봇 reset/ATE가 악화되어 기본 off다.

`vi.init_sig`도 1.5 s 짧은 창의 실제 스케일 오차를 과소평가했다. 실제 스케일이 2.09~2.37배인 창도 1.7~1.9% 표준편차로 분류되어 기각됐다.

### 9.4 잠정 스케일

`vi.scale_prov`는 초기 스케일 불확실도가 높으면 누적 check 일치 전까지 잠정 상태로 두었다. `cid_office_3` 초기 오류에는 이득이 있었지만 실제 문제는 초기 스케일보다 주행 중 누적 드리프트였고, 전역 하나의 스케일 보정이 궤적 앞뒤를 함께 망칠 수 있어 기본 off다.

## 10. 기각 또는 보류된 초기화 후보

- `vi.init_ba_prior`: MH_04 개선과 MH_02 악화로 기각
- `vi.realign_keep_g`: 섭동 MH_05와 로봇 악화
- `vi.realign_grav=2°`: MH_02 악화
- `vi.ba_fixed_max=1/5`: 로봇과 일부 EuRoC 악화
- `vi.gap_propagate`과 drop recovery는 초기화가 아니라 [`reset_imu.md`](reset_imu.md)의 범위
- `kf.decouple`: stereo와 섭동에서 새 점 공급 부족·reset 증가

## 11. 플랫폼별 cold-start 설정

| 플랫폼 | 핵심 설정 |
|---|---|
| EuRoC/고동적 드론 | 4 s 정렬, check 5 s, gate, BA, realign, weak prior; 정지 시작 off |
| 지상 로봇 mono | 정지 시작, 재설계 ZUPT, gate, BA, realign |
| 지상 휠 로봇 | 위 구성 + 휠 속도 약결합과 초기 스케일 보정 |
| Stereo UZH/EuRoC | 초기화와 local scale은 mono 결과와 분리 검증 |

옵션의 정확한 기본값과 채택 상태는 `docs/options.md` 4.7절을 따른다.

## 12. 플랫폼별 개선 방향 (UAV / UGV 분리)

두 플랫폼은 미터 스케일의 출처가 다르므로 cold-start 개선 방향을 분리한다. 지상주행 로봇은 이제 **휠 오도메트리가 항상 있다**(`ugv_wheel_imu_mono.cfg`)는 전제를 따른다.

### 12.1 UGV (휠 상시 보유) — 2026-12-25 실험 결과

현재 코드 기준 공백 및 수정 완료 항목:
- **버그 수정 (`init.sfm=1` + `vi.static=1`):**
  - [`system.cpp`](../slam/system.cpp)의 `vi_imu_` 트리밍 조건이 `have_init_ref_`만 확인하고 `sfm_win_`을 보지 않아, `init.sfm`이 창을 모으는 동안 앞쪽 KF와 정지 구간 IMU 샘플이 `t - 1.0 s` 밖으로 잘려 나갔다. *(UAV `uav_imu_mono.cfg`에도 영향을 주는 버그이므로 UAV 회귀 확인 필요.)*
  - [`system_init.cpp`](../slam/system_init.cpp)에서 `sfm_win_.pop_front()`와 움직임 시작 직후 `vi_static_end_ < last_init_t_` 조건이 정지 구간(`vi_static_ref_`/`vi_static_end_`)을 `0.00 s`로 초기화했다.
  - 수정 후 `cid_apartment1_3`(`static used 4.83 s`, `g ratio 1.000`)와 `cid_office_3`(`static used 2.70 s`, `g ratio 1.000`)에서 정지 초기화가 정상 복구됐다.
- **신규 opt-in 옵션(기본 `0`, off 시 `office1-4` `traj.txt` 바이트 동일):**
  - `init.sfm_wheel_ds` / `init.sfm_wheel_min_m`: 픽셀 시차/시간(`0.25 s`) 대신 휠 직진 이동 거리(`|vx|·dt`, 제자리 회전 오발동 배제)로 임시 KF 승격 및 앵커 기선을 요구.
  - `wheel.init_robust`: 스칼라 `l_wheel / l_vis` 대신 KF 쌍별 `wheel_gyro_delta` / IMU 프레임 변위 비의 중앙값 사용(슬립 `mean_dw > wheel.slip_w` 제외).

마운트된 UGV 16종(`OpenLORIS 14` + `cid_apartment1_3`, `cid_office_3`; `cid_apartment1_1/2`, `cid_office_1/2`는 `/data/cid_sims/` 미보유, `ugv_wheel_imu_mono.cfg`, `sys.async=0`):

| 구성 | `inits` | 총 `reset` (OL14) | `quick_reset` (≤5 KF) | `cov` mean | `rpe1` gm (OL14) | `rpe5` gm (OL14) | `ate6` gm (OL14) | `ate6_se3` gm | `\|log s\|` mean |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `ugv_cs_base` | 52 | 39 (6) | 24 | **0.875** | **6.81%** (6.92%) | 4.64% (4.83%) | 0.0637 (0.0557) | **0.0809** | **0.0495** |
| `ugv_cs_sfm` (`init.sfm=1`, 수정 전) | 55 | 42 (1) | 13 | 0.866 | 7.48% (7.29%) | 4.75% (4.68%) | 0.0630 (0.0540) | 0.0870 | 0.0473 |
| **`ugv_cs_final`** (`sfm`+수정+`wds=0.04/min=0.06`+`wrob=1`) | **28** | **18 (1)** | **0** | 0.856 | 7.26% (7.19%) | **4.24% (4.10%)** | **0.0584 (0.0497)** | 0.0886 | 0.0528 |

파일럿·보조 확인 요약:
- `vi.realign=0`(7종 파일럿): `office1-4`(`ate6 0.020→0.126`, `scale 0.994→0.899`)·`office1-7`(`0.022→0.134`, `1.008→0.895`)·`home1-2`(`0.168→0.316`)가 크게 악화해 **기각**.
- `wheel.init_robust=1` 단독(6종 파일럿 vs 수정 전 `sfm`): 발동 5/5 전승(`home1-4` `scale 1.204→1.018`, `home1-3` `ate6 0.294→0.136`, `cid_office_3` `rpe1 8.02→5.16%`).
- `init.sfm_wheel_min_m=0.15`(6종 파일럿): `office1-4` 출발 지연으로 `cov 0.85→0.44` → `0.06`으로 조정해 `cov 0.82` 회복.
- `vi.reset_carry=1, bg_sigma=0.005, vi.realign_lineage=1`(`cid_apartment1_3` 단독): `reset 33→38`, `ate6 0.142→0.234`, `rpe1 8.01→9.16%`로 악화(**UGV 미채택**).

판정 상태 (2라운드 완료):
- 1라운드 `ugv_cs_final` 회귀 원인 분리:
  - `cid_office_3` (`rpe1 4.68→7.74%`, `scale 1.031→1.120`): 저여기 순수 IMU `vi check`가 `0.860 → 1.116`으로 흔들리며 `vi realign`이 `1.087 × 3` 과잉 발동.
  - `home1-4` (`scale 1.056→1.119`): `vi realign 1.1866` 과잉 발동.
  - `office1-2` (`cov 0.97→0.79`, 실제 `862/900` 포즈·리셋 0): `vi init` 이전 구간이 `4.97 s`(< 5.0 s 컷오프)로 `eval.py` 집계에서 잘린 착시.
- 2라운드 신규 opt-in 옵션(기본 `0`, off 시 `office1-4` `traj.txt` 바이트 동일):
  - `wheel.realign_mode`: `1`=휠 교차 일치 시에만 `vi realign` 허용, `2`=연속 2회 `w_scale`(`wheel_gyro_delta` 중앙값) 일치 시 `w_scale`로 직접 재정렬(중력 `+z` 유지).
  - `vi.static_bg_sigma` / `vi.static_no_g`: `vi.static=1`에서 `bg` soft prior 및 중력 고정 해제 변형.
- 2라운드 파일럿 판정:
  - `wheel.realign_mode=1`(`ugv_r2_wgate`): `home1-1`은 개선(`scale 1.084→1.018`, `se3 0.232→0.184`)했지만 `home1-4`에서 실제 시각 축소(`vi 1.1866 vs w_scale 1.1094`)를 차단만 해 `ate6 0.306`, `rpe1 15.49%`로 악화 → **기각**.
  - `vi.static_bg_sigma=0.005`(`ugv_r2_sbg`) / `+ vi.static_no_g=1`(`ugv_r2_snog`): `cafe1-1`·`office1-1` 동일, `cid_office_3` `ate6 0.186→0.265/0.274`, `rev90 0.340→0.583/0.889 m`로 악화 → **UGV 기각**.
- **2라운드 전체 16종 (`ugv_r2_wdrv` = `ugv_cs_final` + `wheel.realign_mode=2`):**

| 지표 (16종 / OL14) | `ugv_cs_base` | `ugv_cs_final` | **`ugv_r2_wdrv`** |
|---|---:|---:|---:|
| 총 `reset` (OL14) | 39 (6) | **18 (1)** | 19 (2) |
| `quick_reset` (≤5 KF) | 24 | **0** | **0** |
| `rpe5` 공통 9 gm (OL14 n=7) | 4.64% (4.83%) | 4.77% (4.71%) | **4.24% (4.43%)** |
| `\|log s\|` mean (OL14) | 0.0495 (0.0492) | 0.0528 (0.0479) | **0.0434 (0.0406)** |
| `ate6` gm (OL14) | 0.0637 (0.0557) | **0.0584 (0.0497)** | 0.0608 (0.0566) |
| `ate6_se3` gm (OL14) | **0.0809 (0.0715)** | 0.0886 (0.0780) | 0.0831 (0.0775) |
| `rpe1` gm (OL14) | **6.81% (6.92%)** | 7.26% (7.19%) | 7.36% (7.72%) |
| `cov` mean | **0.875** | 0.856 | 0.845 |

  - `cid_apartment1_3`(reset `33→17`, `rpe1 8.01→5.79%`, `rpe5 4.67→3.73%`, `ate6 0.142→0.123`, `se3 0.178→0.151`, `rev90 0.116→0.082 m`), `cid_office_3`(`ate6 0.189→0.083`, `se3 0.206→0.121`, `rev90 0.433→0.137 m`), `cafe1-1/2`, `home1-1/2/3/4/5` 등 **장거리·실주행 9/9에서 `ate6_se3` 전승**.
  - `rpe1`·`ate6` 회귀의 단일 이상치는 OpenLORIS 휠이 7% 짧은 `office1-2`(`M7 §8.17` `wheel/GT=0.932`, `w_scale 0.8590` vs `vi 0.9481` → `scale 0.966→1.131`, `ate6 0.008→0.057`, `rpe1 4.66→10.78%`).
- **3라운드 휠-VI 불일치 가드 (`wheel.realign_agree=0.08`, 같은 부호 + `|log(w_scale/vi_scale)| <= 0.08`) → 채택 (`config/ugv_wheel_imu_mono.cfg` 반영):**
  - `ugv_r2_wdrv`의 `office1-2` 이상치(`w=0.8590 vs vi=0.9481`, `0.0987`)를 차단해 `ate6 0.057→0.008 m`, `rpe1 10.78→4.66%`, `scale 1.131→0.966`으로 복구했다.
  - `home1-1` 과잉 재정렬 4건(`rpe1 10.98→9.73%`, `rpe5 7.13→6.00%`)과 `home1-5` 반대 부호 1건(`cov 0.78→0.84`, `scale 1.039→1.024`)도 차단했다.
  - 단 `cid_apartment1_3`에서는 같은 방향의 큰 시각 축소(`w=1.2830 vs vi=1.0842`, `1.3473 vs 1.1635`)까지 막혀 `reset 17→16`이나 `scale 1.054→1.198`, `ate6 0.123→0.236`으로 악화했다(후속 후보: 같은 부호이면 크기 차이를 넓히는 비대칭 가드).

- **4라운드 비대칭 가드 (`ugv_r4_asym`, 같은 부호에서 `|log(w/vi)| <= 0.08` 또는 `|log w| > |log vi| >= vi.realign_min`) → 채택 반영:**
  - `cid_apartment1_3`의 같은 방향 대스케일 축소(`w=1.2830 vs vi=1.0842` 등)가 다시 허용되며 **`reset 17, rpe1 5.79%, rpe5 3.73%, ate6 0.123 m, se3 0.151 m, scale 1.054`**로 복구됐다.
  - `office1-2`(`ate6 0.008 m, rpe1 4.66%, scale 0.966`), `home1-1`(`rpe1 9.73%, rpe5 6.00%`), `home1-3`(`ate6 0.142 m, scale 0.983`)도 모두 이득을 유지했다.
  - 기각된 `vi.static_bg_sigma` / `vi.static_no_g` 실험 플래그는 코드에서 제거했다.

| 지표 (16종 / OL14) | `ugv_cs_base` | `ugv_r2_wdrv` | `ugv_r3_wdrvg` (대칭 0.08) | **`ugv_r4_asym` (채택)** |
|---|---:|---:|---:|---:|
| 총 `reset` (OL14) | 39 (6) | 19 (2) | **18 (2)** | 19 (2) |
| `quick_reset` (≤5 KF) | 24 | **0** | **0** | **0** |
| `rpe1` gm (OL14) | **6.81% (6.92%)** | 7.36% (7.72%) | 7.17% (7.24%) | **6.94%** (7.17%) |
| `rpe5` gm (OL14) | 4.64% (4.83%) | 4.06% (4.17%) | 4.07% (3.98%) | **3.87% (3.92%)** |
| `ate6` gm (OL14) | 0.0637 (0.0557) | 0.0608 (0.0566) | 0.0584 (0.0508) | **0.0559 (0.0505)** |
| `\|log s\|` mean (OL14) | 0.0495 (0.0492) | 0.0434 (0.0406) | 0.0427 (**0.0320**) | **0.0355** (0.0329) |
| `ate6_se3` gm (OL14) | **0.0809 (0.0715)** | 0.0831 (0.0775) | 0.0871 (0.0777) | 0.0837 (0.0774) |
| `cov` mean | **0.875** | 0.845 | 0.851 | 0.850 |

  - `config/ugv_wheel_imu_mono.cfg`는 `init.sfm=1`, `init.sfm_wheel_ds=0.04`, `init.sfm_wheel_min_m=0.06`, `wheel.init_robust=1`, `wheel.realign_mode=2`, `wheel.realign_agree=0.08` 유지(비대칭 가드는 `slam/system_vi.cpp`에 반영).

### 12.2 UAV (IMU-only, 고동적) — 2026-12-25 실험 결과

- **버그 수정 채택 (`7117c7d`, [`system.cpp`](../slam/system.cpp) `vi_imu_` 트리밍):** `init.sfm=1` 창 수집 중 `t - 1.0 s` 밖으로 잘리던 `vi_imu_`를 보존하자, `uav_imu_mono.cfg` 클린 16종(`EuRoC 11 + UZH-FPV 5`, `sys.async=0`)에서 직전 기준(`rec_combo_20261225`, `bed1fde`) 대비 전 주요 정확도 지표가 크게 개선됐다.
  - `vi_init` 시점이 `MH_03` 2.1 s, `MH_05` 1.5 s, `V1_02` 1.4 s, `V2_02` 1.8 s, `V2_03` 1.2 s, `indoor_forward_5` 4.2 s 앞당겨지고 `cond`/`rot_rms`가 전반적으로 감소했다.

| 지표 (`UAV 16`) | `bed1fde` (수정 전) | **`7117c7d` (수정 후)** | 변화 |
|---|---:|---:|---:|
| `cov` mean | 0.9499 | **0.9599** | **+1.00%p** |
| `rpe1` gm | 3.4942% | **3.2126%** | **-8.1%** |
| `rpe5` gm | 2.3721% | **2.1403%** | **-9.8%** |
| `ate6` gm | 0.1037 m | **0.0953 m** | **-8.1%** |
| `ate6_se3` gm | 0.1675 m | **0.1547 m** | **-7.6%** |
| `\|log s\|` mean | 0.0321 | **0.0285** | **-11.2%** |
| `reset` sum | **6** | 7 | +1 |

  - 대표 개선: `indoor_forward_5`(`rpe1 9.30→4.09%`, `ate6 0.538→0.107 m`, `scale 1.105→1.036`), `MH_03_medium`(`rpe1 6.39→3.94%`, `ate6 0.117→0.057 m`, `realign 1→0`), `V1_01_easy`(`ate6 0.052→0.018 m`), `indoor_forward_9`(`rpe1 4.12→3.06%`).
- **UAV 파일럿 8종(`MH_03/05`, `V1_02/03`, `V2_01/03`, `indoor_forward_6/7`, `V1_01` off 시 `BYTE_IDENTICAL`):**
  - **`vi.init_ba_rec=1` (기각, 기본 `0`):** `vi_init` 직후 `vi.ba_gap_rec_s=15`(`b20`)를 무장하자 초기 저여기 구간에서 `ba`가 스케일/중력 오차를 흡수해 **5/8 악화**(`MH_05` `rpe1 3.37→10.64%`, `ate6 0.226→0.440 m`, `scale 0.969→0.920`; `indoor_forward_7` `ate6 0.377→1.216 m`, `rev90 0.983→3.243 m`; `V1_03` `rpe1 4.48→6.00%`; `V2_01` `rpe1 3.38→5.09%`).
  - **`init.sfm_rot_comp=1` (무변화, 기본 `0`):** 8/8 시퀀스에서 `uav_cs_cur`와 완전히 동일한 지표(클린 시작에서는 이미 병진 시차로 앵커 선정).
  - *두 실험 플래그(`vi.init_ba_rec`, `init.sfm_rot_comp`)는 코드에서 제거했다(`90c91ac`).*
- **EuRoC 11종 `vi.static` / `bg`-only soft prior A/B (`static used` 8/11 발동, `2.55~6.35 s`):**

| 지표 (`EuRoC 11`) | **`vi.static=0` (현행)** | `vi.static=1` (hard `bg`+`g`) | `bg`-only soft (`σ=0.005, no_g=1`) |
|---|---:|---:|---:|
| `reset` sum | 6 | 6 | **5** (`V2_01` 1→0) |
| `cov` mean | 0.9426 | **0.9435** | 0.9433 |
| **`rpe1` gm** | **3.2608%** | 3.4239% (+5.0%) | 3.7012% (+13.5%) |
| **`rpe5` gm** | **1.9550%** | 2.1313% (+9.0%) | 2.3742% (+21.4%) |
| `ate6` gm | 0.0833 m | **0.0810 m** | 0.0916 m |
| `ate6_se3` gm | 0.1241 m | **0.1235 m** | 0.1374 m |
| `\|log s\|` mean | 0.0312 | **0.0301** | 0.0358 |

  - `bg`-only soft prior는 `MH_05`(`rpe1 3.37→7.77%`), `V1_02`(`4.84→6.77%`), `MH_03`(`3.94→5.64%`)에서 크게 악화했고 hard `vi.static=1`도 RPE가 후퇴했다. **UAV `uav_imu_mono.cfg`는 `vi.static=0` 유지 확정.**
- **`LS_BA_IMU_SHADOW` + `tools/gap_gt_check.py` cold-start vs reset episode 계측 (`MH_03/05`, `V1_02`, `V2_03`, `uav_imu_mono.cfg`, `sys.async=0`):**

| episode | `trigger` | `strict K=3` | @2 s `dba_eff / dv / dbg` | @15 s `dba_eff / dv / dbg` | `scale` | `rot` |
|---|---|---:|---:|---:|---:|---:|
| `MH03 ep=0` | `vi_init` | **0.8 s** | `0.023 / 0.026 / 0.0019` | `0.041 / 0.020 / 0.0009` | `0.970` | `2.7°` |
| `MH05 ep=0` | `vi_init` | **5.5 s** | `0.037 / 0.023 / 0.0018` | `0.042 / 0.021 / 0.0011` | `0.969` | `1.5°` |
| `V102 ep=0` | `vi_init` | **1.7 s** | `0.044 / 0.029 / 0.0026` | `0.114 / 0.052 / 0.0026` | `1.038` | `1.9°` |
| `V203 ep=0` | `vi_init` | `18.3 s` | `0.093 / 0.050 / 0.0023` | `0.123 / 0.029 / 0.0059` | **`1.084`** | `0.9°` |
| `V203 ep=4` | `reloc_submap` | `never` | `0.074 / 0.062 / 0.0033` | **`0.303 / 0.055 / 0.0031`** | `1.038` | **`4.3°`** |

  - 클린 UAV cold-start `vi_init`은 `+2 s` 시점에 이미 `dbg 0.0018~0.0026 rad/s`로 정확하며, `MH03`/`MH05`/`V102`는 `0.8~5.5 s`에 `strict K=3`을 통과한다(이것이 `vi.static`·`bg`-only soft prior·`vi.init_ba_rec`가 모두 회귀한 이유).
  - 전 구간 `strict+scale K=3`(`|log s| < 0.03`)은 `never`였다. 남은 핵심 병목은 초기/구간 **스케일 오차(3~8%)**와 reset 후 **`reloc_submap`(`V203 ep=4`: `dba_eff 0.30~0.43`, `rot 4.3°`)**이다.
- **`vi.init_map_ba=1` (ORB-SLAM3식 inertial-only MAP 정밀화, `vi_init.cpp`, 기본 `0`, `V1_01` off 시 `BYTE_IDENTICAL`) 파일럿 6종 (`σ_ba=0.15 m/s²`, `σ_bg=0.02 rad/s`, 시각 오차 플로어 `0.3° / 1 cm/s / 1 cm`):**

| seq (`cond`) | `rst` | `rpe1%` | `rpe5%` | `ate6` (m) | `ate6_se3` (m) | `scale` |
|---|---:|---:|---:|---:|---:|---:|
| `MH_03_medium` (`9.89`) | `0→0` | `3.94→4.49` | `4.01→4.22` | `0.057→0.062` | `0.125→0.148` | `0.970→0.963` |
| `MH_05_difficult` (`9.55`) | `0→0` | `3.37→3.67` | `2.30→3.69` | `0.226→0.274` | `0.333→0.307` | `0.969→0.981` |
| `V1_02_medium` (`31.8`) | `0→0` | `4.84→` **`3.84`** | `2.83→` **`2.33`** | `0.127→` **`0.109`** | `0.142→` **`0.110`** | `1.038→` **`1.010`** |
| `V1_03_difficult` (`10.1`) | `0→0` | `4.48→6.03` | `1.32→2.13` | `0.108→0.141` | `0.136→0.172` | `1.048→1.075` |
| `V2_03_difficult` (`35.4`) | `4→` **`3`** | `4.49→` **`4.18`** | `2.57→2.91` | `0.166→` **`0.110`** | `0.201→` **`0.147`** | `1.084→` **`1.063`** |
| `indoor_forward_5` (`9.4`) | `0→0` | `4.09→5.96` | `3.34→4.86` | `0.107→0.167` | `0.284→0.364` | `1.036→1.048` |

  - 6종 집계: `rpe1 gm 4.17→4.60%`, `rpe5 gm 2.58→3.21%`, `ate6 gm 0.121→0.130 m`, `se3 gm 0.189→0.189 m`, `|log s| mean 0.0437→0.0411`, `reset 4→3`.
  - **판정:** 무조건 적용(`mode=1`)은 조건수가 좋은 4종(`cond 9.4~10.1`)에서 `ba`가 과적합해 RPE를 악화시켰으므로 채택하지 않고, **`mode=2`(`ba=0` 고정)**와 **`mode=1 + vi.init_map_ba_min_cond=20`**을 전체 UAV 16종에서 비교했다.
- **전체 `UAV 16` / `EuRoC 11` 비교 (`vi.init_map_ba=2` vs `vi.init_map_ba=1, min_cond=20`):**

| 지표 (`UAV 16`) | `bed1fde` (초기) | `7117c7d` (`vi_imu_` 수정) | `mode=2` (`ba=0`) | **`mode=1, cond≥20` (채택)** |
|---|---:|---:|---:|---:|
| **`rpe1` gm** | 3.494% | 3.213% | 3.097% | **3.026%** (-13.4% vs 초기) |
| **`rpe5` gm** | 2.372% | 2.140% | 2.089% | **2.083%** (-12.2% vs 초기) |
| **`ate6` gm** | 0.1037 m | 0.0953 m | 0.1020 m | **0.0918 m** (-11.5% vs 초기) |
| **`ate6_se3` gm** | 0.1675 m | 0.1547 m | 0.1471 m | **0.1379 m** (-17.7% vs 초기) |
| **`\|log s\|` mean** | 0.0321 | 0.0285 | 0.0244 | **0.0232** (-27.7% vs 초기) |
| `cov` mean | 0.9499 | 0.9599 | **0.9617** | 0.9584 |
| `reset` sum | **6** | 7 | **6** | **6** |

| 지표 (`EuRoC 11`) | `7117c7d` (`base`) | `mode=2` (`ba=0`) | **`mode=1, cond≥20`** | 변화 (`base` 대비) |
|---|---:|---:|---:|---:|
| **`rpe1` gm** | 3.261% | 2.948% | **2.844%** | **-12.8%** |
| **`rpe5` gm** | 1.955% | 1.784% | **1.768%** | **-9.6%** |
| **`ate6` gm** | 0.0833 m | 0.0799 m | **0.0761 m** | **-8.6%** |
| **`ate6_se3` gm** | 0.1241 m | 0.1039 m | **0.1010 m** | **-18.6%** |
| **`\|log s\|` mean** | 0.0312 | **0.0210** | 0.0217 | **-30.4%** |
| `cov` mean | 0.9426 | 0.9452 | **0.9461** | **+0.35%p** |
| **`reset` sum** | 6 | 5 | **4** | **-33.3%** |

  - **`config/uav_imu_mono.cfg` 채택 반영 완료 (`vi.init_map_ba=1`, `vi.init_map_ba_min_cond=20`).** EuRoC 11에서 발동된 **7/7 전승**(`MH_01` `rpe1 3.52→1.61%`, `se3 0.148→0.036 m`, `scale 1.035→0.998`; `V2_01` `reset 1→0`, `rpe1 3.38→2.46%`; `V2_03` `reset 4→3`, `ate6 0.166→0.110 m`; `V1_02` `rpe1 4.84→3.84%`, `scale 1.038→1.010`). UZH-FPV 5에서는 `f5/f9/f10` 미발동, `f6`(`ate6 0.243→0.305`)·`f7`(`reset 1→2`, `ate6 0.377→0.442`) 소폭 후퇴했으나 UAV 16 전체 지표는 모두 개선.
- **UAV 섭동 50회 회귀 확인 (`rec_combo_20261225` `bed1fde` → `88a2ce9`, 5 시퀀스 × 5 offset × seed 1,2, 5% 드롭):**

| 지표 (`perturb-50`) | `bed1fde` | **`88a2ce9`** | 비고 |
|---|---:|---:|---|
| 붕괴 (`sdrift90 > 30%`) | 0 | **0** | 유지 |
| 총 `reset` (발생 run) | 38 (17) | **38** (19) | `V2_03` `31→29`, `V1_03` `0→2` |
| `cov` mean | 0.9114 | **0.9187** | **+0.73%p (`35W/14T/1L`)** |
| `rpe1` gm / p50 / p90 | 4.020% / 3.87 / 5.70 | **3.985% / 3.81 / 5.63** | 개선 (`24W/4T/22L`) |
| `rpe5` gm | **2.363%** | 2.413% | +2.1% (`23W/4T/23L`) |
| `ate6` gm | 0.0991 m | **0.0989 m** | `MH_05` `0.159→0.121 m` |
| `ate6_se3` gm | **0.1303 m** | 0.1355 m | +4.0% |
| `\|log s\|` mean | 0.0358 | **0.0341** | `V2_03` `0.059→0.044` (-25.4%) |
| `rev90` p50 | **0.1703 m** | 0.1917 m | — |

  - **판정: `88a2ce9` (`uav_imu_mono.cfg`) 유지 확정.** 붕괴 0·총 리셋 동일·커버리지 35승 1패·`rpe1`/`|log s|` 개선으로 섭동 회귀 통과.
- **남은 과제 (`reloc_submap` 후속 완료 → [`reset_imu.md`](reset_imu.md) §18.4):**
  - `vi.ba_gap_rec_reloc=1`을 `config/uav_imu_mono.cfg`에 채택했다(`V2_03` 섭동 발동 5/5 `ate6` 전승 `-10.1%`, `rpe1 -8.0%`, `reset 17→17`; 클린 `V2_03` `ep=4` `dba_eff` `-45~-76%`).
  - 클린 15/16·섭동 45/50은 `reloc_submap` 미발동으로 동일하다.

### 12.3 공통 주의 사항 (`reset_imu.md` 반영)

- **과신하는 내부 지표로 게이트하지 않는다:** `ba_std`, `dba3`, 사후 시각-IMU 잔차, 홀드아웃 재투영 RMSE, 미보정 `Σ_ba`(2σ 커버리지 34.1%)는 모두 GT 수렴/metric 오차와 어긋났다.
- **긴 단일 사전적분 인자 지양:** 키프레임 삭제 후 연속 IMU 샘플 링크 복원(전체/회전만)은 모두 미채택이었다. 임시 KF를 모아도 촘촘한 IMU 체인을 유지한다.
- **미채택/제외:** UGV에서 상시 `ba` 완화·`b20` timer15·`P2.2`(`ba`+중력 이월)·`P3`(`Σ_ba` 경계 가중치)는 재시험하지 않는다.

### 12.4 2026-12-29 §13 5개 잔여 과제 정량 감사 · Huber MAP · 정규화 MAP `vi check` 채택

- **Episode 분리 분석 도구 신규 추가 (`tools/cold_start_eval.py`, §13 #5 해소):**
  - 모든 실행을 `ep=0`(cold-start)과 `ep>=1`(reset 후 새 지도)로 분리해 `aligned`, `qfail(≤5 KF)`, `delay_p50`, `|ls|_init`, `|ls|_seg`, `grav_init`, `realigns`, `BA_relax_p50`을 자동 집계하고, 매 `vi check`와 `vi realign`의 정확도·전후 개선(`helped/hurt/tie`)을 GT 대비 감사한다.
  - 기존 기준선(`val_uav_m3` + `val_uav_m3_s34` 섭동 100회) 감사 결과: `ep=0`(`n=100`, 90 aligned) `|ls|_init p50/p90 = 1.54% / 4.86%`인 반면, `ep>=1`(`n=65`, 29 aligned)은 `2.65% / 16.95%`(`|ls|_seg p90 = 23.37%`)로 최악 10건(`10~42%`) 전원이 `rot_rms = 0.43~0.70°`·`cond ≥ 20` 구간에서 단일 시각 KF 구간 이상치에 L2 `vi.init_map_ba`가 끌려간 결과였다.
  - 기존 비제약 선형 `vi.check_ba=1` 감사 결과: 저여기 호버 구간(`MH_01_easy` 등)에서 `ba ↔ G` 공선성으로 `gravity = 30.5~55.9°`, `|ba| = 5.5~8.1 m/s²`, `scale = 3.73` 폭주가 발생했고, 섭동 100회(`n=1,750`)에서 `|ba|>0.5 m/s²` 점검 55건의 `ck_dg p50 = 7.98°`(정상 `0.57°`의 14×)·오중력 경보(`GT<2°`, `ck_dg>5°`) 32건이 확인됐다.
  - Local BA 고정 KF 스케일 구속(§13 #3) 계측: UAV Local VI-BA는 여기 시 이미 자체 스케일을 완화(`MH_03 -3.02%`, `V1_02 -2.33%`, `V2_01 -2.79%`)하고 있으며, UGV 장거리 복도는 단안 삼각측량 편향으로 `+12~22%` 표류해 무조건 해제(`vi.ba_fixed_max=1`)가 악화되는 구조임을 재확인했다.
- **신규 opt-in 구현 (`slam/vi_init.{h,cpp}`, `slam/system*.{h,cpp}`, `tests/test_m3.cpp`, 전부 기본 `0`, `V1_01_easy`·`office1-4` off 시 100% 바이트 동일, `ctest 7/7`):**
  - `vi.init_map_huber` (기본 `0`): `run_map_lm()`의 9-DoF 백색화 잔차에 Huber IRLS 손실 + 초기 스케일 고정 2% 스텝 비례 시각 위치 공분산 플로어(`(0.02·step_m)²`) 적용(`max_it=15`, `max_dlog=1.0`).
  - `vi.init_map_ba=3` (하이브리드, 기본 `0`): `cond ≥ min_cond`는 `ba` 자유, `cond < min_cond`는 `ba=0` 고정 MAP 정밀화.
  - `vi.check_map_ba` (`0|1|2`, 기본 `0`): `vi check`를 `(g=+z, s=1, ba=ba0, bg=bg0)` 출발 + QR 초기 속도 + 가우시안 사전(`σ_ba=0.15 m/s²`, `σ_bg=0.02 rad/s`, `1`=최근 Local VI-BA `kf->ba` 중앙값, `2`=0) + Huber/스텝 플로어 + 사후 Fisher 분산(`H^{-1}(is,is)`) 기반 정규화 MAP으로 대체.
  - `vi.realign_max_sig`, `vi.realign_both_min` (`1|2`, 연속 2회 기하평균 감쇠), `vi.realign_max_ba` (모두 기본 `0`, opt-in 유지).
- **UAV 전체 검증 (클린 16종 + 섭동 50회 `s1,s2`, `sys.async=0`, `build_snap/run_seq_cs1`):**

| 스위트 / 지표 | `base` (`val_uav_m3`) | `hub` (`huber=3.0`) | **`cmap` (`huber=3.0 + check_map_ba=1`, 채택)** |
|---|---:|---:|---:|
| **UAV 16 클린** `rst` (EuRoC 11) | 6 (6) | **4 (4)** | **4 (4)** (`V2_03` 5→3) |
| `cov` / `rpe1` gm (EuRoC 11) | 0.961 / 2.67% (2.91%) | **0.963 / 2.62% (2.76%)** | **0.963** / 2.67% (**2.84%**) |
| `ate6` gm (EuRoC 11) / `se3` (EuRoC 11) | 0.0861 (0.0746) / 0.1185 (0.0978) | **0.0847 (0.0710)** / 0.1194 (**0.0949**) | **0.0854 (0.0719)** / 0.1203 (**0.0960**) |
| Loop FA | 0 / 419 (0.0%) | **0 / 418 (0.0%)** | **0 / 417 (0.0%)** |
| `vi check` 오중력 경보 (`>5° / >10°`) | 4 / 3 (1.6% / 1.2%) | 4 / 3 (1.6% / 1.2%) | **0 / 0 (0.0% / 0.0%)** |
| `vi check` `\|log(ck/gt)\|` p90 / `>8%` | 3.80% / 4 (1.6%) | 3.94% / 5 (1.9%) | **3.23% (−15.0%) / 3 (1.2%)** |
| `vi realign` scale 악화 / grav 악화 | 2 / 1 | 2 / 2 | **0 / 0** (grav `0.87→0.33°`) |
| **UAV 섭동 50 (`s1,s2`)** 붕괴 / **`rst`** | 0 / 36 | 0 / 34 | **0 / 33 (−8.3%, `V2_03` 28→24)** |
| `rpe1` gm / `rpe5` gm | 3.85% / 2.18% | **3.79%** / 2.13% | **3.80% / 2.12% (−2.8%)** |
| **`ate6` gm / `ate6_se3` gm / `rev90` p50** | 0.0946 / 0.1233 / 0.165 m | 0.0923 / **0.1181** / 0.154 m | **0.0910 (−3.8%) / 0.1187 (−3.7%) / 0.152 m (−7.9%)** |
| Loop FA (max rot err) | 0 / 1,928 (3.65°) | **0 / 2,013** (3.97°) | **0 / 1,981 (0.0%, max 2.85°)** |
| `ep=0` `cond≥20` `\|ls\|_init` p50 | 1.51% | **1.19% (−21.2%)** | **1.19% (−21.2%)** |
| `vi check` 오중력 경보 (`>5° / >10°`) | 15 / 11 (1.7% / 1.3%) | 16 / 10 (1.8% / 1.2%) | **0 / 0 (0.0% / 0.0%)** (`n=862`) |
| `vi check` `\|log(ck/gt)\|` p90 / `>8%` | 4.84% / 33 (3.8%) | 4.84% / 34 (3.9%) | **3.91% (−19.2%) / 21 (2.4%, −36%)** |
| `vi realign` post `\|ls\|` / grav p90 | 4.65% / 1.12° (8W/4L) | 4.22% / 1.14° (8W/4L) | **3.66% / 0.83° (11W/2L)** |

  - **`config/uav_imu_mono.cfg` 채택 반영 (`vi.init_map_huber=3.0`, `vi.check_map_ba=1`):** UAV 66회(`16+50`) 전체에서 오중력 경보 **19→0건(0.0%, `n=1,111`)**, 리셋 **42→37건(−11.9%)**, Loop FA **0/2,398(0.0%)**, `V2_03` 클린 `ep>=1` `health scale drift 1.584` 리셋 완전 제거(`ate6 0.190→0.122 m`).
  - **자식 프리셋 회귀 PASS:** `uav_imu_stereo.cfg`(`MH_01/05`, `V1_01`, `V2_03` 4/4 `rst 0`, 수치 동일, Loop FA `0/120`), `uav_imu_mono_tof.cfg`(`V1_01` 동일).
- **UGV 21종 (`ugv_wheel_imu_mono.cfg`, `sys.async=0`) 및 저가속 비휠 로봇 (§13 #4) 검증:**
  - *UGV 21종 (`ugv_base` vs `ugv_cmap` vs `ugv_cmap_geo`):* `ugv_cmap`은 `vi check` `|log(ck/gt)| p90 13.00→11.94%`, `>8% 25.9→22.7%` 개선 및 `cid_floor13_1` 리셋 `4→2`이나 20/21 동일·`cid_floor13_1` `ate6 0.273→0.559 m` 상충(`wheel.realign_mode=2`가 이미 휠 주도 재정렬 수행). `ugv_cmap_geo`(`realign_both_min=1`)는 OL14 `ate6 0.050→0.048 m`이나 `cid_apartment2_1` `scale 0.439`·FA `3→24` 악화 → **`ugv_wheel_imu_mono.cfg`는 현행 유지(신규 옵션 기본 `0`, `office1-4` 바이트 동일).**
  - *저가속 비휠 로봇 (§13 #4, `wheel.enable=0`, `office1-4`/`home1-3`/`cafe1-2`):* `vi.init_guard=1`은 `office1-4`에서 `rst 0→1, cov 0.854→0.818, ate6 0.026→0.037 m` 악화를 재현. 반면 `vi.init_guard=0 + init_map_ba=1(min_cond=20) + huber=3.0 + check_map_ba=1`은 `office1-4` **`rst 0, rpe1 6.93→3.54% (−49%), ate6 0.026→0.016 m (−41%), scale 0.926→1.018`**, `home1-3` `rst 2→1, cov 0.801→0.902`, `cafe1-2` `ate6 0.164→0.159 m` 개선. 다만 평면 정속 주행의 관성 단독 스케일 가관측성 한계(`home1-3 scale 1.338`)상 지상 로봇은 휠 결합(`ugv_wheel_imu_mono.cfg`)이 근본 해법임이 확인됐다.
- **25초 단기 Rolling-Start 벤치마크 신규 구축 ([`tools/rolling_start_bench.py`](../tools/rolling_start_bench.py)) 및 `vi.realign_max_sig=0.06` 채택:**
  - UAV 8종 + UGV 8종 × 오프셋(`0, 15, 30, 45, 60, 75 s`) × 25초 컷(총 82슬라이스)으로 정지 시작(`t=0`) vs 이동·고속·급회전 중 최초 기동(rolling start)을 측정:
    - **UAV (`n=45`, `t=0` 8 + rolling 37):** `45/45` 초기화 성공, rolling `|ls|_i p50/p90 = 2.4% / 5.1%`, 고속 비행(`≥0.5 m/s`, `n=29`) `STABLE 23/29 (79%)`, `g_e p50 = 0.44°`.
    - **치명적 버그 적발·수정 (P0, `config/uav_imu_mono.cfg`에 `vi.realign_max_sig=0.06` 채택):** `MH_01_easy t=15s`에서 `vi init` 직후 호버 구간(11 KF)에서 `vi.check_map_ba=1`이 비가관측 `scale=6.39/6.57 (rel_sig=6.69/5.97)`을 출력했을 때 `vi.realign`이 `rel_sig`를 미검사해 정상 맵을 6.57× 폭파(`|ls|_e 932.6%, se3 0.314 m`). `vi.realign_max_sig=0.06` 채택(`vi.gate_max_sig=0.06`과 일치) + low-obs 이벤트 로깅으로 **`MH_01_easy t=15s` `|ls|_i 0.13% → |ls|_e 1.07%, se3 0.0005 m, STABLE/STRICT=1`** 복구(기존 UAV 66회 유효 재정렬 23/23건 전원 `rel_sig ≤ 0.0506`, `MH_01`/`V2_01`/`V2_03`/자식 `uav_imu_stereo`·UGV `office1-4` 100% 바이트 동일 확인).
    - **UGV (`n=37`, `t=0` 8 + rolling 29):** `t=0` `rst 0, |ls|_i p50 4.6%, STABLE 5/8 (62%)` 대비 rolling은 `static=0 s`로 `rst 7(16), |ls|_i p50 8.7%, STABLE 11/29 (38%)`(고속 `18%`, 급회전 `20%`). 단기 파일럿 3종 기각 및 코드 정리: `wheel.realign_agree_both=1`(전역 재정렬이 정확한 초기 10초까지 훼손, `cid_floor13_1 t=45s` `|ls|_e 36.5→60.3%`), `vi.init_bg_huber_deg=0.5`(`cid_apartment1_3 t=15s` `rst 0→6, grav 93°`), `wheel.init_min_m=0.15`(`home1-1 t=60s` `31→2.5%`이나 `apt1_3`/`floor13_1 t=15s` 악화).

## 13. 남은 과제

1. ~~저여기 중력 check 신뢰성~~ → **해소 (2026-12-29, `vi.check_map_ba=1` + `vi.init_map_huber=3.0` 채택):** UAV 66회(`n=1,111` checks) 오중력 경보 `19→0건 (0.0%)`, `|log(ck/gt)| p90` −15~19%, `>8%` 아웃라이어 −35%.
2. ~~M7 섭동 cold-start vs reset episode 분리 집계~~ → **해소 (2026-12-29):** [`tools/cold_start_eval.py`](../tools/cold_start_eval.py)로 `ep=0` vs `ep>=1` 및 `vi check`/`realign` GT 감사를 자동화.
3. ~~저가속 로봇 초기화 가드 일반화~~ → **원인·해법 확정 (2026-12-29):** 하드 `vi.init_guard=1`은 저가속 평면 로봇에 구조적 부적합(`office1-4` 리셋 유발). 비휠 저가속은 `init_guard=0 + init_map_huber + check_map_ba`로 완화(`office1-4 ate6 −41%`), 휠 보유 UGV는 `init.sfm_wheel_*` + `wheel.init_robust=1` + `wheel.realign_mode=2`로 해결.
4. **잔여 근본 한계 (단안-IMU 물리/관측 경계):**
   - `ep>=1`(reset 직후 짧은 고동적 창, `rot_rms ≥ 0.4°`)의 잔여 스케일 tail(섭동 `|ls|_init p90 ~21%`, `ep=0`은 `p50 1.19~1.30% / p90 4.0~4.2%`로 안정화) 및 `vi realign` 드문 경계 오차(UGV 휠 미보유 시 `home1-3` 등).
   - Local BA 고정 KF 스케일 구속은 여기 시 UAV에서 이미 점진 완화되나, 저여기/장거리 단안 복도에서는 삼각측량 편향 억제를 위해 유지가 필요함(`vi.ba_fixed_max=1` 기각 유지).

## 14. 재현 자료

| 구분 | 자료 |
|---|---|
| 오프라인 정렬 | `results/M3/vi_init.md` |
| 실행 중 정렬/BA | `results/M3/vi_ba.md` |
| IMU 신뢰도 | `results/M3/imu_check.md`, `results/M3/imu_k.md` |
| M3 전체 판정 | `reports/M3.md` |
| M5 ZUPT/휠 | `reports/M5.md`, `results/M5/` |
| M6 coast/health | `reports/M6.md` |
| M7 초기화 실험 | `reports/M7.md` 8.5~8.6, 8.22~8.28절 |
| M7 Local BA bias 가중치 | [12-23 Shadow 대조 및 클린 32종 판정](../results/M7/judge_ba_accw_20261223_report.md) |
| M7 복구 한정 BA 완화 | [12-24 UAV 섭동·클린 회귀 및 GT 검증](../results/M7/judge_gap_rec_20261224_report.md) |
