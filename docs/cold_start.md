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

## 12. 남은 과제

1. 짧은 창에서도 스케일이 수배 틀릴 수 있으며, realign을 모든 시점에 안전하게 적용하기 어렵다.
2. 저여기 중력 check는 신뢰할 수 없고, 스케일도 로컬 창에 따라 잠깐 틀릴 수 있다.
3. Local BA 고정 KF 스케일 구속은 무조건 해제하면 로봇이 악화한다.
4. 초기화 가드는 EuRoC 고동적 드론에서 유효했지만 저가속 로봇으로 일반화되지 않는다.
5. M7 섭동 집계에는 cold start와 reset 후 새 지도가 섞이므로 별도 episode 집계가 필요하다.

## 13. 재현 자료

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
