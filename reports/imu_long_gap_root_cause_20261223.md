# IMU 장기간 공백 복구: 누적 실험과 근본 원인 재판정

작성: 2026-12-23

대상 코드: `test/vi-gap-recovery-20261223` `e2bc9bb`

현재 판정: **기본 프리셋 변경 금지, 실험 브랜치에서만 유지**

## 1. 결론

IMU 장기간 공백 문제는 하나의 원인으로 설명되지 않는다. 지금까지의 실험은 다음 두 문제를 분리한다.

1. **확인된 상태 단절 버그**
   `System::vi_propagate()`에서 키프레임 간격이 `vi.ba_max_dt`를 넘으면 현재 키프레임에 `has_imu`가 설정되지 않는다. 그다음 키프레임은 `prev->has_imu == false`를 만나 다시 반환하므로, 센서 입력이 정상화되어도 체인이 리셋이나 재위치 전까지 복구되지 않는다.
2. **복구 후 모델 불일치 — 새로운 주 원인 후보**
   단절 상태를 다시 잇는 것만으로는 충분하지 않다. 현재 복구 경로는 gap 전에 추정한 속도·가속도 바이어스·자이로 바이어스를 정상 연속 구간처럼 다음 키프레임으로 넘긴다. 즉, gap 동안 누적된 불확실도 증가와 관측 가능성 변화가 상태/공분산에는 반영되지 않은 채 local BA의 강한 15-DoF IMU factor가 다시 연결된다. 이때 IMU factor가 유효한 관측이 아니라 오래된 상태를 새 시각 지도에 강하게 맞추는 제약으로 작동해, 시퀀스에 따라 재위치와 스케일 드리프트를 일으킨다.

따라서 다음 구현의 목표는 “긴 gap을 정상 IMU 적분으로 이어 붙이기”가 아니라 **상태 전파와 factor-graph 제약을 별도 복구 상태로 전환하는 것**이어야 한다. 현재 증거는 이 제안의 구현 타당성을 높이지만, 아직 단일 최종 설정을 채택할 만큼의 공통 성공은 없다.

## 2. 무엇이 배제되었는가

### 2.1 실제로 IMU 데이터가 24초 동안 없었던 것은 아니다

GP0 V1_02 `o2_s3` 사례의 첫 단절은 `1403715546.462`의 약 1.05초 키프레임 간격이었다. 이후 첫 lost 재위치까지 24.55초가 걸렸지만, 이 25초는 센서 공백이 아니라 **최초 단절 후 `has_imu`가 영구적으로 `false`로 남은 시간**이다.

같은 단절에 대해 정상 간격 두 개로 속도를 다시 시드하면 첫 재시작이 gap 후 0.30초에서 일어난다. 즉 장시간 센서 입력 부재가 아니라 최초 상태 전환 실패가 장시간 연쇄 실패를 증폭시킨다.

### 2.2 긴 간격을 적분하는 수학 자체가 주된 원인은 아니다

`judge_h2`에서 단순 전파(`gap_propagate=1`)보다 1~2초까지 인자를 실제로 연결한 `gp2`가 더 낫지 않았다. `gp2`의 ATE는 비슷했고 RPE는 더 나빴다. 따라서 “preintegration을 긴 간격까지 계속하면 정확도가 떨어진다”는 설명만으로는 복구 후 회귀를 설명할 수 없다.

또한 gap 뒤 짧은 정상 간격 두 개를 사용한 V2 속도 진단은 OFF 대조군과 ON/OFF 궤적이 동일했고 6/6 통과했다. 새 속도와 이전 IMU-only 전파 속도의 차이가 컸지만, 새 속도 계산 자체는 IMU 버퍼와 시각 자세로 재현 가능했다.

### 2.3 VI 프레임 예측만의 문제는 아니다

`track.vi_pred_stale` 및 GP3 이후 추적 prediction을 끄는 대조에서도 리셋/손실이 사라지지 않았다. V1_02에서 local BA IMU factor를 끈 뒤 prediction도 끄자 coast 프레임 수는 오히려 `6→2`, 첫 손실은 +23.75초로 앞당겨졌다. 이는 예측 seed가 회복을 돕기는 하지만, BA에서 이미 누적된 지도·상태 변화의 원인을 제거하지는 못한다는 뜻이다.

### 2.4 local BA 한 번의 직접적인 키프레임 이동만으로 설명되지 않는다

MH_03 `o3_s2`에서 +30–60초 거리 편향은 다음과 같이 관측됐다.

| 구성 | BA 직전 기준 | BA 직후 출력 |
|---|---:|---:|
| GP3 | +4.32% | +4.33% |
| GP3 + IMU factor 제거 | +2.90% | +2.89% |

당회 BA가 좌표를 크게 바꾼 것이 아니다. 그러나 IMU factor 유무에 따라 이전 시점부터 유지되는 지도 해가 달랐다. 따라서 문제는 단일 BA 한 번의 `scale_ratio`가 아니라, 이전 BA가 만든 지도·속도·bias 상태가 이후 BA와 tracking에 계속 반영되는 **누적 피드백**으로 보는 것이 더 타당하다.

## 3. 누적 테스트 기록

### 3.1 M6: 명시적 공백 복구 인프라

- 0.5초 암전: EuRoC/로봇 6종, M6에서 silent collapse 1→0.
- 3.0초 암전: 5/5에서 약 0.57~0.60초에 coast를 종료하고 `Lost`로 전환한 뒤 서브맵 재위치로 100% 복구.
- kidnapped 8/15초: 12/12 silent collapse 0, 서브맵 병합 3건 성공.

**판단:** 공백의 존재 자체보다, 짧은 coast 범위를 넘은 뒤 상태를 안전하게 단절·재초기화하는 정책이 중요하다. M6는 단절 후 재위치를 잘 처리했지만, 짧은 시각 drop 후 정상 프레임이 계속 들어오면서 VI chain만 조용히 끊기는 경우는 별도 문제다.

### 3.2 M7 `judge_h2`~`judge_h4`

- 체인 수정 전 섭동 기준선은 일부 MH 실행에서 local VI BA가 우연히 꺼진 상태였다.
- `gap_propagate=1`은 mono 섭동 MH의 ATE를 1.32배, RPE1을 1.21배 악화시켰다.
- `vi.ba=0`은 클린 MH를 개선했지만 클린 V에서는 리셋과 RPE가 악화됐다.
- `vi.ba_acc_k=30/60`은 클린 EuRoC를 크게 개선했으나 섭동 리셋과 OpenLORIS 리셋을 증가시켜 기각됐다.
- `acc_k=30`에서만 `gap_propagate`가 MH 최악 ATE 개선에 기여했고, 기본 `acc_k=5`에서는 MH 섭동이 나빠졌다.

**판단:** “IMU를 켜거나 끄는 것”이 아니라 IMU factor의 신뢰 구조가 장면·구간에 따라 달라진다. 전역 상수 `acc_k`로 이를 해결할 수 없었다.

### 3.3 2026-12-19: 공백 상태 단절 정량화

섭동 100회 중 61개 run에서 `dt > vi.ba_max_dt` 이후 `ba_imu==0` 영구 단절이 발생했다. 전체 KF의 24.0%, `MH_03`의 85.3%, `MH_05`의 64.2%가 영향을 받았다.

`gp2 + vi.ba_acc_dt_k=5`는 클린 EuRoC ATE를 17.5% 개선하고 섭동 RPE도 개선했으나, 저조도 `MH_04/05`와 `V2_03` 섭동에서 회귀했다. 긴 factor의 공분산을 늘리는 단순 시간 스케일링도 공통 해가 아니었다.

### 3.4 2026-12-20: GP3 속도 복구

클린 EuRoC 11종은 바이트 수준 동일이었다. 섭동 25회에서 리셋은 `38→36`, 최악 ATE6은 `0.656→0.420 m`, V1_02는 13.7% 개선됐다. 반면 MH RPE1은 `3.88→4.37%`로 악화했고 `GP3 + ba_acc_gap_k=5`는 MH_05 최악 ATE6 `1.038 m`를 만들었다.

**판단:** 정상 interval에서 속도를 정확히 되찾아도, 그 뒤 factor 연결이 안정적으로 회복되는 것은 아니다. 속도 초기화와 factor 신뢰 초기화는 서로 다른 문제다.

### 3.5 2026-12-22: `combo_b` 대규모 후속

| 배치 | 실행 | 주요 결과 |
|---|---:|---|
| BA factor gap/covariance sweep | 464 | `cap=3 s, k=1`은 clean MH_03/05 RPE p50을 각각 개선했으나 V1_02에 신규 붕괴 1건 |
| GP3 대조 | 232 | collapse 없이 리셋 감소가 가능했으나 MH RPE가 악화 |
| 인자·잡음·bias prior 대조 | 33 | V1_02와 MH_03을 동시에 통과한 설정 없음 |
| pre-BA handoff / accel noise sweep | 18 | `pre_both`는 V1_02 일부 창은 개선했으나 MH_03 편향 유지 |
| shadow gap velocity V2 | 6 | OFF 대비 궤적·주요 이벤트 동일, 속도 진단 6/6 통과 |
| GP0 실제 restart | 9 | 기능·기본값 동작 9/9 검증, 정확도 방향은 데이터셋 의존 |

GP0 restart의 대표 결과는 다음과 같다.

| 케이스 | GP0 | GP0 + restart | GP3 |
|---|---:|---:|---:|
| V1_02 `o2_s3` 전체 RPE p90 | 10.81% | 7.11% | 5.92% |
| V1_02 +20~25초 RPE p90 | 25.35% | 13.85% | 11.95% |
| V1_02 `sdrift90` | 3.30% | 1.74% | 1.29% |
| MH_03 `o0_s3` 전체 RPE p90 | 4.27% | 8.37% | 4.70% |
| MH_03 `o0_s3` +30~60초 거리 편향 | +1.55% | +6.54% | +1.48% |
| MH_03 `o3_s2` 전체 RPE p90 | 4.88% | 6.03% | 6.66% |
| MH_03 `o3_s2` +30~60초 거리 편향 | +2.17% | +3.67% | +4.33% |

첫 GP3 gap 이후 local BA IMU factor만 제거한 비교도 방향이 갈렸다.

- MH_03: 전체 RPE p90 `6.66→5.63%`, +30~60초 거리 편향 `+4.33→+2.89%`.
- V1_02: +20~25초 RPE p90 `11.89→71.06%`, `sdrift90 1.29→18.05%`, 재위치 `0→2`.

**판단:** MH에서는 복구 후 IMU factor가 편향을 증폭했고, V1에서는 factor가 시각 약화를 막는 앵커였다. 같은 “gap 복구 후”라도 factor의 필요성은 시각 관측의 품질에 따라 반대가 될 수 있다.

## 4. 새로운 근본 원인 모델

### 4.1 현재 코드는 세 종류의 시간을 같은 상한으로 취급한다

- **전파 유효 시간:** gap 이전 속도·bias를 IMU 적분에 사용할 수 있는 시간.
- **factor 유효 시간:** 두 키프레임 사이 IMU 관측이 visual BA에 충분히 신뢰할 만한지.
- **bias 연속 유효 시간:** gap 이전 bias posterior를 gap 이후에도 유지할 수 있는 시간.

기본 코드에서는 첫 두 시간이 `vi.ba_max_dt`에 묶여 있고, bias는 gap 길이와 무관하게 그대로 복사된다. 실험 브랜치가 `vi.ba_factor_max_dt`를 분리했지만, bias의 불확실도는 여전히 정상 연속 구간과 같은 random-walk covariance로 모델링된다.

### 4.2 bias posterior가 “값”으로만 이어지고 불확실도는 이어지지 않는다

복구 시 `kf->ba = prev->ba`, `kf->bg = prev->bg`로 값은 이어지지만, gap 전후 bias uncertainty 또는 “새 chain의 bias”라는 상태는 없다. `imu_residual()`의 bias random-walk residual은 인접 bias 차이를 `acc_w * sqrt(dt)`와 `gyr_w * sqrt(dt)`로 제한한다. 짧은 복구 factor가 붙는 순간 오래된 bias posterior가 현재 pose/velocity와 함께 맞춰지며, `preintegrate()`는 `ki->ba`, `ki->bg`에서 선형화된다.

또한 자체 BA 커널은 bias random-walk 정보가 pose 정보보다 약 `1e7`배 큰 규모까지 될 수 있다고 명시할 만큼 강한 conditioning을 갖는다. gap 전 bias의 값은 이동한 상태임에도 사실상 독립 posterior가 아니라 연속 제약으로 처리된다.

이는 다음 피드백을 만든다.

1. gap 전 bias 또는 velocity posterior가 오래되었다.
2. GP2/GP3가 현재 시각 자세와 짧은 IMU 구간으로 speed/velocity를 재시드한다.
3. local BA는 새 속도와 오래된 bias를 같은 15-DoF factor로 연결한다.
4. bias difference를 허용하기 어려우므로 시각 pose/point scale 쪽 보정이 선택된다.
5. 바뀐 키프레임 pose와 지도가 다음 local BA와 tracking seed에 다시 입력된다.
6. 이후 IMU factor를 제거해도 이미 누적된 지도 편향은 당회 BA에서 바로 사라지지 않는다.

### 4.3 시각 관측 품질에 따라 동일 factor의 역할이 뒤집힌다

- **MH 계열:** 속도 재시드가 가능하고 여러 회의 BA가 있었을 때, 오래된 bias를 강하게 유지하는 factor가 거리 과대 추정에 기여한다. factor 제거가 개선으로 나타난다.
- **V 계열:** 시각 추적 또는 scale 관측이 약한 구간에서 IMU factor가 드리프트를 막는 앵커가 된다. 같은 factor 제거는 급격한 RPE/scale 붕괴를 만든다.

따라서 “gap 이후 IMU factor를 N개 무조건 skip”은 근본 해가 아니다. factor를 즉시 켜거나 끌지 말고 **복구 품질을 확인하면서 점진적으로 재결합**해야 한다.

### 4.4 작업 가설

현재의 최상위 추론은 다음과 같다.

> 장기간 KF gap 뒤에는 IMU 상태가 사라져서 생기는 liveness 문제와, 새로 되살린 상태에 오래된 posterior 신뢰가 붙어서 생기는 correctness 문제가 함께 존재한다. 첫 번째는 velocity 재시드로 해결할 수 있지만, 두 번째는 bias/covariance/factor graph의 새로운 recovery epoch가 없어서 지속된다.

확신도는 높음~중간이다. 직접적인 원인으로 확정하려면 동일 입력의 local BA를 온라인 궤적에서 분리해 bias prior와 factor 유무만 바꾸는 replay가 필요하다.

## 5. 다음 실험에서 검증할 질문

단순 파라미터 스윕을 더 늘리는 대신 아래 인과 실험을 우선한다.

1. **동일 BA 입력 replay**
   gap 복구 직전의 map clone, pose, velocity, bias, IMU buffer, local map selection을 고정하고 IMU factor만 유무를 바꿔 푼다. 대체 해는 실제 map에 적용하지 않는다.
2. **residual 분해**
   각 BA에서 회전·속도·위치·acc bias·gyro bias 잔차의 whitened norm, visual cost, factor별 gradient norm을 별도로 기록한다.
3. **bias 이동량 추적**
   gap endpoint 전후의 `ba/bg`, GT가 있는 실행의 GT bias, VI check 결과와 차이를 비교한다.
4. **recovery epoch 비교**
   동일한 회복 속도에서 다음 네 조건을 비교한다.
   - bias 값만 유지하고 기존 factor
   - bias 값 유지 + bias random-walk 분산 확대
   - 초기 N개 factor skip 후 점진 결합
   - 새 bias block/공분산으로 chain을 새 epoch로 시작
5. **시각 품질 gate**
   inlier 수, pose covariance, parallax, disparity/depth 가용성에 따라 factor 재결합을 지연하는 조건을 시험한다.

성공 조건은 한 run의 RPE 개선이 아니라 다음 모두다.

- V1_02의 tracking loss/relocalization 및 `sdrift90` 회귀 없음
- MH_03 `o0_s3`/`o3_s2` RPE와 +30~60초 거리 편향 개선
- MH_05 및 클린/저조도 회귀 없음
- 동일 offset×seed의 100회 섭동에서 collapse·reset 증가 없음
- 같은 입력 replay에서 첫 접속 factor의 residual/gradient 원인이 재현됨
- 옵션 OFF 시 현재 기준선 trajectory byte identity 유지

## 6. 구현/판정 원칙

- `has_imu`는 상태 liveness, BA factor는 통계적 관측성으로 분리한다.
- gap endpoint는 “연속 chain의 다음 KF”가 아니라 `recovery epoch`로 표시한다.
- 초기 velocity는 시각 자세·짧은 IMU interval로 재시드하되, 이전 bias를 정답 prior로 고정하지 않는다.
- recovery 초기 bias에는 명시적인 covariance를 부여하고, 정상 factor는 확인 구간 후 연결한다.
- 전역 `acc_k`를 키우거나 factor를 영구 제거해 dataset별 타협점을 만들지 않는다.
- RPE를 1차로 보되 scale drift, 재방문 일관성, relocalization, reset/collapse를 독립 판정한다.
- 현 시점에서는 기본 `combo_b`를 유지한다.

## 7. 관련 코드와 근거 자료

- `slam/system_vi.cpp`: `vi_propagate`, `vi_gap_velocity_step`, GP2/GP3 복구
- `slam/system_mapping.cpp`: local BA IMU noise, gap skip/bias prior, pre/post-BA 진단
- `slam/optimizer.cpp`: IMU factor 선택, recovery age, Ceres/자체 커널 bridge
- `slam/imu.cpp`: preintegration covariance와 15-DoF bias random-walk residual
- `slam/kernel/ba_kernel.{h,cpp}`: Ceres 동일 모델과 bias conditioning
- `reports/M6.md`: 명시적 blackout/kidnapped 복구
- `reports/M7.md` §8.27: 체인 끊김, `judge_h2`~`judge_h4`
- `reports/uav_imu_gap_20261222.md`: 2026-12-22 원자료·정량 결과
- `docs/handoff.md` §8: 최신 인계와 채택 보류 판정

원시 run 출력은 `results/runs/` 아래의 로컬 산출물이며 저장소에는 포함하지 않는다. 본 문서는 저장소의 커밋된 수치와 실험 코드의 동작을 바탕으로 한 인과 추론이며, 새로운 대규모 실행 결과를 주장하지 않는다.
