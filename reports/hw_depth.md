# HW 깊이 주입 구현 및 검증

구현 범위는 [개발 계획](../docs/dev_plan.md) §2.14의 Phase 1 HW 깊이 주입이다. ASL `depth0` 입력과 ToF·능동 스테레오·수동 스테레오 프로파일을 추가했다. 근거리 키포인트는 패치 에지 검사와 비동기 자이로 보상을 거쳐 미터 스케일 초기화, 지도 점 생성, 로컬 BA 및 pose-only에 사용한다. 깊이가 빠진 키포인트와 프레임은 단안 추적 및 삼각측량을 사용한다. [설정과 입력 형식](../docs/options.md#4106-hw-깊이-주입-depth)

## 재현

```bash
docker/run.sh 'cmake -S . -B build -G Ninja && cmake --build build -j 3 && ctest --test-dir build --output-on-failure'

docker/run.sh 'build/apps/run_seq --seq /data/openloris/t265/office1-1 \
  --out results/runs/hw_depth/office1-1 --config config/ugv_wheel_imu_mono.cfg \
  --set sys.async_sim_ms=0.001 --set hw.depth=active_stereo --set depth.enable=1'

docker/run.sh 'python3 tools/synth_uav_tof.py --seq /data/euroc/V1_01_easy \
  --output /light_slam/data/synth/V1_01_easy/mav0/depth0'
```

모의 깊이를 생성한 뒤 cam0, cam1, IMU와 캘리브레이션을 포함한 같은 ASL 시퀀스의 `mav0/depth0`에 연결하고 `config/uav_imu_mono_tof.cfg`로 실행한다. 생성기는 Vicon에서 Leica 점군과 GT 포즈를 사용하고, Machine Hall 및 UZH-FPV에서는 보정된 스테레오 SGBM을 사용한다. 15 Hz, 거리 제한, FoV 크롭, 거리 비례 잡음, 경계 혼합과 패치 드롭아웃이 기본 모의 조건이다.

`tools/eval.py --dist 1`로 ATE와 RPE를, `tools/loop_check.py`로 루프 오탐을 평가한다. 깊이 에지 필터의 영향을 보려면 `--set diag.points=1`과 `tools/depth_check.py`를 사용한다. HW 깊이 점의 `r_true`는 측정된 미터 깊이를 GT 다중 관측 삼각측량 깊이로 나눈 값이다.

## 단위 및 회귀 테스트

- Docker의 OpenCV 4.5.4 / Ceres 2.2.0 환경에서 CTest 8개 통과. 새 테스트는 16비트 평면 조회, 범위와 깊이 경계, 신뢰도 마스크, KB4 비정렬 투영과 전경 가림, 양방향 자이로 보상, 최근접 타임스탬프 매칭·율 제한·블랙아웃, 설정 충돌과 1-KF 초기화를 검증했다.
- 핀홀과 KB4 합성 장면에서 f32 XYZ 및 Ceres inverse-depth Local BA의 스케일을 0.70 또는 1.40에서 0.999993–0.999995로 복원했다. 같은 장면에서 pose-only 수렴도 확인했다.
- `ac0c70a`를 따로 빌드하고 `sys.async_sim_ms=0.001`로 고정했다. OpenLORIS `office1-1`에서 UGV Mono·Stereo·LiDAR·ToF 프리셋, EuRoC `MH_01_easy`에서 UAV Mono·Stereo·ToF 프리셋의 앞 350프레임을 비교했다. `depth.enable=0`에서 7개 `traj.txt`가 바이트 단위로 일치했다.

## 자원 기준의 해석

기존 `slam/kernel/ba_kernel.cpp`를 그대로 사용했다. 기본 레이 탐색은 키포인트별 국소 샘플로 깊이를 읽는다. BA 커널은 우측 관측을 받으면 점당 관측 수에 맞춰 임시 작업 공간을 늘린다. 실측 표본에서 설계의 **IDM 증가 0 KB** 기준을 초과했다. 아래 `ba_idm_kb`는 호스트 실행에서 커널이 보고한 작업 공간이며 DSP 실측은 별도 검증 범위다.

## 실측 UGV 표본

OpenLORIS 14종, CID-SIMS 7종의 앞 450프레임을 비교했다. 깊이 주입으로 21종 모두에서 1-KF 초기화에 성공했다. 두 모드 모두 표본 리셋은 0회였다. GT가 유효한 쌍의 시퀀스별 지표 중앙값을 비교했다.

| 실측 트랙 | ATE6 중앙값, Mono → Active | RPE1 이동 중앙값, Mono → Active |
| --- | ---: | ---: |
| OpenLORIS 비정렬 KB4 | 0.0514 → 0.0137 m (14쌍) | 9.40 → 9.14% (11쌍) |
| CID-SIMS 정렬 | 0.0140 → 0.0098 m (5쌍) | 4.21 → 1.50% (5쌍) |

이 표본에서 Active Stereo는 루프 5건 중 오탐 0건이었다. 단안 기준선은 루프 9건 중 오탐 0건이었다. 600프레임의 `office1-1` 별도 비교에서 ATE6는 Mono / LiDAR / Sparse Stereo / Active Stereo 순으로 0.009 / 0.009 / 0.004 / 0.004 m였다. 같은 순서로 RPE1 이동 중앙값은 3.89 / 3.66 / 3.40 / 4.28%였다. 실측 데이터에서 CID-SIMS `cid_apartment1_2`와 `cid_office_2`는 ASL 입력이 없어 제외했다.


### OpenLORIS 전체 길이

14종 24,301프레임 전체에서 Active Stereo의 자세 출력이 23,340 → 24,301개, 리셋이 1 → 0회였다. 시퀀스별 ATE6 중앙값은 0.0999 → 0.0616 m (14쌍), RPE1 이동 중앙값은 8.55 → 7.95% (13쌍)였다. ATE6는 14종 중 7종에서 감소했다. GT로 검증 가능한 Active Stereo 루프 27건의 오탐은 0건이었다. 두 모드에서 공통으로 `rev_t90`을 계산할 수 있는 시퀀스는 없었다. BA 최대 IDM은 Mono 214.0 KB, Active Stereo 219.5 KB였다.

CID-SIMS의 전체 길이 대조와 전체 UGV 시퀀스의 섭동 매트릭스는 별도 검증 범위다. 표본 및 전체 길이 실행의 원시 로그, 궤적, 측정 CSV는 작업 공간의 [검증 결과](../results/runs/hw_depth_validation/)에 있다.

## 결함 및 옵션 비교

- 깊이만 7초 차단한 `office1-1`(209프레임)과 `cid_apartment1_1`(210프레임)에서 차단 구간 깊이 주입 0회, 리셋 0회를 확인했다.
- `office1-1`에서 시작 오프셋 0–4초, 두 시드, 5% 프레임 드롭의 10개 실행은 리셋 0회였다. 1초의 이미지·IMU gap은 리셋 0회, 1초의 카메라 암전은 리셋 1회였다. KLT 게이트 실행에서 의심점 125개 중 27개를 제거했다. 이 표본에서 깊이 복구 브리지가 실제로 발동한 사례는 없었다.
- 회전 ±1°와 이동 ±1 cm, 타임스탬프 ±15 ms, 깊이 픽셀 15%에 최대 ±1.5 m 이상치 주입을 각각 시험했다. 모두 리셋 0회였다. 타임스탬프 +15 ms에서 자이로 보상은 ATE6 0.00307 → 0.00276 m, −15 ms에서는 0.00291 m로 동일했다.
- 같은 `office1-1` 표본에서 BA 깊이 잔차를 끄면 ATE6 0.00286 → 0.00679 m였다. 균일 가중치와 거리별 가중치는 이 표본에서 같은 지표를 보였다. ToF 사거리 및 15 Hz 제한의 ATE6는 0.00317 m였다.
- 에지 필터를 켜면 `office1-1` HW 깊이 점의 GT 기준 `r_true` 중앙값이 0.983 → 0.994, `MH_01_easy`에서는 1.006 → 0.998이었다.

## 모의 UAV 대표 3종

EuRoC Machine Hall SGBM, EuRoC Vicon Leica 및 UZH-FPV 어안 SGBM을 각각 앞 450프레임에서 비교했다. ToF 프리셋의 1-KF 메트릭 초기화 이후 VI 초기화 스케일은 모두 1.000이었다.

| 시퀀스 | Mono ATE6 | Sparse Stereo ATE6 | ToF ATE6 | ToF 리셋 |
| --- | ---: | ---: | ---: | ---: |
| MH_01_easy | 0.004 m | 0.005 m | 0.005 m | 1 |
| V1_01_easy | 0.013 m | 0.009 m | 0.017 m | 0 |
| indoor_forward_5 | GT 구간 부족 | GT 구간 부족 | GT 구간 부족 | 0 |

`depth.init_min=80`은 `MH_01_easy`에서 단안으로 먼저 초기화되면서 리셋을 피했지만 `indoor_forward_5`의 출력이 438개에서 266개로 줄었다. ToF 프리셋은 설계 기본값 60을 적용했다.

나머지 UAV 13종은 앞 220프레임에서 모의 깊이 생성과 Mono·Stereo·ToF 실행을 마쳤다. 대표 3종을 합해 EuRoC 11종과 UZH-FPV 5종의 입력을 확인했으며 전체 16종에서 ToF 1-KF 초기화는 12종이었다. 리셋 합은 Mono 1회, Sparse Stereo 0회, ToF 2회였다. UAV 전체 길이의 ATE·RPE·리셋과 실제 ToF 센서 성능은 별도 검증 범위다. SGBM 입력의 Passive Stereo 프로파일은 `MH_01_easy` 첫 160프레임에서 추적과 고정 스케일 VI 초기화를 확인했다.

## 타이밍 표본

| 시퀀스 및 방식 | 깊이 주입 p50 / p95 / 최대 | BA IDM 최대 |
| --- | ---: | ---: |
| `office1-1`, 레이 탐색 | 0.376 / 0.696 / 1.732 ms | 216.4 KB |
| `office1-1`, Z-buffer 참조 | 6.116 / 13.800 / 17.160 ms | 216.6 KB |
| `cid_apartment1_1`, 정렬 패치 | 0.141 / 0.279 / 2.438 ms | 213.9 KB |

600프레임의 단일 CPU 고정 시험에서 프레임 시간 p95 비교는 `office1-1` Mono 59.92 ms / HW 깊이 58.45 ms, `cid_apartment1_1` Mono 34.89 ms / HW 깊이 35.22 ms였다. 비정렬 레이 탐색의 위 표는 핀홀 투영 최적화를 적용해 같은 `office1-1`을 다시 측정한 결과다. 이 재측정의 깊이 주입 p95는 1 ms 이내였고 최대는 1 ms를 초과했다. 같은 입력에서 기존 Mono의 최대 IDM 212.2 KB에 비해 깊이 주입에서 4.2 KB가 늘었다.

## 전체 길이 검증 및 보완 수정

원시 결과와 스크립트는 [hw_depth_full](../results/runs/hw_depth_full/) 및 [hw_depth_fixes](../results/runs/hw_depth_fixes/)에 저장했다(`sys.async_sim_ms=0.001`).

### OpenLORIS 14종 5-way 전체 (24,301프레임)

| 모드 | 리셋 | 평균 커버리지 | ATE6 중앙값 | SE3 중앙값 | RPE1 (p50 / p90) | `\|log(scale)\|` | 루프 (FA) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `mono` | 1 | 0.865 | 0.0999 m | 0.1089 m | 8.55% / 15.22% | 0.0172 | 29 (0) |
| `active` | 0 | 0.972 | 0.0616 m | 0.0813 m | 7.95% / 16.18% | 0.0363 | 27 (0) |
| `tof15` (3.5 m, 15 Hz) | 0 | 0.928 | 0.0663 m | 0.0879 m | 7.34% / 15.71% | 0.0366 | 34 (0) |
| `stereo` | 0 | 0.930 | 0.0649 m | 0.0722 m | 6.31% / 15.13% | 0.0144 | 29 (0) |
| `lidar` | 0 | 0.866 | 0.0767 m | 0.0844 m | 6.96% / 15.44% | 0.0223 | 34 (0) |

### CID-SIMS 7종 전체 (55,754프레임, 정렬 RealSense)

초기 검증에서 `cid_apartment1_3`(리셋 41회 중 25회 `≤3 KF`)과 `cid_apartment2_1`(20회 중 16회 `≤3 KF`)에서 1-KF 즉시 초기화→즉시 추적 실패 채터링을 발견했다. `mono` 대비 정확도·스케일·루프 오탐은 크게 개선되었다(`mono`: `rst=28, cov=0.900, ate6=0.1264 m, se3=0.1595 m, rpe1=5.70%, |log s|=0.0607, loops=501 FA=4`; 수정 전 `active`: `rst=61, cov=0.975, ate6=0.0674 m, se3=0.0695 m, rpe1=2.17%, |log s|=0.0033, loops=608 FA=0`).

### UAV 16종 전체 모의 ToF (`synth_uav_tof.py`)

| 구분 | 모드 | 리셋 | 커버리지 | ATE6 중앙값 | SE3 중앙값 | RPE1 (p50 / p90) | `\|log(scale)\|` | VI 초기화 | 루프 (FA) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 전체 16종 | `mono` | 4 | 0.963 | 0.0765 m | 0.1223 m | 2.61% / 6.36% | 0.0176 | 5.8 s | 237 (0) |
| 전체 16종 | `stereo` | 2 | 0.986 | 0.0595 m | 0.0716 m | 2.22% / 4.59% | 0.0075 | 7.7 s | 269 (0) |
| 전체 16종 | `tof` | 3 | 0.976 | 0.0817 m | 0.0990 m | 2.32% / 4.13% | 0.0064 | 4.0 s | 269 (0) |
| Vicon 6 (Leica) | `mono → tof` | 3 → 1 | 0.927 → 0.963 | 0.0925 → 0.0677 m | 0.0993 → 0.0679 m | 3.21 → 2.15% | 0.0150 → 0.0031 | 5.1 → 4.0 s | — |

`MH_01_easy` `passive_stereo` 전체(3,682프레임)는 리셋 0, ATE6 0.0365 m, RPE1 1.61%, scale 1.0055였다. UZH-FPV의 모의 SGBM 편향(`indoor_forward_9` scale 0.940)이 전체 16종 ATE6 중앙값을 끌어올렸다.

### 다중 시퀀스 섭동 · 결함 · 아블레이션

- 표준 섭동(`offset 0..4 × seed 1,2, drop=0.05`): `home1-5`, `office1-4`, `cafe1-1`, `cid_office_1`(1500f), `office1-1` 총 **50/50회 리셋 0**, 스트레스 루프 `FA = 0/35`.
- 7 s 깊이 단독 블랙아웃(`home1-5`, `office1-4`, `cafe1-1`, `cid_office_1`, `V1_01_easy`): 차단 구간 주입 0건, 리셋 0회. `V1_01_easy` 20% 이상치(±1.5 m): 리셋 0, ATE6 0.0222 m(정상 0.0240 m).
- 다중 시퀀스 `depth_check.py`: `depth.edge_rel` 활성 시 4종(`home1-1`, `office1-4`, `cid_office_1`, `V1_01_easy`) 모두 RPE1이 개선되었다. `depth.ba=1`은 `cid_office_1`에서 RPE1 `5.38% → 1.93%`로 개선되었다. `depth.new_max=100`(`office1-1`)에서 `new_bal=1`이 RPE1 `3.86%`로 가장 낮았다(`0`: 3.98%, `2`: 3.90%).
- `depth.lost_bridge_s`: 시험한 6개 시퀀스에서는 `track.lost_frames=20` 리셋 또는 기본 추적 복구가 먼저 일어나 `0 bridged`였다.

### 보완 수정 및 재검증

1. **`initialize_metric_depth()` 채터링 방지 (`depth_on_` 전용):** 유효 깊이 키포인트의 2D 공간 분포(`spread >= 0.125 × min(w, h)`) 검사와 `≤5 KF` 리셋 시 지수 백오프 쿨다운(`0.25, 0.5, 1.0, 2.0 s`, 쿨다운 중 단안 폴백 보류)을 추가했다.
2. **`depth_klt_gate()` Z-buffer 전달 수정:** `DepthSampler` 생성 시 `depth_rays_`를 전달하도록 수정했다. `office1-1` `zbuffer_gate` 재검증에서 `310 checked, 67 dropped`(수정 전 `300 / 68`), 리셋 0, ATE6 0.005 m을 확인했다.
3. **재검증 결과:**
   - `active / cid_apartment1_3`: 리셋 `41 → 22` (`≤3 KF`: `25 → 7`), `loops=100 FA=0`.
   - `active / cid_apartment2_1`: 리셋 `20 → 8` (`≤3 KF`: `16 → 4`), ATE6 `0.203 → 0.103 m`, scale `0.970 → 0.995`, `rev_t90` `0.941 → 0.460 m`, `loops=31 FA=0`.
   - `tof15 / cid_apartment1_3`: 리셋 `48 → 25` (`≤3 KF`: `→ 10`), ATE6 `0.471 → 0.054 m`, scale `0.894 → 0.997`, `rev_t90` `1.453 → 0.166 m` *(루프 217건 중 yaw 오탐 2건, max 7.15° / err_m max 0.154 m)*.
   - `tof15 / cid_apartment2_1`: 리셋 `20 → 9` (`≤3 KF`: `→ 3`), `loops=34 FA=0`.
   - `active / office1-1`: 수정 전과 동일(`rst=0, ate6=0.006 m, rpe1=4.20%, scale=1.026`).
   - `test_depth`에 클러스터 깊이 패치 거부 테스트를 추가해 CTest 8/8 통과했고, 비활성 5개 프리셋(`ugv_wheel_imu_{mono,stereo,lidar}`, `uav_imu_{mono,stereo}`) `traj.txt`가 기준선과 바이트 단위로 일치했다.
   - `tof / MH_01_easy`는 프레임 0 분포가 기준을 통과해 `1 keyframes` 리셋 1회가 남았으나(`ate6=0.038 m, scale=1.004`), `depth.init_min=80`에서는 리셋 0이다.
