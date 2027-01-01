# HW 깊이 주입 구현 및 검증

구현 범위는 [HW 깊이 설계](../docs/considerations.md)의 Phase 1이다. ASL `depth0` 입력과 ToF·능동 스테레오·수동 스테레오 프로파일을 추가했다. 근거리 키포인트는 패치 에지 검사와 비동기 자이로 보상을 거쳐 미터 스케일 초기화, 지도 점 생성, 로컬 BA 및 pose-only에 사용한다. 깊이가 빠진 키포인트와 프레임은 단안 추적 및 삼각측량을 사용한다. [설정과 입력 형식](../docs/options.md#4106-hw-깊이-주입-depth)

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

- 깊이만 7초 차단한 `office1-1`과 `cid_apartment1_1`에서 시퀀스당 차단 구간 210프레임에 깊이 주입 0회, 자세 출력 210개, 리셋 0회를 확인했다.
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
