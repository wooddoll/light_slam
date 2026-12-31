# 데이터셋 안내

light_slam이 개발·판정에 쓰는 데이터셋의 특징, 바꾼 것, 주의사항, 용도를 정리한다. 수치는 2026-12-08 기준 실측이다. 출처 스크립트는 각 절에 적었다.

## 1. 한눈에 보기

| 판정 세트 | 데이터 | 실행 수 | 용도 |
|---|---|---|---|
| 깨끗한 세트 | EuRoC 11개 시퀀스 | 11 | 정확도(ATE, RPE, 재방문, 스케일), 비용, 기본값 바이트 동일성 |
| 섭동 세트 | EuRoC 5개 × 시작 오프셋 0~4 s × 드롭 시드 1~4 | 100 | 안정성(붕괴, 리셋). 대원칙 1 판정 |
| 제품 대리 세트 | OpenLORIS-Scene t265 14개 | 14 | 지상 로봇 조건(평면, 저가속, 정지, 제자리 회전). M3부터 판정에 포함 |
| 제품 대리 세트 (CID-SIMS) | CID-SIMS 7개 *(원본 9종 중 7종 보유)* | 7 | 바닥 가까운 지상 로봇, 긴 주행(2~6분), 잦은 제자리 회전, 진동. M3부터 판정에 포함 |

### 1.1 센서 모달리티 보유·추출 현황

| 데이터셋 | 카메라 / 스테레오 | IMU | 휠 (`odom0`) | 2D LiDAR | HW Depth (Active Stereo / RGB-D) |
|---|---|---|---|---|---|
| **EuRoC MAV (11)** | 752×480 GS 스테레오 (20 Hz, radtan) | 200 Hz | 없음 | 없음 | 없음 |
| **UZH-FPV (5)** | 640×480 어안 스테레오 (30 Hz, KB4) | 500 Hz | 없음 | 없음 | 없음 |
| **OpenLORIS-Scene (14)** | T265 848×800 어안 스테레오 (30 Hz, KB4) | 200 Hz | 있음 (`mav0/odom0`) | **추출 완료** (`/scan` Hokuyo 40 Hz → `data/openloris_lidar/*.l2d`, 10 Hz 사용) | **추출 완료** (RealSense D435i `/d400/depth/image_raw` 848×480 30 Hz 16-bit mm → `mav0/depth0`) |
| **CID-SIMS (7)** | RealSense 640×480 단안 (30 Hz, radtan) | 200 Hz | 있음 (`mav0/odom0`) | 없음 | **추출 완료** (RealSense 640×480 30 Hz 16-bit mm, `T_DtoC=I` → `mav0/depth0`; `mask/`는 원본 zip 보관) |

- **데이터 위치:** `~/Workspace/vio_data` (컨테이너 안에서는 `/data`, `LS_DATA`).
- **캘리브레이션·GT 원본:** `~/Workspace/open_vins/config/<데이터셋>`, `ov_data`. **읽기 전용**으로 쓰고 고치지 않는다.
- **시퀀스 목록:** `scripts/lib.sh`의 `EUROC_SEQS`, `OPENLORIS_SEQS`, `CID_SEQS`(`--seqs cid`).
- **로더:** `slam/dataset.{h,cpp}`. ASL 레이아웃을 자동으로 구분한다.
- UZH-FPV(드론 고속 비행)는 참고용 스트레스 세트로 변환해 두었다(4b절). KAIST Urban은 쓰지 않는다(차량 도심 주행으로 제품 조건과 멀다).

## 2. EuRoC MAV

### 2.1 구성

- **기체·센서:** 드론. 카메라는 스테레오 글로벌 셔터 752×480, 20 Hz다(`cam0`만 쓴다). IMU는 ADIS16448, 200 Hz이고, 왜곡 모델은 radtan이다.
- **장소:**
  - Machine Hall(MH_01~05): 넓은 공장. 어둡고 원거리 특징이 많다.
  - Vicon Room(V1, V2): 작은 방. 근거리 텍스처가 많다.
- **길이:** 시퀀스당 약 1.5~3분. MH_01은 184 s, 이미지 3682장이다.
- **GT:** `gt_openvins.csv`(OpenVINS가 다시 추정한 상태, 200 Hz). 위치, 자세, 속도, 자이로 bias, 가속도 bias가 들어 있다.

### 2.2 시퀀스별 특징

출처: `tools/seq_stats.py`, `tools/still_sharpness.py`. 이미지 2장에 1장, 절반 해상도로 쟀다.

| 시퀀스 | 각속도 p50 / p90 °/s | 60 °/s 넘는 시간 | 속도 p50 m/s | 선명도 p50 | 밝기 p5 | 밝기 8% 넘는 급변 / 100프레임 |
|---|---|---|---|---|---|---|
| MH_01 easy | 10 / 24 | 0% | 0.45 | 1432 | 54 | 2.8 |
| MH_02 easy | 10 / 24 | 0% | 0.50 | 1481 | 50 | 2.2 |
| MH_03 medium | 13 / 35 | 0% | 0.98 | 1292 | 55 | 5.7 |
| MH_04 difficult | 11 / 28 | 0% | 0.97 | 966 | 9 | 7.7 |
| MH_05 difficult | 9 / 25 | 0% | 0.90 | 1011 | 9 | 4.6 |
| V1_01 easy | 13 / 33 | 0% | 0.39 | 821 | 104 | 2.8 |
| V1_02 medium | 29 / 57 | 8% | 0.92 | 400 | 104 | 8.5 |
| V1_03 difficult | 33 / 68 | 17% | 0.76 | 228 | 63 | 25.8 |
| V2_01 easy | 13 / 33 | 0% | 0.31 | 747 | 96 | 1.1 |
| V2_02 medium | 31 / 62 | 12% | 0.69 | 582 | 94 | 7.7 |
| V2_03 difficult | 36 / 69 | 18% | 0.69 | 291 | 75 | 24.6 |

- **난이도의 의미가 장소마다 다르다.**
  - V1/V2: 회전 속도, 그리고 AE 급변·흐림을 따라간다.
  - MH: 비행 속도와 어둠(MH_04/05)을 따라간다. 회전은 난이도와 무관하게 비슷하다.
- **difficult의 흐림은 모션 블러만이 아니다.** 거의 정지한 프레임(자이로 15 °/s 미만)만 골라도 V1_03은 V1_01의 55%, V2_03은 V2_01의 66% 선명도다. 초점이 안 맞거나 노출 시간이 긴 영향으로 본다. 빠른 프레임(60 °/s 초과)은 느린 프레임의 약 1/3이다.
- **AE가 동작과 무관하게 흔들린다.** 정지에 가까운 프레임에서도 V1_03은 밝기 급변이 easy의 4배다.

### 2.3 바꾼 것

- **GT:** 원본 `state_groundtruth_estimate0` 대신 `gt_openvins.csv`만 쓴다(규칙). 평가기(`tools/eval.py`)는 GT 자세를 slerp으로 보간한다.
- **카메라-IMU 시간 오프셋:** 0이다. 시각 궤적 각속도와 자이로의 상호상관으로 ±3 ms(분해능) 안에서 0임을 확인했다(`tools/td_check.py`, `results/M3/td_check.md`).
- **섭동** (`Perturb`, `scripts/run_set.sh --perturb`):
  - 시작 오프셋 0~4 s: 앞부분 이미지를 버리고, IMU는 1 s 전부터 남긴다.
  - 시드 고정 프레임 드롭: 5% 확률로 이미지를 뺀다(IMU는 남긴다).
  - 시드는 기본 1, 2이고 `LS_PERTURB_SEEDS="1 2 3 4"`로 100회가 된다.
  - 공백 구간(`gap_t`, `gap_d`)은 M6 kidnapped 시나리오용이다(`run_seq --gap T,D`, `scripts/run_m6_scenarios.sh`).
  - 섭동 대상: MH_03, MH_05, V1_02, V1_03, V2_03.

### 2.4 주의사항

- **GT 시작이 첫 이미지보다 늦다.** MH_01 1.08 s, V2_03 1.24 s다. 초기화 구간은 GT가 없을 수 있다.
- **MH의 자세 GT는 직접 잰 값이 아니다.** Leica는 위치만 잰다. MH의 회전 오차에는 GT 오차가 섞인다.
- **V2_03은 프레임이 빠진다.** 이미지 약 428부터 10 Hz로 떨어지는 구간이 많다(80 ms 넘는 간격 414곳, 698 이후 계속). 리셋 원인에 이것이 섞인다.
- **시작부 동작이 장소마다 다르다.**
  - V1/V2: 처음 약 3~4 s 정지한다(자이로가 bias 수준인 약 5 °/s). 모터 진동 때문에 정지 중에도 영상이 약 1.4 px, 0.1~0.18° 흔들린다. 정지 판정 임계값은 2 px로 둔다.
  - MH: 시작 직후 기체를 손으로 크게 흔든다. 처음 6 s는 가속도 크기 표준편차가 1.8~1.9 m/s²로 비행 중(0.2~0.7)보다 크다. MH_01은 22 s 무렵부터 정지 구간이 있다.
- **정지 중에도 IMU 진동이 크다.** 정지 시 가속도 std p50은 0.13~0.63 m/s²로, 움직일 때 p5(0.7~1.3)와 겹친다. IMU만으로는 정지를 확실히 가를 수 없고 영상 이동량을 함께 쓴다. 정지 구간의 IMU 평균(중력 방향, 자이로 bias)은 믿을 만하다.
- **datasheet IMU 공분산은 과신이다.** 0.5 s에서 10~25배이고, 오차는 bias형이다. 기본 노이즈는 백색잡음을 가속도 ×15, 자이로 ×7로 키운 값이다(`results/M3/imu_check.md`).
- **저조도 구간(MH_04/05 밝기 p5 = 9)에서는 IMU 정렬의 중력이 b_a와 맞바뀐다.** MH_05 이미지 1450~2250에서 GT 중력 오차는 1° 안인데, check 중력은 25~52°로 나온다.
- **문제가 반복되는 구간** (이미지 인덱스 = `mav0/cam0/data.csv` 0부터 센 행 번호):
  - 붕괴: V1_03 약 500~700, V2_03 첫 지도 165~432
  - 리셋 밀집:
    - V1_03: 240~280, 400~480, 1880~1920(거의 매번), 2080~2120
    - V1_02: 920~960
    - V2_03: 726~766, 1021~1063, 1167~1318(가장 많음), 1559~1660, 1794~1827, 1914~끝
  - 초기화 직후 실패: MH_03 40~80, MH_05 80~120, V1_02 80~120, V1_03 120~160
- **EuRoC difficult 튜닝을 제품 판단에 그대로 쓰지 않는다.** 초점과 AE는 이 카메라의 특성이다.

## 3. OpenLORIS-Scene (t265)

### 3.1 구성

- **기체·센서:** 실내 휠 로봇. RealSense T265 어안 스테레오 848×800, 30 Hz(`cam0`/`cam1`), KB4 왜곡, IMU 200 Hz, 휠 오도메트리(`odom0`), **2D LiDAR(Hokuyo UTM-30LX, `/scan` 40 Hz)**, **RealSense D435i RGB-D(`/d400/depth/image_raw` 848×480 30 Hz, `K=[422.14, 422.14, 427.01, 245.22]`)**가 탑재돼 있다.
- **카메라 높이:** 바닥에서 약 0.90 m다(`T_base_cam0`의 z). 로봇청소기보다 훨씬 높다.
- **시퀀스와 GT:**

| 장소 | 시퀀스 | 길이 | GT |
|---|---|---|---|
| office | 1-1 ~ 1-7 | 12~53 s | 모션캡처 240 Hz |
| home | 1-1 ~ 1-5 | 26~153 s | 10~33 Hz |
| cafe | 1-1 ~ 1-2 | 57~90 s | 40 Hz |

- **특징:** 평면 주행, 저가속, 정지, 제자리 회전, 사람과 가구 같은 동적 요소. 로봇청소기 실타깃에 가장 가깝다.

### 3.2 바꾼 것

- **ASL 레이아웃으로 변환했다.** `vio_test` `scripts/convert_openloris.sh`를 썼다. 결과는 `calib.yaml`, `gt_imu.csv`(IMU 자세 GT), `gt_base.txt`, `mav0/{cam0,cam1,imu0,odom0}`이다.
- **2D LiDAR 추출 (`tools/extract_openloris_lidar.py`):** 원본 ROS1 bag의 `/scan` 및 `/tf_static`(`T_imu_laser`)을 14종 모두 `data/openloris_lidar/<seq>.l2d`(총 ~91 MB)로 추출했다(`lidar2d.rate_hz=10.0`으로 10 Hz 다운샘플 사용).
- **HW Depth 추출 (`tools/extract_ugv_depth.py --dataset openloris`):** 원본 ROS1 bag의 `/d400/depth/image_raw` 및 `/d400/depth/camera_info`를 `mav0/depth0/{data/<ns>.png, data.csv, sensor.yaml}`(16-bit mm PNG, `depth_factor=1000`, `T_cam0_depth`/`T_imu_depth` 포함)로 추출했다. *(참고: 원본 bag의 `/d400/depth/image_raw`는 `header.frame_id`가 `d400_color`로 잘못 찍혀 있으나 실제 광학 프레임은 넓은 시야각의 `d400_depth`이며, `sensor.yaml`에는 `d400_depth` 내부/외부 파라미터를 기록한다.)*
- **카메라-IMU 시간 오프셋:** 영상 시각이 IMU보다 7.1 ms 이르다. 상관 0.83 이상인 10개 시퀀스의 중앙값이고, 범위는 6.3~7.9 ms다. 로더 `imu.td`의 기본값 `auto`가 IMU 시각을 −7.1 ms 옮긴다. EuRoC는 0이다.
- **평가기:** GT 주기가 낮은 home에서 최근접 GT를 쓰면 RPE가 0이 되지 않아(GT를 그대로 넣은 실행에서도 1 m RPE 0.44%), slerp 보간으로 고쳤다(`reports/M0.md`).

### 3.3 주의사항

- **GT 자세는 각속도 수준의 회전 검증에 못 쓴다.** 자이로와의 상관이 0.23~0.61이고 오프셋이 흩어진다. GT 위치 지연은 따로 확인해야 한다(M5).
- **home, cafe의 GT는 10~40 Hz로 성기다.** 짧은 RPE(1 m 이하)는 GT 보간 오차가 섞인다.
- **한 시퀀스 안의 재방문 짝은 0~2개뿐이다.** 재방문 평가는 이어 붙인 시퀀스·다중 세션에서 했다(`reports/M5.md`).
- **M2 구성 첫 결과:** office ATE는 3~57 mm다. home1-4는 sdrift90 48%(td 적용 후 15%)이고 cafe1-2는 32%로 붕괴 기준을 넘는다.
- **휠 오도메트리(`odom0`)는 옵션 `wheel.*`으로 약결합한다.** M5에서 채택되어 `config/m5_robot_wheel.cfg` → `config/m7_robot_wheel.cfg`에 들어 있다(`reports/M5.md`). 저여기 구간의 스케일 기준으로 쓴다.

## 4. CID-SIMS

### 4.1 구성

- **기체·센서:** 실내 휠 로봇. RealSense 컬러 640×480, 30 Hz, radtan 왜곡이다. IMU는 200 Hz이고, 깊이·마스크 영상과 휠 오도메트리(`odom.txt`)가 있다.
- **시퀀스와 GT:**

| 시퀀스 | 원본 | 길이 | 경로 | 자이로 p50 / p90 °/s | 60 °/s 넘는 시간 | 속도 p50 m/s | 정지 비율 |
|---|---|---|---|---|---|---|---|
| `cid_office_3` | office_building/office_3.zip | 239 s, 7132장 | 95 m | 17 / 48 | 2.3% | 0.43 | 4.2% |
| `cid_apartment1_3` | apartment/apartment1_3.zip | 377 s, 11280장 | 154 m | 14 / 50 | 4.1% | 0.41 | 2.2% |
| `cid_office_1` | office_building/office_1.zip | 141 s, 4250장 | 42 m | 14 / 35 | 0.1% | 0.30 | 3.8% |
| `cid_office_2` | office_building/office_2.zip | 247 s, 7396장 | 90 m | 24 / 54 | 5.3% | 0.38 | 3.6% |
| `cid_floor13_1` | office_building/floor13_1.zip | 178 s, 5336장 | 130 m | 14 / 37 | 0.4% | 0.72 | 3.3% |
| `cid_apartment1_1` | apartment/apartment1_1.zip | 306 s, 9159장 | 66 m | 8 / 20 | 0.0% | 0.21 | 2.5% |
| `cid_apartment1_2` | apartment/apartment1_2.zip | 207 s, 6179장 | 77 m | 15 / 46 | 1.9% | 0.38 | 3.6% |
| `cid_apartment2_1` | apartment/apartment2_1.zip | 240 s, 7160장 | 68 m | 12 / 36 | 0.9% | 0.29 | 3.0% |
| `cid_apartment3_1` | apartment/apartment3_1.zip | 383 s, 11437장 | 73 m | 5 / 18 | 0.0% | 0.19 | 2.8% |

- **GT:** `groundtruth.txt`(TUM, 약 84 Hz). 높이 변화가 4~5 cm뿐인 평면 주행이다.
- **특징:** 자이로 30 °/s 넘는 시간이 약 30%로 제자리 회전이 많다. 바닥 진동으로 가속도 크기 표준편차가 1.0 m/s²다(EuRoC 비행 중 0.2~0.7). OpenLORIS보다 길고 회전이 잦다.

### 4.2 바꾼 것

- **ASL 레이아웃으로 변환했다.** `tools/cidsims_to_asl.py`를 썼다. 결과는 `~/Workspace/vio_data/cid_sims/<시퀀스>/`의 `calib.yaml`, `gt_imu.csv`, `mav0/{cam0,imu0,odom0}`이다.
  - **카메라 마운트:** `calibration.yaml`의 `T_CHtoW`/`T_CLtoW`로 `--mount high|low`를 정한다. **`cid_apartment1_1`, `cid_apartment2_1`, `cid_apartment3_1`은 lower mount(`T_CLtoW`, `--mount low`)를 쓰고, `cid_apartment1_2`, `cid_apartment1_3`, `cid_office_1`, `cid_office_2`, `cid_office_3`, `cid_floor13_1`은 high mount(`T_CHtoW`, `--mount high`)를 쓴다.** (`GT_z`, `odom`–`GT` 회전 레버 암, IMU/GT 중력 틸트, 깊이+마스크 바닥 평면 높이로 확인: low군은 레버 암 ~0.35 m·카메라 바닥 높이 ~0.03–0.05 m·pitch 틸트 `GT_up_in_I.z` +0.044~+0.050, high군은 레버 암 ~0.27 m·높이 ~0.24–0.26 m·`GT_up_in_I.z` +0.011~+0.015.)
  - 컬러 영상은 8비트 그레이로 바꿨다.
  - **HW Depth 추출 (`tools/extract_ugv_depth.py --dataset cidsims`):** 원본 zip의 `depth/*.png`(640×480 16-bit mm, `depth_factor=1000`, `T_DtoC=I`로 `cam0`와 픽셀 정렬)를 재인코딩 없이 `mav0/depth0/{data/<ns>.png, data.csv, sensor.yaml}`로 추출했다(`mask/`는 원본 zip에 유지).
  - `calib.yaml`은 OpenLORIS 형식에 `dataset: cidsims`, `imu_td:` 줄을 더했다. 로더는 이 표시로 종류를 `cidsims`로 정한다.
  - `T_imu_cam0`는 원본 `T_ItoC`(IMU→카메라 점 변환)의 역행렬이다.
  - 시퀀스 이름 앞에 `cid_`를 붙였다. `office_3`가 OpenLORIS `office*` 매핑과 겹치기 때문이다.
- **카메라-IMU 시간 오프셋:** 원본 캘리브레이션의 `timeshift_CtoI` −9.8 ms(IMU 시각 = 카메라 시각 + shift)를 로더 기본값으로 쓴다. `td_check`로 잰 값은 office_3에서 −11.5 ms(상관 0.53)로 비슷하다.
- **GT 프레임:** GT 각속도가 자이로와 시간 이동 0에서 맞는다(y축 상관 0.996, rms 0.03 rad/s). `T_ItoC`의 회전이 0.5° 안이라 IMU 프레임인지 카메라 프레임인지는 각속도로 가릴 수 없다. IMU 자세로 보고 쓴다(레버 암 3 cm).

### 4.3 주의사항

- **IMU 샘플이 영상 시각에 있지 않다.** 프레임의 마지막 IMU 샘플이 영상 시각보다 최대 한 주기(5 ms) 이르다. 최신 키프레임의 사전적분이 실패하지 않도록, VI 정렬·IMU BA·속도 전파는 마지막 샘플을 영상 시각까지 유지해서 쓴다(`System::vi_imu_to`). EuRoC는 영상 시각마다 샘플이 있어 결과가 같다.
- **IMU 노이즈:** 원본 값(gyr_n 1.8e-4, acc_n 1.1e-3)은 EuRoC와 같은 자릿수다. 지금은 EuRoC 기준으로 키운 기본 노이즈를 그대로 쓴다.
- **GT-IMU 오프셋:** `td_check`로 GT는 −5.9 ms(상관 0.72)다. 짧은 RPE에는 영향이 작다.
- **휠 오도메트리:** `odom0/data.csv`는 원본 열(t x y z qx qy qz qw vx vy vz wx wy wz)을 그대로 두었다. 사용법은 `wheel.*` 옵션과 `reports/M5.md`를 본다.
- **첫 결과 (2026-12-08, `c_m2`, `c_m3`):**

| 시퀀스 | 구성 | 리셋 | 커버리지 | ATE m (Sim3) | ATE m (미터) | sdrift90 |
|---|---|---|---|---|---|---|
| office_3 | M2 (`m2_gftt.cfg`) | 8 | 0.94 | 1.557 | — | 78% |
| office_3 | M3 (vi.init, check, gate, ba, realign) | 0 | 0.96 | 0.125 | 0.240 | 12% |
| apartment1_3 | M2 | 40 | 0.82 | 1.019 | — | 58% |
| apartment1_3 | M3 | 46 | 0.62 | 0.267 | 0.646 | 30% |

  - M2만으로는 두 시퀀스 모두 붕괴 기준(30%)을 넘는다. IMU를 넣으면 office_3는 리셋 없이 끝난다.
  - office_3에서 재정렬이 9번 일어났고 모두 1.08~1.44배로 같은 방향이다. IMU BA가 지도 스케일 감소를 막지 못한다.
  - apartment1_3는 추적 실패 리셋이 45번이다. 정렬 후 리셋이 나면 VI를 처음부터 다시 맞춘다(정렬 16번).

## 4b. UZH-FPV (드론 레이싱, 참고용)

- **기체·센서:** FPV 레이싱 드론의 Qualcomm Snapdragon Flight. 어안 스테레오 640×480(`equidistant`=KB4, 기선 8 cm), 약 30 Hz(간격 최대 0.1 s)이고, IMU는 500 Hz다. 원본은 ROS1 bag(`/home1/moonhyun/Workspace/dataset/UZH-FPV`)이다.
- **시퀀스 (`UZH_SEQS`, `--seqs uzh`):** 실내 정면 카메라 5개. GT는 bag 시작 약 30 s 뒤 비행 구간에만 있다.

| 시퀀스 | bag | GT 구간 | 경로 | 속도 p50 / p90 / 최대 m/s |
|---|---|---|---|---|
| `uzh_indoor_forward_5` | 150 s | 19 s | 53 m | 3.0 / 4.1 / 4.7 |
| `uzh_indoor_forward_6` | 70 s | 30 s | 209 m | 7.1 / 10.6 / 11.8 |
| `uzh_indoor_forward_7` | 118 s | 67 s | 315 m | 4.3 / 7.6 / 12.1 |
| `uzh_indoor_forward_9` | 77 s | 29 s | 124 m | 4.4 / 6.4 / 7.9 |
| `uzh_indoor_forward_10` | 76 s | 30 s | 130 m | 4.3 / 6.5 / 8.5 |

- **변환:** `tools/uzhfpv_to_asl.py` → `~/Workspace/vio_data/uzhfpv/<시퀀스>/`의 `calib.yaml`(`dataset: uzhfpv`, 로더 종류 `uzhfpv`), `gt_imu.csv`, `mav0/{cam0,cam1,imu0}`.
  - 캘리브레이션은 OpenVINS `config/uzhfpv_indoor/kalibr_imucam_chain.yaml`이다. `T_imu_cam = inv(T_cam_imu)`이고, `imu_td`는 Kalibr `timeshift_cam_imu` −16.7 ms다(IMU 시각 = 카메라 시각 + shift).
  - GT는 bag의 `/groundtruth/pose`(Leica 프리즘)가 아니라 OpenVINS `ov_data/uzhfpv_indoor`(IMU 자세, 500 Hz)를 쓴다. EuRoC `gt_openvins.csv`와 같은 출처다.
  - `td_check`(`indoor_forward_6`): GT −17.1 ms, 상관 0.989. 축이 IMU와 맞고, 시각은 카메라 시계(−16.7 ms)와 0.4 ms 안에서 맞는다. 평가에서 따로 옮기지 않는다.
- **주의:** 제품 조건(지상 로봇)과 멀다. 고속·모션 블러·어안 시야 스트레스 테스트로만 쓰고 판정 세트에는 넣지 않는다. bag 앞 약 30 s는 이륙 전이다.
- **첫 결과 (2026-12-17, `m7_euroc.cfg` 그대로, `uzh_mo` / `uzh_st` = `stereo.enable=1`, CSV `build_base_src/j_uzh.csv`):**

| 시퀀스 | mono 리셋 / cov / `rpe1` % / `ate6` m / scale | stereo 리셋 / cov / `rpe1` % / `ate6` m / scale |
|---|---|---|
| `forward_5` | 0 / 1.00 / 8.45 / 0.430 / 1.090 | 0 / 1.00 / 13.64 / 0.852 / 1.156 |
| `forward_6` | 6 / 0.30 / 1.75 / 0.042 / 1.015 | 26 / 0.47 / 6.45 / 1.255 / 1.056 |
| `forward_7` | 5 / 0.74 / 1.61 / 0.037 / 0.993 | 6 / 0.64 / 8.91 / 1.224 / 1.113 |
| `forward_9` | 1 / 1.00 / 1.87 / 0.096 / 1.005 | 5 / 0.54 / 11.24 / 0.732 / 1.153 |
| `forward_10` | 3 / 0.86 / 3.31 / 1.681 / 1.022 | 0 / 1.00 / 18.51 / 1.910 / 1.096 |

  - mono+IMU는 `forward_6/7/9`에서 `rpe1` 1.6~1.9%, 스케일 0.99~1.02로 쓸 만하다. 리셋 대부분은 `health.max_vel` 10 m/s(EuRoC 값)가 드론 속도(최대 12 m/s)보다 낮아서 난다.
  - stereo는 5개 모두 mono보다 나쁘고, 정렬 스케일이 1.06~1.16으로 **한쪽으로 치우친다**(추정 궤적이 짧음 = stereo 깊이가 짧음).
- **stereo 깊이 편향 원인 = 좌우 외부 파라미터 yaw 오차 (2026-12-17, `build_base_src/uzh_depth_check.py`):**
  - 방법: 왼쪽 코너마다 좌→우 LK + `cv2.fisheye.undistortPoints` + `calib.yaml` 외부 파라미터로 삼각측량한 깊이(`z_st`)를, 같은 점의 0.1 s 시간 쌍을 GT 운동으로 삼각측량한 깊이(`z_gt`)와 비교했다. light_slam 코드와 독립이다. GT 운동은 영상 본질행렬과 회전 0.1~0.3° 안에서 맞는다(GT 시각 = 카메라 시계).
  - 결과: `z_st / z_gt` p50 0.52~0.66. 거리 구간과 무관하게 **시차가 +1.4~2.1 px 일정하게 크다**. cam1이 y축(yaw)으로 0.3~0.42° 돌아간 것과 같다. 좌우 영상의 본질행렬도 calib 대비 y축 −0.3~−0.6°를 낸다.
  - cam1 yaw를 보정하면 편향이 사라진다: `forward_9` −0.42° → 시차 오프셋 +2.06 → −0.2 px, `forward_10` −0.38° → 0.0 px. 필요한 값이 시퀀스마다 다르다(`forward_5`/`7` 약 −0.3°, `forward_9`/`10` 약 −0.4°). 비행 사이에 기구가 변하는 것으로 본다.
  - 기선 8 cm, f 278 px에서는 0.1°가 0.5 px 시차라 깊이 2 m에서 약 5% 오차다. 이 데이터의 제공 캘리브레이션으로는 stereo 깊이를 쓸 수 없다. OpenVINS도 UZH에서 카메라 내부 파라미터를 온라인 보정한다(`calib_cam_intrinsics: true`).
  - 진단 실행 `uzh_stfix`: `build_base_src/uzh_fix/<시퀀스>/calib.yaml`(cam1 yaw만 손으로 맞춘 값)로 stereo 4개. 아래 재보정으로 대체됐다.
- **캘리브레이션 재보정 (데이터셋 준비 단계, 모든 실행에 공통):** 제공 캘리브레이션이 틀렸으므로, EuRoC GT를 `gt_openvins.csv`로 바꾼 것과 같이 데이터셋 쪽에서 고친 값을 모두에게 준다.
  - `tools/uzhfpv_fit_stereo.py <시퀀스 폴더>`: GT 운동으로 시간 방향 삼각측량한 점을 기준으로 cam1 회전 3자유도를 강건 최소제곱으로 다시 맞추고 `calib.yaml`의 `T_imu_cam1`을 바꾼다. 기선 벡터와 cam0·내부 파라미터는 Kalibr 값 그대로다. 원본은 `calib_kalibr.yaml`로 남고, 다시 돌리면 항상 원본에서 시작한다.
  - 짝수 초 프레임으로 맞추고 홀수 초로 검증한다. `forward_9`: 회전 변화 [0.011, −0.404, 0.046]°(cam1 x y z), 검증 cam1 재투영 x 오차 p50 +2.27 → −0.10 px, |e| p50 2.46 → 0.63 px.
  - 재보정 뒤 stereo 실행 `uzh_st2`(5개). mono는 cam1을 쓰지 않아 결과가 같다(`forward_9` 바이트 동일 확인).
  - 시퀀스별 회전 변화(cam1 y): `forward_5` −0.26°, `6` −0.31°, `7` −0.29°, `9` −0.40°, `10` −0.40°. 검증 dx p50 +1.4~2.3 → −0.07~−0.28 px.

| 시퀀스 | mono `uzh_mo` 리셋 / cov / `rpe1` / `ate6` / scale | stereo Kalibr `uzh_st` | stereo 재보정 `uzh_st2` |
|---|---|---|---|
| `forward_5` | 0 / 1.00 / 8.45 / 0.430 / 1.090 | 0 / 1.00 / 13.64 / 0.852 / 1.156 | 0 / 1.00 / **3.05 / 0.112 / 1.031** |
| `forward_6` | 6 / 0.30 / 1.75 / 0.042 / 1.015 | 26 / 0.47 / 6.45 / 1.255 / 1.056 | 21 / 0.20 / 0.89 / 0.024 / 0.991 |
| `forward_7` | 5 / 0.74 / 1.61 / 0.037 / 0.993 | 6 / 0.64 / 8.91 / 1.224 / 1.113 | 12 / 0.70 / 2.65 / 0.026 / 1.030 |
| `forward_9` | 1 / 1.00 / 1.87 / 0.096 / 1.005 | 5 / 0.54 / 11.24 / 0.732 / 1.153 | 3 / 1.00 / **1.62 / 0.057 / 1.006** |
| `forward_10` | 3 / 0.86 / 3.31 / 1.681 / 1.022 | 0 / 1.00 / 18.51 / 1.910 / 1.096 | 0 / 1.00 / **2.37 / 0.065 / 1.022** |

  - 재보정으로 stereo 스케일 편향(1.06~1.16 → 0.99~1.03)이 사라지고, `forward_5/9/10`은 mono보다 좋다(`forward_10` `ate6` 1.68 → 0.065 m).
  - 남은 문제는 `forward_6/7`의 리셋(st2 21/12)이다. 사유는 `health.max_vel` 10 m/s(5/3회)와 그 뒤 연쇄 "tracking lost"(16/9회)다. 드론 속도(최대 12 m/s)에 EuRoC 건강 검사 값이 맞지 않는 것이 출발점이다. `kf_ms90`도 1.1~1.8 s로 크다(5개 동시 실행 부하 포함).
  - 교훈: 제품 stereo는 좌우 회전 0.1° 단위 정밀도가 필요하고, 기구 변화를 따라가는 온라인 보정도 필요하다.
- **전용 설정 `config/m7_uzh.cfg` (2026-12-17):** `m7_euroc.cfg` + EuRoC 통합 조합(`init.sfm`, `vi.init_guard`, `loop.mih_bits=14`, `ba.max_pts_grid=800`) + `cam.kb4_lut=1`(어안) + `kfcull.cell_m=0.5`(좁은 방 반복 비행) + `health.max_vel=20`·`max_dp=3`(FPV 속도). stereo는 `--set stereo.enable=1`. 새 데이터셋은 `docs/options.md` 2절을 먼저 보고 전용 cfg를 만든다(처음 두 번은 이걸 빠뜨려 시간을 버렸다).
  - 중간 실행 `uzh_mo_hv`/`uzh_st2_hv`(`m7_euroc` + health 완화만): 리셋은 사라졌지만 KF 예산이 없어 stereo `f7`이 KF 719개·프레임당 7 s까지 커졌다(서버 재부팅으로 중단, 미완).
  - 실행 `uzh_mo_c`/`uzh_st2_c`(`m7_uzh.cfg`, 5개 모두 리셋 0·cov 1.00) — 리셋 / cov / `rpe1` % / `ate6` m / scale:

| 시퀀스 | mono `uzh_mo_c` | stereo `uzh_st2_c` | mono `kf.decouple=1` | stereo `kf.decouple=1` |
|---|---|---|---|---|
| `forward_5` | 0 / 1.00 / 6.17 / 0.254 / 1.061 | 0 / 1.00 / 2.35 / 0.048 / 1.020 | 0 / 1.00 / 7.02 / 0.338 / 1.073 | 0 / 1.00 / 3.72 / 0.121 / 1.034 |
| `forward_6` | 0 / 1.00 / 2.61 / 0.263 / 1.024 | 0 / 1.00 / 0.99 / 0.125 / 0.997 | 0 / 1.00 / 1.99 / 0.500 / 1.013 | 1 / 1.00 / 3.22 / 2.419 / 0.936 |
| `forward_7` | 0 / 1.00 / 5.38 / 0.166 / 1.043 | 0 / 1.00 / 1.91 / 0.099 / 1.013 | 3 / 0.93 / 1.71 / 0.152 / 1.001 | 1 / 0.93 / 1.83 / 0.080 / 1.011 |
| `forward_9` | 0 / 1.00 / 2.40 / 0.064 / 1.016 | 0 / 1.00 / 2.22 / 0.071 / 1.014 | 0 / 1.00 / 2.38 / 0.056 / 1.008 | 0 / 1.00 / 2.61 / 0.109 / 0.998 |
| `forward_10` | 0 / 1.00 / 3.82 / 0.082 / 1.033 | 0 / 1.00 / 2.85 / 0.074 / 1.028 | 0 / 1.00 / 3.58 / 0.057 / 1.029 | 0 / 1.00 / 3.14 / 0.123 / 1.017 |

  - `ate6`이 `uzh_mo`/`uzh_st2`보다 커 보이는 시퀀스는 예전 실행이 리셋으로 어려운 구간을 평가에서 빼서다(cov 0.2~0.7 → 1.00).
  - **처리 시간이 문제다:** `forward_7`은 비행 구간 프레임의 46%가 KF가 되고(KLT `klt.kf_ratio` 트리거 → ORB 프레임 → 무조건 KF), 지역 KF 350개·`fuse_ms` KF당 1.3~2.2 s로 mono 2520 s·stereo 2309 s(실시간 106 s). `klt.kf_ratio` 0.5/0.6은 빠르지만 정확도가 무너졌고(`results/M7/uzh_kr.csv`), KF만 분리한 `kf.decouple=1`은 총 시간 4204→1162 s(mono)·4527→813 s(stereo)지만 stereo `forward_6` `ate6` 2.4 m로 아직 실험적이다(`reports/M7.md` §8.28).
- **고속·밀집 실내 백엔드 병목 분석 및 최적화 (2026-12-18, `indoor_forward_5` / `uav_imu_mono.cfg`):**
  - **원인 재진단 (`sys.async=0` 프로파일링):** Local BA(`ba_ms`) 자체는 `ba.max_free=15`·`max_fixed=20`·`max_pts_grid=800`으로 상한 고정되어 후반에도 ~65–72 ms/KF로 폭증하지 않는다. 실제 백엔드 과부하의 주범은 3가지였다:
    1. **`fuse_ms` 폭증 (1.3 → 434.8 ms/KF):** `fuse_neighbors()`가 1차 20 + 2차 5씩(최대 ~120 KF) 전체에 `Map::update_covis(t)`를 호출하고, `update_covis`가 매 호출마다 모든 이웃의 `ordered`를 `std::map::at` 비교자로 재정렬해 $O(T \cdot D^2 \log D)$로 폭증.
    2. **`vi_ms` 5초 주기 스파이크 (최대 1,793 ms):** 일반 `vi_check`가 서브샘플링 없이 최근 10초 창 전체 KF(고속 비행 시 70~105개)를 `vi_init_align` 밀집 `JacobiSVD`($O(n^3)$)에 투입.
    3. **`loop_ms` 400~1,000 ms 스파이크:** MIH+PnP 자체는 평균 5~20 ms(최대 ~34 ms)이며, 400+ ms 스파이크는 `sys.async=0` 측정 시 `loop_launch_gba()`가 `loop_step()` 안에서 동기 실행되어 합산된 것(`sys.async=1`에서는 3번 스레드 비동기).
  - **적용한 무손실 최적화 (기본 ON, `ctest` 7/7 통과):**
    - `Map::update_covis_batch` 배치화(`unordered_map` 집계, 가중치 변경 KF만 1회 일괄 정렬, `std::map::at` 제거) + `Features::in_area` 버퍼 재사용 + `Matcher::fuse` 조기 컬링 순서 변경(`z`/`dist²`/`normal` → `project`).
    - `vi.check_max_kfs = 30` 기본 적용(일반 `vi_check` 10초 창 균등 서브샘플링).
  - **`indoor_forward_5` (`sys.async=0`, 1800–2000프레임 후반 구간) 전/후 비교:** `fuse_ms` **434.8 → 53.2 ms(−87.8%, 8.2×)**, `vi_ms` 최대 **1,793 → 130–189 ms(−89.5%, ~9×)**, `lm_ms` 평균 **610.9 → 197.2 ms(−67.7%, 3.1×)**, 4,162프레임 전체 리셋 0 완주(4분 18초).
  - **2차 이웃 투영 축소 (`fuse.second_nbrs=3, fuse.asym=1, fuse.min_cos=0.0`):** `indoor_forward_5`에서 `fuse_ms`를 57.6→37.9 ms(−34%) 추가 절감하고 `ATE_SE3` 0.546→0.477 m·`ATE_Sim3` 0.153→0.137 m 개선했으나, EuRoC `V1_03_difficult`에서 `cov` 0.91→0.36·`rpe1` 7.03→16.23% 추적 저하가 발생해 **전역 기본값은 OFF(`5 / 0 / -1.0`, opt-in 전용)**로 유지한다(`docs/options.md` `#122`–`#124`).

## 5. 판정과 평가 방법

- **실행:**

```bash
docker/run.sh scripts/run_set.sh NAME --seqs euroc -j 4 -- --config /light_slam/config/m2_gftt.cfg
```

```bash
docker/run.sh "LS_PERTURB_SEEDS='1 2 3 4' scripts/run_set.sh NAME --perturb --seqs 'V1_02_medium V1_03_difficult V2_03_difficult MH_03_medium MH_05_difficult' -j 4 -- ..."
```

- **설정:** 현재 공식 프리셋은 EuRoC `config/m7_euroc.cfg`, OpenLORIS·CID-SIMS `config/m7_robot.cfg`(휠 사용 시 `m7_robot_wheel.cfg`)다. M3 당시에는 `m3_euroc.cfg`/`m3_robot.cfg`였고, 알고리즘 키는 같고 정지 시작 초기화 같은 플랫폼 키만 다르다(`results/M3/imu_k.md` 5절).
- **평가:** `tools/eval.py --root results/runs --names REGEX [--sim3]`.
  - `--sim3`는 스케일 없는 지표다. IMU 정렬 전 단안 실행에 쓴다.
  - IMU 정렬 후 미터 스케일 정확도는 `--sim3` 없이 잰다.
- **구간 절단:** `events.log`에서 "reset at"(리셋으로 센다)과 "frame change at"(VI 정렬·재정렬; 리셋으로 세지 않는다)에서 궤적을 자르고, 5 s 미만 구간은 평가에서 뺀다.
- **붕괴:** 구간별 10 m 창 스케일 드리프트의 p90(sdrift90)이 30%를 넘는 경우다.
- **결정성:** 기본(`sys.async=0`) 실행은 단일 스레드이고 결정적이다(`sys.async=1`은 `sys.async_sim_ms > 0`일 때만 결정적). 옵션을 추가하면 기본값 출력이 바이트 단위로 같은지(`traj.txt`, `kf_traj.txt`) 확인한다.
