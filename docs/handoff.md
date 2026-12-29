# 인수인계 안내

이 문서만 읽고 light_slam 개발을 이어받을 수 있도록, 목적·현재 상태·규칙·환경·코드 구조·실험 절차·남은 일을 한곳에 모았다. 세부 수치와 판단 근거는 각 절에 적은 문서에 있다. 2026-12-14 기준(M0~M7 완료 + 후속 최적화/확장 검증 완료)이다.

## 1. 무엇을 만드는가

- **목표:** 같은 공간을 오래 반복 주행하는 실내 로봇(목표 제품: 로봇청소기, 나중에 임베디드 벡터 DSP — 256b VPU×2, 800 MHz, 256 KB IDM)용 경량 하이브리드 단안 Visual-Inertial SLAM (향후 Sparse Stereo / ToF / LiDAR ICP 착탈식 확장).
- **설계 문서:** [`docs/dev_plan.md`](dev_plan.md). 마일스톤 M0~M7, 아키텍처(KLT 전용·ORB 전용·공용 특징점, 점당 다중 descriptor, 매 프레임 경로와 KF 경로 분리, MIH 루프 클로저), 평가 원칙(1.3절)이 있다.
- **전체 옵션 레퍼런스:** [`docs/options.md`](options.md). 선언된 전체 244개 옵션의 기본값, M7 3종 프리셋 적용값, 구현 위치, M1–M7 데이터셋별 A/B 결과 및 채택·opt-in·기각 근거, 상황별 권장 조합표(Quick Recipe)를 정리했다.
- **할 일 목록:** [`docs/TODO.md`](TODO.md). 상단 "미구현 · 후속 과제"에 남은 항목을 모았고, 완료 항목에는 결과·근거 문서가 붙어 있다.
- **마일스톤 보고서:** [`reports/M0.md`](../reports/M0.md) ~ [`reports/M7.md`](../reports/M7.md). 각 보고서는 목표, 구현, 정량 표, 실패 원인, 채택/기각 판정, 재현 명령 순서다(`dev_plan.md` 4절 규약).
- **데이터셋 안내:** [`docs/datasets.md`](datasets.md). 데이터셋별 특징, 변환·보정한 것, 주의사항, 판정 방법.

## 2. 현재 상태 (2026-12-14)

| 마일스톤 | 상태 | 요약 |
|---|---|---|
| M0 하네스 | 완료 | 결정적 실행기, 평가기(`tools/eval.py`), 기준선(vio_test E8, ORB-SLAM3). `reports/M0.md` |
| M1 순수 시각 ORB-SLAM | 완화 조건으로 종료 | Ceres covisibility local BA, 스케일 수축 대책. `reports/M1.md` |
| M2 KLT 브리지 | 종료 (사용자 승인 2026-12-08) | GFTT + upright BRIEF(KF) + KLT(사이 프레임). 최종 구성 `config/m2_gftt.cfg`. `reports/M2.md` |
| M3 IMU 통합 | **진행 중 (경계 조정 2026-12-10)** | 정렬·건강 게이트·IMU BA·재정렬·정지 시작 + 약한 프레임 prior와 0.5 s IMU coast-through 결합(`m5g`: 붕괴 0, 섭동 리셋 263 → 189, 로봇 ATE 0.169 → 0.144 m) **채택 → `config/m3p_*.cfg`**. `reports/M3.md` 10~17절 |
| M4 MIH 루프 클로저 | **완료 (2026-12-11)** | `slam/mih.{h,cpp}`, `slam/pnp4dof.{h,cpp}`, `slam/pose_graph.{h,cpp}`, `reloc.prev=1`, `loop.enable=1` + 하드웨어 `popcnt`·연령 게이트 MIH(`loop_ms` idle p50 `1.66–6.72 ms`) + twist-yaw 짐벌락 수정(`m4l3`/`m4l3.p`: 섭동 100 붕괴 0·리셋 147, EuRoC GT 오수락 **0/3,016**, `kf_traj` ATE6 gmean 0.0753 m / `rev_t90` gmean 0.0731 m, `odom` RPE 악화 0%) **채택 → `config/m4_*.cfg`**. `reports/M4.md` 2~5절 |
| M5 장기 주행·다중 세션 | **완료 (2026-12-11)** | 이어 붙인 시퀀스(`MH_01_05`, `V1_01_03`, `V2_01_03` 붕괴 0), 지도 직렬화(`LSMAP001`, `map.save`/`load`)·재세션 재위치(GT 오수락 0/41), ZUPT 재설계(**채택 → `config/m5_robot.cfg`**), 휠 오도메트리 약결합(`m5_w_soft` 로봇 16 전체 루프 오수락 **0/275**, `sim3 ate6` −6.0%, `cid_office_3` `0.237→0.163 m`, **채택 → `config/m5_robot_wheel.cfg`**). `reports/M5.md` |
| M6 추적 실패 복구 | **완료 (2026-12-12)** | `--blackout` 하네스, 상태 플래그·6-DoF 포즈 공분산(`out.state=1`, `state.csv`)·coast 출력(`track.coast_output=1`), Health Gate 보강(`health.*`, 누적 스케일 드리프트 차단), 원시 IMU `up_c` 2-pt 4-DoF PnP 재위치(`reloc.pnp4=1`), Atlas 서브맵 분할·병합(`submap.max_count=4`, `Map::merge_from`, `PoseGraph` `seq_break`). 암전 0.5 s/3.0 s·kidnapped 8 s/15 s M6 24회 붕괴 **0**, 클린 27개 루프 GT 오수락 **0/473**(**채택 → `config/m6_*.cfg`**). `reports/M6.md` |
| M7 자체 커널·DSP & 후속 확장 | **완료 (2026-12-13)** | 핫패스 Ceres·OpenCV 호출 **0** 달성(`slam/kernel/`: `ba_kernel`, `klt_kernel`, `feat_kernel`, `pnp_kernel`, `slam/camera.cpp`). 풀스택 27개: EuRoC 11 붕괴 0 · `sim3 ate6 −12.0%`, 로봇 16 16/16 완주 · `sim3 ate6 −16.6%`, `pyr 8×`/`orb 1.8–1.9×`/`ba 2.2–2.6×` 단축, 전체 연산 `1,319 MOPS` (**채택 → `config/m7_*.cfg`**). M7-11 무손실 Streaming Schur(`ba_idm_kb` max **`202.3 KB` < 256 KB IDM**) + `ba.max_pts_grid`, §8.1–8.11 후속 최적화/확장 전수 A/B 완료(권장 opt-in: `kfcull.cell_m=0.5`, `loop.mih_bits=14`, `cam.kb4_lut=1`, `init.sfm+vi.init_guard`, `track.dyn_mask`, `map.two_tier`, `tri.bearing_only` — 상세는 [`docs/options.md`](options.md)), §8.12 데이터셋별 opt-in 조합 전체 A/B, §8.13 `sys.async` 백엔드 hand-over 수정·150 ms 지연 모의 판정(`실험적`, 기본 `0` 유지, `sys.async_defer` 기각). `reports/M7.md` |

- **최신 스냅샷:** `build_snap/run_seq_g76` (§8.13 판정은 `g75`). g76 이후 커밋(`Map::load` 검증, `Config` 엄격 파싱, `search_keyframe` 회전 히스토그램, GFTT 행 버퍼 초기화)은 리뷰 수정이며 판정 세트·대표 시퀀스에서 바이트 동일을 확인했다.
- **현재 공식 테스트 기준선 프리셋 (2026-12-20 기준, standalone):**
  - **UAV 기본 기준선:** `config/uav_imu_mono.cfg` (고동적 UAV/FPV: IMU + Mono + `kf.decouple` + `klt.revive` + `svo_align` + `ba.max_pts_grid=800` + `ba.grid_depth_bal=1` + `loop.gba` + 3스레드 비동기)
    - 파생 센서 구성: `config/uav_imu_stereo.cfg` (+ Sparse Stereo), `config/uav_imu_mono_tof.cfg` (+ ToF 예약)
  - **UGV 기본 기준선:** `config/ugv_wheel_imu_mono.cfg` (지상 휠 로봇: Wheel + IMU + Mono + ZUPT + `track.dyn_mask` + `kfcull.cell_m` + `ba.max_pts_grid=800` + `ba.grid_depth_bal=1` + `loop.gba` + 3스레드 비동기)
    - 파생 센서 구성: `config/ugv_wheel_imu_stereo.cfg` (+ Sparse Stereo), `config/ugv_wheel_imu_tof.cfg` (+ ToF 예약), `config/ugv_wheel_imu_lidar.cfg` (+ 10 Hz 2D LiDAR)
  - **향후 모든 A/B 판정은 `config/uav_imu_mono.cfg`(UAV)와 `config/ugv_wheel_imu_mono.cfg`(UGV)를 기준으로 수행한다** (단일 스레드 결정성 확인 시 `--set sys.async=0`).
  - 이전 `m2_gftt.cfg`~`m7_{euroc,robot,robot_wheel}.cfg`는 상속 체인 및 과거 마일스톤 기준선 재현용으로 유지한다(`m6_clean` `V1_01_easy` 바이트 동일성 기준).
  - 운용 조건별 opt-in 조합(장기 주행 `kfcull.cell_m`, 256 KB IDM `ba.max_pts_grid`, 저RAM MIH `loop.mih_bits=14`, 동적 로봇 `track.dyn_mask`, 연산 제약 로봇 `map.two_tier` 등)은 [`docs/options.md`](options.md) 2절 참조.

## 3. 규칙 (사용자 합의, 바꾸지 않는다)

- **대원칙 (우선순위 순):** 실패 금지(침묵 붕괴 0, 리셋 최소) > 비용 효율 > 작은 메모리.
- **라이브러리:** M0~M5는 OpenCV, Ceres, Eigen만 쓴다. 자체 커널은 M7에서 치환한다(`dev_plan.md` 1.1~1.2).
- **라이선스:** ORB-SLAM3(GPL) 소스는 저장소 밖(`~/Workspace/vio_ws/third_party/ORB_SLAM3`)에 두고 읽기만 한다. 블랙박스 실행만 한다(`scripts/run_orbslam3_mono.sh`).
- **vio_test(선행 저장소, `~/Workspace/vio_test`):** 소스는 필요할 때 복사하고 출처 파일과 커밋을 주석·보고서에 적는다. 문서와 결과는 참고만 한다(구속력 없음).
- **GT:**
  - EuRoC는 OpenVINS가 다시 추정한 `gt_openvins.csv`만 쓴다. 원본 `state_groundtruth_estimate0`는 쓰지 않는다.
  - 캘리브레이션과 GT 원본은 `~/Workspace/open_vins/config/<데이터셋>`과 `ov_data`에 있다. 읽기 전용.
- **`docs/considerations.md`:** 별도 관리 주체가 쓰는 아이디어·리뷰 문서다. 개발 측은 만들거나 고치지 않는다. 새 버전이 오면(pull) 읽고, 적용할지 판단해 `docs/dev_plan.md`나 `docs/TODO.md`로 옮긴다. 이 문서는 갱신 때 초기화될 수 있으므로 판단 기록은 TODO에 남긴다.
- **`docs/cid_tracking_lost.md`:** CID-SIMS 잔여 `tracking lost` 조사 기록(원인, 시험한 계열과 판정, 휠 브리지 A/B, 섭동·`async=1` 결과, 남은 과제). 이 문제의 상세는 `DONE.md`/`TODO.md`가 아니라 여기에 쌓는다.
- **새 기능은 옵션으로, 기본 off:** 옵션을 끈 상태에서 기존 실행과 출력이 바이트 단위로 같아야 한다(6.4절). 채택이 정해지면 설정 파일(`config/*.cfg`)에 넣고, 코드 기본값은 대개 그대로 둔다.
- **커밋·푸시:**
  - 단계가 끝날 때마다 묻지 않고 커밋하고 푸시한다. 반쯤 된 작업은 푸시하지 않는다.
  - `results/runs/`(원시 실행), `results/baselines/`, `build*/`(바이너리, 스냅샷 포함)는 `.gitignore`로 제외된다.
  - 커밋 작성자 설정은 저장소 소유자(`moonhyun.lee <moonhyun.lee@lge.com>`)를 따르고, 원격 설정(`origin`)은 바꾸지 않는다. SSH 키가 있는 호스트는 `git push git@github.com:wooddoll/light_slam.git main`, 없으면 `git push origin main`(https)으로 민다.
- **문서:** 문서만 보고 이어받을 수 있게 쓴다. 동기·가설, 바뀐 코드와 옵션, 실행 이름·바이너리·설정·재현 명령, 비교 기준과 지표 정의, 결론과 근거, 남은 일(TODO 연결), 실패·버그와 수정을 적는다.

## 4. 환경

| 항목 | 위치 |
|---|---|
| 저장소 | `~/Workspace/light_slam` (컨테이너 안 `/light_slam`) |
| 데이터 | `~/Workspace/vio_data` (`LS_DATA`, 컨테이너 안 `/data`, 읽기 전용). `euroc/`, `openloris/t265/`, `cid_sims/` |
| 캘리브·GT 원본 | `~/Workspace/open_vins/config`, `ov_data` (읽기 전용) |
| 선행 저장소 | `~/Workspace/vio_test` (컨테이너 안 `/vio_test`, 읽기 전용). E8 VIO 기준선 결과 |
| ORB-SLAM3 | `~/Workspace/vio_ws` (GPL, 저장소 밖) |
| 컨테이너 | `docker/run.sh "<명령>"`. 이미지 `vio-ros2:humble`(vio_test `docker/ros2`에서 빌드: Ubuntu 22.04, OpenCV 4.5, Eigen 3.4, Ceres 2.2, numpy/scipy) |

- 빌드와 실행은 모두 컨테이너 안에서 한다. 평가 스크립트(`tools/*.py`)는 numpy만 있으면 호스트에서도 돈다.
- 호스트 사양은 머신마다 다르다(현재 개발 서버 32코어·62 GiB, 공용). 실행 전 `uptime`·`free -h`로 여유를 보고 `-j`를 정한다. 참고: 4코어 WSL2에서 `-j 4`로 EuRoC 11개 약 15~20분, 섭동 100회 약 1.5~2시간. 병렬 실행 중에는 `timing.csv`의 시간이 덜 깨끗하다(비용 판정은 한가한 머신에서 따로 잰다, `results/M2/cost_idle.md`).

## 5. 저장소 지도

### 5.1 라이브러리 `slam/`

| 파일 | 역할 |
|---|---|
| `config.{h,cpp}` | `key = value` 설정. `declare(키, 기본값, 설명)`로 등록, `--config FILE`(`include FILE` 지원, 포함 파일 기준 상대 경로), `--set k=v`. `requires()`/`ignored_when()` 선언적 의존성·그림자 경고와 `validate()` 일괄 검증 및 `hw.*` HW 구성 게이트 지원. 실행마다 전체 값이 `run.txt`에 기록된다 |
| `dataset.{h,cpp}` | ASL 레이아웃 로더(EuRoC, OpenLORIS, CID-SIMS 자동 구분). 왜곡 모델, `T_bc`, IMU, GT, `imu.td`, 섭동(시작 오프셋, 프레임 드롭) |
| `camera.{h,cpp}` | 핀홀. 키포인트를 한 번 왜곡 제거한 뒤 정규화 좌표로 처리. `cam.kernel=own`(M7 프리셋): radtan·KB4 어안 모두 자체 Newton 역왜곡(선택 `cam.kb4_lut`), `opencv`: `cv::undistortPoints` / `cv::fisheye`. `project_distorted()`로 왜곡 영상 좌표 역투영 지원(`klt.pred_distort`) |
| `orb_features.{h,cpp}` | ORB 추출, GFTT + upright BRIEF 추출(`front.detector=gftt`; `front.feat_kernel=own`이면 `kernel/feat_kernel`) |
| `frame.h`, `map.{h,cpp}` | `Frame`, `KeyFrame`(자세 `T_cw`, IMU 상태 `v`, `ba`, `bg`, `has_imu`), `MapPoint`(점당 다중 descriptor), covisibility, `Map::save`/`load`(`LSMAP001`; `load(path, cam, n_levels, meta, err)`는 레코드 수와 octave 범위를 검증), `merge_from`(서브맵 병합) |
| `matcher.{h,cpp}` | descriptor 매칭(BoW 없음): 직전 프레임 투영, 지역 지도 투영, KF 대 프레임, 초기화, 삼각측량 쌍, 점 융합 |
| `geometry.h` | SE3, so3 exp/log, skew |
| `ba_costs.h` | Ceres 비용: `PoseManifold`(T_cw, 오른쪽 섭동), 재투영(`ReprojXYZ`, `ReprojFixedPoint`, `ReprojInvDepth`), `ImuCost`(15차원 사전적분 잔차), `ZeroVelCost`(ZUPT), `PosePriorCost`(약한 프레임 prior `track.vi_prior_*`; M7 자체 커널에서는 `KPosePrior`) |
| `optimizer.{h,cpp}` | `optimize_pose()`(pose-only, Huber, 2패스 outlier 재분류, 선택적 `PosePrior`), Local BA(발산 가드, `ImuBa`로 IMU 인자). `ba.kernel`/`track.pose_kernel`로 Ceres 대신 `kernel/ba_kernel` 사용 |
| `imu.{h,cpp}` | 사전적분(Forster 2017 형태, midpoint), bias 1차 야코비안, 15차원 잔차와 야코비안, `imu_noise_default()`(EuRoC datasheet 백색잡음 × 가속도 15, 자이로 7) |
| `vi_init.{h,cpp}` | 시각-관성 정렬(VINS-Mono 구조): 자이로 bias → 속도·중력·스케일 선형 → |G| 고정 정밀화. 중력 기지(정지 시작, 5c) 경로 |
| `system.{h,cpp}` | 전체 파이프라인(5.3절). 옵션(`SystemParams::declare`)이 여기 모여 있다 |
| `mih.{h,cpp}`, `pnp4dof.{h,cpp}`, `pose_graph.{h,cpp}` | MIH 루프 후보 검색, 4-DoF PnP(재위치·루프 검증), 4-DoF 포즈 그래프(M4, M6) |
| `kernel/` | M7 자체 커널: `ba_kernel`(BA·pose-only, Streaming Schur), `gba_kernel`(Matrix-Free Streaming Schur + Schur-Jacobi PCG Full Global BA), `klt_kernel`(피라미드·KLT), `feat_kernel`(GFTT+BRIEF), `pnp_kernel`, `arena.h`(스레드별 Arena), `opcount.h`, `real.h`, `small.h`, `kernel_common.cpp` |
| `output.{h,cpp}` | 실행 디렉터리 출력(6.2절) |

### 5.2 앱, 도구, 스크립트, 테스트

| 경로 | 역할 |
|---|---|
| `apps/run_seq.cpp` | 시퀀스 1개를 결정적으로 1회 실행(`sys.async=0`이면 단일 스레드). `run_seq --seq DIR --out DIR [--config F] [--set k=v ...] [--start-offset S] [--drop-seed K --drop-prob P] [--gap T,D] [--blackout T,D ...] [--commit H]`. 인자 없이 실행하면 모든 옵션과 설명을 출력한다 |
| `apps/vi_init_eval.cpp` | 기존 실행의 KF 창으로 정렬을 오프라인 평가(`results/M3/vi_init.md`) |
| `scripts/run_set.sh` | 설정 하나를 시퀀스 세트로 실행(6.1절) |
| `scripts/lib.sh` | 시퀀스 목록(`UAV_SEQS` = EuRoC 11 + UZH-FPV 5, `UGV_SEQS` = OpenLORIS 14 + CID 2; 개별 `EUROC_SEQS`, `UZH_SEQS`, `OPENLORIS_SEQS`, `CID_SEQS`), 섭동 정의, 데이터 경로 |
| `scripts/run_seg.sh` | 초기화 구간 단위 테스트(`config/seg_init.txt`, `tools/seg_summary.py`, M2 6.2절) |
| `scripts/m0.sh`, `import_baselines.sh`, `run_orbslam3_mono.sh` | M0 하네스, vio_test 기준선 가져오기, ORB-SLAM3 단안 기준선 |
| `scripts/run_m6_scenarios.sh` | M6 암전(`--blackout`)·kidnapped(`--gap`) 시나리오 |
| `tools/eval.py` | 정확도·안정성·비용 지표(6.3절) |
| `tools/perturb_summary.py` | 섭동 세트 요약표(리셋, 리셋 난 실행, 붕괴, ATE) |
| `tools/summarize.py` | 기준 실행 대비 비교표 |
| `tools/vi_summary.py` | 실행별 VI 정렬 요약 |
| `tools/revisit_recall.py` | 재방문 매칭 재현율(M4 시작 게이트, `diag.map_dump=1` 실행 필요, 컨테이너에서) |
| `tools/vi_check_gt.py`, `tools/vi_check_run.py` | `vi.check_s` 스케일을 GT 국소 스케일과 대조(세트 단위 / 실행 단위) |
| `tools/imu_check.py`, `tools/imu_noise_k.py`, `tools/td_check.py` | IMU 신뢰도(EuRoC GT), 필요 노이즈 팽창 계수(자세 GT만 있는 데이터), 카메라·GT-IMU 시간 오프셋 |
| `tools/cidsims_to_asl.py` | CID-SIMS zip → ASL 변환 |
| `tools/scale_track.py`, `depth_check.py`, `feat_overlap.py`, `desc_match.py`, `seq_stats.py`, `still_sharpness.py` | 진단·오프라인 분석(M1~M2) |
| `tools/loop_check.py` | 루프 GT 오수락 집계(0.3 m / 5°) |
| `tools/win_ate.py` | 20 s 창 SE3+스케일 정렬 ATE (`eval.py ate6`의 구간 길이 편향 보정) |
| `tools/m6_summary.py`, `m7_profile.py`, `zupt_check.py`, `check_m0.py`, `orb_final_to_tum.py` | M6 시나리오 요약, M7 단계별 시간·연산 프로파일, ZUPT 진단, M0 자체 점검, ORB-SLAM3 결과 변환 |
| `tests/test_m0`, `test_m1`, `test_m3` ~ `test_m7` | 단위 테스트 7개(`ctest`). `test_m3`는 사전적분, 정렬, `ImuCost`·`PosePriorCost` 야코비안(수치 미분 대조), EuRoC 실데이터 일관성(`LS_DATA` 필요). `test_m5`는 지도 저장·로드와 손상 파일 거부, `test_m7`은 자체 커널 |
| `config/` | 공식 테스트 기준선 `uav_imu_mono.cfg` · `ugv_wheel_imu_mono.cfg` 및 센서 파생 `uav_imu_{stereo,mono_tof}.cfg` · `ugv_wheel_imu_{stereo,tof,lidar}.cfg`. 과거 마일스톤 기준선·상속 체인용 `m2_gftt.cfg`~`m7_{euroc,robot,robot_wheel}.cfg`, `seg_init.txt` |
| `results/M<n>/` | 커밋되는 평가 표·CSV. `results/runs/`의 원시 실행은 커밋하지 않는다 |

### 5.3 `System` 처리 흐름 (`slam/system*.cpp`)

`System` 구현은 기능별 파일로 나뉘어 있다(멤버·헤더는 `slam/system.h` 하나). 기능을 빌드에서 빼거나 고칠 때 해당 파일만 보면 된다.

| 파일 | 내용 |
|---|---|
| `system.cpp` | 생성자, `track()` 프레임 진입점, `reset`, `finish`, 밝기 정규화, 자이로 헬퍼 |
| `system_params.cpp` | 옵션 선언(`SystemParams::declare`)과 파싱(`from`)·검증 |
| `system_init.cpp` | 단안 지도 초기화(`initialize_sfm`, `initialize`) |
| `system_track.cpp` | 매 프레임 경로: `predict`, `klt_track`, `track_local_map`, KF 판단, 동적 마스크 |
| `system_svo.cpp` | `track.svo_align` 블러 폴백 |
| `system_mapping.cpp` | KF 경로: `local_mapping`, 점 생성·승격·융합·컬링, KF 컬링 |
| `system_reloc.cpp` | `reloc.*`·`submap.*` 재위치, 서브맵 병합 |
| `system_vi.cpp` | VI 초기화·IMU BA·건강 게이트(`vi_step`, `vi_apply`), 프레임 IMU 예측 |
| `system_loop.cpp` | 루프 검출·pose graph |
| `system_async.cpp` | `sys.async` 백그라운드 KF 스레드 |
| `system_output.cpp` | 지도·KF 덤프, `state.csv` |

- **`track(t, img, imu)`** (프레임마다):
  1. IMU를 `imu_buf_`(추적용, 몇 초)와 `vi_imu_`(정렬·BA용, 첫 KF부터 또는 `vi.imu_keep_s`)에 쌓는다.
  2. `vi_frame_predict()`(5b, `track.vi_pred`): 직전 프레임 IMU 상태에서 현재 포즈를 예측한다.
  3. KLT 브리지(`klt_track`): 직전 프레임 트랙을 따라가 pose-only 최적화. 초기 포즈는 `predict()`(등속 모델, `track.gyro_pred`면 자이로 회전, 5b면 IMU 예측).
  4. KF가 필요한 프레임은 GFTT/ORB 추출 후 `track_local_map` 등으로 지도 점을 다시 찾는다. 실패하면 `track_reference`, `relocalize`.
  5. 점프 검사(`jump_ratio`), 자이로 일관성(`gyro_err_deg`).
  6. KF 판단(`need_keyframe`) → `create_keyframe` → `local_mapping`(점 생성·융합·컬링, Local BA, IMU BA) → `vi_step()`.
  7. 손실이 이어지면 `reset()`. `vi_reset_`(건강 게이트)이 서면 프레임 끝에서 리셋.
- **`vi_step()`** (KF마다): 정렬 전이면 `vi.init_s` 이상, KF 10개 이상에서 `vi_init_align`을 시도하고 성공하면 `vi_apply`(지도를 중력 정렬·미터 단위로 변환, "frame change at" 이벤트). 정렬 뒤에는 `vi.check_s`마다 최근 KF로 다시 정렬해 기록(check)하고, 건강 게이트(`vi.gate`)와 지연 재정렬(`vi.realign`)을 판단한다.
- **좌표 규약:** 지도 자세는 `T_cw`(세계→카메라). 몸체 자세 `T_wb = T_cw⁻¹ · T_bc⁻¹`. 정렬 뒤 세계는 z-up, 중력 G = (0, 0, −9.81). `PoseManifold`는 R ← R·Exp(dθ), t ← t + dt.

## 6. 실행과 평가

### 6.1 실행

```bash
docker/run.sh "cmake -S . -B build -G Ninja && cmake --build build && ctest --test-dir build"
```

```bash
docker/run.sh "scripts/run_set.sh NAME --seqs uav -j 4 -- --config /light_slam/config/uav_imu_mono.cfg --set KEY=VALUE"
docker/run.sh "scripts/run_set.sh NAME --seqs ugv -j 4 -- --config /light_slam/config/ugv_wheel_imu_mono.cfg --set KEY=VALUE"
```

- `--seqs`: **`uav`**(EuRoC 11 + UZH-FPV 5 = 16개), **`ugv`**(OpenLORIS 14 + CID 2 = 16개), 또는 개별 `euroc`(11개), `uzh`(5개), `openloris`(14개), `cid`(2개), `"SEQ SEQ ..."`.
- `--perturb`: 섭동 세트. 결과는 `results/runs/NAME.p/o<오프셋>_s<시드>/<seq>/`. NAME에 `.p`를 붙이지 않는다.
- `LS_BIN=/light_slam/build_snap/run_seq_gNN`: 고정 바이너리로 실행(6.5절). 지정하지 않으면 `build/apps/run_seq`.
- `LS_PERTURB_SEEDS="1 2 3 4"`: 판정용 섭동 100회(기본은 시드 1, 2로 50회).
- 같은 NAME으로 다시 돌리면 덮어쓴다(건너뛰기 없음).

### 6.2 실행 디렉터리 내용

| 파일 | 내용 |
|---|---|
| `run.txt` | 커밋(`-dirty`면 작업 트리), 실제 명령줄(바이너리 포함), 시퀀스 정보, 섭동, 전체 설정 값(기본값과 다르면 `# (default …)`) |
| `traj.txt` | 프레임마다 몸체 자세(TUM: t x y z qx qy qz qw) |
| `kf_traj.txt`, `map_odom.txt` | KF 자세, map→odom |
| `events.log` | 초기화, 리셋("reset at"), 좌표계 변경("frame change at": vi init / vi realign), VI 정렬·check, 재정렬 등 |
| `timing.csv` | 프레임별 시간·카운터(`total_ms`, `track_path`, `n_inliers`, `klt`, `vi_ms` 등) |
| `stdout.txt` | 표준 출력·오류. 실행이 바로 끝났으면 여기부터 본다 |
| `state.csv` | 프레임별 상태 플래그·포즈 공분산(`out.state=1`, M6~M7 프리셋) |
| `map_dump.csv`, `points.csv` | 선택 진단 출력(`diag.*`) |

### 6.3 평가 (`tools/eval.py`)

```bash
python3 tools/eval.py --root results/runs --names '(asj_sync|NAME)' --csv out.csv
```

- 실행 이름은 `--root` 아래 상대 경로, 시퀀스는 마지막 디렉터리다. `--names`는 정규식 **fullmatch**다(`asj_.*`처럼 쓴다).
- **리셋과 좌표계 변경에서 궤적을 자르고** 구간마다 따로 정렬한다. 5 s 미만 구간은 버린다. 좌표계 변경은 리셋으로 세지 않는다.
- 지표 (자세한 정의는 `tools/eval.py` 머리말):
  - `n_reset`, `coverage`(평가된 구간이 GT 시간에서 차지하는 비율)
  - **판정 우선순위: RPE가 먼저, ATE는 그다음.** 약간의 전역 스케일 오차는 주행에 문제가 되지 않으므로 ATE에서 봐준다
  - `rpe<D>_t50/t90`: GT 경로 D m 상대 자세의 이동 오차 % (vio_test `eval_rpe.py`와 같은 정의). `rpe<D>_r`: 회전 °
  - `ate6`/`ate4`: SE3 / 4-DoF 정렬 후 ATE RMSE (m). 정렬할 때 스케일을 `1 ± scale_tol` 안에서 함께 맞춘다(`--scale_tol`, 기본 0.03). 그 밖의 스케일 오차는 그대로 남는다
  - `ate6_se3`: 스케일 없는 SE3 정렬 ATE. 2026-12-14 이전 보고서의 `ate6`가 이 값이다(`--scale_tol 0`이면 `ate6`도 같아진다). `scale`: 가장 긴 구간의 Sim3 스케일(추정→GT, 제한 없음)
  - `rev_t/r`: 재방문 오차
  - `--sim3`: 구간마다 Sim3 스케일을 먼저 맞춘다(스케일 무관 지표, M1 단안용). `sdrift50/90`: 10 m 창 스케일 드리프트 %
  - `frame_ms50/90/max`, `kf_ms50/90`, `n_kf`
- **붕괴(collapse):** `--sim3` 평가에서 `sdrift90 > 30%`. 침묵 발산이며 대원칙 1 위반이다.

### 6.4 판정 세트와 절차 (2026-12-20 기준: UAV / UGV 분리)

| 세트 | 명령 | 구성 |
|---|---|---|
| **UAV 클린 16** | `run_set.sh NAME --seqs uav -j N -- --config /light_slam/config/uav_imu_mono.cfg ...` | EuRoC 11 + UZH-FPV 5 (`uav_imu_mono.cfg` 기준) |
| **UAV 섭동 100** | `LS_PERTURB_SEEDS='1 2 3 4' run_set.sh NAME --perturb --seqs "V1_02_medium V1_03_difficult V2_03_difficult MH_03_medium MH_05_difficult" -j N -- --config /light_slam/config/uav_imu_mono.cfg ...` | EuRoC 대표 5종 × 5 오프셋 × 4 시드 |
| **UGV 클린 16** | `run_set.sh NAME --seqs ugv -j N -- --config /light_slam/config/ugv_wheel_imu_mono.cfg ...` | OpenLORIS 14 + CID-SIMS 2 (`ugv_wheel_imu_mono.cfg` 기준) |

*(과거 마일스톤 M7 기준선: `asj_sync` / `m7_euroc.cfg` / `m7_robot_wheel.cfg`)*

여러 세트를 한 번에 돌릴 때는 `run_set.sh`를 세트별로 잇달아 돌리지 않고, 모든 실행을 한 큐에 긴 시퀀스부터 넣어 `xargs -P N`으로 돌린다(예: M7 §8.13 `asj_*`). 긴 실행은 `docker/run.sh`가 `-i`로 표준입력을 연결하므로 `setsid nohup ... > LOG 2>&1 < /dev/null &`로 백그라운드 실행한다.

섭동 요약:

```bash
python3 tools/eval.py --root results/runs/NAME.p --sim3 --csv NAME.p.csv
```

```bash
python3 tools/eval.py --root results/runs/NAME.p --csv NAME.p.m.csv
```

```bash
python3 tools/perturb_summary.py --label NAME NAME.p.csv --metric NAME.p.m.csv
```

**새 옵션의 실험 절차:**

1. 옵션을 기본 off로 추가한다(`SystemParams` 필드, `declare`, `load`). 다른 옵션이 필요하면 `load`에서 검사하되, 필요한 값을 읽은 뒤에 검사한다(5b에서 순서를 틀려 모든 실행이 시작 직후 종료된 적이 있다).
2. 빌드, 단위 테스트(새 비용 함수는 수치 미분 대조 테스트를 `tests/test_m3.cpp`에 추가).
3. **바이트 동일성:** 옵션 off로 V1_01을 돌려 기준 실행과 `cmp`한다.

```bash
docker/run.sh "cd /light_slam && build/apps/run_seq --seq /data/euroc/V1_01_easy --out /tmp/id --config config/m7_euroc.cfg >/dev/null 2>&1; cmp /tmp/id/traj.txt results/runs/asj_sync/V1_01_easy/traj.txt && echo identical"
```

4. 바이너리를 스냅샷으로 고정한다: `cp build/apps/run_seq build_snap/run_seq_gNN`(다음 번호).
5. 대표 시퀀스 몇 개로 시범 → 판정 세트 3종.
6. 결과를 `reports/M<n>.md`와 `results/M<n>/`에 쓰고 TODO를 갱신한 뒤 커밋·푸시한다.

### 6.5 바이너리 스냅샷 (`build_snap/`, 커밋 안 됨)

판정 실행은 실행 중 코드가 바뀌어도 같은 바이너리를 쓰도록 `build_snap/run_seq_gNN`으로 돌린다. 각 실행의 `run.txt`에 바이너리와 커밋이 남는다. 스냅샷은 커밋되지 않으므로, 다른 머신에서 재현하려면 `run.txt`의 커밋을 체크아웃해 빌드한다. `-dirty`는 그 커밋 위의 작업 트리라는 뜻이고, 해당 코드는 바로 다음 커밋에 들어 있다(`reports/M3.md` 재현 절에 실행별로 정리).

## 7. 다음 확장 과제 (상세는 `docs/TODO.md` 상단 "미구현 · 후속 과제")

- **Sparse Stereo:** 완료(`stereo.enable=1` opt-in, M7 §8.26–8.27). 아래 ① 깊이 인터페이스(`Features::depth`/`kpr`)는 ToF/RGB-D가 재사용한다.
- **착탈식 다중 센서 결합 (ToF / LiDAR ICP):** 기존 단안 파이프라인의 80% 이상을 유지하면서 2개 공통 인터페이스(① KF 깊이 보강 `(depth, depth_sigma)` — Sparse Stereo / ToF 공용 1프레임 미터 초기화·근거리 삼각측량·BA 잔차, ② 외부 상대 포즈 Factor `(kf_i, kf_j, ΔT, Λ_6x6)` — 2D/3D LiDAR ICP Hessian 정보 행렬 기반 퇴화 자동 보완 및 4-DoF PG 결합)로 확장.
- **제품 하드웨어 확정 후 튜닝:** 실기 IMU·동기·프레임률 확정 후 `tools/imu_noise_k.py`로 `track.vi_prior_r`/`p` 결정, 실기 20 Hz 페이싱 환경에서 `sys.async` 재튜닝.
- **추가 데이터셋:** KAIST `urban32` → EuRoC ASL 변환(Bayer BGGR, IMU, 휠).

## 8. 세션 인계 (2026-12, M7 §8.25 이후)

2절 표는 2026-12-14 기준이다. 그 뒤 진행 상황은 아래와 `reports/M7.md` §8.25–8.28에 있다.

- **최신 스냅샷:** `build_snap/run_seq_g102` = `143b902` + `kf.decouple`(기본값 동작은 `g101`과 바이트 동일). §8.28 판정은 이 바이너리다. 그 뒤 외부 커밋(`loop.gba`, `klt.revive`, `hw.*`, `stereo.klt_gate`, `lidar2d.*`, 아래 2026-12-17 추가 구현)과 rebase로 합쳐졌으므로, 다음 판정 전에 현재 코드로 새 스냅샷(`g103`)을 만들고 기본값 기준선을 다시 돌린다. 판정 스크립트·CSV는 `build_base_src/judge_g99.sh`~`judge_dc.sh`, `g99_cmp.py`, `st_cmp.py`, `h2~h4_cmp.py`, `dc_cmp.py`(커밋 안 됨, 정리된 CSV는 `results/M7/`).
- **기준선 run 이름 (`results/runs`):** EuRoC mono `rl2_g92`(클린, `g101` 기본 = `gp_g101`) / `rl2_g92.p`(섭동), 로봇·OpenLORIS `cal0_g82` = `ol_b_g101`(`m7_robot_wheel.cfg`), stereo `st_g101` / `st_b_g102`(클린) / `st_g99.p`(섭동), UZH `uzh_mo_c` / `uzh_st2_c`(`m7_uzh.cfg`).
- **Sparse stereo (M7 §8.26–8.27):** `stereo.enable=1` opt-in. 좌우 매칭은 자체 KLT + `klt.photo`(`V2_03` 좌우 밝기 차 대응). mono 대비 EuRoC `ate6` gm ×0.36·리셋 9→2, OpenLORIS ×0.43·리셋 7→0, 섭동 리셋 172→57(남은 리셋은 전부 `V2_03`).
- **IMU 체인 끊김 버그 (M7 §8.27, 미해결):** KF 간격 > `vi.ba_max_dt`(1 s)면 `vi_propagate`가 체인을 끊고 리셋 전까지 VI BA가 꺼진다. 고치는 `vi.gap_propagate=1`은 mono 섭동 MH `ate6` ×1.32로 악화(MH 편향 판정이라 보류, 아래 `judge_h2`), `track.vi_pred_stale`은 중립. 둘 다 기본 `0`이라 현재 동작은 버그가 있는 그대로다.
- **`judge_h2` 결과 (M7 §8.27 끝):** 간격 너머 적분 방식은 원인이 아니다(가설 1 기각). `vi.ba=0`은 클린 MH만 좋고 V는 리셋 9→18로 나빠진다. 체인 끊김은 섭동 MH에서만 생기므로 `gap_propagate` 기각은 MH 편향 판정이었다. `vi.gap_propagate`는 "보류"로 바꿨다.
- **`judge_h3` 결과 (M7 §8.27 끝):** 클린에서는 체인이 끊기지 않는다(`gp_g101` 바이트 동일). EuRoC·로봇 cfg의 `vi.ba_acc_k`는 5(M3)인데, 30으로 완화하면 클린 EuRoC `ate6` ×0.655·`rpe1` ×0.927(MH ×0.44, V ×0.91)로 크게 좋아진다. 섭동 MH는 여전히 버그 동작이 가장 좋다(체인 수정 시 `rpe1` ×1.14~1.21). 우선순위는 `acc_k` 재조정이고, `gap_propagate`는 여기에 묶어 판정한다.
- **`judge_h4` 결과 = 판정 (M7 §8.27 끝):** `acc_k` 15/30 완화는 섭동 리셋 172→196/224, OpenLORIS 리셋 7→12/11로 **기각**(`acc_k` 5 유지). `gap_propagate`는 `acc_k` 30에서만 이득(`MH_05` 최악 2.27→0.89 m)이고 `acc_k` 5에서는 섭동 MH만 나빠져 기본 `0` 유지. 체인 끊김은 알려진 결함으로 남긴다. 후속 후보(간격 뒤 첫 IMU 인자 공분산 확대, 간격 뒤 속도 재설정)는 stereo 과제보다 뒤.
- **보류 브랜치:** `wip/merge-rigid-loop-correct` — §8.25 이후 `merge_rigid`·`loop.correct` 작업(stash에서 옮김). stereo로 스케일이 고정된 뒤 다시 볼 것.
- **남은 stereo 과제:** `V2_03` 섭동 리셋, `MH_05` coverage 0.93→0.77, KF 비용(`stereo_ms` ~65 ms), `stereo.new_max`·`stereo.ba` 전체 A/B.
- **2026-12-17 추가 구현 (모두 기본 `0` opt-in, `ctest` 7/7·바이트 동일성 검증 완료):**
  - **자체 `float32` Full Global BA (`loop.gba=1`, `loop.gba_kernel=f32`):** `slam/kernel/gba_kernel.{h,cpp}` (Matrix-Free Streaming Schur + 6×6 Schur-Jacobi PCG, 외부 라이브러리 0, 카메라 블록 ~90 KB @ 200 KFs). `test_m7` #13 `f64` vs Ceres `0.077 mm` / `f32` vs `f64` `1.16 µm`. 지연 2 s(`loop.gba_sim_ms=2000`) 4-DoF $k_0$ 정렬 무점프 commit + `gba_epoch_` 무효화(`vi_apply` 경합 차단). 대표 3종(`V1_01`, `V1_02`, `V2_01`): Ceres 대비 **4.1–6.2× 고속화**(`kfcull.cell_m=0.5` 조합 시 0.4–1.1 s), `kf_traj ate6` `V1_01` −47% / `V1_02` −39% / `V2_01` −26%, 붕괴 0.
  - **KLT 탈락 랜드마크 부활 (`klt.revive=1`):** `last-KF` 피라미드·시드 풀을 보관해 탈락 점 중 예측 투영이 화면 안인 점만 `last-KF → cur` KLT로 부활. 부활률 24–80%, 5종 시퀀스 KF −5~−14%, `V1_03` p50 `115.7→31.3 ms`(3.7×↑), `office1-4` cov `0.83→0.99`·`ate6` −41%(단 `cid_office_3` mono 스케일 표류 트레이드오프).
  - **`Config` 선언적 의존성·`hw.*` HW 구성 키 (`8753d55`):** `hw.camera`/`hw.imu`/`hw.wheel`/`hw.depth`/`hw.lidar` + `requires()`/`ignored_when()`/`validate()`로 센서 불일치 즉시 차단 및 그림자 옵션 경고.
  - **스테레오 KLT 깊이 게이트 (`stereo.klt_gate=1`):** 예측 대비 의심 점(`> 4 px`)만 cam1 깊이 검증(소수 불일치 제거, 다수 불일치 시 3D–3D Kabsch RANSAC). `V2_03` 리셋 `2→1`·cov `0.95→0.99`(RANSAC 121회), 정적 EuRoC는 기존 2-pass Huber가 충분해 기본 `0` opt-in 유지.
  - **2D LiDAR 10 Hz 이종결합 1~3차 (`hw.lidar=2d`, `lidar2d.enable=1`):** `slam/lidar2d.{h,cpp}`, `tools/extract_openloris_lidar.py`, `ba_kernel` 이방성 Hessian $\Lambda_{xy}$ `RelPoseCost`, 지연 스케일 재정렬(`lidar2d realign`), 4-DoF PG 2D 서브맵 루프 클로저(`lidar2d.loop=1`). OpenLORIS 14종 전체(`m7_robot.cfg` 대비): **붕괴 `1→0`**(`cafe1-2` `sdrift90` `34.4→17.1%`), `home1-3` `kf_ate6` `0.338→0.114 m`(−66%)·`scale` `1.397→1.063`, `home1-1`(15)·`home1-2`(11) 반대 방향 루프 검출, `kf_ate6` gm `0.983`, `frame_ms` p50 `7.8→9.6 ms`. 기본 `0` opt-in 유지.
- **UZH-FPV (참고용, `docs/datasets.md` 4b):** `tools/uzhfpv_to_asl.py`로 실내 정면 5개를 `vio_data/uzhfpv/uzh_indoor_forward_*`에 변환했다(로더 종류 `uzhfpv`, `--seqs uzh`). 제공 cam1 캘리브레이션이 0.3~0.4° 틀려 `tools/uzhfpv_fit_stereo.py`로 재보정한 `calib.yaml`을 모두에게 준다(원본 `calib_kalibr.yaml`). 실행은 전용 `config/m7_uzh.cfg`. 판정 세트에는 넣지 않는다.
- **`kf.decouple` (M7 §8.28, `실험적`, 기본 0):** UZH `forward_7`이 KF 과다(비행 구간 프레임 46%)로 프레임당 1~2 s가 되는 문제에서 출발. KLT가 요구한 ORB 프레임은 BRIEF 재탐색·포즈·재시드만 하고 KF는 `need_keyframe_dc()`(inlier < 0.75×기준 / < 80 / `kf.max_frames`)로 정한다. 총 시간 −27~−82%지만 stereo 리셋 2→7·`ate6` ×1.62, 섭동 리셋 172→221, UZH stereo `forward_6` 2.4 m로 채택 못 함.

- **2026-12-19 IMU 체인 끊김 버그 점검·수정 (`9186b66`):** `m7_clean.p`에서 `dt > vi.ba_max_dt` 이후 `ba_imu==0` 영구 단절(61/100 run, 24.0% KF, `MH_03` 85.3%·`MH_05` 64.2%) 확인. `vi chain break at ...` 이벤트 로그, `vi.gap_propagate=2`(시각 `Δp/Δt` 속도 재초기화), `vi.ba_acc_dt_k`(`acc_n *= 1 + k*dt`) 추가(기본 `0`, 바이트 동일). `gp2+dt5`는 클린 EuRoC 11 `ate6` −17.5%·섭동 25 `rpe1`/`rpe5` 개선이나, 저조도 `MH_04`/`MH_05` 클린 RPE 악화(`3.5~4.0%→6.4%`)·`V2_03` 섭동 리셋 `25→27`로 기본 `0` 유지.
- **2026-12-19 시각화 옵저버(`VizObserver`) 및 DSP 단일 코어 모의(`set_dsp_sim_core`):** `slam/viz_observer.h` 및 `System` 콜백 연동 추가.
- **2026-12-19 `kf.decouple` 조건 보강 (`kf.dc_max_s`, `kf.dc_min_cells`) → `m7_euroc.cfg` 채택:** 코드 기본값 `0`, `m7_euroc.cfg`(및 `m7_uzh.cfg`)에 `kf.decouple=1, kf.dc_max_s=0.3, kf.dc_min_cells=20` 적용. 클린 EuRoC 11 총 KF −31.5%(`7,994→5,473`)·`ate6` −16.6%(`0.0868→0.0724 m`)·리셋 `10→10`, 섭동 25회 총 KF −28.5%(`20,842→14,899`)·리셋 `40→38`(run `18→16`)·붕괴 0·`rpe1`/`rpe5` 개선, `UZH indoor_forward_6` 리셋 `1→0`·총 시간 2.0× 단축(`141.9→71.6 s`).
- **2026-12-19 `vi.init_ba_prior`·`vi.realign_keep_g` 재판정 (둘 다 기본 `0` 유지):** `vi.init_ba_prior`는 `MH_02` `ate6` 3~4.7× 악화(`01dd6ed`). `vi.realign_keep_g`는 거부 시 점검 이력 초기화 버그(`if (applied)`)를 수정했으나 섭동 25회에서 `MH_05` `ate6 0.219→0.332 m` 악화로 기각.
- **2026-12-20 IMU 체인 끊김 2차 정교화 (`vi.gap_propagate=3`, `vi.ba_acc_gap_k`):** `m7_euroc.cfg`(`kf.dc_max_s=0.3`) 기준 클린 11 단절 0건, 섭동 25회 16/25 run(23건) 확인 후, 갭 뒤 첫 정상 구간 `(kf, kf_next)` 포즈·사전적분 역산 초기 속도(`gp3`)와 갭 직후 국소 공분산 완화(`ba_acc_gap_k`) 구현·검증(`ctest` 7/7, 기본값 바이트 동일). `gp3`는 클린 11 바이트 동일(저조도 회귀 0)·섭동 25 리셋 `38→36`·최악 `max_ate6 0.656→0.420 m`(−36%)·`V1_02 −13.7%`이나 MH `rpe1` 상승(`3.88→4.37%`, `acc_k=5` 과신)으로 기본 `0` opt-in 유지(`gp3+gap_k=5`는 `MH_05` 최악 `1.038 m` 상승으로 기본 `0`).
- **2026-12-20 거리 대역별 점 역할 분리 (`map.close_ratio`, `map.close_m`, `ba.grid_depth_bal`):** `ba.grid_depth_bal=1`은 `ba.max_pts_grid=800` EuRoC 4종에서 리셋 `9→8`·`V1_03` `ate6 −9.7%`/`rev_t90 −27.6%`·`V2_03` `ate6 −14.1%`/`rev_t90 −33.9%` 전면 개선(`max_pts_grid` 권장 동반 opt-in). `map.close_ratio=0.5, map.close_m=0.8`은 로봇 4종 리셋 `43→36`(−16.3%)·`frame_ms` p50 −27~−41% 개선(EuRoC는 악화 → 로봇 전용 opt-in, 기본 `0`).
- **2026-12-20 UAV / UGV 공식 프리셋 및 테스트셋 분리:** `config/mav_imu_*.cfg` → `config/uav_imu_{mono,stereo,mono_tof}.cfg` 개명 + `config/ugv_wheel_imu_{mono,stereo,tof,lidar}.cfg` 신설(`include` 구조, 전체 7종 검증 통과). `scripts/lib.sh`·`scripts/run_set.sh`에 `--seqs uav`(EuRoC 11 + UZH-FPV 5 = 16종)와 `--seqs ugv`(OpenLORIS 14 + CID-SIMS 2 = 16종) 추가. 향후 기본 테스트는 **UAV(`uav_imu_mono.cfg` + `--seqs uav`)**와 **UGV(`ugv_wheel_imu_mono.cfg` + `--seqs ugv`)**로 분리 수행.
- **2026-12-21 야간 UAV/UGV 파라미터 스윕 및 결합 검증 반영 (`sweep_20261220`, 71종 × 16종 = 1,136 runs):**
  - **UAV (`uav_imu_mono.cfg` 반영):** `uav_combo1`(`kf.decouple=0`, `map.close_ratio=0.3`, `kfcull.cell_m=0.3`, `ba.model_stop=1e-4`)이 16종 전체에서 **붕괴 `1→0`, 리셋 `8→5`(−37.5%), `ate6 0.1490→0.1214 m`(−18.5%), `kf_ate6 0.0676→0.0612 m`, `rpe1 4.16→3.89%`, `rev90 0.112→0.077 m`(−31.3%), 루프 `0/158→0/290`(+84%, FA 0), `ms p50 18.1→15.2 ms`(−16%)** 전면 개선으로 채택.
  - **UGV (`ugv_wheel_imu_mono.cfg` 반영):** `vi.ba_acc_k=3`(#1)이 16종 전체에서 **붕괴 `1→0`, 리셋 `53→43`(−19%), `ate6 0.0681→0.0635 m`, `rpe1 8.10→7.53%`, `FA 24→14`**로 채택(`tri.bearing_only=1`과 결합 시 `cafe1-2` `sdrift90 34.1%` 소폭 초과로 단독 #1만 기본 반영).
- **2026-12-21 UZH-FPV 데이터셋 재변환·재보정 및 신규 기능 5종 구현 (모두 기본 `0` opt-in, `ctest` 7/7 · 기본값 바이트 동일 검증 완료):**
  - **UZH-FPV 데이터셋 정비:** `~/Workspace/vio_data/uzhfpv/indoor_forward_{5,6,7,9,10}`을 `tools/uzhfpv_to_asl.py` + `tools/uzhfpv_fit_stereo.py`로 재변환·재보정(`dataset: uzhfpv`, `gt_imu.csv`, `imu_td: [-0.016684572]`, 시퀀스별 `T_imu_cam1` yaw −0.26~−0.40° 보정, `calib_kalibr.yaml` 백업; `td_check` `indoor_forward_6` `gt -17.1 ms, corr 0.989`).
  - **다중 Descriptor 로그 거리 다양성 + `LOST` 쿼리 피라미드 확대 (`34e1e3b`):** `map.desc_dist_ratio`(기본 `0`, `Map::add_descriptor`/`MapPoint::distance` 각도+로그 거리 비), `reloc.query_levels`(기본 `0`, `LOST`/Kidnap 쿼리 프레임 전용 `level_step=1` 6~8레벨). 파일럿(`sys.async=0`): Kidnap(`--gap 30,15`) `V1_01` inlier `105→136`·`V2_01` 리셋 `2→1`, 3D UAV `V2_03` `ate6 −35.6%`/`rev90 −70.3%`·`indoor_forward_6` `ate6 −32.5%`, FA `0/313`.
  - **경량 기하 바닥 필터 + `kfcull.cell_m` 앵커·공시 이웃 보호 (`d8f89db`):** `floor.filter=1`(`(T_base_imu * T_imu_cam0).z` 자동 $h_c$ 기반 반사 차단 + `MapPoint::is_floor` MIH·다중 descriptor 격리) + `kfcull.cell_protect=1`(`KeyFrame::loop_anchor`·활성 공시 이웃 보호). UGV 4종 파일럿 결합(`ugv_both`): 리셋 `1→0`, FA `10→3`(max err `0.806→0.366 m`), `cafe1-2` `ate6 −14.6%`·`home1-3 −9.0%`·`office1-4 −10.0%`·`frame_ms −20~29%`.
  - **계보 한정 `vi_apply` 검증·기각 (`adbc75d`):** `vi.realign_lineage=1`(기본 `0` 기각). 단일 맵 내 이종 스케일 이음매가 GBA/루프에서 왜곡(`cid_apartment1_3` `ate6 0.154→0.582 m`). *(2026-12-25 업데이트: UAV는 `submap.merge_sim3=1`·`vi.reset_carry=1`·`bg_sigma=0.005`와 결합해 `uav_imu_mono.cfg` 채택, 아래 참조; UGV 미검증.)*
  - **슬립·회전 동적 분산 + 창 내 multi-hop `wheel.rel` (`dec2828`):** `wheel.rel_adapt=1`(`max_dw`/`mean_dw` 슬립 하드 게이트 + 시각-휠 극단 불일치 차단 + `wheel.rel_rot_k` 회전 분산 확대) + `wheel.rel_span`(슬립 없는 연속 구간 multi-hop 팩터). UGV 4종 파일럿(`w_span4`): `vi realign` `8→3`(−63%), `cid_office_3` 리셋 `1→0`·`rpe10 −33%`·FA `10/143→0/147`.
  - **5-DoF(Sim3-gravity) 서브맵 병합 (`7c9623c`):** `submap.merge_sim3=1`(`Map::transform_sim3`, 3D–3D 접합 깊이비 중앙값으로 단일 스케일 통합). `cid_apartment1_3`: 4회 병합 `scale 0.78~0.87` 포착, `vi.realign_lineage` 이음매 왜곡 해소(`ugv_sim3`: 리셋 `36→34`, cov `0.72→0.77`, `rpe5 4.59→4.08%`, `ate6 0.176 m`).
  - **야간 통합 스윕 배치 (`scripts/sweep_20261221.sh`, 30종 × 16종 = 480 runs 완료, 원자료 `results/M7/sweep_20261221_report.md`):**
    - **UAV (`uav_imu_mono.cfg` 채택 — `combo_b` #1, score `0.770`):** `map.desc_dist_ratio=1.8`, `reloc.query_levels=8`, `kfcull.cell_protect=1`, `submap.merge_sim3=1` 채택. 16종 전체 **붕괴 0, 리셋 `6→5`(−16.7%), `ate6 0.1295→0.1026 m`(−20.8%), `kf_ate6 0.0677→0.0550 m`(−18.8%), `rpe1 3.92→3.57%`, `rpe5 3.09→2.57%`, `rev90 0.081→0.069 m`, FA `0/264`, `ms p50 19.7→14.3 ms`(−27.4%)** 전면 개선 (`kf.decouple=0` 유지 확인).
    - **UGV (`ugv_wheel_imu_mono.cfg` 채택 — `rl2_sim3m` #1, score `0.853`):** `reloc.lost=2`, `submap.merge_sim3=1` 채택. 16종 전체 **붕괴 0, 리셋 `43→40`(−7.0%), `cov 0.872→0.876`, `ate6 0.0635 m` 유지, `kf_ate6 0.0399→0.0380 m`, `rpe5 5.24→5.11%`, `rev90 0.269→0.110 m`(−59.1%), FA `14/327→10/261`(−28.6%)**. (`floor.filter=1`은 FA `14→5`, `wheel.rel_span=3/4`는 FA `14→0` 효과가 뚜렷하나 16종 전체 리셋 증가·`cafe1-2` 붕괴 1건으로 opt-in 유지.)

#### 2026-12-22 UAV local BA IMU 인자 간격 채택 검증 — 보류

- **범위:** `uav_fdt_resume_20261221` 단일 LPT 큐로 **332/332 완료**(클린 16종 × 2 + 섭동 100회 × 3, 24병렬). 실행은 `760e240-dirty` 바이너리와 리베이스 전 UAV 프리셋(`sweep_20261220`의 `uav_combo1`, `sys.async=0`)을 고정했다. 이후 `f97eb51`이 채택한 `combo_b`에서는 이 조합을 검증하지 않았다.
- **실험 변수:** `cap = vi.ba_factor_max_dt`는 local BA의 IMU 인자 시간 상한만 바꾼다(`0`은 `vi.ba_max_dt` 상속, `-1`은 IMU 버퍼 범위까지 허용). `k = vi.ba_acc_dt_k`는 `acc_n *= 1 + k*dt`로 긴 인자의 가속도계 잡음을 늘린다. `vi_propagate`의 시간 상한은 그대로다. 이 배치에서 사용한 `vi.ba_factor_max_dt` 구현은 미커밋 실험 코드였다.

| 클린 RPE1 위치 오차 중앙값 | 기준 `cap=0, k=0` | `3.0, 0` | `-1, 0` | `-1, 0.5` | `-1, 1.0` |
|---|---:|---:|---:|---:|---:|
| `MH_03_medium` | 3.85% | 5.43% | 6.00% | 4.14% | 3.95% |
| `MH_05_difficult` | 3.13% | 5.73% | 6.06% | 5.22% | 5.13% |

클린 `k=0` 열은 이전 `*_s20` 결과다. 새 `k=0.5/1.0` 후보는 `MH_03` 회귀를 줄였으나 `MH_05`는 기준보다 약 2%p 높다. `k=1.0`의 `MH_04_difficult` ATE6는 2.97 m였다.

섭동은 `MH_03`, `MH_05`, `V1_02`, `V1_03`, `V2_03` × 시작 오프셋 0–4초 × 시드 1–4, 프레임 드롭률 5%. 붕괴는 Sim3 평가의 `sdrift90 > 30%`로 판정했다.

| 섭동 100회 | 리셋 총수 (발생 run) | 붕괴 run (`sdrift90`) | 루프 오수락 / 평가 루프 |
|---|---:|---|---:|
| `cap=0, k=0` | 71 (36) | 1: `V2_03/o0_s3` (58.95%) | 3 / 2990 |
| `cap=-1, k=0` | 69 (35) | 1: `V1_02/o2_s1` (31.32%) | 5 / 3512 |
| `cap=-1, k=0.5` | 70 (34) | 1: `V1_02/o0_s3` (32.45%) | 4 / 3547 |

**판정:** `-1`은 총 리셋을 늘리지 않았지만 `V1_02`에서 새 붕괴를 만들었고 `MH_05` 클린 RPE1 회귀를 해소하지 못했다. UAV 프리셋에 반영하지 않았다. `-1, 1.0`의 섭동 100회와 `3.0, 0.5/1.0` 조합은 미검증이다. 다시 검토한다면 현행 `combo_b` 기준으로 `cap=3.0, k=0.5/1.0`의 클린 `MH_03/04/05`부터 확인한 뒤, 통과 후보만 클린 16종과 동일 섭동 100회로 검증한다.

로컬 산출물(`results/runs/uav_fdt_resume_20261221/`, Git 제외): `jobs.tsv`, `input.sha256`, `clean_mh_compare.csv`, `perturb_summary.md`, metric/Sim3/loop CSV.

#### 2026-12-22 UAV `combo_b` 후속 — 재시작 성공, 채택 보류

- `combo_b`에서 간격 스윕 464회와 GP3 대조 232회를 완료했다. V1_02 `o2_s3`의 GP0 단절은 **1.05초 KF gap 이후 IMU 상태가 재시드되지 않은 것**이며 센서 입력의 25초 공백이 아니다. 첫 단절에서 재지역화까지 24.55초(`cap=3 s, k=1`). GP3에서 local BA IMU 인자만 끈 뒤 약 24초에 발생한 짧은 시각 추적 손실은 별개다.
- 정상 간격 두 개로 GP0를 재시작하면 V1_02는 gap +0.30초에 복구하고 20–25초 1 m RPE p90 `25.35→13.85%`로 개선된다. 그러나 MH_03 `o0_s3` 전체 RPE p90 `4.27→8.37%`, +30–60초 거리 편향 `+1.55→+6.54%`; `o3_s2`도 회귀. 프리셋 변경 없음. 진단 및 실험 코드는 로컬 작업 트리에 남아 있으며 이 문서 커밋에 포함하지 않는다.
- 다음 분석: `MH_03/o0_s3`에서 같은 local BA 입력을 복제하고 IMU 인자 유무만 바꿔 풀어 KF 변위·거리 변화를 비교한다. 대체 해는 반영하지 않는다. [대조 실험·원자료·다음 판정 기준](../reports/uav_imu_gap_20261222.md)

#### 2026-12-25 IMU Reset 복구(P1–P5) 검증 및 `P2.1` soft `bg` 이월 채택 (`bed1fde`)

- **채택 (`config/uav_imu_mono.cfg`, `uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 자동 상속):** `vi.reset_carry=1`, `vi.reset_carry_bg_sigma=0.005`, `vi.realign_lineage=1` (`vi.gap_propagate=3`, `vi.ba_bnd_wa_k=20`, `vi.ba_gap_rec_s=15` 유지). `timer15` 제거 시 `V203_o0_s1` `reset 3→4`·`rev90 0.135→0.457 m`로 악화하므로 유지.
- **검증 결과 ([`docs/reset_imu.md` §18](reset_imu.md)):**
  - UAV 클린 16종(`results/runs/rec_combo_20261225/clean16/`): 16/16 `carry=0, merge=0`, 기준선과 소수점 4자리 일치(`rst=6`, `cov=0.950`, `rpe1 gm=3.49%`, `ate6 gm=0.1037 m`, `ate6_se3 gm=0.1675 m`, `rev90 gm=0.101 m`).
  - UAV 섭동 50회(`results/runs/rec_combo_20261225/perturb50/`, seed 1,2): 비발동 42/50 무변화(`V203_o1_s1`·`o2_s1` 바이트 동일). 발동 8/50(전부 `V2_03`): `ate6 0.1520→0.1066 m`(−29.8%, 7W/1T/0L), `ate6_se3 0.1823→0.1464 m`(−19.7%, 7W/1T/0L), `rev_t90 0.3254→0.1685 m`(−48.2%, 7W/1T/0L), `rpe1_t50 4.70→4.13%`(5W/1T/2L), `rpe5_t50 2.93→2.34%`(5W/1T/2L), `reset 24→24`. 전체 50회 붕괴 `0→0`, reset `38(17)→38(17)`.
  - `V2_03/o0_s1` 수렴 속도: `strict GT K=3` 미달성(`>25 s`) → `P2.1` 하드 고정 **`23.40 s`**, +15 s `dba_eff 0.751→0.235`, `dv_GT 0.267→0.048`, `dbg 0.0110→0.0027`, `scale 1.058→1.015`. `bg_sigma=0.005`로 `o1_s2` 회귀(`0.187→0.262→0.160 m`) 해소.
- **기각·보류 및 계측:** P1(`KBiasPrior`/`KBiasRW`), P2.2(`bg+ba+g`·3 s 이전 KF·`reset_carry_rec=1`), P4(`kfcull.local_keep_dt=1.0`) 기각 및 실험 플래그 제거. P3(`Σ_ba` 경계 가중치) 보류(`LS_BA_IMU_SHADOW`의 `sig_ba_x/y/z/norm` 덤프만 유지). `P5` 트리거 태그(`gap`, `post_gap`, `reloc_lost`, `reloc_prev`)와 `tools/gap_gt_check.py` `strict+scale K=3`(`|log(s)| < 0.03`) 추가.
- **미검증:** 섭동 seed 3·4(추가 50회), UGV(`ugv_wheel_imu_mono.cfg`), `uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg`.

**다음 세션 이어서 할 일 (우선순위 순):**
1. **`kf.decouple` KF 조건 보강:** `slam/system_track.cpp` `need_keyframe_dc()`에 (a) 새 영역 커버리지(추적 맵포인트의 8×6 격자 점유율이 낮거나 빈 셀이 늘면 KF), (b) 시간 상한(예: 마지막 KF 뒤 0.3 s), (c) stereo일 때 더 엄격한 조건을 옵션으로 추가. 끌 때 바이트 동일은 `build_base_src/pilot_dc.sh`(스냅샷 이름만 바꿈)로 확인.
2. **시험 순서:** UZH `forward_6/7/9` mono·stereo(`build_base_src/pilot_dc2.sh` 꼴) → 통과하면 `build_base_src/judge_dc.sh`(스냅샷 `g103`으로 복사, 157 jobs, `P=28`) → `python3 build_base_src/dc_cmp.py`(호스트 python, 기준 run 이름은 스크립트 안에 있음). 섭동 평가는 `--names '(dc_g103|rl2_g92)\.p/.*'`(`fullmatch`라 `.*` 필요).
3. **채택 조건:** 클린 EuRoC mono/stereo·OpenLORIS·섭동 100의 리셋이 기준보다 늘지 않고 `ate6` 비 ≤ 1.05, UZH 총 시간 절반 이하. 채택되면 `m7_uzh.cfg`부터 켜고, 전 프리셋은 별도 판정.
4. 그다음: KLT+BRIEF 관측 결합 A/B(같은 맵포인트는 KLT 위치 우선), 지역 KF 수 상한(`update_local_map`은 직접 관측 KF를 전부 넣음 — `fuse_neighbors` 프로파일 뒤).
5. 이전 백로그: 남은 stereo 과제(위), IMU 체인 끊김 후속, `wip/merge-rigid-loop-correct`.

- **실행 주의:** 모든 실행은 저장소 루트에서 `docker/run.sh "..."`(호스트 실행은 OpenCV 라이브러리 없어 실패). 긴 작업은 `setsid nohup ... &`, 컨테이너 `/tmp`는 호스트 `/tmp`가 아니다. 새 데이터셋은 `docs/options.md` 2절을 보고 전용 cfg부터 만든다.
