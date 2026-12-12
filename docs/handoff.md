# 인수인계 안내

이 문서만 읽고 light_slam 개발을 이어받을 수 있도록, 목적·현재 상태·규칙·환경·코드 구조·실험 절차·남은 일을 한곳에 모았다. 세부 수치와 판단 근거는 각 절에 적은 문서에 있다. 2026-12-09 기준이다.

## 1. 무엇을 만드는가

- **목표:** 같은 공간을 오래 반복 주행하는 실내 로봇(목표 제품: 로봇청소기, 나중에 임베디드 벡터 DSP)용 경량 하이브리드 단안 Visual-Inertial SLAM.
- **설계 문서:** [`docs/dev_plan.md`](dev_plan.md). 마일스톤 M0~M7, 아키텍처(KLT 전용·ORB 전용·공용 특징점, 점당 다중 descriptor, 매 프레임 경로와 KF 경로 분리, MIH 루프 클로저), 평가 원칙(1.3절)이 있다.
- **할 일 목록:** [`docs/TODO.md`](TODO.md). 마일스톤별 체크리스트이고, 완료 항목에는 날짜·결과·근거 문서가 붙어 있다.
- **마일스톤 보고서:** [`reports/M0.md`](../reports/M0.md) ~ [`reports/M4.md`](../reports/M4.md). 각 보고서는 목표, 구현, 정량 표, 실패 원인, 채택/기각 판정, 재현 명령 순서다(`dev_plan.md` 4절 규약).
- **데이터셋 안내:** [`docs/datasets.md`](datasets.md). 데이터셋별 특징, 변환·보정한 것, 주의사항, 판정 방법.

## 2. 현재 상태 (2026-12-11)

| 마일스톤 | 상태 | 요약 |
|---|---|---|
| M0 하네스 | 완료 | 결정적 실행기, 평가기(`tools/eval.py`), 기준선(vio_test E8, ORB-SLAM3). `reports/M0.md` |
| M1 순수 시각 ORB-SLAM | 완화 조건으로 종료 | Ceres covisibility local BA, 스케일 수축 대책. `reports/M1.md` |
| M2 KLT 브리지 | 종료 (사용자 승인 2026-12-08) | GFTT + upright BRIEF(KF) + KLT(사이 프레임). 최종 구성 `config/m2_gftt.cfg`. `reports/M2.md` |
| M3 IMU 통합 | **진행 중 (경계 조정 2026-12-10)** | 정렬·건강 게이트·IMU BA·재정렬·정지 시작 + 약한 프레임 prior와 0.5 s IMU coast-through 결합(`m5g`: 붕괴 0, 섭동 리셋 263 → 189, 로봇 ATE 0.169 → 0.144 m) **채택 → `config/m3p_*.cfg`**. `reports/M3.md` 10~17절 |
| M4 MIH 루프 클로저 | **완료 (2026-12-11)** | `slam/mih.{h,cpp}`, `slam/pnp4dof.{h,cpp}`, `slam/pose_graph.{h,cpp}`, `reloc.prev=1`, `loop.enable=1` + 하드웨어 `popcnt`·연령 게이트 MIH(`loop_ms` idle p50 `1.66–6.72 ms`) + twist-yaw 짐벌락 수정(`m4l3`/`m4l3.p`: 섭동 100 붕괴 0·리셋 147, EuRoC GT 오수락 **0/3,016**, `kf_traj` ATE6 gmean 0.0753 m / `rev_t90` gmean 0.0731 m, `odom` RPE 악화 0%) **채택 → `config/m4_*.cfg`**. `reports/M4.md` 2~5절 |
| M5 장기 주행·다중 세션 | **완료 (2026-12-11)** | 이어 붙인 시퀀스(`MH_01_05`, `V1_01_03`, `V2_01_03` 붕괴 0), 지도 직렬화(`LSMAP001`, `map.save`/`load`)·재세션 재위치(GT 오수락 0/41), ZUPT 재설계(**채택 → `config/m5_robot.cfg`**), 휠 오도메트리 약결합(`m5_w_soft` 로봇 16 전체 루프 오수락 **0/275**, `sim3 ate6` −6.0%, `cid_office_3` `0.237→0.163 m`, **채택 → `config/m5_robot_wheel.cfg`**). `reports/M5.md` |
| M6 추적 실패 복구 | **완료 (2026-12-12)** | `--blackout` 하네스, 상태 플래그·6-DoF 포즈 공분산(`out.state=1`, `state.csv`)·coast 출력(`track.coast_output=1`), Health Gate 보강(`health.*`, 누적 스케일 드리프트 차단), 원시 IMU `up_c` 2-pt 4-DoF PnP 재위치(`reloc.pnp4=1`), Atlas 서브맵 분할·병합(`submap.max_count=4`, `Map::merge_from`, `PoseGraph` `seq_break`). 암전 0.5 s/3.0 s·kidnapped 8 s/15 s M6 24회 붕괴 **0**, 클린 27개 루프 GT 오수락 **0/473**(**채택 → `config/m6_*.cfg`**). `reports/M6.md` |
| M7 자체 커널·DSP | **완료 (2026-12-12)** | 핫패스 Ceres·OpenCV 호출 **0** 달성(`slam/kernel/`: `ba_kernel`, `klt_kernel`, `feat_kernel`, `pnp_kernel`, `slam/camera.cpp`). `ba.kernel=f32`, `track.pose_kernel=f32`, `ba.model_stop=2e-4`, `klt.kernel=own`(`mean_norm`, `win=15`), `front.feat_kernel=own`(GFTT+BRIEF), `cam.kernel=own`(RADTAN/KB4), `reloc.pnp_kernel=own`(Lambda Twist P3P) + `coast` 가드. 풀스택 27개: EuRoC 11 붕괴 0 · `sim3 ate6 −12.0%`, 로봇 16 `office1-3` 포함 16/16 완주 · `sim3 ate6 −16.6%`, `pyr 8×`/`orb 1.8–1.9×`/`ba 2.2–2.6×` 단축, 전체 연산 **`1,319 MOPS` (1.32 GOPS)** (**채택 → `config/m7_*.cfg`**). `reports/M7.md` |

- **지금 하던 일:** M3 5단계(추적에 IMU 넣기) + 리셋 원인 분해 기반 보강.
  - 5a(`track.vi_bg`): 중립, 설정에 넣지 않음(`reports/M3.md` 11절).
  - 5b(`track.vi_pred` IMU 포즈 예측 + `track.vi_prior_*` pose-only prior): 처음 형태는 **기각**(prior가 건강 게이트의 독립성을 없애 섭동 붕괴, 12절). 재설계(약한 프레임에서만 prior, 예측은 prior에만: `track.vi_pred=2 track.vi_prior_r=0.5 track.vi_prior_p=0.02 track.vi_prior_weak=50`)는 붕괴 0, 섭동 리셋 −8%, 로봇 ATE −12%(15절). coast와 결합해 **채택**(17절).
  - 5c(`vi.realign_keep_g` 재정렬 시 중력 유지): 보류(13절). `vi.realign_grav` 2°: 기각, MH_02 재정렬 항목 종결(14절).
  - 어안(KB4) KLT 재왜곡(`klt.pred_distort`, 기본 `0`, `slam/camera.{h,cpp}`, `slam/system.{h,cpp}`, `tests/test_m0.cpp`): OpenLORIS 14 + CID 2 A/B에서 KLT 추적 중립(ATE4 0.177→0.201, 리셋 44→44) → 기본 off 옵션으로 유지(16절).
  - 5d(`track.vi_coast_s` 0.5 s IMU coast-through + `track.vi_motion_map` IMU 포즈 폴백, 기본 `0`, `slam/system.{h,cpp}`): 리셋 원인 분해(~50% `quick_fail_pre_vi` 연쇄, ~45% `State::Lost` 미복구) 기반으로 M6에서 앞당겨 구현 완료. A/B 결과 **붕괴 0**, EuRoC clean 11 리셋 12 → **9 (−25%)**, V1_03+V2_03 섭동 ×20 리셋 110 → **88 (−20%)**, 로봇 16 리셋 44 → 44(16.3절).
  - 5b 재설계 + 5d 결합 판정(`m5g`, 17절, 2026-12-10): 붕괴 0, 섭동 리셋 263 → 189(−28%), 깨끗한 EuRoC 리셋 12 → 7(ATE 0.127 → 0.125 m), 로봇 ATE 0.169 → 0.144 m(리셋 44 → 44). coast 단독(`m5h`)은 섭동 218, 로봇 무변화. **채택: `config/m3p_euroc.cfg`, `config/m3p_robot.cfg`**(= `m3_*.cfg` + 6개 키). 이후 판정 기준선은 `m5g`/`m5g.p`.
  - M4 시작 게이트 **통과** (2026-12-10, `reports/M4.md` 2절): 이전 지도 재위치 2 s 창 성공률 EuRoC 86%, 로봇 79%. EPnP 거울 해 → C++ PnP에 깊이 부호 검사 필수.
  - M4 1단계 직전 지도 재위치 **채택** (2026-12-10, `reports/M4.md` 3절): `slam/mih.{h,cpp}` + `reloc.prev=1` (`m4r1`: 섭동 100 붕괴 0, 리셋 189 → 149(V2_03 121 → 81), 로봇 16 리셋 44 → 41 / ATE 0.144 → 0.142 m). `config/m4_euroc.cfg`, `config/m4_robot.cfg` 추가. 이후 판정 기준선은 `m4r1`/`m4r1.p`.
  - M4 2단계 증분 MIH 루프 클로저 + 2-pt 4-DoF PnP + 경쟁 가설 + 4-DoF Pose Graph **채택** (2026-12-11, `reports/M4.md` 4절): `slam/pnp4dof.{h,cpp}`, `slam/pose_graph.{h,cpp}`, `tools/loop_check.py`, `loop.enable=1` (`m4l2`: 붕괴 0/27, gross 오수락 0/457, EuRoC `kf_traj` ATE6 gmean 0.082→0.076 m / `rev_t90` 0.114→0.091 m, `odom` 26/27 바이트 동일).
  - M4 마감 및 **완료** (2026-12-11, `reports/M4.md` 5절): 하드웨어 `popcnt` + 연령 게이트 MIH + 대표 descriptor 1개 색인(`loop.mih_rep_desc=1`, `vote_ham=40`, `query_kps=350`, `stop=32`)으로 단독 idle `loop_ms` p50 `1.66–6.72 ms`(7–10× 단축), world-+z twist yaw + 지오데식 `yaw_mo`로 EuRoC 짐벌락 오수락 6건 해소(**EuRoC 0/3,016 오수락**), `loop.fuse=1` A/B **기각**(기본 off), `m4l3.p` 섭동 100회 **붕괴 0 / 리셋 147** 확인. `config/m4_euroc.cfg`, `config/m4_robot.cfg` 반영. 이후 판정 기준선은 `m4l3`/`m4l3.p`.
  - **다음:** M5 진입(이어 붙인 시퀀스 `MH_01→05`·`V1_01→03`·`V2_01→03`, 경량 지도 직렬화 및 재세션 MIH 재위치, `cid_office_3` 고정 KF 스케일 구속 해소, 관성 정렬 bias MAP 및 ZUPT 재설계, OpenLORIS 장기 반복 주행 및 메모리·KF당 시간 O(1) 검증). M3 후속은 prior σ·문턱 하드웨어별 결정, V2_03 섭동 sdrift 분리, 게이트 보강.
- **제품 기본 설정:** `config/m5_robot.cfg`(지상 로봇, 2026-12-11부터; `m4_robot.cfg` + 재설계 ZUPT `vi.zupt=1`, `vi.zupt_acc_std=0.05`, `vi.zupt_gyr_max=0.03`, `vi.zupt_sigma=0.1`, `vi.zupt_huber=3.0`). 개발·회귀용은 `config/m4_euroc.cfg`(드론). `m3_*.cfg`·`m3p_*.cfg`·`m4_robot.cfg`는 이전 기준선 재현용으로 남긴다. 두 설정은 알고리즘 키가 같고 플랫폼 키(정지 시작, ZUPT)만 다르다. 플랫폼마다 움직임이 달라 파라미터를 공유하지 않는다는 것이 사용자 방침이다.

## 3. 규칙 (사용자 합의, 바꾸지 않는다)

- **대원칙 (우선순위 순):** 실패 금지(침묵 붕괴 0, 리셋 최소) > 비용 효율 > 작은 메모리.
- **라이브러리:** M0~M5는 OpenCV, Ceres, Eigen만 쓴다. 자체 커널은 M7에서 치환한다(`dev_plan.md` 1.1~1.2).
- **라이선스:** ORB-SLAM3(GPL) 소스는 저장소 밖(`~/Workspace/vio_ws/third_party/ORB_SLAM3`)에 두고 읽기만 한다. 블랙박스 실행만 한다(`scripts/run_orbslam3_mono.sh`).
- **vio_test(선행 저장소, `~/Workspace/vio_test`):** 소스는 필요할 때 복사하고 출처 파일과 커밋을 주석·보고서에 적는다. 문서와 결과는 참고만 한다(구속력 없음).
- **GT:**
  - EuRoC는 OpenVINS가 다시 추정한 `gt_openvins.csv`만 쓴다. 원본 `state_groundtruth_estimate0`는 쓰지 않는다.
  - 캘리브레이션과 GT 원본은 `~/Workspace/open_vins/config/<데이터셋>`과 `ov_data`에 있다. 읽기 전용.
- **`docs/considerations.md`:** 별도 관리 주체가 쓰는 아이디어·리뷰 문서다. 개발 측은 만들거나 고치지 않는다. 새 버전이 오면(pull) 읽고, 적용할지 판단해 `docs/dev_plan.md`나 `docs/TODO.md`로 옮긴다. 이 문서는 갱신 때 초기화될 수 있으므로 판단 기록은 TODO에 남긴다.
- **새 기능은 옵션으로, 기본 off:** 옵션을 끈 상태에서 기존 실행과 출력이 바이트 단위로 같아야 한다(6.4절). 채택이 정해지면 설정 파일(`config/*.cfg`)에 넣고, 코드 기본값은 대개 그대로 둔다.
- **커밋·푸시:**
  - 단계가 끝날 때마다 묻지 않고 커밋하고 푸시한다. 반쯤 된 작업은 푸시하지 않는다.
  - `results/runs/`(원시 실행), `build*/`(바이너리, 스냅샷 포함)는 `.gitignore`로 제외된다. `results/tmp_sharp/`도 커밋하지 않는다.
  - 커밋 작성자 설정은 저장소 소유자(`moonhyun.lee <moonhyun.lee@lge.com>`)를 따르고, 원격 설정(`origin`)은 바꾸지 않고 SSH 주소로 민다: `git push git@github.com:wooddoll/light_slam.git main`.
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
- 호스트는 WSL2이고 코어 수가 적다. 판정 세트는 `-j 4` 정도로 돌리며, EuRoC 11개 약 15~20분, 섭동 100회 약 1.5~2시간 걸린다. 병렬 실행 중에는 `timing.csv`의 시간이 덜 깨끗하다(비용 판정은 한가한 머신에서 따로 잰다, `results/M2/cost_idle.md`).

## 5. 저장소 지도

### 5.1 라이브러리 `slam/`

| 파일 | 역할 |
|---|---|
| `config.{h,cpp}` | `key = value` 설정. `declare(키, 기본값, 설명)`로 등록, `--config FILE`(`include FILE` 지원, 포함 파일 기준 상대 경로), `--set k=v`. 실행마다 전체 값이 `run.txt`에 기록된다 |
| `dataset.{h,cpp}` | ASL 레이아웃 로더(EuRoC, OpenLORIS, CID-SIMS 자동 구분). 왜곡 모델, `T_bc`, IMU, GT, `imu.td`, 섭동(시작 오프셋, 프레임 드롭) |
| `camera.{h,cpp}` | 핀홀. 키포인트를 한 번 왜곡 제거한 뒤 정규화 좌표로 처리(radtan: `cv::undistortPoints`, KB4 어안(OpenLORIS): `cv::fisheye`). `project_distorted()`로 왜곡 영상 좌표 역투영 지원(`klt.pred_distort`) |
| `orb_features.{h,cpp}` | ORB 추출, GFTT + upright BRIEF 추출(`front.detector=gftt`) |
| `frame.h`, `map.{h,cpp}` | `Frame`, `KeyFrame`(자세 `T_cw`, IMU 상태 `v`, `ba`, `bg`, `has_imu`), `MapPoint`(점당 다중 descriptor), covisibility |
| `matcher.{h,cpp}` | descriptor 매칭(BoW 없음): 직전 프레임 투영, 지역 지도 투영, KF 대 프레임, 초기화, 삼각측량 쌍, 점 융합 |
| `geometry.h` | SE3, so3 exp/log, skew |
| `ba_costs.h` | Ceres 비용: `PoseManifold`(T_cw, 오른쪽 섭동), 재투영(`ReprojXYZ`, `ReprojFixedPoint`, `ReprojInvDepth`), `ImuCost`(15차원 사전적분 잔차), `ZeroVelCost`(ZUPT), `PosePriorCost`(5b, 기각된 옵션에서만 쓰임) |
| `optimizer.{h,cpp}` | `optimize_pose()`(pose-only, Huber, 2패스 outlier 재분류, 선택적 `PosePrior`), Local BA(발산 가드, `ImuBa`로 IMU 인자) |
| `imu.{h,cpp}` | 사전적분(Forster 2017 형태, midpoint), bias 1차 야코비안, 15차원 잔차와 야코비안, `imu_noise_default()`(EuRoC datasheet 백색잡음 × 가속도 15, 자이로 7) |
| `vi_init.{h,cpp}` | 시각-관성 정렬(VINS-Mono 구조): 자이로 bias → 속도·중력·스케일 선형 → |G| 고정 정밀화. 중력 기지(정지 시작, 5c) 경로 |
| `system.{h,cpp}` | 전체 파이프라인(5.3절). 옵션(`SystemParams::declare`)이 여기 모여 있다 |
| `output.{h,cpp}` | 실행 디렉터리 출력(6.2절) |

### 5.2 앱, 도구, 스크립트, 테스트

| 경로 | 역할 |
|---|---|
| `apps/run_seq.cpp` | 시퀀스 1개를 결정적으로 1회 실행(단일 스레드). `run_seq --seq DIR --out DIR [--config F] [--set k=v ...] [--start-offset S] [--drop-seed K --drop-prob P] [--commit H]`. 인자 없이 실행하면 모든 옵션과 설명을 출력한다 |
| `apps/vi_init_eval.cpp` | 기존 실행의 KF 창으로 정렬을 오프라인 평가(`results/M3/vi_init.md`) |
| `scripts/run_set.sh` | 설정 하나를 시퀀스 세트로 실행(6.1절) |
| `scripts/lib.sh` | 시퀀스 목록(`EUROC_SEQS`, `OPENLORIS_SEQS`, `CID_SEQS`), 섭동 정의, 데이터 경로 |
| `scripts/run_seg.sh` | 초기화 구간 단위 테스트(`config/seg_init.txt`, `tools/seg_summary.py`, M2 6.2절) |
| `scripts/m0.sh`, `import_baselines.sh`, `run_orbslam3_mono.sh` | M0 하네스, vio_test 기준선 가져오기, ORB-SLAM3 단안 기준선 |
| `tools/eval.py` | 정확도·안정성·비용 지표(6.3절) |
| `tools/perturb_summary.py` | 섭동 세트 요약표(리셋, 리셋 난 실행, 붕괴, ATE) |
| `tools/summarize.py` | 기준 실행 대비 비교표 |
| `tools/vi_summary.py` | 실행별 VI 정렬 요약 |
| `tools/revisit_recall.py` | 재방문 매칭 재현율(M4 시작 게이트, `diag.map_dump=1` 실행 필요, 컨테이너에서) |
| `tools/vi_check_gt.py`, `tools/vi_check_run.py` | `vi.check_s` 스케일을 GT 국소 스케일과 대조(세트 단위 / 실행 단위) |
| `tools/imu_check.py`, `tools/imu_noise_k.py`, `tools/td_check.py` | IMU 신뢰도(EuRoC GT), 필요 노이즈 팽창 계수(자세 GT만 있는 데이터), 카메라·GT-IMU 시간 오프셋 |
| `tools/cidsims_to_asl.py` | CID-SIMS zip → ASL 변환 |
| `tools/scale_track.py`, `depth_check.py`, `feat_overlap.py`, `desc_match.py`, `seq_stats.py`, `still_sharpness.py` | 진단·오프라인 분석(M1~M2) |
| `tests/test_m0`, `test_m1`, `test_m3` | 단위 테스트(`ctest`). `test_m3`는 사전적분, 정렬, `ImuCost`·`PosePriorCost` 야코비안(수치 미분 대조), EuRoC 실데이터 일관성(`LS_DATA` 필요) |
| `config/` | `m2_gftt.cfg`(M2 최종), `m3_euroc.cfg`, `m3_robot.cfg`, `m3p_euroc.cfg`, `m3p_robot.cfg`(현재 기본, M3 17절), `seg_init.txt` |
| `results/M<n>/` | 커밋되는 평가 표·CSV. `results/runs/`의 원시 실행은 커밋하지 않는다 |

### 5.3 `System` 처리 흐름 (`slam/system.cpp`)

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
docker/run.sh "scripts/run_set.sh NAME --seqs euroc -j 4 -- --config /light_slam/config/m3_euroc.cfg --set KEY=VALUE"
```

- `--seqs`: `euroc`(11개), `openloris`(14개), `cid`(2개), 또는 `"SEQ SEQ ..."`.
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

### 6.3 평가 (`tools/eval.py`)

```bash
python3 tools/eval.py --root results/runs --names '^(m3e|NAME)$' --csv out.csv
```

- 실행 이름은 `--root` 아래 상대 경로, 시퀀스는 마지막 디렉터리다.
- **리셋과 좌표계 변경에서 궤적을 자르고** 구간마다 따로 정렬한다. 5 s 미만 구간은 버린다. 좌표계 변경은 리셋으로 세지 않는다.
- 지표 (자세한 정의는 `tools/eval.py` 머리말):
  - `n_reset`, `coverage`(평가된 구간이 GT 시간에서 차지하는 비율)
  - `ate6`/`ate4`: SE3 / 4-DoF 정렬 후 ATE RMSE (m). IMU가 있으면 스케일을 맞추지 않은 미터 단위 값이다
  - `rpe<D>_t50/t90`: GT 경로 D m 상대 자세의 이동 오차 % (vio_test `eval_rpe.py`와 같은 정의). `rpe<D>_r`: 회전 °
  - `rev_t/r`: 재방문 오차
  - `--sim3`: 구간마다 Sim3 스케일을 먼저 맞춘다(스케일 무관 지표, M1 단안용). `sdrift50/90`: 10 m 창 스케일 드리프트 %
  - `frame_ms50/90/max`, `kf_ms50/90`, `n_kf`
- **붕괴(collapse):** `--sim3` 평가에서 `sdrift90 > 30%`. 침묵 발산이며 대원칙 1 위반이다.

### 6.4 판정 세트와 절차

| 세트 | 명령 | 기준 실행 |
|---|---|---|
| 깨끗한 EuRoC 11 | `run_set.sh NAME --seqs euroc -j 4 -- --config .../m4_euroc.cfg ...` | `m4l3` (이전 `m4r1`, `m5g`) |
| 로봇 16 | `--seqs openloris`와 `--seqs cid`를 `m4_robot.cfg`로 | `m4l3` (이전 `m4r1`, `m5g`) |
| 섭동 100 | `LS_PERTURB_SEEDS='1 2 3 4' run_set.sh NAME --perturb --seqs "V1_02_medium V1_03_difficult V2_03_difficult MH_03_medium MH_05_difficult" -j 4 -- --config .../m4_euroc.cfg ...` | `m4l3.p` (리셋 147, 리셋 난 실행 70, 붕괴 0; 이전 `m4r1.p` 149/70/0, `m5g.p` 189/70/0) |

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
docker/run.sh "cd /light_slam && build/apps/run_seq --seq /data/euroc/V1_01_easy --out /tmp/id --config config/m3_euroc.cfg >/dev/null 2>&1; cmp /tmp/id/traj.txt results/runs/m3e/V1_01_easy/traj.txt && echo identical"
```

4. 바이너리를 스냅샷으로 고정한다: `cp build/apps/run_seq build_snap/run_seq_gNN`(다음 번호).
5. 대표 시퀀스 몇 개로 시범 → 판정 세트 3종.
6. 결과를 `reports/M<n>.md`와 `results/M<n>/`에 쓰고 TODO를 갱신한 뒤 커밋·푸시한다.

### 6.5 바이너리 스냅샷 (`build_snap/`, 커밋 안 됨)

판정 실행은 실행 중 코드가 바뀌어도 같은 바이너리를 쓰도록 `build_snap/run_seq_gNN`으로 돌린다. 각 실행의 `run.txt`에 바이너리와 커밋이 남는다. 스냅샷은 커밋되지 않으므로, 다른 머신에서 재현하려면 `run.txt`의 커밋을 체크아웃해 빌드한다. `-dirty`는 그 커밋 위의 작업 트리라는 뜻이고, 해당 코드는 바로 다음 커밋에 들어 있다(`reports/M3.md` 재현 절에 실행별로 정리).

## 7. 지금 가장 중요한 미해결 문제 (자세한 것은 TODO.md M3)

- **M3 완료 조건 미달 (`reports/M3.md` 10절):** 섭동 리셋 263회(리셋 난 실행 73/100) 대 E8 VIO 2/110. 깨끗한 EuRoC RPE 기하평균 1 m +10.5%, 5 m +40%. 원인은 매 프레임 추적이 순수 시각이라는 것이다. 5b·5c가 그 대책이다.
- **CID apartment1_3 리셋 37회 내외:** 바닥 가까운 카메라, 잦은 제자리 회전. 5b(IMU prior)가 대상.
- **CID office_3 스케일 축소:** check 스케일이 GT 국소 스케일을 잘 따르므로 실제 시각 지도 스케일이 줄어든다. 고정 KF가 스케일을 붙잡는 가설(TODO).
- **ZUPT 재설계 (M5):** 지상 로봇 저속 주행(약 0.03 m/s)이 정지로 오판된다. 지금은 두 설정 모두 off.
- **VI 정렬 전 odom 출력 여부:** 사용자 결정 사항(M5까지).
