# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션 및 DSP 실기 이식·저수준 SIMD/언롤/FreeRTOS 연동)은 SLAM 코어 범위 밖의 시스템·실기 구현 항목으로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [ ] **`[개선 여지]` UGV / CID-SIMS 잔여 `tracking lost` 및 `vi realign` 드리프트 완화 (`winhi21` 채택 후 26건 리셋; 완료 진단·A/B·채택 이력은 [`docs/DONE.md`](DONE.md) 참조):**
  - *2026-12-28 기각 완료([`docs/DONE.md`](DONE.md) 참조): `klt.retry_min`, `track.coast_wheel`, `vi.realign_damp_rep`(및 `damp=0.75` 조합)은 `rst`↔`rpe1` 상충 또는 효과 없음으로 기본 off 유지. 아래 항목은 이 옵션들을 제외하고 진행.*
  - *2026-12-28 추가 진단·A/B 완료([`docs/DONE.md`](DONE.md) 참조): 병목은 코스트 예측 포즈나 구간 길이가 아니라 블러·지속 회전 구간의 트랙 붕괴(`n_klt 129→21`, `flow_med 11→18 px`, 약 12프레임)와 이후 디스크립터 매칭 실패. `vi_coast_s` 연장, `klt.{fallback,keep_fallback,seed_local,blur_dps,kf_ratio,min}`, `gftt.n=1200`, `track.{min_inliers=20,svo_align,th_motion=25}`는 `rst` 감소와 정확도 비악화를 동시에 만족하지 못해 기각. 남은 방향: ① 트랙 붕괴 전(`n_klt` 감소 시작 시점) 선제 키프레임·재시드, ② 블러 구간 직접법(`svo_align`) 정합 개선, ③ 리셋 후 서브맵 병합. 현행 UGV 23종 기준선 `rst 32`(OpenLORIS 0 + CID-SIMS 32).*
  - **저여기 `local BA` 스케일 수축 완화:** `cid_office_3` 등에서 `ba_scale=l1/l0 > 1.0`(~75%)로 상향 `vi realign`이 반복 누적되는 근본 원인 개선(저여기 구간 `local BA` 스케일 구속 또는 방향/빈도 적응형 `vi.realign` 감쇠).
  - **`winhi21 + vi.realign_damp=0.75` 중간 파레토 확인 (선택):** `winhi21`(`rst 26`, `m.rpe1 5.65%`, `async cid_office_3 FA 43/457`)과 `winhi21_d05`(`rst 23`, `m.rpe1 6.31%`, `async FA 21/589`, `apt1_1 async rst 2`) 사이의 중간점(`damp=0.75`)에서 `m.rpe1` 손실 없이 리셋·`async FA`를 함께 개선할 수 있는지 점검.
  - **`sys.async=1` 핸드오버 비결정성 · 연쇄 `vi realign` 안정성 점검:** `home1-3`(`flow_p90` 최대 `7.63 px`, `klt.own_win_hi` 미발동)에서도 `vi init` 핸드오버 1프레임 차이로 `sc 1.021 ↔ 1.810` 분기 확인 → `vi init`/`vi realign` async 핸드오버 경계 및 `cid_office_3` 연쇄 realign 안정성 재검증(필요 시 `vi.realign_damp` 기본화 재판단).
  - **근접 벽 대변위·블러(`20–37 px/frame`, `lapVar 14–36`) 잔여 리셋 26건 대응:** `cid_apartment1_3`(15)·`cid_apartment2_1`(7)·`cid_floor13_1`(4) 잔여 `tracking lost` 구간 대상 `klt.own_win_hi` 확장/단계화 또는 IMU·휠 기반 블러 브릿지 검토.
  - **`winhi21` 상속 자식 프리셋(`ugv_wheel_imu_{stereo,tof,lidar}.cfg`) 회귀 확인:** `config/ugv_wheel_imu_mono.cfg` 변경 후 OpenLORIS 14종(`flow_p90 < 12 px` 무변화 확인) 및 CID-SIMS 등 고-`flow_p90` 환경 회귀 검증.
- [ ] **`[잔여 과제]` Cold-start / 재정렬 한계 ([`docs/cold_start.md` §13](cold_start.md)):** 초기·구간 스케일 오차(3~8%), 저여기 중력 check 신뢰성, Local BA 고정 KF 스케일 구속 해제 부작용, 저가속 로봇 초기화 가드 일반화, M7 섭동 cold-start vs reset episode 분리 집계.
- [ ] **`[개선 여지]` Sparse Stereo 잔여 과제 (`stereo.enable=1`):**
  - **`stereo_klt_gate()`와 `stereo_depth()` 중복 제거:** `st_pyr_r_` frame-id 캐시 재사용, `method=epi`일 때 gate `epi` 옵션, KF 미채택 프레임 `stereo_depth()` 호출 비율 점검.
  - **추가 알고리즘/회귀 점검:** `stereo.method=epi` 레벨 `2→1→0` 3단 탐색 · 에피폴라 스텝 축소, `st_c3_v203.p` 섭동 seed 2~4(15회) 및 `o4_s1` 연속 구간 드리프트 점검, `ba_ms` `backsub` 재선형화 제거 검토, `feat_det` 다운샘플 또는 격자 FAST 경로 검토. *(순수 DSP 언롤·SIMD/NEON 항목은 [`dev_plan.md`](dev_plan.md) 5.2절로 이관.)*
- [ ] **`[개선 여지]` `lidar2d.enable=1`의 `office1-2/3/4` 초기 정지 노이즈 (`odom_ate6` 소폭 상승):**
  - **현상:** OpenLORIS 14종 붕괴 `1→0`·`home1-3` −66% 달성했으나 초기 정지 구간의 ICP 노이즈가 `odom_ate6`에 유입(`options.md` 4.11.1). `f698114` 상속 재검증(`val_child_presets`)에서도 기존 `l2d14_s3` 대비 크게 개선(`rst 11→0, ate6 0.1277→0.0682 m`)됐으나 `mono` 대비 `office1-2`(`rpe1 3.18→9.17%, ate6 0.007→0.047 m`)·`office1-4`(`3.07→6.06%, 0.006→0.033 m`)·`office1-5`(`3.33→5.43%, 0.010→0.032 m`)·`home1-3`(`11.81→15.81%, scale 1.019→1.173`) 열화 잔존.
  - **확인/개선:** ZUPT 정지 구간에서 2D ICP 포즈 주입 억제 및 문턱/카펫 통과 시 IMU pitch/roll 급변 바닥 스캔 게이트 보강(`dev_plan.md` 2.7절).
- [ ] **`[개선 여지]` `sys.async` 비동기 백엔드 지연 시 정확도 하락 (`sim_ms=150`):**
  - **현상:** hand-over 수정 후에도 150 ms 지연 모의에서 Robot 16 `sim3` `0.073→0.185` 악화(`reports/M7.md` 8.13절).
  - **확인/개선:** 백엔드 연산 추가 단축 후, 실기 20 Hz 페이싱 + 비블로킹 KF 큐 환경에서 재판정.
- [ ] **`[예상 외 결과 / 버그 의심 · 낮은 우선순위]` 이론과 어긋난 기각 옵션 원인 점검:**
  - `front.grav_brief`(EuRoC 루프 −68% 급감: 회전각 부호/좌표계 변환 버그 여부), `klt.pred_distort`(로봇 ATE4 `0.177→0.201` 악화: KB4 왜곡 투영 좌표계 불일치 여부), `ba.point=invdepth`(robot 리셋 `32→56`: host 선택·노이즈 민감도).

---

## 2. `dev_plan.md` 기반 신규 · 미구현 핵심 과제

### 2.1 다중 센서 & DSP 백엔드 확장 (`dev_plan.md` 2.7~2.8절)
- [ ] **ToF / RGB-D 깊이 주입 (`hw.depth=tof|rgbd`):**
  - `Features::depth` 공통 인터페이스 재사용, `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 1프레임 미터 초기화·삼각측량·BA 깊이/가상시차 잔차 연결(원거리/유리 반사 단안 폴백). 구현 완료 후 `uav_imu_mono_tof.cfg` · `ugv_wheel_imu_tof.cfg` 실측/모의 검증 수행.
- [ ] **3D LiDAR ICP 외부 상대 포즈 Factor (`hw.lidar=3d`) 및 2D LiDAR Tightly-Coupled 확장(선택):**
  - 6×6 Hessian 정보 행렬 `Λ` 기반 `RelPoseCost` 확장; 필요 시 2D LiDAR 대표 에지 100~150점 `point-to-line` 잔차의 `ba_kernel.cpp` 직접 통합(256 KB IDM 내).
- [ ] **Full Global BA (`gba_kernel`) 4-DoF 경량화 (`dev_plan.md` 2.8절):**
  - 카메라 변수 6→4-DoF(roll/pitch 고정 또는 강한 중력 prior)로 Schur 행렬 44% 축소 검토. *(FreeRTOS 실기 DDR Low-priority 태스크 연동은 [`dev_plan.md`](dev_plan.md) 5.2절로 이관.)*

---

## 3. 진행 중 단기 작업 (`handoff.md` §8 인계 우선순위)

- [ ] **`kf.decouple` 근본 수정 검토:** stereo UZH `forward_7` 붕괴(`sdrift90` 73%, KF 17→7/s로 local BA 자유 KF 15→5 축소; GBA·루프·병합 꺼도 51.7%) 및 UGV 악화로 현행 UAV/stereo 프리셋은 `kf.decouple=0` 유지. 재도전 시 local BA 창 크기 기반 KF 조건 검토.

---

## 4. 기각 옵션 재검토 잔여 후보 (2026-12-15 백로그)

재판정은 `g82` 이후 동일 바이너리, EuRoC 11 + Robot 16(+ 필요 시 섭동)으로 수행한다. 기각 기능 코드는 재검토가 끝날 때까지 삭제하지 않는다.

| 우선 | 옵션 | 원래 판정 시점 | 다시 볼 이유 |
|---|---|---|---|
| 중간 | `track.jump_ratio`, `track.gyro_gate_deg`, `track.vel_dt` | M1~M2 (IMU 없음) | IMU 예측·VI 건강 게이트 도입 이후 대체/유효성 미검증 |
| 중간 | `tri.starve_points`, `init.min_tri`, `init.min_parallax_deg`, `init.gyro_gate_deg`, `init.reuse_s` | M2 (단안) | VI 초기화·`init.*` 변경 이후 미검증 |
| 중간 | `track.pose_passes`, `map.replace_clean` | M7 §8.1~8.4 (EuRoC 3개만) | 세트가 작고 robot 미검증 |
| 낮음 | `front.klt`, `klt.carry`, `gftt.fast`, `track.reloc_kfs`, `loop.fuse`, `img.eq`, `klt.keep_fallback`/`fallback`/`fallback_min`/`blur_dps`/`seed_local`/`seed_radius`/`gain_max`/`pred_distort`, `match.level_win`, `track.vi_bg`, `track.gyro_bias_ema`, `vi.realign_grav`, `front.grav_brief`, `track.cov_radius`, `init.multi_parallax`, `tri.rot_comp_px`, `ba.cull_sigma`, `wheel.calib_scale` | M1~M7 | 죽은 경로 정리 또는 최근 판정 근거 확인 후 코드 정리 대상 |

- **1단계 바이트 동일 탐침 요약 (`run_seq_g83`):** 죽은 경로 5종(`gftt.fast`, `front.klt`, `klt.carry`, `kf.min_*`/`young_kfs`/`weak_ratio`, `init.multi_parallax`/`reuse_s`), 4 seq 미발동 5종(`klt.fallback`, `klt.gain_max`, `init.gyro_gate_deg`, `vi.realign_grav`, `reloc.lost`), 결과 변화 37종 중 미판정 항목을 위 표 우선순위대로 2단계 처리.

---

## 5. 하드웨어 확정 후 · 데이터셋 · 과거 마일스톤 잔여 백로그 (낮은 우선순위)

- [ ] **제품 하드웨어 확정 후 튜닝:**
  - `track.vi_prior_r`/`p` 튜닝(`tools/imu_noise_k.py`), 실기 20 Hz 페이싱 `sys.async` 재튜닝.
  - 롤링 셔터·`td` 온라인 추정, `R_CI` 온라인 보정, AE/게인 메타데이터 밝기 보정(`considerations` `dd66c53` 보류 항목).
- [ ] **KAIST `urban32` → EuRoC ASL 변환:** Bayer BGGR 디베이어, `/imu/data_raw`, 휠 엔코더(캘리브 `~/Workspace/open_vins/config/kaist`, GT `vio_data/kaist_urban/urban32.txt`).
- [ ] **과거 마일스톤 잔여 분석 백로그:**
  - **M1:** KF culling ORB-SLAM3 정렬(최근 KF 보호, 4개 이상 중복) + 삼각측량/fuse 이웃 수(30/20) ablation; ORB-SLAM3 단안 기준선 한가한 머신 재실행; 순수 단안 `tri.min_baseline` MH 회귀 및 빠른 회전 스케일 수축 2차 기제 분석.
  - **M2:** Local BA 관측 가중치 차등 재검토(KLT/ORB 구분 제거 후).
  - **M3:** `m5g` `V2_03` 섭동 `sdrift90` 구간 길이 분리; VI 초기화 전환 조건 튜닝 및 초기화 검증 구간; 고정 KF 없는 관성 Local BA 사전적분 보관 비용 확인; 섭동 리셋 2/110 목표 추가 축소.
  - **M4:** 재방문 약한 구간 원인 분석(`V1_03` 74%, `home1-1` 38%, `home1-4` 59%, `results/M4/csv/rv_*_pairs.csv`).
