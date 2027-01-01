# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(5.1 제품 시스템 연동: 360° 제자리 회전 누적 재위치·들림 감지·충전 도크 지도 컴팩션, 5.2 DSP 실기 이식·저수준 SIMD/언롤/FreeRTOS 연동, 5.3 제품 하드웨어 확정 후 보정·튜닝, 5.4 코어 분리형 정수 TSDF/ESDF, 5.5 2D LiDAR 실기 고도화 잔여 항목)은 SLAM 코어 범위 밖·실기/제품화 단계 항목으로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

[최적화 전 구현 검토](review.md)에 입력 누락, 지도 저장·복원, ESKF 출력, 의심 자세 처리, 인스턴스 간 설정 공유, 종료 시 지도 선택과 휠 슬립 검사을 정리했다. 각 항목의 재현 절차로 영향 범위를 확인한 뒤 수정 여부를 판단한다.

---

## 2. `dev_plan.md` 기반 신규 · 미구현 핵심 과제

### 2.1 다중 센서 확장 (`dev_plan.md` 2.14절)
- [ ] **ToF / RGB-D 깊이 주입 (`hw.depth=tof|rgbd`):**
  - `Features::depth` 공통 인터페이스 재사용, `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 1프레임 미터 초기화·삼각측량·BA 깊이/가상시차 잔차 연결(원거리/유리 반사 단안 폴백). 구현 완료 후 `uav_imu_mono_tof.cfg` · `ugv_wheel_imu_tof.cfg` 실측/모의 검증 수행.
  - *(2D LiDAR 실기 잔여 결합·Full Deskewing 및 코어 분리형 정수 TSDF/ESDF는 `dev_plan.md` §5.4~5.5로 이관; 고가 3D LiDAR `hw.lidar=3d`는 제품 범위에서 제외.)*

- [x] **T265 KB4 심한 어안 구형 접평면 패치 + 실효 피라미드 옥타브 매핑** (`gftt.kb4_spherical_patch=1`, **UGV KB4 기본 채택**)
  - 키포인트마다 2×2 국소 야코비안으로 균일 각도 BRIEF 패치를 샘플링하고, 방사 방향 밀도에 따라 샘플링 옥타브를 선택한다(기술자 각도 스케일은 검출 옥타브와 동일).
  - 모순된 `match_levels` 오프셋 제거 및 `fuse`/`promote_candidates`/스테레오 `right_chi2` 게이트를 `cam.kb4_spherical_residual`과 정합했다. 2027-01-01 강건성 우선 원칙으로 `ugv_wheel_imu_mono.cfg`에 `cam.kb4_max_fov_deg=168`, `cam.kb4_spherical_residual=1`, `gftt.kb4_spherical_patch=1` 기본 채택(CID-SIMS Radtan 바이트 동일). OpenLORIS 14종 Mono `s0`/LiDAR/Stereo 모두 `rst 0`, FA `0%`, weak pose −82~−96%, 인라이어 +22~+24%(단 Mono `a150` `home1-3` 스케일 점프 리셋 1회, UAV UZH-FPV는 `rst 0→2`로 `uav_imu_mono.cfg` OFF 유지). 기능별 정리: [`docs/kb4_fisheye.md`](kb4_fisheye.md) / [M7 §8.31](../reports/M7.md#831-kb4-투영-검색과-동일-보간-비교)

### 2.2 1-core DSP 스케줄링 · 실시간성 최적화 (`dev_plan.md` 2.11~2.13절)
- [ ] **GBA·LBA 협조 스케줄링 및 연속 루프 Coalescing (`dev_plan.md` §2.13):**
  - *GBA 실행 중 LBA 슬림화:* `gba_running_` 동안 `ba.max_free`(`15→5~8`)·`ba.max_pts_grid`(`800→400`) 일시 축소, 비필수 `vi_check`·신규 루프 탐색 중지, `loop_try_commit_gba()` 직후 정상 창 LBA 1회 실행.
  - *연속 루프 Coalescing + `gba_dirty_` 누적:* `pg_.add_loop_edge()`/`optimize()`는 즉시 반영하고, GBA 발동만 `debounce_s`(1~2 s) / `max_wait_s`(3 s) 동안 지연해 연속 루프의 `(kf, inliers)`를 `pending_gba_loops_`에 전량 투입; `gba_running_` 중 도착한 루프도 `gba_dirty_`로 누적해 commit 직후 1회 추가 실행.
- [ ] **1-core DSP KF 절감 보조 기법 (`dev_plan.md` §2.12 #3):**
  - *T2 최소 간격(Cooldown) + 급락 예외:* T2 직후 3~4프레임(≈0.1 s) 동안 위기 조건 외 KF 생성 억제. *(1순위 `kf.decouple` 공시 창 가드 `kf.dc_min_covis=15` UAV 채택 및 2순위 선명도 유예/선점 `kf.dc_blur_ratio`/`kf.dc_sharp_pre` 1-core DSP opt-in 검증은 2026-12-31 완료, [`docs/DONE.md`](DONE.md) 참조.)*
  - *그리드 밀도·활성 텍스처 커버리지 KF 정책 (`kf.dc_grid_mode=9`, `kf.dc_grid_cap=3`):* 2027-01-01 `6×4` 포화 커버리지 + 2D 단축 분산 가드(`mode=9`)를 `uav_imu_mono.cfg`(`r=0.85`)·`ugv_wheel_imu_mono.cfg`(`r=0.88, dc_max_s=0.3`)에 기본 채택 완료(KF −24~−44%, `lm_s` −33~−59%). 기능별 정리: [`docs/kf_decouple.md`](kf_decouple.md)
- [ ] **`vi_ms` / `loop_ms` 유휴 양보(Yielding) (`dev_plan.md` §2.11):**
  - `sys.async=1`에서 직전 프레임 대기 발생 또는 `n_inliers / klt_seed_n_` 저하 시 `loop_step`과 비필수 `vi_check`를 1 KF 연기해 p99 tail latency 억제.
- [ ] **`KeyFrame` 단위 `free2` 에피폴라 격자 캐시 (`dev_plan.md` §2.11):**
  - `Matcher::search_triangulation`의 `32×32` 격자를 매 이웃 호출마다 재구성하지 않고 `KeyFrame`에 1회 캐시(관측 추가 시 `k2.mps[j]`만 스킵).

### 2.3 아키텍처 재조립 — ESKF 척추 + 모드별 Primary Backbone (`dev_plan.md` §2.15, Phase 2)
*(현행 §2.1~2.2 구성요소 완성·검증 후 착수. 기존 `eskf`, `lidar2d`, `mih`, `pnp4dof`, `pose_graph`, `ba_kernel`, `Features::depth`를 그대로 재사용해 재조립한다.)*
- [ ] **L0 ESKF 척추 승격 (`slam/eskf.{h,cpp}`):** `odom` 출력 주기를 외수용 센서 주기와 분리; 이방성 2D 포즈 갱신(`x, y, yaw, Λ`) 및 비동기 지연 측정 반영용 상태 버퍼 추가.
- [ ] **모드별 Primary Frontend 분리 (`sys.mode`):**
  - `lidar2d_primary`: ESKF(200 Hz) + 2D LiDAR(10 Hz) 메인, Mono는 1~2 Hz MIH/2-pt PnP Kidnap Recovery · 루프 교차검증 · `min_eig_xy` 퇴화 보조 전용으로 경량화(30 Hz KLT/Visual LBA off). OpenLORIS 14종 + Kidnap 시나리오로 현행 `ugv_wheel_imu_lidar.cfg` 대비 정확도·연산량·IDM 정량 대조.
  - `rgbd_primary`: Sparse RGB-D VO(10~30 Hz 가변) + 저텍스처 경량 Depth 평면/TSDF 보조, 단안 전용 스케일 초기화/재정렬/`Sim3` 비활성화. 현행 `ugv_wheel_imu_tof.cfg` 대비 정량 대조.
  - `vio_primary` / `vio_lidar_tight`: Phase 1 기준선과 바이트 동일 유지.

---

## 3. 진행 중 단기 작업 (`handoff.md` §8 인계 우선순위)

*(현재 미해결 단기 인계 항목 없음 — `kf.decouple` 공시 창 기반 근본 수정(`kf.dc_min_covis=15`, UAV 채택 · UGV opt-in 유지)은 2026-12-31 완료, [`docs/DONE.md`](DONE.md) 참조.)*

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

## 5. 데이터셋 · 과거 마일스톤 잔여 백로그 (낮은 우선순위)

*(제품 하드웨어 확정 후 보정·튜닝 항목은 [`docs/dev_plan.md`](dev_plan.md) §5.3으로 이관했다.)*

- [ ] **KAIST `urban32` → EuRoC ASL 변환:** Bayer BGGR 디베이어, `/imu/data_raw`, 휠 엔코더(캘리브 `~/Workspace/open_vins/config/kaist`, GT `vio_data/kaist_urban/urban32.txt`).
- [ ] **과거 마일스톤 잔여 분석 백로그:**
  - **M1:** KF culling ORB-SLAM3 정렬(최근 KF 보호, 4개 이상 중복) + 삼각측량/fuse 이웃 수(30/20) ablation; ORB-SLAM3 단안 기준선 한가한 머신 재실행; 순수 단안 `tri.min_baseline` MH 회귀 및 빠른 회전 스케일 수축 2차 기제 분석.
  - **M2:** Local BA 관측 가중치 차등 재검토(KLT/ORB 구분 제거 후).
  - **M3:** `m5g` `V2_03` 섭동 `sdrift90` 구간 길이 분리; VI 초기화 전환 조건 튜닝 및 초기화 검증 구간; 고정 KF 없는 관성 Local BA 사전적분 보관 비용 확인; 섭동 리셋 2/110 목표 추가 축소.
  - **M4 (2027-01-01 완료):** GT 재방문 에피소드 감사 + 퍼널 진단 + UGV 루프 패키지 채택(`loop.anchor_near=1, loop.max_dp=2.5, loop.scale_gate=0.20, loop.mih_rep_desc=0`). UAV 16종은 드리프트 미검출 `0`건 확인으로 기본 유지, OpenLORIS `home1-1/2/4` 미검출은 문틀 통과 시점의 물리적 비매칭(스케일 3.5–4×, 정적 중첩 <15%)으로 확인, CID-7 FA `24→1(gross 0)`·OL14 4스위트 루프 +92~+275%(`FA 0%`) 달성. 상세: [`docs/loop_revisit.md`](loop_revisit.md).
