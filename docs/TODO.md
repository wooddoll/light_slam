# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션 및 DSP 실기 이식·저수준 SIMD/언롤/FreeRTOS 연동)은 SLAM 코어 범위 밖의 시스템·실기 구현 항목으로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [~] **`[개선 완료 · 잔여: ep>=1 고동적 리셋 직후 스케일 tail]` Cold-start / 재정렬 한계 ([`docs/cold_start.md` §12.4, §13](cold_start.md)):**
  - **2026-12-29 해소 ([`config/uav_imu_mono.cfg`](../config/uav_imu_mono.cfg) 채택, [`docs/DONE.md`](DONE.md) 참조):** `tools/cold_start_eval.py`(`ep=0` vs `ep>=1` 분리 + `vi check`/`realign` GT 감사) 구축, `vi.init_map_huber=3.0` + `vi.check_map_ba=1` 채택으로 UAV 66회(`16+50`) 오중력 경보 **`19→0건 (0.0%, n=1,111)`**, 리셋 **`42→37 (−11.9%)`**, Loop FA **`0/2,398 (0.0%)`**, 섭동 50회 `ate6 −3.8%`·`se3 −3.7%`·`rev90 −7.9%`·`vi check p90 −19.2%` 달성(자식 `uav_imu_stereo` 회귀 0, `ugv_wheel_imu_mono` 현행 유지·바이트 동일). 저가속 비휠 로봇(§13 #4) 및 Local BA 고정 KF 구속(§13 #3) 원인·경계 확정.
  - **잔여:** `ep>=1`(reset 직후 `rot_rms≥0.4°` 짧은 창) 잔여 스케일 tail(`|ls|_init p90 ~21%`; `ep=0`은 `p50 1.2~1.3% / p90 4.0~4.2%`).
- [x] **`[2026-12-29 완료 → DONE.md]` Sparse Stereo 잔여 과제 (`stereo.enable=1`):**
  - KF 미채택 `stereo_depth()` 실제 낭비 `0.00~0.15%`(섭동 `0.81%`) 확인(지연 불필요 종결); `stereo.klt_gate=2`(`epi` 게이트, `f7` 게이트 4.60×↓·`klt p99 −51%`·`ate6 −45%`)·`3`(`fb_levels/max_iters` 연동), `stereo.epi_levels=3`(`2→1→0` 3단, `ugv_wheel_imu_stereo.cfg` 채택 — OL14 `rst 0, ate6 −3.6%, rev90 −4.9%, FA 0/24`), `stereo.epi_step`, `feat_kernel` `gftt.fast`(자체 FAST-9+Shi-Tomasi)·`gftt.det_ds=2`(2× 다운샘플+원본 4×4 스냅, `ops_feat_det −53.6%`, OL14 `feat_s −42.6%`) 구현·검증 완료; `V2_03` 섭동 `s1~s4` 20회 + UAV 16 전체 비교로 `uav_imu_stereo.cfg` 기본 `klt+c3` 유지(`rst 1`, UZH 5/5 무리셋, FA `0/498`) 및 DSP opt-in 레시피 갱신. *(순수 DSP 언롤·SIMD/NEON 항목은 [`dev_plan.md`](dev_plan.md) 5.2절로 이관.)*
- [~] **`[개선 완료 · 잔여: office1-2/4/5 lidar2d.ba 저속 구간 튜닝]` `lidar2d.enable=1` 정지 노이즈 · 바닥/문턱 피치 게이트:**
  - **2026-12-29 해결 ([`config/ugv_wheel_imu_lidar.cfg`](../config/ugv_wheel_imu_lidar.cfg) 채택, [`docs/DONE.md`](DONE.md) 참조):** `lidar2d.zupt_gate=1` + `lidar2d.max_tilt_dps=15` 구현·채택으로 OpenLORIS 14종 `rst 0`, Loop FA `0/15 (0.0%)`, `mean_ate6 0.0971→0.0826 m (−14.9%; BASE_mono 0.0940 m 대비 −12.1% 역전)`, `sim3 sdrift90 6.22→3.97% (−36.2%)` 달성(`home1-3` `rpe1 15.81→12.12%, ate6 0.247→0.140 m, sc 1.173→1.051`, `home1-1` `0.196→0.132 m`).
  - **잔여:** `office1-2`(`rpe1 9.17%, ate6 0.047 m`)·`office1-4`(`6.06%, 0.033 m`)·`office1-5`(`5.43%, 0.032 m`)의 저속 주행 구간 `lidar2d.ba` 잔여 열화(소형 스텝 `lidar2d_ba` 최소 이동 거리 게이트 검토).
- [~] **`[개선 완료 · 잔여: 비블로킹 KF 큐 / `office1-4` 실스레드 스케일 분기 점검]` `sys.async` 비동기 백엔드 지연 시 정확도 하락 (`sim_ms=150`):**
  - **2026-12-28 해결 (`slam/system_async.cpp`, `system_vi.cpp`, `system.cpp`, `system_track.cpp`, `system_mapping.cpp`, `system_stereo.cpp`, `matcher.cpp`, `apps/run_seq.cpp`):**
    - 원인: ① `bg_handover()`가 `fr_t_`를 과거 `kf->t`로 롤백해 다음 `vi_frame_predict()`가 150~183 ms 개루프 적분 + 고정 prior 과신, ② `klt_seed_n_`이 pre-BA 기준이며 핸드오버에서 이미 탈락한 `bad` 시드 미차감, ③ `Map::replace` 포인터 미추적(4개 seq에서만 `mp_rep` 5,991건 유실), ④ `dyn_grid_` 데이터 레이스, ⑤ 지연 중 KLT 조기 `klt=1`로 KF 폭증(`home1-1` gap p50=2프레임, `home1-3` p50=1프레임), ⑥ `Matcher::search_triangulation` 브루트포스 $O(N_1 N_2)$ `hamming()` 병목(`tri_ms`가 `lm_ms`의 43~57%).
    - 수정: `fr_*`를 핸드오버 보정된 `last_.t`까지 IMU 전파 + `sys.async` 지연 `dt > 0.06 s` 시 prior 공분산 완화(`σ_r ∝ dt`, `σ_p ∝ dt²`), `bg_seed_mps_` 초기 시드 기준 정밀 `klt_seed_n_` 보정 + `Map::replace` 포워딩/중복 제거, `bg_dyn_grid_` 스냅샷, 적응형 지연 옵션(`sys.async_defer_adapt`, `sys.async_defer_ratio=0.65`, `sys.async_defer_dps=60`, 기본 `0`), `Matcher::search_triangulation` `32×32` 에피폴라 격자 가속(5/5 바이트 동일), `run.pace_hz` 실스레드 페이싱 옵션. `ctest` 7/7 및 `sys.async=0` 바이트 동일(`home1-3`, `home1-1`, `office1-4`, `cafe1-2`, `cid_office_3`) 확인.
    - **Robot 16 (`ugv_wheel_imu_mono.cfg`, `sim_ms=150`, `async_b_sync` → `async_b_s150` → `async_v1_d5a65`):** `rst 15 → 19 → 17` (OpenLORIS 14 `0 → 3 → 0`), `ate6 0.1007 → 0.1861 → 0.0942 m (−49.4% vs s150, −6.5% vs sync)`, `sim3 0.0780 → 0.1010 → 0.0805 m (−20.3%)`, `rpe1 7.825 → 8.301 → 7.134% (−14.1%)`, `rpe5 4.010 → 4.239 → 3.500% (−17.4%)`, `sd90 8.94 → 9.47 → 8.70%`, `nkf 8,833 → 17,451 → 10,997 (−37.0%)`, `waits 16,051(92.0%) → 6,292(57.2%, OpenLORIS 18.9%)`. `home1-3` `ate6 1.039 → 0.132 m`, `frame_ms p50 168.6 → 7.4 ms`.
    - **`MH_03_medium` 섭동 20회 (`uav_imu_mono.cfg`, `sim_ms=150`, `offsets 0..4 × seeds 1..4`):** `sync` `rst 2, col 0, sim3 0.0354(max 0.104)` / 핸드오버 수정 + 레거시 `defer=5` **`rst 2, col 0, sim3 0.0284(max 0.035), rpe1 2.633%, waits 0.8%`** / 적응형 `defer=5, ratio=0.65` `rst 2, col 0, sim3 0.0434(max 0.062), rpe1 2.988%, waits 64.3%`.
    - **`tri_ms` 무손실 가속 (5/5 바이트 동일):** `home1-3` `152.4→22.8 ms (6.5×↓)`·`lm_ms 284.6→141.3 ms (1.95×↓)`, `home1-1` `73.8→11.2 ms (7.1×↓)`·`lm_ms 177.8→91.7 ms`, `cafe1-2` `123.9→23.1 ms (5.1×↓)`, `cid_office_3` `46.0→9.9 ms (4.7×↓)`·`lm_ms 106.6→71.2 ms`, `office1-4` `74.0→17.6 ms (4.1×↓)`.
    - **`ba_ms` 무손실 가속 (`slam/kernel/ba_kernel.cpp`, 3/3 바이트 동일, `ba_idm_kb` max `173.3 KB`):** `ops_ba_schur`(65.6%) 대상 L1d 연속 `6×6` 블록 누적기(`Bblk`) + `W`/`V` 전치 레이아웃 + 비분기 `sub6x6_full`/`diag` + `BaPhase<T>`(`cfloat` 외 `g_phase` 접근 제거, `vis()` 원본 유지). `office1-4` `ba_ms 59.7→44.8 ms (1.49×)`·`lm_ms 166.7→80.2 ms (누적 1.96×)`, `cafe1-2` `ba_ms 71.8→41.1 ms (2.06×)`·`lm_ms 243.5→83.9 ms (누적 2.75×)`, `home1-3` `ba_ms 71.3→44.2 ms (1.80×)`·`lm_ms 284.6→94.3 ms (누적 2.90×)`.
    - **실스레드 30 Hz 페이싱 (`run.pace_hz=30, sys.async=1, sim_ms=0, -j 1`, `office1-4`/`cafe1-2`/`home1-3`):** `pace30_d0`(`rst 1, ate6 0.1553, sim3 0.1085, waits 1,388/1,988 57.3 s, p90 38.9/41.3/93.3 ms`) → **`pace30_d5a65`(`rst 0, ate6 0.1265, sim3 0.0917, waits 155/1,263 4.28 s (−92.5%), p50 9.6/7.5/8.1 ms, p90 31.2/31.6/33.3 ms ≤ 33.3 ms 실시간 달성!`)**.
    - **실스레드 20 Hz 페이싱 (`run.pace_hz=20, sys.async=1, sim_ms=0, -j 1`, `uav_imu_mono.cfg`):** `V1_03_difficult` `d0 → d5a65`: `rst 0→0`, `cov 0.908→0.909`, `ate6 0.140→0.126 m`, `sd90 6.8→3.6%`, `rpe1 6.63→5.65%`, `p50 65.6→34.4 ms (−48%)`, `waits 1,260→1,088`; `V2_03_difficult`: `rst 3→4`, `cov 0.873→0.852`, `ate6 0.110→0.107 m`, `sim3 0.085→0.092 m`, `sd90 5.9→5.9%`, `rpe1 4.39→4.06%`, `p50 64.4→57.1 ms`, `waits 1,176→1,037`.
    - **2026-12-29 UGV 공식 채택 (`config/ugv_wheel_imu_mono.cfg`, 상세 [`docs/DONE.md`](DONE.md)):** `sys.async_defer=5, adapt=1, ratio=0.65, dps=60, dt_k=1.8` + `bg_handover()` 위생 수정 채택. UGV 21종 `sim_ms=150`에서 `cid_office_3 FA 11/121→0/385`, OL14 `m.rpe1 −11.0% / m.rpe5 −21.9% / ate6 −14.4%`, 실스레드 3회 반복에서 `cid_office_3 FA 63/838→10/465 (−84%)`·`home1-3 rst 3/3→1/3`·`p50 −65~75%`·`waits −40~94%`, 자식 프리셋(`stereo`/`lidar`/`tof`) 회귀 0 PASS.
  - **잔여 과제:** ① 실스레드 `vi realign`/초기화 타이밍 비결정성(`office1-4` 일부 회차 `scale 0.859~0.898`, `home1-3` 1/3 회차 리셋), ② `cid_apartment1_3` 잔여 리셋(`15→17`, 15건 동일 시점 + 2건 `vi realign`/`ba reject streak`). *(참고: `Map` 무잠금 구조로 단순 2-slot KF 큐는 데이터 레이스를 유발하므로, 도입 시 스냅샷/코피 분리 선행 필요.)*
- [ ] **`[미해결]` CID-SIMS 잔여 `tracking lost` (`sys.async=0` 9종 `rst 32`, `cov 0.900`, `ate6 0.132 m`, FA `4/637`):** 조사 기록 전체는 [`cid_tracking_lost.md`](cid_tracking_lost.md). 채택 1건(`winhi21`) 외 모든 변종 기각, 기본값 불변. 유망 후보 `track.wheel_bridge_par=4.0`은 FA `+16%`·`async=1` 열세로 opt-in 보류.
  - **남은 과제:** ① 부트스트랩 직후 FA 군집 원인 분석·억제, ② 부트스트랩 점 BA 가중 반영, ③ `par 4.0`의 UGV 23종 `async=1` 5회 이상 확증, ④ 트랙 고갈 자체를 줄이는 새 접근 ([`cid_tracking_lost.md`](cid_tracking_lost.md) §7).
- [x] **`[2026-12-29 감사 완료 → DONE.md]` 이론과 어긋난 기각 옵션 원인 점검:** `klt.pred_distort`(버그 없음), `front.grav_brief`(`max_off=border-1` 수정 + mode `2` opt-in), `ba.point=invdepth`(`ba.inv_host_fix` opt-in; 3.5–5.5× 속도 열위 확인).

---

## 2. `dev_plan.md` 기반 신규 · 미구현 핵심 과제

### 2.1 다중 센서 & DSP 백엔드 확장 (`dev_plan.md` 2.7~2.8절)
- [ ] **ToF / RGB-D 깊이 주입 (`hw.depth=tof|rgbd`):**
  - `Features::depth` 공통 인터페이스 재사용, `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 1프레임 미터 초기화·삼각측량·BA 깊이/가상시차 잔차 연결(원거리/유리 반사 단안 폴백). 구현 완료 후 `uav_imu_mono_tof.cfg` · `ugv_wheel_imu_tof.cfg` 실측/모의 검증 수행.
- [ ] **3D LiDAR ICP 외부 상대 포즈 Factor (`hw.lidar=3d`) 및 2D LiDAR Tightly-Coupled 확장(선택):**
  - 6×6 Hessian 정보 행렬 `Λ` 기반 `RelPoseCost` 확장; 필요 시 2D LiDAR 대표 에지 100~150점 `point-to-line` 잔차의 `ba_kernel.cpp` 직접 통합(256 KB IDM 내).
- [x] **Full Global BA (`gba_kernel`) 4-DoF 경량화 (`dev_plan.md` 2.8절, 2026-12-29 → [`DONE.md`](DONE.md)):**
  - `loop.gba_dof=4` opt-in 구현(카메라 블록 6×6→4×4 −55.6%, `E` −33.3%, UGV 21종 GBA 2.00× 고속; CID-SIMS 일부 FA/리셋 상충으로 기본 `6` 유지). *(FreeRTOS 실기 DDR Low-priority 태스크 연동은 [`dev_plan.md`](dev_plan.md) 5.2절로 이관.)*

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
