# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션)은 SLAM 코어 범위 밖의 시스템 레벨 아이디어로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [ ] **`[2026-12-21 g103~g105 판정]` 공식 기준선·P1 결과 요약 (`build_base_src/judge_g103.sh`, `judge_c1.sh`, `judge_kd2.sh`):**
  - g101→g103 바이트 불일치 원인: `3018f02` `fuse_neighbors`가 `kf->mps` 대신 스냅샷 `kf_pts`로 융합(되돌리면 동일 확인). 유지.
  - `kfcull.cell_keep_dt`(기본 0, 중복도·면적 퇴출 모두 보호): 계측 결과 IMU 간격은 면적 퇴출이 아니라 **중복도 퇴출**이 만든다(UAV 660·UGV 1,786회, local BA IMU 인자 탈락 3,807/949). 보호 시 탈락 442/114로 줄지만 UAV 리셋 8→11·`forward_7` `sdrift90` 17.7%, UGV `ate6` +8.5%, CID 섭동 10회 루프 FA 3.0%→2.7%·리셋 387→394로 **기각**(클린 FA 24→1은 분산). 중복도 퇴출이 IMU 인자를 끊는 결함 자체는 남아 있음.
  - `kf.decouple`: stereo UZH `forward_7` 붕괴(`sdrift90` 73%)는 KF 17→7/s로 local BA 자유 KF 15→5로 줄어 생기는 발산(GBA·루프·병합 꺼도 51.7%). stereo 프리셋은 `kf.decouple=0` 필요, UGV 적용은 리셋·RPE 악화로 기각. 근본 수정 후보: local BA 창 크기 기반 KF 조건.
  - `vi.gap_propagate=3`: UAV 섭동 100 붕괴 4→0·리셋 77→72, 단 `MH_03` `rpe1` p50 2.88→5.25%. 클린 무변화. 보류.
  - UAV 섭동 100 기준선(`uav_b_g103`, `combo_b` 이전 기준선) 붕괴 4건(V1_02 ×2, MH_05, V1_03) — `GP3`로 4→0 해소 확인 및 현행 `combo_b`(`sys.async=0`) 기준선 붕괴 0으로 아래 항목에 통합.
- [x] **`[2026-12-24 채택 완료 → uav_imu_mono.cfg]` UAV IMU 상태 체인 단절·복구 (`vi.gap_propagate=3, vi.ba_bnd_wa_k=20, vi.ba_gap_rec_s=15`):** UAV 섭동 100회 붕괴 `3 → 0`·리셋 `74(36) → 72(33)`·`MH_03` RPE 회귀 해소·전체 RPE/ATE/FA 개선 + UAV 클린 16종 **16/16 바이트 동일** 통과로 `config/uav_imu_mono.cfg` 채택 완료 ([판정 보고서](../results/M7/judge_gap_rec_20261224_report.md), [`DONE.md`](DONE.md)).
  - **`[GT 검증 완료·기각]` `ba_std < 0.015` + `dba_3s < 0.06`, `K=3/4/5`, `dt ∈ [5,25] s`:** `MH_03/o0_s3`에서 `6.15/6.35/6.50 s`에 종료됐고, `o3_s2` K3는 `5.60/7.00 s` 종료 후 RPE5 `1.96→3.15%`·ATE `0.037→0.057 m`로 악화됐다. `MH_05`도 K3/4는 `6.75 s`, K5는 `20.40 s`에 종료되어 `timer15` 대비 RPE1 `+2.1~3.0%`, ATE `+8.6~24.0%` 악화됐다. 동일 시드 GT shadow 재검증에서 K3 실제 종료 5/5가 엄격 기준(`dba_eff<0.05 m/s²`와 `dv_GT<0.08 m/s`, 3 BA 연속)을 실패했고, timer15의 9개 terminal episode도 3 pass/6 fail이라 타이머는 수렴 증명이 아니다. 단 `timer25`는 `MH_05` ATE `0.216→0.291 m`로 악화해 공식 운영은 **조기 종료 없이 15초 dwell/cap 유지**가 결론([판정 보고서 §8~9](../results/M7/judge_gap_rec_20261224_report.md)).
- [x] **`[2026-12-25 채택 완료 → uav_imu_mono.cfg, bed1fde]` UAV reset `bg` soft 이월 + `vi.realign_lineage=1` 및 P1–P5 검증 (`vi.reset_carry=1, vi.reset_carry_bg_sigma=0.005, vi.realign_lineage=1`):** UAV 클린 16종 **16/16 `carry=0, merge=0`**(기준선과 소수점 4자리 일치), 섭동 50회(seed 1,2) 비발동 42/50 무변화·발동 8/50(`V2_03`) `ate6 −29.8%`(7W/1T/0L)·`ate6_se3 −19.7%`(7W/1T/0L)·`rev_t90 −48.2%`(7W/1T/0L)·`reset 24→24`, `V2_03/o0_s1` `strict GT K=3` 미달성→`23.40 s`(하드 고정). P1/P2.2/P4 기각, P3 보류(`Σ_ba` 덤프 유지), P5 트리거 태그 + `strict+scale K=3` 반영 완료 ([`docs/reset_imu.md` §18](reset_imu.md), [`DONE.md`](DONE.md)).
- [x] **`[2026-12-25 채택 완료 → ugv_wheel_imu_mono.cfg, 7117c7d · 9b95557]` UGV 휠 구동 cold-start + 비대칭 휠-VI realign 가드:** `vi_imu_` 트리밍(`system.cpp`) 및 `sfm_win_` 정지 구간(`system_init.cpp`) 버그 수정 + `init.sfm=1, init.sfm_wheel_ds=0.04, init.sfm_wheel_min_m=0.06, wheel.init_robust=1, wheel.realign_mode=2, wheel.realign_agree=0.08`(+ `system_vi.cpp` 비대칭 가드) 반영. UGV 16종(`ugv_cs_base → ugv_r4_asym`): `quick_reset 24→0`, `reset 39(6)→19(2)`, `rpe5 4.64→3.87%`, `ate6 0.0637→0.0559 m`, `|log s| 0.0495→0.0355`(`rpe1 6.81→6.94%`, `ate6_se3 0.0809→0.0837 m`, `cov 0.875→0.850`). `vi.realign=0`, `wheel.realign_mode=1`, `vi.static_bg_sigma`/`vi.static_no_g` 기각·제거 ([`docs/cold_start.md` §12.1](cold_start.md), [`DONE.md`](DONE.md)).
- [x] **`[2026-12-25 채택 완료 → uav_imu_mono.cfg, 7117c7d · 88a2ce9 · a4e31bb]` UAV `vi_imu_` 트리밍 수정 + `vi.init_map_ba=1, min_cond=20`:** UAV 클린 16종(`bed1fde → 7117c7d → 88a2ce9`): `rpe1 3.494→3.213→3.026%`, `rpe5 2.372→2.140→2.083%`, `ate6 0.1037→0.0953→0.0918 m`, `ate6_se3 0.1675→0.1547→0.1379 m`, `|log s| 0.0321→0.0285→0.0232`, `reset 6→7→6`, `cov 0.9499→0.9599→0.9584`(EuRoC 11 발동 7/7 전승, `reset 6→4`). UAV 섭동 50회(seed 1,2, `bed1fde → 88a2ce9`) PASS: 붕괴 `0→0`, `reset 38(17)→38(19)`, `cov 0.9114→0.9187`(35W/14T/1L), `rpe1 gm 4.020→3.985%`, `|log s| 0.0358→0.0341`. `vi.init_ba_rec`/`init.sfm_rot_comp` 기각·제거, EuRoC `vi.static=0` 유지 확정 ([`docs/cold_start.md` §12.2](cold_start.md), [`DONE.md`](DONE.md)).
- [x] **`[2026-12-25 채택 완료 → uav_imu_mono.cfg, 1983c51]` `vi.ba_gap_rec_reloc=1` (`reloc_submap`/`reloc_prev` 복구 확장):** 클린 `V2_03_difficult` `ep=4` `dba_eff −45~−76%`(후반 `reset 3→4`), 섭동 50회 발동 5건(전부 `V2_03`) `ate6 0.122→0.110 m`(5W/0T/0L, `−10.1%`)·`ate6_se3 −6.3%`(4W/1T/0L)·`rpe1 3.56→3.28%`(4W/0T/1L, `−8.0%`)·`reset 17→17`, 나머지 클린 15/16·섭동 45/50 무변화 ([`docs/reset_imu.md` §18.4](reset_imu.md), [`DONE.md`](DONE.md)).
- [ ] **`[후속 검증]` `bed1fde` · `88a2ce9` · `1983c51` · `7117c7d`/`9b95557` 미검증 범위:**
  - UAV 섭동 **seed 3·4**(추가 50회) — `bed1fde` · `88a2ce9` · `1983c51` 통합 회귀 확인.
  - `uav_imu_mono.cfg` 상속 프리셋(`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg`) 및 `ugv_wheel_imu_mono.cfg` 상속 프리셋(`ugv_wheel_imu_stereo.cfg`·`ugv_wheel_imu_tof.cfg`·`ugv_wheel_imu_lidar.cfg`) 검증.
  - UGV에서 `bed1fde`(`vi.reset_carry=1, bg_sigma=0.005, vi.realign_lineage=1`)는 `CID-SIMS 7` 단독 재평가에서도 미채택 확정(`rst 33→33, col 1→2, rpe1 +5.0%, rpe5 +7.7%, ate6 +14.4%`, [`DONE.md`](DONE.md)). OpenLORIS(KB4)에서 기각/보류됐던 비-KB4 옵션 7종(`rev_c03`, `fl_cp`, `wrel_sp2`, `desc_ql8`, `rcarry`, `harris`, `blur3`) 모두 순수 `radtan` `CID-SIMS 7`에서 `ugv_wheel_imu_mono.cfg` 기준선 대비 `rpe1/rpe5/ate6/se3` 악화 확인(`DONE.md`). *(참고: 기준선 `rst=33` 중 `25`건이 저높이 `apt1_3`(17)·`apt2_1`(8)에 집중 — 필요 시 저높이 아파트 리셋 원인 별도 분석.)*
- [ ] **`[잔여 과제]` Cold-start / 재정렬 한계 ([`docs/cold_start.md` §13](cold_start.md)):** 초기·구간 스케일 오차(3~8%), 저여기 중력 check 신뢰성, Local BA 고정 KF 스케일 구속 해제 부작용, 저가속 로봇 초기화 가드 일반화, M7 섭동 cold-start vs reset episode 분리 집계.
- [x] **`[2026-12-25 개선 완료 → uav_imu_stereo.cfg]` Sparse Stereo 진단 · `stereo_ms` 최적화 · `stereo.ba`/`new_max`/`klt_gate` A/B:** `MH_05`/`MH_04` coverage 하락(`0.77`/`0.88`) 원인은 `max_depth_b=40`(`4.4 m`)+`init_min=80`에 따른 `22.2 s`/`9.3 s` 프리-init 대기(`MH_05` 전체 시간의 `56.3%`를 `stereo_ms`에 소모), `V2_03` `frame_ms p50=215 ms`는 `State::Lost` 구간 `stereo_depth` 반복 호출 확인. `klt_cur_own_pyr_` 무손실 재사용 + `stereo.{fb_levels,max_iters,skip_lost}`(기본 off 바이트 동일, `ctest` 7/7) 추가 및 `stereo.ba=0` 기각(`MH_05`/`V2_03` 오차 `2~4×` 악화). `uav_imu_stereo.cfg`에 `max_depth_b=80, fb_levels=0, max_iters=15, skip_lost=1, new_max=150, klt_gate=1` 채택 → **EuRoC 11** `reset 4→2`, 붕괴 `0→0`(max `sdrift90 2.9%`), `cov 0.9427→0.9747`(`MH_05 0.77→0.94`, `MH_04 0.88→0.95`, `V2_03 0.91→0.99`), `rpe1 2.053→2.011%`, `ate6 0.0423→0.0402 m`, **`stereo_ms 892.1→390.3 s`(2.29× 단축)**, `fuse_ms −16.9%`, 총 시간 `−18.3%`. **`V2_03` 섭동(o0~o4, s1)** `reset 9→9`, 붕괴 `0→0`, `cov 0.930→0.940`, **`stereo_ms 930.8→452.3 s`(2.06× 단축)** ([`DONE.md`](DONE.md)).
- [ ] **`[개선 여지]` Sparse Stereo 잔여 과제 (`stereo.enable=1`):**
  - **UGV (`ugv_wheel_imu_stereo.cfg`):** `stereo.method=epi, stereo.epi_win=5, stereo.skip_lost=1` **OpenLORIS 14/14 채택 완료**(`rst 0→0`, `rpe5 −8.3%`, `ate6 −5.0%`, `se3 −7.7%`, **`stereo_ms 340.1→18.4 s` 18.5×↓**). `ek_w21_j4f1` opt-in 검증 완료(`cafe1-1/1-2` 스케일 `1.036/1.035→1.002/1.007`, `ba −22%`, `tot −10%`, `st p50 13.3~21.3 ms`; `epi5` 기본 유지 + 주석 opt-in 기록). 잔여: `cafe1-2` `sdrift90 31.8%`(T265 6.4 cm 단기선) 확인.
  - **UAV (`uav_imu_stereo.cfg`):** EuRoC 11 + UZH-FPV 5 검증 완료. **`ek_w21_j4f1` 기본값 승격 기각(`klt+c3` 기본 유지 확정)**: `V2_03` 섭동 `s1`에서 `rst 9→21`(`cov 0.940→0.888`, `s1~s4` 20런 `rst=64`, `col=0`). **`ba_kernel.cpp` `solve_streaming()` 최적화 완료(`DONE.md`)**: 중복-`tc` 병합 + `pd==3` 언롤(`mono` 바이트 동일, `stereo` `ops_ba_schur 2.86×↓`, 유휴 `ba 2.34~2.58×↓`, EuRoC 11 `ba 983.3→603.3 s`, OpenLORIS 14 `ba 434.6→232.7 s` / `tot −22.5%`). 남은 항목: `V2_03` `y +1.53 px` 캘리브레이션 오프셋 대응 여부, `st_c3_v203.p` 섭동 seed 2~4(15회) 및 `o4_s1` 연속 구간 드리프트 점검, `ba_ms` 추가 절감(SIMD/`backsub` 재선형화 제거 검토).
  - **추가 개선 아이디어 판정 (2026-12-26, [`DONE.md`](DONE.md)):**
    1. `[채택 완료 → ugv_wheel_imu_stereo.cfg + uav DSP opt-in]` **`stereo.ba_max_depth_b=30`:** `epi5` UZH-FPV(`f10 rpe1 9.32→2.33%, ba −41%`, `f5 7.99→2.95%, ba −48%`)·OpenLORIS 14(`cafe1-1/1-2 sc 1.034/1.026→1.010/1.016, ate6 −6.8%, rev90 −19.5%`) 대성공. `klt+c3`(EuRoC)는 기본 `0` 유지.
    2. `[채택 완료 → ugv_wheel_imu_stereo.cfg + uav DSP opt-in]` **`stereo.epi_dy_calib=1`:** EuRoC V2 리그 3/3(`-1.538~-1.570 px`) 자동 보정, 잘 보정된 16/16 시퀀스 `(+0.000,+0.000)` 무개입. `V2_03` 섭동 `s1` `rst 21→5` (`c3`의 `9` 대비 −44%, `st 3.85×↓`).
    3. `[기각]` **`stereo.klt_init_tp=1,2`:** `tp1` 폴백 이중 비용(`MH_05 p99 156→252 ms`), `tp2` `V2_03 rst 1→7` 악화 → 기본 `0` 유지.
    4. `[기각]` **`stereo.new_bal=1,2`:** 근거리 고SNR 우선(`new_bal=0`)이 유리(`MH_03/V2_03/UZH` 전반 후퇴) → 기본 `0` 유지.
    5. `[대기]` **`stereo_klt_gate()`와 `stereo_depth()` 중복 제거:** `st_pyr_r_` frame-id 캐시 재사용, `method=epi`일 때 gate `epi` 옵션, KF 미채택 프레임 `stereo_depth()` 호출 비율 점검.
    6. `[대기]` **`stereo.method=epi` DSP 자체 가속:** `5×5` 고정 언롤, 레벨 `2→1→0` 3단 탐색, 에피폴라 스텝 축소, SIMD/NEON.
    7. `[완료 → DONE.md]` **잔여 검증 A·B·C 완료 (2026-12-26):** ① A: `dc_e5_b30dy` `V2_03` 섭동 `s1` `rst=29`(`klt+c3` 기본 유지 최종 확정; `s2_ek_dy`는 `rst=5`). ② B: `ba_weight_depth_b=20/30`·`b=40` 기각(`b=30` 하드 컷오프 유지). ③ C: `cafe1-2` `sdrift90 ≈ 32%`는 `gt_imu.csv` 고주파 지터 착시 확정(1 s 경로비 `0.945~0.961`, `disp_r 0.969~1.022`, OpenLORIS 14/14 실질 무붕괴). *(잔여 선택 항목: `st_c3_v203.p` 섭동 seed 2~4 및 `o4_s1` 연속 드리프트.)*
  - **DSP 1코어 ≥30 Hz 고속화:** `feat_kernel` Arena NMS(채택·바이트 동일, `orb_ms p99 −17%`, `fe_kf p99 −29%`), `gftt.blur=3`(기각·기본 `5` 유지), `gftt.score=harris`(기각·기본 `"shitomasi"` 유지: EuRoC 11 `rpe1 +17.5%`/`se3 +35.5%`, OpenLORIS 14 `rpe5 +9.3%`) 판정 완료. 향후 `feat_det` 추가 절감은 **DSP SIMD / 다운샘플 또는 격자 FAST** 경로 검토.
- [ ] **`[개선 여지]` `lidar2d.enable=1`의 `office1-2/3/4` 초기 정지 노이즈 (`odom_ate6` 소폭 상승):**
  - **현상:** OpenLORIS 14종 붕괴 `1→0`·`home1-3` −66% 달성했으나 초기 정지 구간의 ICP 노이즈가 `odom_ate6`에 유입(`options.md` 4.11.1).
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
  - `Features::depth` 공통 인터페이스 재사용, `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 1프레임 미터 초기화·삼각측량·BA 깊이/가상시차 잔차 연결(원거리/유리 반사 단안 폴백).
- [ ] **3D LiDAR ICP 외부 상대 포즈 Factor (`hw.lidar=3d`) 및 2D LiDAR Tightly-Coupled 확장(선택):**
  - 6×6 Hessian 정보 행렬 `Λ` 기반 `RelPoseCost` 확장; 필요 시 2D LiDAR 대표 에지 100~150점 `point-to-line` 잔차의 `ba_kernel.cpp` 직접 통합(256 KB IDM 내).
- [ ] **Full Global BA (`gba_kernel`) 4-DoF 경량화 및 FreeRTOS 실기 연동 (`dev_plan.md` 2.8절):**
  - 카메라 변수 6→4-DoF(roll/pitch 고정 또는 강한 중력 prior)로 Schur 행렬 44% 축소 검토, 실기 DDR Low-priority 태스크 연동.

---

## 3. 진행 중 단기 작업 (`handoff.md` §8 인계 우선순위)

- [ ] **`kf.decouple` 근본 수정 검토:** stereo UZH `forward_7` 붕괴(자유 KF 15→5 축소) 및 UGV 악화로 현행 UAV/stereo 프리셋은 `kf.decouple=0` 유지. 재도전 시 local BA 창 크기 기반 KF 조건 검토.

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
