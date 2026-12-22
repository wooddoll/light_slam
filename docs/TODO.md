# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션)은 SLAM 코어 범위 밖의 시스템 레벨 아이디어로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [x] **`[원인 규명 · 기각]` `reloc.lost=2` 서브맵 병합 후 `vi realign` 스케일 붕괴 (`vi.realign_lineage`, 2026-12-21):**
  - **검증 결과:** 계보별 강체 유지(`vi.realign_lineage=1`, `ctest` 7/7·바이트 동일)를 구현해 `cid_apartment1_3`에서 판정. `m7_robot_wheel.cfg`에서는 525 s 재위치 뒤 스케일 붕괴가 `0.248→0.579`로 완화됐으나 리셋(48회)을 막지 못했고, `ugv_wheel_imu_mono.cfg`에서는 리셋 `36→34`·cov `0.72→0.78` 개선 대신 두 계보 경계의 스케일 이음매가 GBA/루프에서 왜곡돼 `ate6 0.154→0.582 m`·FA `4→13` 악화 → **기본 `0` 유지(기각)**.
  - **추가 확인:** 최신 `ugv_wheel_imu_mono.cfg`에서는 `reloc.lost=2` 단독(`vi.realign_lineage=0`) 시 `cid_apartment1_3` 회귀가 발생하지 않음(`ugv_base`와 완전 동일: 리셋 36, `ate6 0.154 m`, FA `4/165`). 근본 해결은 7-DoF/Sim3 병합(`wip/merge-rigid-loop-correct`)으로 이관.
- [ ] **`[개선 여지]` `klt.revive=1`의 `cid_office_3` mono 스케일 표류:**
  - **현상:** 부활률 24–80%, `V1_03` 3.7× 고속화, `office1-4` `ate6` −41%로 큰 이득이나 `cid_office_3` mono에서 스케일 표류가 발생해 opt-in 유지(`4b57c16`).
  - **확인/개선:** 근거리(Close) 오부활 여부 점검 및 Far·Middle 우선 부활 적용(`dev_plan.md` 2.10절 연계).
- [x] **`[개선 완료 · opt-in]` `tri.floor_z=0.4` 일반화 → 경량 기하 바닥 필터 (`floor.filter=1`, 2026-12-21):**
  - **원인:** 고정 `tri.floor_z=0.4`가 OpenLORIS($h_c \approx 0.90\text{ m}$)에서 바닥 위 0.5 m 정상 물체까지 자르고, 반복 바닥점은 MIH에 남아 FA를 유발.
  - **해결:** `(T_base_imu * T_imu_cam0).z` 자동 $h_c$ 기반 `floor.filter=1` + `kfcull.cell_protect=1` 구현(아래 §2.1 참조). UGV 4종 파일럿(`sys.async=0`)에서 `cid_office_3` FA `10→3`(단독 `floor` `10→1`, 단독 `prot` `10→0`), 리셋 `1→0`, 4종 전수 `ate6`·`frame_ms` 개선.
- [x] **`[개선 완료 · opt-in]` `kfcull.cell_m=0.5` 루프 앵커 · 활성 공시 이웃 보호 (`kfcull.cell_protect=1`, 2026-12-21):**
  - `KeyFrame::loop_anchor` 및 현재 KF 활성 공시 이웃(`kf->covis.count(k)`) 보호 추가(`ctest` 7/7, 기본값 바이트 동일). `floor.filter=1`과 결합 시 `cid_office_3` 리셋 `1→0`·FA `10→3`·`rev90 0.378→0.230 m` 개선(UGV 16종 전체 채택 판정은 후속).
- [ ] **`[2026-12-21 g103~g105 판정]` 공식 기준선·P1 결과 요약 (`build_base_src/judge_g103.sh`, `judge_c1.sh`, `judge_kd2.sh`):**
  - g101→g103 바이트 불일치 원인: `3018f02` `fuse_neighbors`가 `kf->mps` 대신 스냅샷 `kf_pts`로 융합(되돌리면 동일 확인). 유지.
  - `kfcull.cell_keep_dt`(기본 0, 중복도·면적 퇴출 모두 보호): 계측 결과 IMU 간격은 면적 퇴출이 아니라 **중복도 퇴출**이 만든다(UAV 660·UGV 1,786회, local BA IMU 인자 탈락 3,807/949). 보호 시 탈락 442/114로 줄지만 UAV 리셋 8→11·`forward_7` `sdrift90` 17.7%, UGV `ate6` +8.5%, CID 섭동 10회 루프 FA 3.0%→2.7%·리셋 387→394로 **기각**(클린 FA 24→1은 분산). 중복도 퇴출이 IMU 인자를 끊는 결함 자체는 남아 있음.
  - `kf.decouple`: stereo UZH `forward_7` 붕괴(`sdrift90` 73%)는 KF 17→7/s로 local BA 자유 KF 15→5로 줄어 생기는 발산(GBA·루프·병합 꺼도 51.7%). stereo 프리셋은 `kf.decouple=0` 필요, UGV 적용은 리셋·RPE 악화로 기각. 근본 수정 후보: local BA 창 크기 기반 KF 조건.
  - `vi.gap_propagate=3`: UAV 섭동 100 붕괴 4→0·리셋 77→72, 단 `MH_03` `rpe1` p50 2.88→5.25%. 클린 무변화. 보류.
  - UAV 섭동 100 기준선(`uav_b_g103`) 붕괴 4건(V1_02 ×2, MH_05, V1_03) — 최우선 원인 분석 대상.
- [ ] **`[채택 보류]` UAV IMU 인자 시간 상한 및 상태 체인 복구 (2026-12-22):** 현행 `combo_b`에서 `cap=3 s, k=1, GP0`는 클린 MH_03/05를 개선했으나 V1_02 섭동 1건 붕괴. GP3와 정상 간격 재시작은 V1_02를 개선하지만 MH_03 섭동 RPE 회귀가 남았다. 프리셋 유지. 다음은 `MH_03/o0_s3`의 **동일 local BA 입력**으로 IMU 인자만 빼고 다시 풀어 KF 변위·거리 편향을 비교(대체 해는 지도에 적용하지 않음). 후보가 V1_02 및 MH_03 두 시드를 모두 통과할 때만 MH_05와 최종 섭동 100회로 넘어간다. [검증 보고서](../reports/uav_imu_gap_20261222.md)
- [ ] **`[개선 여지]` Sparse Stereo 잔여 과제 (`stereo.enable=1`, `handoff.md` §8):**
  - **현상:** mono 대비 EuRoC `ate6` ×0.36·리셋 `9→2`로 큰 이득이나, 남은 섭동 리셋 57건이 전부 `V2_03`에 집중, `MH_05` coverage `0.93→0.77` 하락, KF 비용 `stereo_ms` ~65 ms 과다.
  - **확인/개선:** `V2_03`·`MH_05` 원인 분석, `stereo_ms` 단축, `stereo.new_max`·`stereo.ba` 전체 A/B.
- [ ] **`[개선 여지]` `lidar2d.enable=1`의 `office1-2/3/4` 초기 정지 노이즈 (`odom_ate6` 소폭 상승):**
  - **현상:** OpenLORIS 14종 붕괴 `1→0`·`home1-3` −66% 달성했으나 초기 정지 구간의 ICP 노이즈가 `odom_ate6`에 유입(`options.md` 4.11.1).
  - **확인/개선:** ZUPT 정지 구간에서 2D ICP 포즈 주입 억제 및 문턱/카펫 통과 시 IMU pitch/roll 급변 바닥 스캔 게이트 보강(`dev_plan.md` 2.7절).
- [ ] **`[개선 여지]` `sys.async` 비동기 백엔드 지연 시 정확도 하락 (`sim_ms=150`):**
  - **현상:** hand-over 수정 후에도 150 ms 지연 모의에서 Robot 16 `sim3` `0.073→0.185` 악화(`reports/M7.md` 8.13절).
  - **확인/개선:** 백엔드 연산 추가 단축 후, 실기 20 Hz 페이싱 + 비블로킹 KF 큐 환경에서 재판정.
- [x] **`[개선 완료 · opt-in]` `wheel.rel` 동적 슬립·회전 분산 (`wheel.rel_adapt`) 및 창 내 multi-hop (`wheel.rel_span`, 2026-12-21):**
  - `optimizer.cpp` `KWheelRel`에 `wheel_gyro_delta` `max_dw`/`mean_dw` 슬립 하드 게이트 + 시각-휠 극단 불일치 차단 + 회전량/슬립 비례 동적 분산(`wheel.rel_rot_k`) + 슬립 없는 연속 구간 `wheel.rel_span` multi-hop 팩터 추가(`ctest` 7/7, 바이트 동일).
  - UGV 4종 파일럿(`sys.async=0`): `w_span4`(`sigma0=0.015, sigma_k=0.02, span=4`)에서 `vi realign` `8→3`(−63%), **`cid_office_3` 리셋 `1→0`·`rpe10 −33%`·루프 FA `10/143→0/147`**, `home1-3` `ate6 0.199→0.159 m`·`scale 1.193→1.079` 달성(단 `home1-3` 리셋 `0→3`·`cafe1-2` `sdrift90 27.8→32.8%` → `span=2`/sigma 튜닝 및 UGV 16종 전체 판정 후속).
- [x] **`[구현 완료 · opt-in]` 5-DoF(Sim3-gravity) 서브맵 병합 (`submap.merge_sim3=1`, 2026-12-21):**
  - `Map::transform_sim3()` + `try_merge_submaps()` 3D–3D 접합 inlier 깊이비 중앙값(`s ∈ [0.4, 2.5]`, `MAD ≤ 0.25`)으로 옛 서브맵을 활성 맵 스케일에 맞춰 단일 스케일 통합(`ctest` 7/7, `test_merge_sim3`, 바이트 동일).
  - `cid_apartment1_3` A/B(`sys.async=0`): 4회 병합 모두 `scale = 0.78~0.87`로 수축 불일치 포착. `sweep_20261221` 16종 전체 검증에서 **UAV `combo_b`(#1) 및 UGV `rl2_sim3m`(#1: 리셋 `43→40`, `rev90 −59%`, FA `14→10`)으로 양쪽 공식 프리셋 채택**(`results/M7/sweep_20261221_report.md`).
- [ ] **`[예상 외 결과 / 버그 의심 · 낮은 우선순위]` 이론과 어긋난 기각 옵션 원인 점검:**
  - `front.grav_brief`(EuRoC 루프 −68% 급감: 회전각 부호/좌표계 변환 버그 여부), `klt.pred_distort`(로봇 ATE4 `0.177→0.201` 악화: KB4 왜곡 투영 좌표계 불일치 여부), `ba.point=invdepth`(robot 리셋 `32→56`: host 선택·노이즈 민감도).

---

## 2. `dev_plan.md` 기반 신규 · 미구현 핵심 과제

### 2.1 거리 대역별 점 관리 · 다중 Descriptor · 바닥 필터 · 휠 슬립 (`dev_plan.md` 2.10절)
- [x] **점당 다중 Descriptor 각도 + 거리 다양성 & `LOST` 쿼리 피라미드 확대 (공통: MAV + 로봇, 2026-12-21 기본 `0` opt-in 구현):**
  - `map.desc_dist_ratio`(기본 `0`, `> 1.0` 시 `Map::add_descriptor`/`Map::replace` 교체 규칙 및 `MapPoint::distance` 1~2개 선택 기준에 로그 거리 비 `|log(d_i / d_j)|` 반영) + `reloc.query_levels`(기본 `0`, `LOST`/Kidnap 쿼리 프레임에서만 `level_step=1`로 6~8레벨 추출해 MIH + PnP 질의).
  - 검증: `ctest` 7/7 통과, `V1_01_easy` 기본값 바이트 동일 확인. `sweep_20261221` UAV 16종에서 `combo_b`(#1: `map.desc_dist_ratio=1.8` + `reloc.query_levels=8` + `kfcull.cell_protect=1` + `submap.merge_sim3=1`, 리셋 `6→5`, `ate6 −20.8%`, `ms −27.4%`, FA `0/264`)로 **`uav_imu_mono.cfg` 채택**; UGV는 opt-in 유지.
- [x] **경량 기하 바닥 필터 (지상 로봇 전용, 2026-12-21 기본 `0` opt-in 구현):**
  - `floor.filter=1`, `floor.cam_height`(0 = `(T_base_imu * T_imu_cam0).z` 자동), `floor.margin=0.15`, `floor.tol=0.10`: 바닥 아래(`z < cam_z - h_c - margin`) 반사·오추적 점 즉시 폐기 + 바닥 근처(`|z - (cam_z - h_c)| < tol`) 점 `MapPoint::is_floor`로 표시해 MIH 색인·`match_neighborhood`·다중 descriptor에서 제외. UGV 4종 파일럿(`ugv_both`, `kfcull.cell_protect=1` 결합): 리셋 `1→0`, FA `10→3`(max err `0.806→0.366 m`), `cafe1-2` `ate6 −14.6%`, `home1-3` `ate6 −9.0%`, `office1-4` `ate6 −10.0%`, `frame_ms −20~29%`.
- [x] **휠 슬립 구간 자동 감지 및 동적 가중치 (지상 로봇 전용, 2026-12-21 기본 `0` opt-in 구현):**
  - `wheel.rel_adapt=1`, `wheel.rel_rot_k=0.08`, `wheel.rel_span`(multi-hop): `|wz_wheel - wz_gyro|`(`max_dw`/`mean_dw`) + 시각-휠 단기 변위 불일치 슬립 게이트 및 회전량·슬립 비례 동적 분산 적용(상세 결과 위 §1 참조).

### 2.2 다중 센서 & DSP 백엔드 확장 (`dev_plan.md` 2.7~2.8절)
- [ ] **ToF / RGB-D 깊이 주입 (`hw.depth=tof|rgbd`):**
  - `Features::depth` 공통 인터페이스 재사용, `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 1프레임 미터 초기화·삼각측량·BA 깊이/가상시차 잔차 연결(원거리/유리 반사 단안 폴백).
- [ ] **3D LiDAR ICP 외부 상대 포즈 Factor (`hw.lidar=3d`) 및 2D LiDAR Tightly-Coupled 확장(선택):**
  - 6×6 Hessian 정보 행렬 `Λ` 기반 `RelPoseCost` 확장; 필요 시 2D LiDAR 대표 에지 100~150점 `point-to-line` 잔차의 `ba_kernel.cpp` 직접 통합(256 KB IDM 내).
- [ ] **Full Global BA (`gba_kernel`) 4-DoF 경량화 및 FreeRTOS 실기 연동 (`dev_plan.md` 2.8절):**
  - 카메라 변수 6→4-DoF(roll/pitch 고정 또는 강한 중력 prior)로 Schur 행렬 44% 축소 검토, 실기 DDR Low-priority 태스크 연동.

---

## 3. 진행 중 단기 작업 (`handoff.md` §8 인계 우선순위)

- [ ] **`kf.decouple` 전 프리셋 확대 판정:** `m7_euroc.cfg`/`m7_uzh.cfg` 채택에 이어 OpenLORIS·stereo·섭동 100 전체 판정(`judge_dc.sh`, `dc_cmp.py`) 및 stereo 전용 엄격 조건 검토.
- [ ] **KLT + BRIEF 관측 결합 A/B:** 같은 맵포인트에 대해 KLT 서브픽셀 위치 우선 사용 여부 판정.
- [ ] **지역 KF 수 상한:** `update_local_map()`이 직접 관측 KF를 전부 넣는 구조에 상한 검토(`fuse_neighbors` 프로파일 선행).
- [ ] **(조건부) 평면 주행 중력 soft prior:** roll/pitch 드리프트나 `ba_z`–중력 공선성이 확인될 때만 구현.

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
