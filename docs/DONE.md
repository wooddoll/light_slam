# DONE (`light_slam` 완료 아카이브)

`docs/TODO.md`에서 완료(`✅` / `[x]`)된 마일스톤(M0~M7), 후속 최적화/확장, Ablation, 기각 판정 기록을 옮겨 보관한다.
진행 중인 할 일과 완료 항목 중 버그 의심·개선 여지 재검증 대상은 [`docs/TODO.md`](TODO.md)에서 관리한다.

---

## M7 후속 완료 과제 (2026-12-13 ~ 2026-12-25)

### IMU Reset 복구(P1–P5) 검증 및 `P2.1` soft `bg` 이월 채택 (`bed1fde`, 2026-12-25)
- [x] **`vi.reset_carry=1`, `vi.reset_carry_bg_sigma=0.005`, `vi.realign_lineage=1` → `config/uav_imu_mono.cfg` 채택** ([`docs/reset_imu.md` §18](reset_imu.md)):
  - **UAV 클린 16종 (`results/runs/rec_combo_20261225/clean16/`):** 16/16 `carry=0, merge=0`, 기존 기준선(`results/M7/judge_gap_rec_20261224_report.md`)과 소수점 4자리까지 일치(`resets=6`, `cov=0.950`, `rpe1 gm=3.49%`, `rpe5 gm=2.37%`, `ate6 gm=0.1037 m`, `ate6_se3 gm=0.1675 m`, `rev90 gm=0.101 m`; `V2_03_difficult`·`indoor_forward_6` 바이트 동일).
  - **UAV 섭동 50회 (`results/runs/rec_combo_20261225/perturb50/`, 5종×5 offset×seed 1,2, 5% drop):** 비발동 42/50 `carry=0, merge=0`(`V203_o1_s1`·`o2_s1` 바이트 동일). 발동 8/50(전부 `V2_03_difficult`): `ate6` `0.1520→0.1066 m`(**−29.8%**, 7W/1T/0L), `ate6_se3` `0.1823→0.1464 m`(**−19.7%**, 7W/1T/0L), `rev_t90` `0.3254→0.1685 m`(**−48.2%**, 7W/1T/0L), `rpe1_t50` `4.70→4.13%`(−12.1%, 5W/1T/2L), `rpe5_t50` `2.93→2.34%`(−20.1%, 5W/1T/2L), `reset 24→24`. 전체 50회: 붕괴 `0→0`, reset `38(17)→38(17)`, `rpe1 p50/p90 3.90/15.07→3.87/13.50%`, `ate6_se3 p50 0.143→0.137 m`, `rev90 p50 0.190→0.170 m`.
  - **수렴 속도 (`V2_03/o0_s1`, `LS_BA_IMU_SHADOW`):** `base`는 `strict GT K=3` 미달성(`>25 s`, +15 s `dba_eff=0.751 / dv_GT=0.267 / dbg=0.0110 / scale=1.058`) → `P2.1` 하드 고정은 **`23.40 s`**(+15 s `0.235 / 0.048 / 0.0027 / 1.015`). `bg_sigma=0.005`로 완화해 하드 고정 `o1_s2` 회귀(`0.187→0.262 m`)를 `0.160 m`로 해소. `timer15` 제거는 `V203_o0_s1` `reset 3→4`·`rev90 0.135→0.457 m`로 기각해 유지.
  - **계측 보완 (`P5` + `Σ_ba` + `strict+scale K=3`):** `events.log`에 `vi gap rec trigger at <t>: <tag>`(`gap`, `post_gap`, `reloc_lost`, `reloc_prev`) 추가, `LS_BA_IMU_SHADOW`에 envelope `LDL^T` 기반 `sig_ba_x/y/z/norm` 출력 추가(off 시 무오버헤드), `tools/gap_gt_check.py`에 `|log(s)| < 0.03` 결합 `strict+scale K=3` 추가(`p1_005_nob20` `4/9→2/9` 교정).
  - **기각·보류:** P1 단항 `KBiasPrior`/이항 `KBiasRW`(기각: `MH03_o3_s2` `rpe1 2.76→6.14~7.12%`, `scale 0.921~0.923`, `V203` reset `3→4~5`), P2.2 `bg+ba+g`·3 s 이전 KF·`reset_carry_rec=1`(기각: `cond 26→131`, tilt `4.46°→7.39°`, `ba_gt 1.58~1.91`), P3 `Σ_ba` 경계 가중치(보류·덤프만 유지: `axis ≤2σ` 커버리지 `34.1%` 과신, `notimer` `indoor_forward_6` `rpe1 2.96→4.52~6.21%`, `k=12 cap15` `P2.1` 단독 대비 열세, `wa3` `MH05` reset `0→1`), P4 `kfcull.local_keep_dt=1.0`(기각: `MH03_o0_s3` reset `0→2`, `rpe1 3.03→7.01%`). 실험용 플래그 전부 제거, Docker `ctest` 7/7 통과.
  - **미검증 범위:** 섭동 seed 3·4(추가 50회), UGV(`ugv_wheel_imu_mono.cfg`), `uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg`는 `TODO.md`에 남김.

### 단기 A/B 배치 검증 (`sweep_20261222_ab`, 240 runs, `results/M7/sweep_20261222_ab_report.md`, 2026-12-22)
- [x] **KLT + BRIEF 관측 결합 A/B** (`klt.obs_prefer=2/4`, 기본 `0` 기각): `klt == 1` KF 프레임(`gftt.keep_tracks=0`)에서 BRIEF 매칭 맵포인트가 KLT inlier와 `≤ px` 이내일 때 KLT 서브픽셀 좌표로 치환(`ctest` 7/7, 기본 `0` 바이트 동일). UAV 16종 `klt_obs2` `ate6 0.1026→0.1143 m`·`kf_ate6 0.0550→0.0763 m`(score `1.080`), `klt_obs4` 리셋 `5→9`(score `1.316`); UGV 16종 `klt_obs2` 붕괴 `0→1`·리셋 `40→47`, `klt_obs4` 리셋 `40→43`·`rev90 0.110→0.361 m`·FA `10→19` → **기각(기본 `0` 유지)**.
- [x] **`update_local_map()` 지역 KF 수 상한 및 `fuse.second_nbrs=2` A/B** (`track.local_kf_cap=30/50/80`, 기본 `0` 기각): 선행 프로파일에서 UAV `indoor_forward_7` `n_local_kf` p50/p90/max `181/385/506`·`fuse_ms` p90 `128 ms` 확인 후 1차 공시 KF 포함 상한 구현(`ctest` 7/7, 기본 `0` 바이트 동일). UAV 16종 `lkf30/50/80` 모두 리셋 `5→6~7`·`ate6` 악화·`ms p50` 무개선(score `1.084~1.140`), `fuse2` 리셋 `5→8`(score `1.194`), UGV `lkf30` 리셋 `40→51`·`rev90 0.110→0.375 m`(score `1.567`) → **기각(기본 `0` 유지)**.
- [x] **(조건부) 평면 주행 중력 soft prior 진단 → 구현 불필요 종료:** `sweep_20261221` UGV 16종 `vi check` 분석 결과 중력 오차 `p50 0.08–0.37°`·`p90 0.18–0.80°`, `|ba_z| ≤ 0.23 m/s²`로 roll/pitch 드리프트 및 `ba_z`–중력 공선성 미관측.
- [x] **Gap/재위치 한정 `ba` 복구 게이트 (`vi.gap_propagate=3, vi.ba_bnd_wa_k=20, vi.ba_gap_rec_s=15`, `results/M7/judge_gap_rec_20261224_report.md`, 2026-12-24) → `config/uav_imu_mono.cfg` 채택:** `vi_propagate` gap 및 `LOST` 재위치 직후 15초 동안만 고정 선행 KF 경계 `ba` random walk를 20배 완화(`vi.ba_bnd_wa_k=20`)하고 정상 주행 중에는 `acc_w=3e-3`을 유지(`ctest` 7/7 통과). **UAV 섭동 100회(200 runs):** 붕괴 **`3 → 0`**(`V1_02` 최악 `sdrift90 41.8→5.5%`, `MH_05 23.6→6.1%`), 리셋 `74(36) → 72(33)`(`V1_03 6→2`), `MH_03` RPE p50 `2.87→2.95%`(p90 `5.34→4.99%`, ATE `0.040→0.033 m`), 전체 중앙값 `rpe1 4.32→4.22%` / `p90 8.39→7.71%` / `ate6_se3 0.152→0.144 m`, 루프 FA율 `1.81→1.76%`. **UAV 클린 16종(32 runs):** **16/16 바이트 동일**(회귀 0) → `uav_imu_mono.cfg` 공식 채택.
- [x] **Local BA IMU Shadow 대조 및 `ba` 수렴 가속(`vi.ba_acc_w_k`, `vi.ba_bnd_wa_k`) 전체 판정 (`results/M7/judge_ba_accw_20261223_report.md`, 2026-12-23) → 기본 `1.0` 유지(기각):** `LS_BA_IMU_SHADOW`로 동일 local BA 입력에서 IMU 인자 유무를 대조해 `MH_03` 거리 과대추정(+5.1%)의 직접 원인이 **미수렴 `ba`(GT 대비 `0.15 m/s²` 오차) + 고정 선행 경계 `acc_w=3e-3`로 인한 15~40초 수렴 지연**임을 규명(`MH_03/o0_s3`, `o3_s2` `imu − no-IMU = +1.38~+1.60%`, 원시 IMU GT 적분 `+1.42%`와 일치). 파일럿 30회에서 `vi.ba_acc_w_k=10`(`1a_w10`)·`vi.ba_bnd_wa_k=20`(`1b_b20`)은 `MH_03`/`MH_05`/`V1_02`를 크게 개선(`MH_03` 클린 `rpe1 6.47→2.57%`)했으나, 전체 클린 32종(96 runs)에서 저여기 구간의 `ba`–스케일 공선성으로 **UAV**(`1a_w10` 붕괴 `0→1`·리셋 `5→8`·`rpe1 3.44→3.74%`, `1b_b20` 리셋 `5→7`·`rpe1 3.44→3.66%`·`indoor_forward_6` `0.185→1.554 m`) 및 **UGV**(`1a_w10` 붕괴 `0→1`·리셋 `40→53`·FA `10→45`, `1b_b20` 붕괴 `0→1`·리셋 `40→45`·FA `10→19`) 모두 악화 → **기각(기본 `1.0` 유지, 프리셋 미변경)**.
- [x] **OpenLORIS 14종 KB4 원형 렌즈 마스크 재평가 (`cam.kb4_max_r`, `cam.kb4_max_fov_deg`, `sweep_20261223_openloris_mask` · `sweep_20261223_fov`, `results/M7/sweep_20261223_openloris_mask_report.md` · `results/M7/sweep_20261223_fov_report.md`, 2026-12-23) → 기본 `0` 유지(기각):** T265 렌즈 홀더 경계(`165°–170°`, `r ≈ 388–395 px`, `tools/draw_fov_circles.py` 실측) 제외용 KB4 원형 마스크를 구현(`ctest` 7/7, `office1-3` 바이트 동일). 1차(`m128`/`m122`/`m115` + OpenLORIS 악화 옵션 16종)는 `border` 중복 차감으로 정상 외곽까지 잘려 악화. `border` 차감 제거 후 `cam.kb4_max_fov_deg=165/170/160` 재검증에서 `fov165`는 붕괴 `0`(`cafe1-2` `0.260→0.245 m`/`sdrift90 27.7%`, `cov 0.876→0.880`, `rpe5 5.42→5.36%`, 루프 `0/19→0/24`)을 달성했으나 `home1-3`/`cafe1-1` 리셋 증가(`6→9`, `ate6 0.0544→0.0656 m`)로 기본 `0` 유지.
- [x] **KB4 유효 영역·점 분포·시각 잔차·패치 샘플링 통합 재평가 (`roi_grid_*`, 2026-12-23) → 모두 기본 `0` 유지(기각):**
  - **BA 유효 원 8×6 격자:** OpenLORIS 14종 `ba.grid_valid_roi=1`은 165° 마스크 단독과 리셋 `9`가 같고(기준 `6`), ATE `0.0656→0.0627 m`·RPE5 `5.36→5.22%` 일부 개선만 있어 기각.
  - **GFTT 유효 원 격자:** 완전 균등 배분은 리셋 `6→5`, RPE5 `5.42→4.21%` 이득이나 `cafe1-2 sdrift90 36.2%` 붕괴. 혼합 `0.10`은 4종에서는 버텼지만 OpenLORIS 14종에서 리셋 `9`, 붕괴 1(`office1-3` coverage `0`), `0.12/0.15/0.20`부터 `cafe1-2`가 즉시 무너진다. 응답 순 + 셀 상한 적응형도 `0.10/1.0` 모두 `cafe1-2 sdrift90 33.4/32.6%`, `0.10`은 `office1-3` 리셋 1로 기각.
  - **FoV 경계 재확인:** 판별 4종 baseline/165°/168°/170°/172° 리셋은 `3/5/6/3/3`. 170°·172°는 리셋을 되찾았지만 `home1-3` ATE `0.199→0.295/0.312 m`, `cafe1-2 sdrift90 27.8→32.6/33.7%`로 실패.
  - **KB4 외곽 Jacobian 관측 가중치:** `origin/exp/kb4-periphery-weighting`에서 `cam.kb4_obs_weight` 구현·성능 시험 후 기각. 이 방식은 외곽 점을 제거하지 않고 residual/outlier sigma만 키우지만 기준 성능보다 못했다(브랜치 미병합).
  - **Unit-ray spherical residual:** `cam.kb4_spherical_residual=1` 4종에서 `cafe1-2 sdrift90 27.8→34.1%`, `home1-3` 리셋 `0→1`·ATE `0.199→0.265 m`, `office1-3` ATE `0.021→0.044 m`; `office1-1` 리셋 `3→0`의 정확도는 ATE `0.0049→0.0553 m`로 악화해 기각.
  - **KB4 BRIEF patch sampling:** pinhole 31×31 패치의 256쌍을 KB4 원시 영상으로 역투영해 샘플했으나 `home1-3` 리셋 `0→4`, `office1-3` coverage `0.56→0`, `cafe1-2 sdrift90 27.8→32.8%`, `orb_ms 16→36 ms`; descriptor seed도 3종에서 감소해 기각.
  - **종합:** 외곽 반사광 제거, 강제 균일 분포, 외곽 하향 가중, 각도 잔차, 왜곡 보정 descriptor 패치 모두 기준선보다 못했다. T265 기준선은 반사광 후보와 고응답 외곽점 중 최종 KLT/pose/BA가 살아남는 조합을 내부적으로 쓰며, 외곽을 더 적극적으로 바꾸면 스케일 관측성과 초기화 안정성이 깨진다. 모든 옵션은 기본 `0`; `office1-3` OFF 재검증의 `traj/kf/map/state/events`는 baseline과 바이트 동일, CTest 7/7.
- [x] **현행 `uav_imu_mono.cfg` 기준 `klt.revive=0` 검증 (`sweep_20261223_uav_rev0`, 16 runs, `results/M7/sweep_20261223_uav_rev0_report.md`, 2026-12-23):** `klt.revive=0` 시 리셋 `5→6`, `ate6 0.1026→0.1124 m`, FA `0→5`, `ms p50 14.8→23.9 ms`(+61.5%) 악화 → UAV는 `klt.revive=1 + map.close_ratio=0.3` 유지 확정.
- [x] **UGV 16종 `klt.revive=1` + Close 제외 검증 (`sweep_20261222_revive`, 80 runs, `results/M7/sweep_20261222_revive_report.md`, 2026-12-22) → UGV 기본 `0` 유지(기각):** `map.close_ratio=0.3/0.4/0.5` 결합 시 `cid_office_3` 스케일 표류(`sdrift90 9.10→3.65~4.88%`, `ate6 0.238→0.166~0.193 m`)는 해소됐으나, UGV 16종 전체에서 `rev1`/`r03`/`r04`는 `cafe1-2` 붕괴 1건(`sdrift90 34.0–34.8%`), `r05`/`r04_m06`은 리셋 `40→48/50`·`ate6`·`rev90` 악화(score `1.473`/`1.505`)로 UGV는 `klt.revive=0` 유지(UAV는 `klt.revive=1` + `map.close_ratio=0.3` 채택 완료).
- [x] **UGV 16종 12/22 수정분 재검증 (`floor_fix`, `wrel_sp2`, `floor_wsp2`) → 기본 프리셋 미반영(opt-in 유지):** `floor.filter=1 + kfcull.cell_protect=1`(`27abaf7`·`57248c4` 반영 후) 리셋 `40→46`·`ate6 0.0635→0.0673 m`·`rev90 0.110→0.439 m`·FA `10→15`(score `1.413`), `wrel_sp2` 붕괴 `0→1`·리셋 `40→48`(score `1.494`), `floor_wsp2` 리셋 `40→51`·FA `10→17`(score `1.623`)으로 현행 `ugv_wheel_imu_mono.cfg` 기준선 유지.

### UAV/UGV 고도화 · 바닥 필터 · 휠 슬립 · Sim3 병합 (2026-12-21)
- [x] **5-DoF(Sim3-gravity) 서브맵 병합** (`submap.merge_sim3=1`, `7c9623c`, 2026-12-21): `Map::transform_sim3()` + `try_merge_submaps()` 3D–3D 접합 inlier 깊이비 중앙값(`s ∈ [0.4, 2.5]`, `MAD ≤ 0.25`)으로 옛 서브맵을 활성 맵 스케일에 맞춰 단일 스케일 통합(`ctest` 7/7, `test_merge_sim3`, 바이트 동일). `cid_apartment1_3` 4회 병합 모두 `scale = 0.78~0.87` 수축 불일치 포착. `sweep_20261221` 16종 전체 검증에서 **UAV `combo_b`(#1) 및 UGV `rl2_sim3m`(#1: 리셋 `43→40`, `rev90 −59%`, FA `14→10`)으로 양쪽 공식 프리셋 채택**(`results/M7/sweep_20261221_report.md`).
- [x] **점당 다중 Descriptor 각도 + 거리 다양성 & `LOST` 쿼리 피라미드 확대** (`map.desc_dist_ratio`, `reloc.query_levels`, `34e1e3b`, 2026-12-21): `Map::add_descriptor`/`Map::replace` 교체 규칙 및 `MapPoint::distance` 1~2개 선택 기준에 로그 거리 비 `|log(d_i / d_j)|` 반영 + `LOST`/Kidnap 쿼리 프레임 전용 `level_step=1` 6~8레벨 추출(`ctest` 7/7, 기본 `0` 바이트 동일). `sweep_20261221` UAV 16종 `combo_b`(#1: `map.desc_dist_ratio=1.8`, `reloc.query_levels=8`, `kfcull.cell_protect=1`, `submap.merge_sim3=1`, 리셋 `6→5`, `ate6 −20.8%`, `ms −27.4%`, FA `0/264`)로 **`uav_imu_mono.cfg` 채택**; UGV는 opt-in 유지.
- [x] **`kfcull.cell_m=0.5` 루프 앵커 · 활성 공시 이웃 보호** (`kfcull.cell_protect=1`, `d8f89db`, 2026-12-21): `KeyFrame::loop_anchor` 및 현재 KF 활성 공시 이웃(`kf->covis.count(k)`) 보호 추가(`ctest` 7/7, 기본 `0` 바이트 동일). UAV `combo_b`로 **`uav_imu_mono.cfg` 채택**; UGV 4종 파일럿에서 `floor.filter=1`과 결합 시 `cid_office_3` 리셋 `1→0`·FA `10→3`·`rev90 0.378→0.230 m` 개선(UGV 16종 채택 판정은 `TODO.md` 이관).
- [x] **`tri.floor_z=0.4` 일반화 → 경량 기하 바닥 필터** (`floor.filter=1`, `d8f89db`, 2026-12-21): 고정 `tri.floor_z=0.4`가 OpenLORIS($h_c \approx 0.90\text{ m}$)에서 정상 물체까지 자르고 반복 바닥점이 MIH에 남아 FA를 유발하던 문제를 해결. `(T_base_imu * T_imu_cam0).z` 자동 $h_c$ 기반 반사·오추적 점 폐기(`floor.margin=0.15`) + 바닥 근처(`floor.tol=0.10`) `MapPoint::is_floor` MIH·`match_neighborhood` 격리(기본 `0` opt-in). UGV 4종 파일럿(`ugv_both`, `kfcull.cell_protect=1` 결합): 리셋 `1→0`, FA `10→3`(max err `0.806→0.366 m`), `cafe1-2` `ate6 −14.6%`, `home1-3 −9.0%`, `office1-4 −10.0%`, `frame_ms −20~29%`(UGV 16종 재판정은 `TODO.md` 이관).
- [x] **`wheel.rel` 동적 슬립·회전 분산 및 창 내 multi-hop** (`wheel.rel_adapt=1`, `wheel.rel_rot_k=0.08`, `wheel.rel_span`, `dec2828`, 2026-12-21): `optimizer.cpp` `KWheelRel`에 `|wz_wheel - wz_gyro|`(`max_dw`/`mean_dw`) 슬립 하드 게이트 + 시각-휠 극단 불일치 차단 + 회전량/슬립 비례 동적 분산 + 슬립 없는 연속 구간 multi-hop 팩터 추가(`ctest` 7/7, 기본 `0` 바이트 동일). UGV 4종 파일럿(`w_span4`, `sys.async=0`): `vi realign` `8→3`(−63%), `cid_office_3` 리셋 `1→0`·`rpe10 −33%`·FA `10/143→0/147`, `home1-3` `ate6 0.199→0.159 m`·`scale 1.193→1.079` 달성(`span=2`/sigma 튜닝 및 UGV 16종 판정은 `TODO.md` 이관).
- [x] **`reloc.lost=2` 서브맵 병합 후 `vi realign` 스케일 붕괴 원인 규명 · 계보 한정 `vi_apply` 기각** (`vi.realign_lineage`, `adbc75d`, 2026-12-21): 계보별 강체 유지(`vi.realign_lineage=1`, `ctest` 7/7·바이트 동일)를 `cid_apartment1_3`에서 판정한 결과, `ugv_wheel_imu_mono.cfg`에서 두 계보 경계 스케일 이음매가 GBA/루프에서 왜곡돼 `ate6 0.154→0.582 m`·FA `4→13` 악화 → **기본 `0` 기각**. 최신 `ugv_wheel_imu_mono.cfg`에서는 `reloc.lost=2` 단독 회귀 없음 확인, 근본 해결은 `submap.merge_sim3=1` 채택 및 `wip/merge-rigid-loop-correct`로 이관. *(2026-12-25 업데이트: UAV에서는 `submap.merge_sim3=1`·`vi.reset_carry=1`·`bg_sigma=0.005`와 결합해 `uav_imu_mono.cfg`에 채택 완료, `bed1fde` — UGV는 미검증.)*

### 실시간 · DSP · 프론트엔드 · 백엔드
- [x] **KB4 왜곡 LUT** (`cam.kb4_lut`, `reports/M7.md` 8.7절): 4 KB float32 `theta(td)` LUT + 1-step branchless Newton 보정 (`test_m7` `kb4_lut_err=1.66e-8 px`). `office1-4` 정확도 동일(`ate6 0.041 m`), `total_ms` p50 −4.4% / p90 −9.8% (**PASS**, 기본 `0` opt-in 유지)
- [x] **BA Powell Dogleg** (`ba.dogleg`, `reports/M7.md` 8.7절·8.20절): 버그 3개 수정 + 전체 공간 정석 구현(`ba.dogleg=2`) + shadow 비교 완료. LM 대비 이득 없음 → **기각(기본 `0` LM 유지)**
- [x] **추적·매핑 경로 비동기 분리 1차 및 hand-over 수정** (`sys.async`, `run_seq_g75`, `reports/M7.md` 8.7절·8.13절): `thread_local` Arena + 스냅샷 KLT + 백그라운드 KF 스레드 + 상대포즈 hand-over 수정. `sim_ms=150`에서 Robot 16 `sim3` 악화(`0.073→0.185`)로 **기본 `0` 동기 유지** (`sys.async_defer` 기각; 실기 20 Hz 페이싱 재검증은 `TODO.md` 이관)
- [x] **VI 초기화 움직임 게이트 및 잠정 스케일** (`vi.init_excite`, `vi.scale_prov`, `run_seq_g77`~`g79`, `reports/M7.md` 8.14절·8.22절): `vi.init_excite` 결함 2개 수정 후 EuRoC 이득·robot 악화로 `실험적`(기본 `0`). `vi.scale_prov`도 `실험적`(기본 `0`)
- [x] **휠-자이로 상대 위치 제약 + 추적 예측 1차** (`wheel.rel`, `track.wheel_pred`, `run_seq_g80w`, `reports/M7.md` 8.16절): Robot 16 리셋 `50→45`·`rpe5` `5.47→5.17%`, `rpe1`/`home1-4` 악화로 `실험적`(기본 `0`, 강도·슬립 후속은 `TODO.md` 이관)
- [x] **휠 스케일 보정 진단** (`LS_WHEEL_DEBUG`, `tools/wheel_check.py`, `run_seq_g82`, `reports/M7.md` 8.17절): 미끄러짐 2% 이하 확인. `wheel.calib_scale`이 시각 스케일 드리프트를 따라가는 현상 확인 → `m7_robot_wheel.cfg`에서 `0`으로 변경(Robot 16 `rpe5` `5.47→4.99%`, 리셋 `50→32`)
- [x] **`ba.point` / `track.svo_align` 같은 바이너리 재판정** (`run_seq_g82`, `reports/M7.md` 8.18~8.19절): `ba.point`는 IDM 비슷하나 robot 리셋 `32→56`으로 `xyz` 유지. `svo_align=2`는 EuRoC `rpe5` ×0.92만 → opt-in 유지
- [x] **자체 `float32` Full Global BA** (`loop.gba=1`, `slam/kernel/gba_kernel.{h,cpp}`, `fb2e63c`, 2026-12-17): Matrix-Free Streaming Schur + 6×6 Schur-Jacobi PCG, Ceres 대비 4.1–6.2× 고속화, 무점프 4-DoF commit (`기본 0 opt-in`)
- [x] **KLT 탈락 랜드마크 부활** (`klt.revive=1`, `4b57c16`, 2026-12-17): `last-KF` 피라미드 예측 부활(부활률 24–80%), KF −5~−14%, `V1_03` 3.7× 고속화 (`기본 0 opt-in`, `cid_office_3` 표류 개선은 `TODO.md` 이관)
- [x] **`Config` 선언적 의존성 · `hw.*` HW 구성 키** (`8753d55`, 2026-12-17): `hw.{camera,imu,wheel,depth,lidar}` + `requires()`/`ignored_when()`/`validate()`
- [x] **`kf.decouple` 조건 보강 및 `m7_euroc.cfg`/`m7_uzh.cfg` 채택** (`kf.dc_max_s=0.3`, `kf.dc_min_cells=20`, 2026-12-19): 클린 EuRoC 11 총 KF −31.5%·`ate6` −16.6%, 섭동 25 리셋 `40→38`, UZH `forward_6` 2.0× 고속화 (전 프리셋 확대 판정은 `TODO.md` 이관)
- [x] **IMU 체인 끊김 1차 점검·복구 옵션 구현 및 2차 정교화 판정** (`vi.gap_propagate=2/3`, `vi.ba_acc_dt_k`, `vi.ba_acc_gap_k`, `9186b66` · 2026-12-20): `m7_euroc.cfg`(`kf.dc_max_s=0.3`) 기준 클린 EuRoC 11 체인 단절 0건, 섭동 25회 16/25 run(23건) 확인. 갭 뒤 첫 정상 구간 포즈·사전적분 기반 정확한 초기 속도 역산(`vi.gap_propagate=3`) 및 갭 직후 국소 완화(`vi.ba_acc_gap_k`) 구현·검증 완료(`ctest` 7/7, 기본값 바이트 동일). `gp3`는 클린 11 바이트 동일(저조도 회귀 0), 섭동 25회 붕괴 0·리셋 `38→36`·최악 `max_ate6` `0.656→0.420 m`(−36%)·`V1_02` −13.7% 달성(단 MH에서 `vi.ba` 복구로 `acc_k=5` 과신 `rpe1 3.88→4.37%` 소폭 상승해 기본 `0` opt-in 유지; `gp3+gap_k=5`는 `MH_03` `rpe1` 개선이나 `MH_05` 최악 `1.038 m` 상승으로 기본 `0` 유지)
- [x] **15-DoF IMU 인자 Huber loss 검증** (`vi.ba_imu_huber`, 2026-12-20): Ceres·`ba_kernel` 양쪽 구현(`ctest` 7/7, 기본 `0` 바이트 동일). `MH_03` 클린 및 `gp3` 섭동 파일럿에서 `5.0`/`3.0` 모두 L2 대비 단조 악화(클린 `rpe1 4.83→5.31/5.76%`, 섭동 `4.74→4.88/8.33%`, 스케일 표류) → **기각(기본 `0` L2 유지)**
- [x] **거리 대역별(Far / Middle / Close) 점 역할 분리** (`map.close_ratio`, `map.close_m`, `ba.grid_depth_bal`, `dev_plan.md` 2.10절, 2026-12-20): `ctest` 7/7 및 기본 `0` 바이트 동일. ① `ba.grid_depth_bal=1`은 `ba.max_pts_grid=800` EuRoC 4종에서 리셋 `9→8`·`V1_03` `ate6 −9.7%`/`rev_t90 −27.6%`·`V2_03` `ate6 −14.1%`/`rev_t90 −33.9%` 전면 개선(**PASS**, `max_pts_grid` 권장 동반 opt-in). ② `map.close_ratio=0.5, map.close_m=0.8`은 로봇 4종 리셋 `43→36`(−16.3%)·`cid_apartment1_3` `ate6 −14.3%`·`frame_ms` p50 −27~−41% 개선(EuRoC `0.4`는 `MH_03`/`V2_03` 악화 → **지상 로봇 전용 opt-in, 기본 `0` 유지**)
- [x] **시각화 옵저버(`VizObserver`) 및 DSP 단일 코어 모의** (`slam/viz_observer.h`, 2026-12-19)

### 로봇 · 정확도 · 다중 센서 확장
- [x] **중력 정렬 BRIEF 패치** (`front.grav_brief`, `reports/M7.md` 8.8절): EuRoC 루프 −68%(`197→63`)·2 FA, 로봇 리셋 증가 → **기각(기본 `0`)**
- [x] **경량 동적 물체 마스킹** (`track.dyn_mask`, `reports/M7.md` 8.8절): 로봇 `office1-4` `cov 0.83→0.99`·`cid_office_3` `sdrift90 18.4→4.4%`, EuRoC 고속 블러 리셋 `4→9` → **로봇 opt-in(기본 `0`)**
- [x] **회전 보상 시차 기반 KF 판단** (`tri.rot_comp_px`, `reports/M7.md` 8.8절): 기존 `tri.min_baseline`+`min_parallax_deg`와 중복(5/6 비트 동일) → **기각(기본 `0`)**
- [x] **불확실도 기반 탐색 반경** (`track.cov_radius`, `reports/M7.md` 8.8절): EuRoC/로봇 모두 악화 → **기각(기본 `0`)**
- [x] **원거리 저시차 점 bearing-only 처리** (`tri.bearing_only`, `reports/M7.md` 8.10절, `run_seq_g73`): 평면 로봇 정확도 개선, EuRoC `sim3` 악화·리셋 증가 → **로봇 opt-in(기본 `0`)**
- [x] **2계층 점 승격** (`map.two_tier`, `reports/M7.md` 8.11절, `run_seq_g74`): `ba_ms` p50 −41~−71%·로봇 0리셋, 고속 EuRoC 리셋 증가 → **연산/메모리 제약 로봇 opt-in(기본 `0`)**
- [x] **면적 기준 KF 예산** (`kfcull.cell_m=0.5`, `cell_yaw_deg=60`, `cell_max=2`, `reports/M7.md` 8.9절, `run_seq_g72`): 장기 반복 KF −62.6~−83.8%·`total_ms` −40~−54%·`O(Area)` 포화 (**PASS**, 기본 `0` opt-in; `cid_office_3` 리셋/FA 트레이드오프 점검은 `TODO.md` 이관)
- [x] **Sparse Stereo 1차 구현 및 검증** (`stereo.enable=1`, `stereo.klt_gate=1`, M7 §8.26–8.27, 2026-12-17): mono 대비 EuRoC `ate6` gm ×0.36·리셋 `9→2`, OpenLORIS ×0.43·리셋 `7→0`, 섭동 리셋 `172→57` (잔여 과제는 `TODO.md` 이관)
- [x] **2D LiDAR 10 Hz 이종결합 1~3차** (`hw.lidar=2d`, `lidar2d.enable=1`, 2026-12-17): OpenLORIS 14종 붕괴 `1→0`, `home1-3` `kf_ate6` −66%, 4-DoF PG 2D 루프 (`기본 0 opt-in`; `office1-2/3/4` 초기 정지 노이즈 점검은 `TODO.md` 이관)
- [x] **기각 옵션 재검토 완료 항목 (2026-12-15 ~ 12-19):**
  - `ba.max_pts`/`cull.max_miss` (`ba.max_pts_grid` 대체, `cull.max_miss` opt-in), `ba.dogleg` (기각 유지), `kf.min_frames`/`min_baseline`/`young_kfs`/`weak_ratio` (GFTT+KLT 죽은 경로 확인), `fuse.max_targets` (기각 유지), `vi.ba_fixed_max` (기각 유지), `vi.init_excite` (실험적), `reloc.lost=2` (EuRoC 채택, 로봇 병합 후 realign 과제는 `TODO.md` 이관), `vi.init_ba_prior`·`vi.realign_keep_g` (기각 유지)

---

## 시작 전 결정·확인 (2026-12-05)

- [x] `vio_test` 자산 재사용 방식: **필요할 때 소스 복사**(출처 파일·커밋 hash 기록). 후보: `core/`(`imu`, `ransac2pt`, `hamming`, `pose_only`, `triangulate`, `arena`, `opcount`), `pipeline/posegraph.cpp`
- [x] 평가 도구: `tools/eval_rpe.py` → `tools/eval.py` 복사·수정 (`reports/M0.md` 3절)
- [x] 의존성: Eigen 3.4, OpenCV 4.5.4, Ceres 2.2.0 (`vio-ros2:humble` 이미지)
- [x] 기준선 고정: `vio_test` `7c6288e` E8 runs → `scripts/import_baselines.sh`, `results/M0/baseline_table.md`

---

## M0. 프로젝트 골격 · 기준선 · 평가 하네스 ✅ (`reports/M0.md`)

- [x] CMake 골격 (`slam/`, `apps/`, `tests/`, `tools/`, `scripts/`, `docker/`)
- [x] 결정적 오프라인 실행기 `run_seq` (단일 스레드, 섭동 옵션), 결정성 바이트 일치 확인
- [x] 로더: EuRoC(`gt_openvins.csv`), OpenLORIS(`calib.yaml`, `gt_imu.csv`)
- [x] 출력 규약: `traj.txt`, `kf_traj.txt`, `map_odom.txt`, `events.log`, `timing.csv`, `run.txt`
- [x] 평가: ATE, RPE 1/5/10 m, 재방문, 리셋, coverage, 시간 (`tools/eval.py`, `summarize.py`, `check_m0.py`)
- [x] 섭동 세트: 오프셋 0~4 s × 시드 1,2 × 드롭 5% (110회)
- [x] 기준선 표: E8 VIO / E8 PG(인과적·최종) / ORB-SLAM3 stereo(인과적·최종·루프 끔)
- [x] OpenLORIS 시간 동기 확인 — M3 완료 (`results/M3/td_check.md`, t265 `td = 7.1 ms`, `imu.td=auto`)
- [x] 이어 붙인 시퀀스 실행기 — M5 완료 (`Sequence::open_concat()`, `reports/M5.md` 3.1절)

---

## M1. 순수 시각 ORB-SLAM MVP (IMU 없음) ✅ 완화 조건으로 종료 (`reports/M1.md`)

- [x] `Map` / `Keyframe` / `MapPoint` 자료구조 (점당 descriptor `K ≤ 4` + 관측 방향 `n_k` + 거리 범위)
- [x] 다중 descriptor 추가 규칙 (관측 각도 `> 25–30°` 또는 해밍 `> 35`), 시선 근접 1~2개 비교, 점 간 ratio test
- [x] 공시 그래프 (가중치 = 공유 MapPoint 수), 1·2차 이웃 조회
- [x] `SearchLocalPoints`: 투영 + 시야각·거리 필터 + 좁은 반경 매칭
- [x] 공시 삼각측량: 에피폴라·시차·재투영 검사, 최소 깊이·시차 하한, 다중 뷰 일관성, 생성 점 깊이 분포 진단(`new_depth_ratio`, `tools/depth_check.py`)
- [x] Ceres 6-DoF 공시 Local BA: 자유 KF + 고정 고리 전체 관측, Huber, 2-pass 3 px drop, BA 후 `R` 정규직교화, `1/d` vs XYZ 옵션
- [x] MapPoint Culling (3 KF 내 관측 `< 3`, `found/visible < 0.25`), KF Culling (90% 중복)
- [x] BA 발산 가드 및 `1/d` NaN 결함 수정 (`reports/M1.md` 4절)
- [x] 스케일 수축 1차: `tri.min_baseline 0.03` + `tri.starve_points 150` 채택 (섭동 붕괴 `11→6`)
- [x] ORB-SLAM3 순수 단안 기준선 11개 (`reports/M1.md` 7절)
- [x] 판정: `1/d` vs XYZ — 기본 XYZ 유지 (`reports/M1.md` 6절, M7-2 최종 기각)
- [x] 기각: `kf.min_frames`, `track.reloc_kfs`, `kf.young_kfs`, `kf.min_baseline`, `track.vel_dt`, `track.jump_ratio`

---

## M2. 비키프레임 KLT 브리지 & 3종 특징점 ✅ (`reports/M2.md`)

- [x] 결정성 결함 수정: 포인터 키 map 순회 → id 순서 (`f7e77b6`)
- [x] 특징점 설계 1~2단계 GT 매칭 비교: upright = oriented, GFTT 점당 1.3~1.6배 (`reports/M2.md` 4절)
- [x] 통합 검출기 (`front.detector=gftt`): 3레벨 + 반경 2배에서 깨끗한 11개 ATE −43%, RPE 1 m −42%; KF에서 새 검출 좌표 사용(`gftt.keep_tracks=0`)
- [x] KLT 실패 후 모션 모델 투영 탐색 `klt.motion_map` (`f7353fb`)
- [x] `config/m2_gftt.cfg`: 섭동 5×10 붕괴 0, 깨끗한 11개 ATE −51% (`reports/M2.md` 6.1절)
- [x] 비용 정밀 측정 및 M7-7 자체 GFTT+BRIEF 커널로 `orb_ms` 3.0–4.9× 단축 해소
- [x] M2 종료 전 점검 (2026-12-07):
  - 초기화 직후 손실 분석 (`scripts/run_seg.sh`, `reports/M2.md` 6.2절)
  - 코드 리뷰 잠재 버그 처리: `kf.sync_mps` 기각, `match.level_win` 기각, `search_local` `Xc.z()<=0` 수정, `pyr_` 범위 검증 추가, `map.replace_clean` 옵션화, `RotHist::add` 클램핑 수정
  - `track.gyro_pred=1` 재판정 유지, `fuse.max_targets` 기각
  - 영상 밝기 전처리: `img.eq` 기각, `klt.gain=1` 채택 (`reports/M2.md` 6.4절), `klt.gain_max=0.3` 기각
  - `track.pose_passes` (`4` 기각, 기본 `2` 유지)
  - 섭동 100회 붕괴 0/100 해소 (M3/M6/M7 건강 게이트 + `coast_output` 가드)

---

## M3. IMU 통합 & 2단계 초기화 ✅ (`reports/M3.md`)

- [x] 오프라인 IMU 신뢰도·적분 신뢰도 GT 평가 (`results/M3/imu_check.md`, `tools/imu_check.py`)
- [x] OpenLORIS 시간 오프셋 확인 (`results/M3/td_check.md`, `imu.td=auto` = 7.1 ms)
- [x] 사전적분 이식 (`vio_test` `7c6288e`, `double` 복사, 단위 테스트)
- [x] 2단계 초기화(`vi_init`), 건강 게이트(`vi.gate`), Local BA IMU 인자(`vi.ba`), 지연 재정렬(`vi.realign`)
- [x] 정지 시작 IMU 초기화 + 플랫폼별 설정 분리 (`config/m3_robot.cfg`, `config/m3_euroc.cfg`)
- [x] `track.vi_bg` (중립 기각), `track.vi_pred=2` + `track.vi_prior_weak=50` + `track.vi_coast_s=0.5` 결합 판정 → **채택 (`config/m3p_*.cfg`, 섭동 리셋 `263→189`, 붕괴 0)**
- [x] 다중 프레임 초기화 (`init.multi`, `init.sfm` + `vi.init_guard`, `reports/M7.md` 8.5~8.6절, 기본 `0` opt-in)

---

## M4. MIH 루프 클로저 & 4-DoF Pose Graph ✅ (`reports/M4.md`, 2026-12-11)

- [x] 시작 게이트: 실제 지도 재방문 매칭 재현율 확인 (`tools/revisit_recall.py`, 통과)
- [x] 리셋 시 직전 지도 재위치 (`slam/mih.{h,cpp}`, `reloc.prev=1`, 섭동 리셋 `189→149`)
- [x] 증분 MIH + 2-point 4-DoF PnP + 2회 연속 일치 + yaw 2° 게이트 + 경쟁 가설 검사 (`slam/pnp4dof.{h,cpp}`)
- [x] `loop.fuse=1` A/B 판정 → **기각(기본 off 유지)**
- [x] 4-DoF Pose Graph + `map → odom` 분리 출력 (`slam/pose_graph.{h,cpp}`, `loop.enable=1` 채택 → `config/m4_*.cfg`)
- [x] GT 오수락 검사 및 ZYX Euler 짐벌락 수정(world-+z twist yaw): EuRoC 11 `0/261`, 섭동 100 `0/2,755`
- [x] 비용 최적화: 하드웨어 `popcnt` + 연령 게이트 + 대표 descriptor 색인으로 idle `loop_ms` p50 `46.2–51.0 → 1.66–6.72 ms`

---

## M5. 장기 주행 & 다중 세션 ✅ (`reports/M5.md`, 2026-12-11)

- [x] 이어 붙인 시퀀스 실행기 (`Sequence::open_concat()`, `MH_01→05`, `V1_01→03`, `V2_01→03` 붕괴 0)
- [x] 지도 직렬화 (`Map::save`/`load`, `LSMAP001`) 및 재세션 재위치 (교차 루프 GT 오수락 `0/41`)
- [x] OpenLORIS + CID 로봇 16개 평가 및 ZUPT 재설계 (**채택 → `config/m5_robot.cfg`**)
- [x] `cid_office_3` 고정 KF 스케일 구속 검증(`vi.ba_fixed_max=1` 기각), 어안 KLT 예측(`klt.pred_distort` 기각), `cull.max_miss`/`ba.max_pts` 검증
- [x] 휠 오도메트리 약결합 (`wheel.init`, `WheelVelCost`, 슬립 감지 `wheel.slip_w`/`slip_v`, **채택 → `config/m5_robot_wheel.cfg`**, 루프 오수락 `0/275`)
- [x] 바닥 높이 반사점 필터 (`tri.floor_z`, 광택 바닥 전용 opt-in)
- [x] 메모리·KF당 시간 O(1) 확인 (M7-11 Streaming Schur DMA 작업셋 피크 `202.3 KB < 256 KB IDM`)

---

## M6. 추적 실패 복구 ✅ (`reports/M6.md`, 2026-12-12)

- [x] Health Gate (`health.max_ba_reject`, `max_vel`, `max_dp`, `max_ba`, `max_bg`, `scale_hard`)
- [x] IMU-only coast-through(`track.vi_coast_s=0.6`) + 출력 상태·6-DoF 포즈 공분산(`out.state=1`, `state.csv`, `track.coast_output=1`)
- [x] 원시 IMU `up_c` 2-point 4-DoF PnP 재위치 (`reloc.pnp4=1`, `bo30` 5/5 100% 복구)
- [x] Atlas식 서브맵 분할·병합 (`submap.max_count=4`, `submap.max_kfs=400`, `submap.merge=1`)
- [x] 암전(`0.5 s`/`3.0 s`)·kidnapped(`8 s`/`15 s`) 24회 붕괴 **0**, 클린 27개 루프 GT 오수락 **0/473** (**채택 → `config/m6_*.cfg`**)

---

## M7. 자체 커널 치환 & DSP 프로파일링 ✅ (`reports/M7.md`, 2026-12-12 ~ 12-13)

- [x] **M7-1 ~ M7-5 (1차 BA/Pose-only 치환):** `slam/kernel/ba_kernel.{h,cpp}` (`float32` + Arena, hot path 동적 할당 0), `ba.point=xyz` 주력 채택, `[vb, poses]` + `ldlt_factor_env`, `ba.model_stop=2e-4`, 1 GOPS DSP p90 점유율 55.4%
- [x] **M7-6 (자체 KLT + 광도 보정):** `slam/kernel/klt_kernel.{h,cpp}`, `klt.photo=mean_norm` 채택 (`pyr_ms` 8×, `lk_ms` 13–23% 단축)
- [x] **M7-7 (자체 GFTT + upright BRIEF):** `slam/kernel/feat_kernel.{h,cpp}` (`orb_ms` 3.0–4.9× 단축)
- [x] **M7-8 (자체 카메라 왜곡·P3P):** `slam/camera.{h,cpp}` (`cam.kernel=own`), `slam/kernel/pnp_kernel.{h,cpp}` (Lambda Twist P3P + MSAC), hot path Ceres/OpenCV 호출 **0** 달성
- [x] **M7-9 (`ba.cull_sigma` 기각 & `coast_output` 속도 가드 수정):** `MH_05` 섭동 2건 해소 → 섭동 100회 붕괴 **0/100**
- [x] **M7-10 (풀스택 27개 통합 판정):** `config/m7_{euroc,robot,robot_wheel}.cfg` 채택, 전체 연산 `1,319 MOPS`
- [x] **M7-11 (256 KB IDM 최적화):** Streaming Schur + Packed `S` (DMA 작업셋 `202.3 KB`), `ba.max_pts_grid` (`grid=600+free=12` 전체 Arena `205.4 KB`)

---

## 완료된 Ablation 및 `considerations` 기각 아카이브

- [x] MIH 조각 비트 수 (`loop.mih_bits` 12/14/16): 16-bit 기본, 14-bit(`2.25 MB`) 저메모리 파레토
- [x] 점당 descriptor 수 (`map.max_desc` 1/2/4): EuRoC 기본 `4`, 평면 로봇 `1` opt-in
- [x] 고정 고리 크기 (`ba.max_fixed` 8/15/20): 기본 `20` 유지
- [x] `vio_test` 이식 재확인: `ba_marginalize` 미사용, BA/Pose-only 후 `SE3::orthonormalize()` 적용 완료
- 기각 (`considerations` `dd66c53` 2.1-12): MSCKF식 비키프레임 갱신 (현재 pose-only + KF BA 구조와 부합하지 않음)
- 보류(자체 커널 필요/효과 미미, `dd66c53`): host-KF 패치 정합(2.1-2, KF 새 검출로 연쇄 드리프트 영향 작음), ZNCC KLT(2.1-4, `klt.photo=mean_norm` 채택), 확률적 depth filter(2.1-9), edgelet(2.1-10)
