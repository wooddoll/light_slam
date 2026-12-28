# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션 및 DSP 실기 이식·저수준 SIMD/언롤/FreeRTOS 연동)은 SLAM 코어 범위 밖의 시스템·실기 구현 항목으로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [ ] **`[개선 여지]` UGV / CID-SIMS 잔여 `tracking lost` 및 드리프트 완화 (현재 26건 리셋; `winhi21` 채택 완료, 기존 `wg_span2` `f698114` 28건→26건):**
  - **2026-12-27 1차 진단 및 기존 옵션 8종 전수 A/B 완료 (`build_snap/run_seq_wg`, `sys.async=0`, 기준 `val_ugv_wg_span2/wg_span2` `apt1_3 16 / apt2_1 8 / floor13_1 3`, FA `0/153`):**
    - **대변위 광류 이탈 원인 확정:** 27건 중 `peak_f50 >= 10 px` 23건(med `19.1 px`), `>= 20 px` 12건. 원본 영상 + OpenCV KLT 실측 결과(`apt2_1 1677489130.57`, `apt1_3`), 회전 성분(`35–65 °/s` → `8–15 px`)이 아니라 `0.26 m` 레버암으로 근거리 벽(`~0.10–0.20 m`)을 스칠 때 발생하는 균일 수평 이동 **`20–37 px/frame` + 심한 블러(`lapVar = 14–36`, 최대 19프레임 연속)**가 원인.
    - **`reloc submap` 핑퐁:** `wg_span2` 기준 `apt1_3` 7건 전원 `45–223` inliers(이전 `38–40` 대비 개선)이며 `3.9 s`~종료까지 유지.
    - **CID-SIMS 휠–IMU 각도 바이어스:** `tools/cidsims_to_asl.py` 변환 정상(`SVD(T_CHtoW @ T_ItoC)`). 7종 전부 `dyaw ≈ 0.00°`(`−0.02°~+0.08°`), 직진 상수 편차 `a0 = +0.53°~+1.07°`(원본 `T_CHtoW`/`T_CLtoW` 잔류 외인성 오프셋), `wz` 기울기 `+6~+11 ms`(직접 비교 시 미반영 `imu_td = −9.76 ms`와 부호·크기 일치).
    - **반복 `vi realign`:** `cid_office_3`(리셋 0 → 단일 lineage)에서 5회(`1.085–1.161`, 누적 `1.71×`) 발동하나 각 직후 `w_scale ≈ 0.98–1.00`으로 복귀하는 실제 국소 축소 보정임(`vi.realign_lineage=1` 미적용 대상).
    - **기각된 기존 옵션 8종 (모두 `wg_span2` 유지):**
      - `track.wheel_pred=1` (`val_cid_wpred_full` + `val_cid_track_ab`, 6종): `rst 28→26(−2)`·`sdrift90` 개선(`apt1_1/1_3/2_1`), **단 `office_3 ate6 0.106→0.298 m (+181%)`**, `rpe1 4.17→5.49%`, `sdrift90 4.5→7.9%`, Loop FA **`4/434 (0.9%, max 0.385 m) → 8/447 (1.8%, max 1.541 m / 5.06°)`**.
      - `klt.fb_px=1.0` (`val_cid_fb10_lin`): `rst 27→33(+6)`, `floor13_1 ate6 0.489→0.942 m`, `sdrift90 6.5→23.2%`, FA `0/153→7/261(max 5.49°)`.
      - `klt.levels=4` (`val_cid_track_ab` 96% + 오프라인): `40×30` 과조대(`130→128`, `161→155`), `apt1_3` 조기 리셋 `1677483409` 추가(`15 vs 15`).
      - `klt.revive=1` (`val_cid_klt2` 부분): `apt2_1` `vi scale jump` 리셋 추가(기존 `ate6 0.055→0.255`와 동일).
      - `kf.sync_mps=1` (`val_cid_klt2` 부분): `nklt50 130→255`, **단 `klt.kf_ratio=0.8` 연쇄 발동으로 `ms50 26.6→335.2 ms (12.6×)`**.
      - `klt.fallback=1 + klt.fallback_min=30` (`val_cid_rec`): `wg_span2`와 100% 동일(no-op).
      - `track.lost_frames=60` (`val_cid_rec`): `reloc lost: 0 recovered`(리셋 `1.3 s` 지연만 유발, `health scale drift 1.58–1.60`, FA `0/27→10/32 (31.2%)`).
      - `vi.realign_lineage=1` (`val_cid_fb10_lin`, `apt1_3`): `rst 16→15`, `sim3 sdrift90 5.8→4.3%`, **단 metric `ate6 0.175→0.287 m (+64%)`**, `rpe1 6.40→7.01%`, FA `0/124→3/136(max 0.331 m)`.
  - **남은 신규 알고리즘 후보 (기존 플래그 외 구현 필요):**
    - **[완료 · 2026-12-28]** 고-`flow_p90` 프레임 한정 적응형 `klt.own_win=21` (상시 `win=21` +78% 비용 회피) → 아래 `val_cid_klt_bundle/winhi21` 채택.
    - **[기각 · 2026-12-28]** `kf.sync_mps=1`과 `klt.kf_ratio` 분리(`klt_seed_n_`에 신규 삼각측량 점 미포함) → 아래 `val_cid_klt_bundle/sync2` 비용 해결했으나 리셋 폭증(`27→42`).
    - **[부분 완료 · 2026-12-28] `vi realign` 쿨다운/상한/감쇠 (opt-in, 기본 off 바이트 동일 `office1-4` 확인, `ctest 7/7`, `build_snap/run_seq_realign`):**
      - *근본 원인 검증:* `cid_office_3` 100+ 기존 실행 전수 확인 결과 `ba_scale=l1/l0`가 ~75% 양수(`sum_log=+2.0~+3.7`, `mean=1.0010~1.0017`)이며 21/24건 `vi realign`이 `>1.08×` 상향 보정. `wheel.rel_sigma0/k=0.015/0.02`(`val_wrel_s15_20`)는 역효과(`office_3 realigns 5→7, prod 2.022×, FA 4/129→24/226`, `apt1_3 FA 0/124→5/85`). `vi.realign=0`(`val_norealign`)은 `w_scale`이 `0.942~1.165`로 유계이나 정확도 대폭 악화(`office_1 rpe1 5.07→9.98%, scale 1.078→1.153, ate6 0.102→0.282 m`; `office_3 ate6 0.106→0.265 m, rev t50 0.102→0.313 m`; `apt2_1 ate6 0.170→0.356 m` + `vi scale jump`).
      - *신규 opt-in 옵션 3종:* `vi.realign_cool_s`(기본 `0`), `vi.realign_max`(기본 `0`), `vi.realign_damp`(기본 `1.0`, `s_eff = exp(damp*log(s))`, `wheel.realign_mode=2`는 `s_eff`로 속도 재해결).
      - *`val_realign_ab` (`cid_office_3`):* `cool60` `FA 0/114, ate6 0.191`, `max2` `FA 0/43, ate6 0.201`, `cool60_damp05` `FA 0/87, ate6 0.129, sd90 2.7%`, **`damp05` (`vi.realign_damp=0.5`) `realigns 5 (prod 1.712→1.304×), FA 4/129→0/66 (0.0%), ate6 0.106→0.082 (−23%), ate6_se3 0.132→0.110 (−17%), rpe5 2.93→2.43% (−17%), scale 1.040→1.037`.**
      - *`damp05` / `damp075` 전체 UGV 21/21 (`wg_span2 → damp075 → damp05`, 무리얼라인 8종 동일):*
        - **`rst`:** `28 → 27 → 27` (`damp075`: `apt1_3 16→15, floor13_1 3→3`; `damp05`: `apt1_3 16→14, floor13_1 3→4`).
        - **Loop FA:** `6/514 (1.2%, max 0.385 m, 3.90°) → 6/592 (1.0%, max 0.452 m, 5.97°) → 4/635 (0.6%, max 0.331 m, 5.35°)` (`office_3` `4→2→0`, `office_1` `2→0→0`).
        - **`sim3`:** `sdrift90` **`6.01 → 4.57 → 3.33%`**, `rpe1` **`4.08 → 3.79 → 3.70%`**, `rpe5` **`2.40 → 2.21 → 1.84%`**, `ate6` `0.084 → 0.085 → 0.076`.
        - **metric:** `rpe1` `6.07 → 5.93 (−2.3%) → 6.20% (+2.1%)`, `rpe5` `3.99 → 4.06 → 4.06%`, `rpe10` `2.73 → 2.42 (−11.3%) → 3.08%`, `ate6` `0.102 → 0.103 → 0.082 (−19.7%)`, `ate6_se3` `0.125 → 0.132 → 0.110`, `|scale−1|` `0.040 → 0.046 → 0.049` (둘 다 `home1-3 1.019→1.223`).
        - **판정:** **`ugv_wheel_imu_mono.cfg`는 `wg_span2` 유지** (`damp075`/`damp05` 모두 `home1-3` 스케일 상승 및 `max err_deg` `3.90°→5.97°/5.35°` 동반; `sdrift90`/`FA` 최우선 시 `vi.realign_damp=0.5` opt-in 권장).
      - *후속 여지:* 저여기 `local BA` 스케일 구속 또는 `winhi21 + vi.realign_damp=0.5` 조합(`sys.async=1`의 `cid_office_3` 연쇄 realign 완화) 재검증.
    - **[완료 · 2026-12-28] `val_cid_klt_bundle` (`build_snap/run_seq_klt2`, `ctest 7/7`, 기본 off 바이트 동일 `office1-4` 확인):**
      - *신규 opt-in 옵션:* `klt.own_win_hi`(기본 `0`, `config/ugv_wheel_imu_mono.cfg`에 `21` 채택), `klt.hi_flow_px`(기본 `12.0`), `kf.sync_mps=2`(기본 `0`, `klt_seed_n_`에 신규 삼각측량 점 미포함).
      - **기각 — `kf.sync_mps=2` (`val_cid_klt_bundle`, 3 CID-SIMS):** 비용 폭발(`ms50 16→7 ms`)은 해결했으나 미검증 단기 기선 점이 pose-only KLT를 오염시켜 리셋 폭증. `sync2` `rst 27→42` (`apt1_3 16→27, apt2_1 8→10, floor13_1 3→5`), `floor13_1 ate6 0.489→0.915 m`, `apt2_1 sc 1.092→0.798`. `winhi21_sync2` `rst 44`, `winhi21_sync2_d05` `rst 47` → opt-in 유지, 프리셋 기각.
      - **채택 — `winhi21` (`klt.own_win_hi=21, klt.hi_flow_px=12`, 전체 UGV 21/21, `sys.async=0`, `wg_span2 → winhi21`):**
        - **OpenLORIS 14/14:** `0/14` 차이(완전 동일, `rst 0`).
        - **발동률 (`flow_p90 >= 12 px`):** `home1-3 0.0% (0/2641)`, `apt1_1 2.5%`, `floor13_1 12.7%`, `apt2_1 15.7%`, `apt1_3 20.9%`, `office_3 32.0%`.
        - **`rst`:** **`28 → 26 (−2, −7.1%)`** (`apt1_1 1→0`, `apt1_3 16→15`, `apt2_1 8→7`, `floor13_1 3→4`).
        - **Loop FA:** **`6/514 (1.2%, max 0.385 m, 3.90°) → 3/556 (0.5%, max 0.461 m, 4.37°)`** (`20/21` seq `0.0%`, `office_3 4/129→3/126`, `office_1 2→0`).
        - **metric:** `rpe1` **`6.07 → 5.65% (−7.0%)`**, `rpe5` **`3.99 → 3.72% (−6.8%)`**, `rpe10` `2.73 → 2.75% (+0.6%)`, `ate6` **`0.102 → 0.101 m (−0.7%)`**, `ate6_se3` **`0.125 → 0.115 m (−7.9%)`**, `|scale−1|` **`0.040 → 0.037 (−8.5%)`**.
        - **`sim3`:** `rpe1` **`4.08 → 3.70% (−9.4%, CID −21.3%)`**, `rpe5` **`2.40 → 2.10% (−12.4%)`**, `rpe10` `1.97 → 2.06% (+4.5%)`, `ate6` `0.084 → 0.084`, `sdrift90` **`6.01 → 4.56% (−24.1%, CID −33.2%)`**.
        - **CID-SIMS 주요 개선:** `apt1_1 rst 1→0, cov 0.95→0.97, rev50 0.077→0.052 m`; `apt2_1 rst 8→7, rpe1 6.47→5.25%, rpe5 5.09→2.61%, ate6 0.170→0.101 m, sc 1.092→0.989, sd90 1.83%`; `floor13_1 rpe1 10.05→8.04%, ate6 0.489→0.273 m, s_rpe1 3.99→2.78%, sd90 6.52→3.44%`. (`office_1/3` 소폭 metric 상승: `office_3 rpe1 4.17→4.73%, sc 1.040→1.061, rev50 0.102→0.230 m`.)
        - **`config/ugv_wheel_imu_mono.cfg` 채택 완료** (`stereo`/`tof`/`lidar` 하위 프리셋 `include` 상속).
        - **`sys.async=1` 스모크 검증 (`val_winhi21_async`, `wg_span2_async` 대비):**
          - `cid_apartment1_1`: `rst 1→1, cov 0.97→0.97, FA 0/150→0/162 (0.0%), rpe1 2.89→4.69%, ate6 0.046→0.092 m, sc 0.998→1.029, s_rpe1 2.76→2.81%, sd90 2.23→2.76%`.
          - `home1-3`: `rst 1→1, cov 0.90→0.90, FA 0/19→0/14 (0.0%)`, 단 `ate6 0.324→1.029 m, sc 1.021→1.810` — `flow_p90` **최대 `7.63 px` (`0/2641 >= 12 px`)로 `klt.own_win_hi` 미발동**이며, `vi init` 핸드오버 1프레임 차이(`48.27→48.24 s`)와 `63 s` `vi realign` 가드 여부가 갈린 순수 `sys.async=1` 스케줄링 비결정성임.
          - `cid_office_3`: `rst 0→0, cov 0.97→0.97`, 단 `vi realign`이 `3회(1.319×) → 6회(1.908×)` 누적되며 `gba commit dt` 최대 `1.258 m`, `rival=11→133`, `FA 0/243 (0.0%) → 43/457 (9.4%, max 1.076 m)`, `rpe1 3.88→5.20%, sc 1.007→1.070`.
    - **[완료 · 2026-12-28] `winhi21 + vi.realign_damp=0.5` 조합 검증 (`val_winhi21_d05` / `val_winhi21_d05_async`, `build_snap/run_seq_klt2`):**
      - *UGV 21/21 (`sys.async=0`, `OpenLORIS 14`는 전 구간 `flow_p90 < 12 px`로 `damp05`/`winhi21` 재사용, `wg_span2 | damp05 | winhi21 | winhi21_d05`):*
        - **`rst`:** `28 | 27 | 26 |` **`23`** (`wg_span2` 대비 `-5, −17.9%`; CID 7 전 시퀀스 개선/동률: `apt1_3 15→14, apt2_1 7→6, floor13_1 4→3`).
        - **Loop FA:** `6/514 (1.2%, max 0.385 m, 3.90°) | 4/635 (0.6%, max 0.331 m, 5.35°) | 3/556 (0.5%, max 0.461 m, 4.37°) | 5/811 (0.6%, max 0.355 m, 5.15°)` (CID `apt1_3 156→265, apt3_1 50→109, floor13_1 0→14, office_1 55→100, office_3 126→144`).
        - **metric:** `rpe1 6.07|6.20|` **`5.65`** `|6.31%`, `rpe5 3.99|4.06|` **`3.72`** `|4.11%`, `rpe10 2.73|3.08|2.75|3.00%`, `ate6 0.102|0.082|0.101|0.116`, `ate6_se3 0.125|0.110|0.115|0.149`, `|scale−1| 0.040|0.049|` **`0.037`** `|0.046` (`floor13_1 rpe1 8.04→13.66%, ate6 0.273→0.494 m, sd90 3.44→11.07%` 및 `home1-3 1.019→1.223` 영향).
        - **`sim3`:** `rpe1 4.08|3.70|3.70|3.89%`, `rpe5 2.40|1.84|2.10|2.39%`, `rpe10 1.97|1.93|2.06|2.03%`, `ate6 0.084|0.076|0.084|` **`0.074`**, `sdrift90 6.01|3.33|4.56|` **`3.88%`**.
      - *`sys.async=1` 스모크 (`winhi21_async → winhi21_d05_async`):*
        - `cid_office_3`: `vi realign 6회(1.908×) → 5회(1.330×)`, `gba dt max 1.258→0.577 m`, `rival 133→25`, **`FA 43/457 (9.4%, max 1.076 m) → 21/589 (3.6%, max 0.733 m)`**, `rpe1 5.20→4.95%, rpe5 3.98→3.03%, ate6 0.127→0.124 m, sc 1.070→1.051, s_rpe1 4.10→3.38%, sd90 3.94→3.81%`.
        - `cid_apartment1_1`: `rst 1→2, cov 0.97→0.95, FA 0/162→0/181 (0.0%), rpe1 4.69→3.16%, rpe5 2.32→1.58%, ate6 0.092→0.053 m, sc 1.029→1.013, sd90 2.76→1.36%`.
        - `home1-3`: `rst 1→1, cov 0.90→0.90, FA 0/14→0/15 (0.0%), rpe1 20.35→11.81%, rpe5 33.86→3.95%, ate6 1.029→0.717 m, sc 1.810→1.028, sd90 15.25→3.61%`.
      - **판정:** **`config/ugv_wheel_imu_mono.cfg`는 `winhi21` (`vi.realign_damp=1.0`) 유지.** `winhi21_d05`는 `sys.async=1` `cid_office_3` 연쇄 realign을 크게 완화하고 `rst 26→23`·`sdrift90 4.56→3.88%`·루프 `556→811`을 달성했으나, `sys.async=0` 전 지표 RPE(`m.rpe1 +11.8%, m.rpe5 +10.5%, m.ate6_se3 +28.9%, m.|sc-1| +24.3%`, `floor13_1 rpe1 8.04→13.66%`) 및 `sys.async=1` `apt1_1 rst 1→2` 트레이드오프가 뚜렷함. 최소 리셋·`sdrift90`·`async` `cid_office_3` 안정성 우선 시 `vi.realign_damp=0.5` opt-in 권장.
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
