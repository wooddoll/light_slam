# DONE (`light_slam` 완료 아카이브)

`docs/TODO.md`에서 완료(`✅` / `[x]`)된 마일스톤(M0~M7), 후속 최적화/확장, Ablation, 기각 판정 기록을 옮겨 보관한다.
진행 중인 할 일과 완료 항목 중 버그 의심·개선 여지 재검증 대상은 [`docs/TODO.md`](TODO.md)에서 관리한다.

---

## M7 후속 완료 과제 (2026-12-13 ~ 2026-12-31)

### 사후 오라클 KF 하한선 규명 · 선명도 유예/선점 + 기하·공시 창 KF 삽입 조건 (`kf.dc_blur_ratio`, `kf.dc_sharp_pre`) 구현 및 검증 (2026-12-31)
- [x] **사후 오라클 KF 하한선 측정 (`LS_KF_PROBE` · `LS_KF_ALLOW` 환경변수 훅, 미설정 시 바이트 동일, 대표 4종 × 8단계 = 32 runs):**
  - *최종 생존 KF(`surv`)만 리플레이:* 4종 전부 실패(`cid_office_3` rst `0→13`, `V2_03` `3→5`, `home1-3` `0→3`, `forward_7` `ate6 2×↑`). 온라인 삼각측량·추적·BA 창 유지를 위해 최종 생존 KF 대비 **1.5–4× 임시 발판(scaffolding) KF**가 필수임을 확인.
  - *실제 인과적 KF 하한선 ($K^*$):* `V2_03_difficult` **~427 (40%, 3.7/s, `rpe1 −17%, sd90 5.7→2.7%, lm −70%`)**, `indoor_forward_7` **~556 (54%, 4.7/s, `ate6 0.223→0.170 m, lm −54%`)**, `home1-3` **~131–238 (22–40%, 1.5–2.7/s, `rst 0, ate6 −28~53%`)**, `cid_office_3` **~876–1,050 (41–49%, 3.7–4.5/s, `g_15cm_sharp rst 0` vs 비선명 `g_15cm rst 5/붕괴`)**.
  - *핵심 발견:* ① 현행 `cov15`가 하한선에 못 미친 주원인은 **`kf.dc_ratio=0.75`가 전체 `klt==1`의 71–88%에서 강제 발동**(`home1-3`은 `dc_min_cells=20`도 65%)한 것, ② UGV에서 리셋 여부를 가르는 결정적 요인은 KF 총량이 아니라 **블러 프레임의 KF 승격 회피(선명도 선택)**임.
- [x] **온라인 선명도 유예/선점 + 기하·공시 창 조건 구현 (`slam/system.{h,cpp}`, `slam/system_params.cpp`, `slam/system_track.cpp`, `ctest 7/7`, 기본 `0` 5개 출력 파일 바이트 동일):**
  - *구현:* 외곽 12% 제외 4×4 스트라이드 정수 라플라시안 분산 `fast_lap_var()`(`< 0.05 ms`), `kf.dc_blur_ratio`/`kf.dc_blur_max`(블러 시 비위기 KF 최대 `N`프레임 유예 후 선명도 회복 시 즉시 `klt=1` 승격, 타임스탬프 역전 0, `sys.async=1` 완전 호환), `kf.dc_sharp_pre`(선명 프레임 선제 승격).
  - *대표 4종 선명도 A/B (`geo_c15 → geo_c15_sh`):* 4/4 전승 — `V2_03` `rst 4→3 · rpe1 3.98→2.99%`, `home1-3` `ate6 0.135→0.109 m · sd90 6.2→3.3%`, `forward_7` `rpe1 1.88→1.70% · rpe5 1.33→1.01%`, `cid_office_3` `rpe1 5.94→4.79% · sd90 11.7→5.1%`.
  - *전체 세트 검증 (`geo_c15_sh`: `dc_ratio=0, dc_min_cells=0, dc_min=70, dc_min_covis=15, dc_max_s=0.4, dc_max_base=0.08, dc_max_rot=8, dc_blur_ratio=0.80, dc_blur_max=2, dc_sharp_pre=0.75`):*
    - **OpenLORIS 14 (`s0`, vs `base`):** **`rst 0→0` (14/14 무리셋)**, **`cov 0.8518→0.8564`**, **`rpe1 7.04→6.74% (−4.3%)`**, **`ate6 0.0500→0.0462 m (−7.6%)`**, **`se3 0.0736→0.0670 m (−9.0%)`**, **Loop FA `0/8`**, **총 KF `3,029→2,147 (−29.1%)`**, **`lm_ms 171.5→114.4 s (−33.3%)`**.
    - **OpenLORIS 14 (`a150`, vs `base`):** **`rst 0→0`**, `ate6 0.0475→0.0467 m`, `rpe1 6.63→6.88%`, **Loop FA `0/18`**, **총 KF `4,027→2,556 (−36.5%)`**, **`lm_ms 243.4→137.2 s (−43.6%)`**, **대기 `745→484 (−35.0%)`**.
    - **CID-SIMS 7 (`s0`, vs `base`):** **`col 0→0`**, **`rst 26→26`**(`floor13_1 4→2`, `apt1_1 0→2`), **`cov 0.9020→0.9067`**, **Loop FA `3/543→2/367 (−33%)`**, **총 KF `13,846→8,648 (−37.5%)`**, **`lm_ms 938.5→511.7 s (−45.5%)`** (`apt1_3 ate6 −20%`, `apt2_1 ate6 −34%`, 단 전체 `rpe1 4.86→5.26%` +8.2%).
    - **UAV 16 Mono (`s0`, vs `base`):** **`col 0→0`**, **`rst 4→4`**, **`rpe1 2.64→2.50% (−5.3%)`**, **`rpe5 1.83→1.64% (−10.4%)`**, `ate6 0.0846→0.0816 m`, **Loop FA `0/262`**, **총 KF `10,330→6,393 (−38.1%)`**, **`lm_ms 655.0→423.3 s (−35.4%)`**.
    - **UAV 16 Stereo (`s0`, vs `cov15`):** `indoor_forward_5 rst 1→0`이나 `V2_03` `rst 0→3`으로 UAV 기본은 `cov15` 유지.
  - *판정:* 기본 프리셋은 안정성·RPE 우선으로 **UAV `cov15` · UGV `kf.decouple=0`** 유지, `geo_c15_sh`는 **1-core DSP / 저연산 UGV opt-in**으로 [`config/ugv_wheel_imu_mono.cfg`](../config/ugv_wheel_imu_mono.cfg)에 주석 프리셋으로 수록(KF −29~38% · `lm_ms` −33~46% · `waits` −35%).
- [x] **후속 확장 1 — `geo_c15_sh` 추가 조건 탐색(10종 어블레이션 + 오라클 10피처 AUROC) 및 `geo_c15_sh_r55` (`kf.dc_ratio=0.55`) 67런 전 플랫폼 검증 (2026-12-31):**
  - *오라클 10피처 AUROC (4개 시퀀스 생존 vs 컬링 KF):* 상위 5개(`base` 0.58–0.72, `dt_kf` 0.63–0.69, `n_covis` 0.38–0.43 음수, `rot_deg` 0.60–0.65 UGV, `lap_var` 인과 선명도)는 이미 `geo_c15_sh`에 포함; 미포함 신호 중 `n_occ`/`flow_p90`/`pre_klt_inl`은 변별력 없음(`cell16`/`klt45` 어블레이션으로 실증, 시험 구현 `dc_klt_ratio` 원복). 유일한 유효 추가 조건은 **`kf.dc_ratio=0.55` (`rat55`, blur-defer 유지)**.
  - *67런 풀 검증 (`val_kfdc_r55`, `geo_c15_sh + kf.dc_ratio=0.55`, 기존 코드 0수정):*
    - **UAV 16 Mono (`s0`, vs `cov15`):** **`col 0`**, **`rst 4→3`**(`V2_03 3→2`), **`rpe1 med 2.30→2.15% (−6.5%)`**, `rpe5 1.56→1.54%`, `ate6_se3 0.1049→0.1012 m`, **Loop FA `0/258 (0.0%)`**, **`cov15` 대비 KF 추가 −23.0% (`8,492→6,543`) · `lm` −29.6% (`510.9→359.9 s`)**.
    - **UAV 16 Stereo (`s0`, vs `cov15`):** **`col 0`**, **`rst 1→1`**(`indoor_forward_5 1→0`, `V2_03` 시퀀스 종료 직전 암전 후 마지막에서 두 번째 프레임 `0→1`, `cov 0.9868→0.9866`; `sh1`의 `V2_03` 비행 중 리셋 3회 해소), **`rpe1 med 2.01→1.93% (−4.0%)`**, **Loop FA `0/298 (0.0%)`**, **KF 추가 −12.8% · `lm` −18.2% (`562.9→460.5 s`)**.
    - **UGV (`CID 7 s0`, `OL14 s0/a150`):** `OL14 a150 rst 0→1` (`home1-4`), `CID 7 s0 rst 26→28` · `FA 2/367→6/328`로 안정성 우선 기준에서는 기존 `geo_c15_sh`(`dc_ratio=0`)이 우세.
  - *채택/수록:* **UGV 1-core opt-in은 `geo_c15_sh`(`dc_ratio=0`) 유지**, **`geo_c15_sh_r55`(`dc_ratio=0.55`)는 UAV 저연산/1-core opt-in**으로 [`config/uav_imu_mono.cfg`](../config/uav_imu_mono.cfg)에 주석 프리셋 수록.
- [x] **후속 확장 2 — 임시 발판(Scaffold) KF 사후 컬링 (`kfcull.sharp_order`, `kfcull.scaf_redundant/blur/age`) 3종 실험 및 기각 (2026-12-31, 코드 원복 · `ctest 7/7`):**
  - *동기:* `cid_apartment1_1` 등 위기 구간에서 삽입은 허용하고 지나간 뒤 블러/버스트 발판 KF만 컬링으로 정리해 리셋 0과 맵·BA 경량화를 동시에 달성할 수 있는지 검증.
  - *실험 3종 (UGV `base` 5종 + UAV `cov15` 3종):* ① `ord` (`sharp_order=1`만: `apt1_1 rst 0→1`, `apt3_1 0→1`, `office_3 FA 3→13`), ② `scaf75` (`age=3, blur=0.85, is_burst, >=2 obs 75%`: 전체 KF의 55–62% 태그 후 활성 창 내 조기 삭제로 6/8 시퀀스 리셋 폭증 — `apt1_1 0→3`, `home1-3 0→1`, `V2_03 st 0→3`, `lm` 절감 미미), ③ `mature_scaf` (블러 전용 `sharp_rel<0.75`, 활성 BA 창 이탈 후 `age>=15`·`vi_ba_max_dt` 보호·`>=2 obs 80%`: `home1-3` 단 12개 컬링만으로 `rst 0→1 · rpe5 8.09→56.14% · ate6 0.300→1.054 m` 붕괴, `apt1_1 rst 0→2`, `V2_03 st rst 0→2`, `V2_03 mono rpe1 2.62→4.50%`, `kf_surv` 절감 0–4%).
  - *근본 원인 규명:* ① `>= 2` 타 관측 기준 완화 컬링은 3-view 맵점을 2-view로 떨어뜨려 후속 컬링/아웃라이어 제거 시 **연쇄 맵점 소멸(cascade deletion)**을 유발해 `ba_fixed` 앵커와 공시 그래프를 훼손, ② 현행 `kfcull.redundant=0.90`(>=3 obs 불변량) + `kfcull.cell_m`이 이미 UGV 85–91%를 안전하게 컬링 중이며, 생성 후 컬링은 생성 시점 Local BA 비용(`lm_ms`)을 전혀 줄이지 못함. **결론:** 사후 완화 컬링보다 **삽입 시점 선명도 유예(`kf.dc_blur_ratio/sharp_pre`)**가 구조적 우월해 시험 코드 전량 원복.

### `kf.decouple` Local BA 공시 창 기반 근본 수정 (`kf.dc_min_covis=15`) 및 UAV 프리셋 채택 (2026-12-31)
- [x] **근본 원인 규명 · 구현 · 전 플랫폼 검증 (`slam/system.h`, `slam/system_params.cpp`, `slam/system_track.cpp`, [`config/uav_imu_mono.cfg`](../config/uav_imu_mono.cfg) — `stereo`/`tof` 상속, `ctest 7/7`, `kf.decouple=0` 및 기존 `kf.decouple=1` 모두 5개 출력 파일 100% 바이트 동일):**
  - *근본 원인:* 기존 `need_keyframe_dc()`는 `ref_kf_->n_tracked(3)`(관측 ≥3회 점)과 `kf.dc_max_s=0.3`만 사용해 고속 구간(UZH `forward_7`, KF 간 `dp p90 1.22 m / dr p90 26°`)에서 KF가 줄어들수록 3회 이상 관측 점 자체가 줄어 `0.75 * ref_n` 기준이 같이 내려가는 **하향 래칫**을 유발했다. 그 결과 `n_inliers`가 `210→74` 바닥까지 추락하며 공시성 그래프가 단절(`ba_free 16→10`, `ba_fixed 20→7~11`, `ba_obs 7,408→3,480`)되어 stereo `forward_7` `ate6 0.037→0.316 m`·mono `0.223→0.740 m` 악화를 일으켰다.
  - *해결 (`slam/system_track.cpp` `need_keyframe_dc()`, 신규 opt-in 전부 기본 `0`):* `cur_`의 추적 인라이어가 15개 이상 겹치는 활성 KF 수(`n_covis`, `Map::update_covis` 동일 정의)가 `kf.dc_min_covis`(`-1`=`ba.max_free`) 미만이면 KF 생략을 금지해 Local BA 공시 자유 창 고갈을 원천 차단. 보조 기하·복구 opt-in(`kf.dc_max_base`, `kf.dc_max_rot`, `kf.dc_last_ratio`, `kf.dc_no_gap_rec`)도 함께 구현했으나, 단일 옵션 `kf.dc_min_covis=15`(`cov15`)가 UAV 16에서 정확도·비용·단순성 모두 복합 조합(`c15m`)을 상회해 `cov15`를 최종 채택.
  - *UAV 16종 단안 (`uav_imu_mono.cfg`, `sys.async=0`, `base → cov15`):* **붕괴 `0→0`**, **`rst 4→4`**, `cov 0.965→0.965`, **`rpe1 2.64→2.58% (−2.3%)`**, **`rpe5 1.83→1.72% (−6.0%)`**, **`ate6 0.0846→0.0776 m (−8.3%)`**, **`ate6_se3 0.1196→0.1079 m (−9.8%)`**, **`rev90 0.1068→0.1043 m (−2.3%)`**, **Loop FA `0/358 (0.0%)`**, **총 KF `10,330→8,492 (−17.8%)`**, **`lm_ms 655.0→510.9 s (−22.0%)`**, **`frame_ms p90 84.4→73.0 ms (−13.5%)`** (`forward_7 ate6 0.223→0.082 m, rev90 0.620→0.196 m`).
  - *UAV 16종 스테레오 (`uav_imu_stereo.cfg`, `sys.async=0`, `base → cov15`):* **붕괴 `0→0`**, **`rst 1→1` (EuRoC 11/11 전원 리셋 0)**, `cov 0.9867→0.9868`, `rpe1 1.94→2.01%`, `rpe5 1.28→1.30%`, **`ate6 0.0498→0.0493 m (−1.0%)`**, **`sd90_max 3.3→2.6%`**, **Loop FA `0/360 (0.0%)`**, **총 KF `9,680→7,464 (−22.9%)`**, **`lm_ms 786.0→562.9 s (−28.4%)`**, **`frame_ms p90 118.0→94.9 ms (−19.6%)`** (`forward_6 ate6 0.171→0.114 m`, `forward_7 sdrift90 1.1% · ate6 0.059 m`).
  - *UAV 16종 단안 비동기 (`uav_imu_mono.cfg`, `sys.async=1, sim_ms=150`, `base → cov15`):* **붕괴 `0→0`**, **`rst 6→5` (UZH 5/5 전원 리셋 0)**, `cov 0.9613→0.9613`, **`rpe1 2.89→2.81% (−2.8%)`**, **`rpe5 1.84→1.78% (−3.3%)`**, **`ate6 0.0839→0.0758 m (−9.7%)`**, **`ate6_se3 0.1195→0.1067 m (−10.7%)`**, **`rev90 0.1075→0.0983 m (−8.6%)`**, **Loop FA `0/278 (0.0%, +7%)`**, **총 KF `7,292→6,522 (−10.6%)`**, **대기(waits) `2,564→2,339 (−8.8%)`**, **`p90 72.5→65.4 ms (−9.8%)`**.
  - *UAV 섭동 50회 (`V1_02/V1_03/V2_03/MH_03/MH_05 × o0..4 × s1..2`, `sys.async=0`, `base → cov15`):* **붕괴 `0→0` (`sd90_max 7.4→7.0%`)**, **`rst 34(19)→33(18)`**, `cov 0.9251→0.9263`, **`rpe1 3.71→3.51% (−5.4%, 5/5 시퀀스 전승)`**, **`rpe5 2.11→1.92% (−9.0%)`**, **`ate6 0.0903→0.0830 m (−8.1%)`**, **`ate6_se3 0.1181→0.1058 m (−10.4%)`**, **`rev90 0.1433→0.1369 m (−4.5%)`**, `V2_03 max ATE 0.267→0.120 m (−55%)`, **Loop FA `0/1,748 (0.0%)`**, **총 KF `36,490→30,325 (−16.9%)`**, **`lm_ms 2,275.2→1,810.4 s (−20.4%)`**. *(UAV 98회 누적 Loop FA `0 / 2,744 (0.0%)`.)*
  - *UGV 판정 (`ugv_wheel_imu_mono.cfg`, `kf.decouple=0` 유지 · opt-in):* CID-SIMS 2종에서는 개선(`cid_office_3 ate6 0.112→0.074 m · rev90 0.299→0.135 m`, `cid_apartment1_3 rst 15→15 · rpe1 6.92→6.13%`, KF −10~12%)됐으나, OpenLORIS 14종에서 KF 절감이 `−4.5%`(`3,029→2,893`)로 작고 `home1-3`에 리셋 `0→1`(`ate6 0.300→0.335 m`)이 발생해 UGV 프리셋은 `kf.decouple=0` 유지(`sys.async_defer=5`로 연발 흡수).

### `lidar2d.ba` 저속 구간 다중 홉 스팬 (`lidar2d.ba_span_m=0.15`, `lidar2d.ba_span_max_rot=0.52`) 구현 및 UGV LiDAR 채택 (2026-12-31)
- [x] **근본 원인 규명 및 채택 (`slam/optimizer.{h,cpp}`, `slam/system.h`, `slam/system_params.cpp`, `slam/system_mapping.cpp`, [`config/ugv_wheel_imu_lidar.cfg`](../config/ugv_wheel_imu_lidar.cfg), `ctest 7/7`, 기본 `0` 100% 바이트 동일):**
  - *원인:* OpenLORIS 저속 구간(`office1-1..7` KF 스텝의 64–100%, `home1-5`의 83%가 `< 0.15 m`, p50 `0.044–0.131 m`)에서 2D ICP 복셀 양자화 오차(`kVoxelM=0.05 m`)가 인접 KF마다 고정 `sigma=0.05 m`로 누적 주입되어 `lidar2d.ba=1`이 `ba=0` 대비 10/13 시퀀스의 `rpe1` 및 `office1-2/5`의 `se3`를 열화시킴.
  - *대안 기각 (코드 정리):* 단순 인접 스킵(`skip15/25`)·인접 거리 비례 감쇠(`sqrt`/`linear`)는 `home1-3` 스케일 앵커 약화(리셋 또는 `ate6 0.641 m`), 무제한 다중 홉(`span15`/`span25`)은 급회전 시 슬라이딩 윈도우 ICP 요 드리프트 유입(`office1-4 ate6 0.023→0.054 m`, `home1-4` 리셋 1건), `ba_sigma=0.10`은 `home1-3`/`office1-4` 악화.
  - *해결 (`lidar2d.ba_span_m=0.15`, `lidar2d.ba_span_max_rot=0.52` ≈ 30°):* `imu->chain`을 최대 `2.5 s` 역추적하되 회전 `> 0.52 rad` 또는 `imu_break`에서 중단하고 평면 변위 `≥ 0.15 m`인 최근접 2D LiDAR KF 쌍에 인자를 주입(소형 스텝 복셀 노이즈 제거 + 메트릭 스케일 앵커 보존 + 급회전 요 드리프트 차단).
  - *OpenLORIS 14종 A/B (`sys.async=0`, `ba=1 → ba_span_m=0.15, max_rot=0.52`):* **`rst 0→0`**, **Loop FA `0/18 (0.0%)`**, **`rpe1 6.93→6.66% (−3.9%, mean 7.98→7.72%; ba=0 6.82% 역전, 11/13 개선)`**, **`rpe5 3.58→3.49%`**, **`ate6 0.0480→0.0453 m (−5.6%, mean 0.0803→0.0792 m)`**, **`se3 0.0704→0.0663 m (−5.8%)`**, **`sim3 sdrift90 5.88→3.99% (−32.1%)`**; 저속 타깃 `office1-1..7` **`rpe1 4.20→4.03% / ate6 0.0168→0.0157 m / se3 0.0329→0.0292 m`**(`office1-2 se3 0.051→0.041`, `office1-5 rpe1 3.74→3.33% · se3 0.036→0.023`, `home1-5 ate6 0.096→0.060 m`).
  - *OpenLORIS 14종 A/B (`sys.async=1, sim_ms=150`, 기본 실시간 모드):* **`rst 0→0`**, **Loop FA `0/32 (0.0%)`**, **`rpe1 6.95→6.88%`**, **`rpe5 3.93→3.40% (−13.5%)`**, **`ate6 0.0456→0.0417 m (−8.6%, mean 0.0783→0.0718 m)`**, **`se3 0.0759→0.0682 m (−10.1%, mean 0.1032→0.0918 m)`**, **`|log(scale)| 0.0355→0.0273 (−23.1%)`**, `sim3 sdrift90 6.46→5.93%`; `office1-1..7` **`rpe1 4.67→4.53% / ate6 0.0158→0.0140 m / se3 0.0370→0.0335 m`**(`office1-2 se3 0.056→0.028`, `office1-4 ate6 0.041→0.017`).

### `vi_apply()` 지역 스케일 보정 (`vi.realign_local=1`, opt-in) 구현 및 검증 (2026-12-31)
- [x] **구현 및 전 플랫폼 검증 (`slam/system_vi.cpp`, `system_async.cpp`, `system_reloc.cpp`, `system.{h,cpp}`, `system_params.cpp`, `docs/cid_tracking_lost.md` §5.9, `ctest 7/7`, 기본 `0` `office1-4` 바이트 동일):**
  - *구조:* `"vi realign"` 시점에 정상 체크 이력(`vi_last_ok_t_`)이 있고 동결 가능한 과거 KF(+타 계보)가 `>= 20`개 이상이면 과거 KF/맵점은 강체(`1.0×`)로 동결하고, 최근 체크 창 시작 `t_act0`(공시 프론티어 `<25 s` 보호 포함) 이후 활성 구간만 연속 앵커 $O$ 기준 균일 Sim(3)로 재스케일(`sys.async=1` `bg_frame_t_` 핸드오버 합성; 드리프트 역추적·5초 램프 변종은 `office_3`/`wb apt1_3` FA 악화로 기각·제거).
  - *`wheel_bridge` (`fix=3`, `loop.scale_gate=0`):* CID-4 `a150` **`FA 16/658(2.4%) → 0/548(0.0%, max 0.28 m)`**, `rst 21→20`, `cov 0.867→0.877`, **`ate6 0.280→0.236 m (−15.7% vs base, −21.6% vs sg25)`**; 12런 쌍체 섭동(`vs wb_fix3+sg25`) **`FA 39/821(4.75%) → 27/1,431(1.89%, −60.2% FA율 · 루프 +74%, max 1.17→0.43 m)`**, **`ate6 0.295→0.264 m (med 0.264→0.203 m)`**(단 `rst 57→62`, `rpe1 5.49→6.95%`).
  - *기본 UGV 21 (`a150`/`s0`) & UAV (`s0`):* `a150` 동일 바이너리 10종 `rst 27→25`(OpenLORIS 14/14 무리셋), `ate6 gm 0.1494→0.1431 m`, `loops 671→824 (+23%)`, `s0` 무리셋 장기 3종 완승(`cid_office_3 FA 3/126→0/118, ate6 0.112→0.099 m`), UAV `V1_03 ate6 0.136→0.115 m (−15.4%)·rpe10 −24.5%·FA 0/65`. 단 다중 리셋 `apt1_3` 상충(`FA 0→4~5`)으로 기본 프리셋 `0` 유지, 장기 단일-계보/`wheel_bridge` 권장 opt-in 확정.

### Cold-start / `ep>=1` 고동적 리셋 직후 스케일 tail 해소 — `submap.reloc_unaligned=1` UAV 채택 (2026-12-30)
- [x] **근본 원인 규명 및 채택 ([`config/uav_imu_mono.cfg`](../config/uav_imu_mono.cfg), [`tools/cold_start_eval.py`](../tools/cold_start_eval.py), 상세 [`docs/cold_start.md`](cold_start.md) §12.5):**
  - *원인:* `ep>=1` 최악 8건(`|ls|_init 5.67~28.54%`) 전원 `V2_03_difficult` 리셋 직후 저속 병진+급회전 4.0 s 구간(`48~59 KF`)에서 IMU 없는 단기선 단안 삼각측량 편향(`new_depth_ratio 0.38~0.63`)으로 내부 스케일이 5×~300× 지수 축소(implosion)되고 `vi.init_map_ba=1`이 이를 허위 `ba_z +0.37~+0.55 m/s²`로 흡수. 대안 5종(전역 시차 강화, `ba=0`, `init_s=1.5/2.0`, 사전 자이로 BA `KImuRot`, `vi.init_slide=3 + vi.init_max_drift=0.50`)은 모두 조기 이탈 또는 Rolling-Start 저여기 오발동(`rst 3(12)→6(18)`)으로 기각·코드 원복(`ctest 7/7`).
  - *해결 (`submap.reloc_unaligned=1`, 기존 `slam/system.cpp:578` opt-in, C++ 기본 `0`):* `!vi_done_` 키프레임(`bg_sync()` 이후, `sys.async=1` 스레드 안전)에서 `reloc.pnp4=1` + 2프레임 일관성 + `vi.ba_gap_rec_reloc=1`로 동결 메트릭 서브맵에 즉시 복귀(10/10건 83~103 inliers, `grav 0.87~1.24°`)해 4초 단안 축소를 원천 우회.
  - *UAV 66회 (`16 클린 + 50 섭동`, `sys.async=0`):* **`ep>=1 |ls|_init p50/p90 2.74%/20.29% → 1.01%/2.60% (max 2.96%)`**, `|ls|_seg p90 20.87→12.84%`, `grav p90 2.85→1.68°`, `ep>=1 realigns 9→3`, **`ALL |ls|_init p90 7.75→3.91% (−49.5%)`**, `realign` grav 악화 `2→0`, **Loop FA `0/2,460 (0.0%)`**. 클린 16: 15/16 바이트 동일, `V2_03` `cov 0.86→0.89, rpe1 4.00→3.43%, ate6 0.122→0.105 m`. 섭동 50: 붕괴 `0`(max `sdrift90 7.41%`), 40/50 동일, `V2_03` `cov 0.854→0.883, rpe1 3.79→3.34%(p90 9.74→7.08%), ate6 0.110→0.106 m`.
  - *`sys.async=1` (`a150`, `V2_03` 클린+섭동10) · Rolling-Start · 자식 프리셋:* `a150` **`rst 30→26`**, `cov 0.853→0.883`, `rpe1 3.98→3.63%`, `rev90 0.193→0.173 m`, **`ep>=1 |ls|_init p90 45.63→0.72%`**, **Loop FA `0/305 (0.0%)`**; Rolling-Start UAV 45슬라이스 `STABLE 34/45 (76%)` 회귀 0; 자식 `uav_imu_stereo`(3종)·`uav_imu_mono_tof`(1종) 4/4 바이트 동일, `ugv_wheel_imu_mono` 독립·미적용.

### `sys.async` 비동기 백엔드 완결 · 무손실 `tri_ms`/`ba_ms` 가속 · `seeds` 수정 & `extract_gftt` 오버랩 · UAV `async_defer=3` 채택 (2026-12-28 ~ 2026-12-30)
- [x] **1차 해결 (2026-12-28, `slam/system_async.cpp`, `system_vi.cpp`, `system.cpp`, `system_track.cpp`, `matcher.cpp`, `slam/kernel/ba_kernel.cpp`, `apps/run_seq.cpp`):**
  - *근본 원인 6종 해소:* `bg_handover()` `fr_*` IMU 전파 + 지연 `dt > 0.06 s` prior 완화, `bg_seed_mps_` 기반 정밀 `klt_seed_n_` 보정 + `Map::replace` 포워딩, `bg_dyn_grid_` 스냅샷, 적응형 지연(`sys.async_defer_adapt`/`ratio`/`dps`), `Matcher::search_triangulation` `32×32` 에피폴라 격자 가속(5/5 바이트 동일: `tri_ms` **4.1–7.1×↓**, `home1-3 152.4→22.8 ms`), `ba_kernel` L1d 연속 `6×6` 블록 Schur 누적기 `Bblk`(3/3 바이트 동일, `ba_idm_kb max 173.3 KB`: `ba_ms` **1.5–2.1×↓**, `lm_ms` 누적 1.96–2.90×↓), `run.pace_hz` 실스레드 페이싱.
  - *초기 검증:* Robot 16 `sim_ms=150` `ate6 0.1861→0.0942 m (−49.4% vs s150, −6.5% vs sync)`·OpenLORIS 14 `rst 3→0`·`nkf −37%`·`home1-3 p50 168.6→7.4 ms`; `MH_03_medium` 섭동 20회 `rst 2, col 0, sim3 0.0284(max 0.035)`; UGV 30 Hz 실스레드 `p90 31.2~33.3 ms ≤ 33.3 ms` 실시간 달성 및 2026-12-29 `config/ugv_wheel_imu_mono.cfg` 공식 채택.
- [x] **2차 완결 (2026-12-30, `slam/system.{h,cpp}`, `slam/system_params.cpp`, `slam/system_async.cpp`, `config/uav_imu_mono.cfg`, `ctest 7/7`, `sys.async=0` 100% 바이트 동일):**
  - *핵심 수정 3종:* ① `bg_handover()`에서 `cur_.mps`의 `Map::replace` 체인도 추적하고 `seeds` 수집을 `bg_sync()` 이후로 이동해 `track_seeded(seeds)`의 병합 점 누락 버그 해소, ② `klt != 2`에서 백엔드 실행 중일 때 `bg_sync()` 대기 전에 순수 `extract_gftt()`를 병렬 선행해 실스레드 대기 시간 절감, ③ `sys.async_defer_flow_px`(기본 `0`=레거시 `hi_flow_px/12 px`, `<0`=해제) 추가로 UAV 고속 비행에서 하드코딩 `12 px`가 지연의 ~85%를 막던 병목 해소.
  - *UGV 21종 (`a150`) & 30 Hz 실스레드 검증:* `val_eskf_m3_a150` 대비 **Loop FA `7/953 (0.73%) → 3/811 (0.37%, −57%)`**(20/21 시퀀스 `0.0%` FA), **`ate6 0.1245 → 0.1064 m (−14.5%)`**, `cid_apartment1_3` `rst 17→16`·`ate6 0.263→0.120 m (−54%)`·`FA 2/162→0/306 (0.0%)`. 비페이싱 실스레드 3회 반복 `office1-4` 3/3 `scale 0.937~0.973`·`FA 0/13`·`home1-3` 3/3 **`rst 0`**·`FA 0/23`(기존 스케일 분기/리셋 해소); `run.pace_hz=30`에서 `home1-3` **`waits 129(2.79 s) → 59(0.92 s, −67%)`**, `p50/p90 9.3/32.1 ms ≤ 33.3 ms`, `office1-4` **`1 wait (61.7 ms)`**, `p50/p90 10.1/29.1 ms`, `FA 0/14`.
  - *채택 — `config/uav_imu_mono.cfg`에 `sys.async_defer=3, adapt=1, ratio=0.55, dps=180, dt_k=1.8, flow_px=-1` 공식 채택 (`uav_imu_stereo`/`tof` 상속, `sys.async=0` 영향 0):*
    - **UAV 16종 (`a150`, `d0 → d3nf`):** **`rst 9 → 7 (−22.2%, UZH 5 3→1)`**, **`ate6 0.1178 → 0.1115 m (−5.3%)`**, **`se3 0.1699 → 0.1647 m`**, **`rev90 0.189 → 0.162 m (−14.3%)`**, **Loop FA `0/258 (0.0%)`**, **`kfs 14,284 → 7,293 (−48.9%)`**, **`waits 12,305(1,071 s) → 2,569(141 s, −86.8%)`**, **평균 `p50 48.7 → 19.8 ms (−59.3%)`**(16종 전원 `16.9~25.0 ms`).
    - **UAV 섭동 20회 (`MH_03`+`V2_03`, `o0..4 × s1..2`, `a150`):** **`rst 33 → 27 (−18.2%, V2_03 32→26)`**, 붕괴 **`0→0`**, `cov 0.8975→0.9095`, **`rpe1 3.60→3.38%`**, **`rpe5 2.41→1.94% (−19.5%)`**, **`ate6 0.0789→0.0723 m (−8.4%)`**, **`se3 0.1100→0.0936 m (−14.9%)`**, **`p50 51.8→20.1 ms (−61.2%)`**, **Loop FA `0/314 (0.0%)`**.
    - **UAV 실스레드 20 Hz (`run.pace_hz=20, sim_ms=0, -j 1`, `d0 → d3nf`):** `V1_03_difficult` **`p50/p90 25.0/65.6 → 14.6/25.6 ms`**·**`waits 943(26.9 s) → 71(1.29 s, −95.2%)`**·`sd90 5.3→4.3%`·`FA 0/71`; `V2_03_difficult` **`p50/p90 25.1/62.4 → 18.0/42.5 ms ≤ 50 ms (20 Hz 실시간 달성)`**·**`waits 756(16.8 s) → 167(2.69 s, −83.9%)`**·`rpe1 4.34→3.68%`·`sd90 6.1→5.2%`·`FA 0/37`.
    - **자식 프리셋 `uav_imu_stereo.cfg` (3종 `V1_01`/`V2_03`/`indoor_forward_7`, `a150`):** `rst 2→2`, `FA 0/82 (0.0%)`, **`p50 85.6 → 10.9 ms (7.9×↓)`**, **`waits 263.9 → 46.4 s (−82.4%)`**, `V2_03 ate6 0.069→0.060 m`.

### CID-SIMS 잔여 `tracking lost` 근본 원인 종결 · `wheel_bridge_fix` / `loop.scale_gate` · 비균등 FOE/TTL 특징점 추출 검증 (2026-12-30)
- [x] **근본 원인 규명 및 opt-in 정제 (`fcaa2eb`, `837b5fe`, 상세 [`docs/cid_tracking_lost.md`](cid_tracking_lost.md) §5.7, §7):**
  - *프론트엔드 물리적 한계 확정:* `cid_floor13_1` 위기 프레임(`ok < 35`) KLT 이탈의 80.5%가 `fb > 0.5 px`이고 그중 **67.8%가 `> 2.0 px`**(근접 벽 19프레임 연속 모션 블러 `lapVar 14–36` 패치 오수렴). `klt.hi_fb_px=0.9/1.5` 기각 → 단안 KLT는 `own_win_hi=21`이 한계.
  - *`track.wheel_bridge_fix=3` & `loop.scale_gate=0.25` (기본 `0`, 바이트 동일, `ctest 7/7`):* `create_points(kf2)` 1.0° 재삼각측량 누수 차단(`& 1`) + `sys.async=1` `kf2` 동기 백엔드(`& 2`) + `vi_apply()` 누적 재스케일 FA 차단 깊이비 게이트(`loop.scale_gate`). `a150` 쌍체 섭동 12런에서 `rst 77→57 (−26%)`(or `fix=0` `47, −39%`), **FA `63/1,457→39/821 (−38%)`**, 붕괴 `0`, 단 블라인드 휠+단기선 2-view 본질 오차로 `win20 0.1559→0.2175 m (+40%)` → 기본값 불변(`track.wheel_bridge_s=0`), 연속성 우선 권장 opt-in 조합 확정.
  - *`loop.scale_gate=0.25` 단독 기본 채택 검증 → 기각:* UGV 21 `a150`에서 `cid_apartment2_1` 정상 루프 기각 후 붕괴(`ate6 0.162→1.030 m`, FA `7/976→9/727`), UAV 16 `s0`에서 `V1_03_difficult` 정상 루프 `86→29` 기각(`ate6 0.136→0.180 m, +32%`), 완화값 `0.35`도 CID-7 FA `7→11` 악화 → `wheel_bridge` 전용 opt-in 유지.
- [x] **추가 단안 탐색 — `vi realign` 융합/가변 댐핑 및 비균등 FOE/TTL 특징점 추출 8종 검증 (`a3594b1`, `507b47d`, `2558651`, 상세 [`docs/cid_tracking_lost.md`](cid_tracking_lost.md) §5.8) → 전부 기각 · 코드 원복:**
  - *`vi realign` 융합/가변 댐핑 (CID-4 `a150` vs `val_eskf_m3_a150`: `rst 26, win20 0.1538 m, FA 3/588`)*: `wheel.realign_fuse=1`($\sqrt{w \cdot vi}$) `win20 +40%`, `vi.realign_damp=0.4, damp_mag=0.25` `win20 +43%`·FA `18/639` (등속 직선 복도 `floor13_1` 저여기 IMU 미추종으로 `win20 +44~53%` 악화).
  - *비균등 소실점(FOE)/생존시간(TTL) GFTT 특징점 추출 8종 (전부 기각 · `feat_kernel` 원복)*: ① 정적 FOE(`foe_bias=3.0, md=0.5`, `win20 +26%`, FA `26/451`), ② 자이로 회전 유입(`turn_s=0.30`, `win20 +84%`), ③ 순수 랭킹(`bias=1.0, md=0`, FA `38/437`), ④ 약한 FOE+간격(`bias=0.5, md=0.2`, `win20 +105%`), ⑤ 속도 가변(`vmin=0.55, wmax=0.25`, FA `58/573`), ⑥ 고속 직진(`vmin=0.65, wmax=0.20`, `win20 +21%`, `apt1_3` FA `2→25`, `cafe1-2 ate6 0.146→0.181`), ⑦ 2-pass 75% 8×6 균등 바닥 + 25% 중앙 고정(`ttl_bonus=0.25, motion=0`, `rst 26`, `win20 +17%`, `office_3 ate6 0.139→0.317`·FA `0→9`, `fl13 rst 3→4`), ⑧ 2-pass 75% 균등 + 25% 전후진·회전 TTL(`ttl_bonus=0.25, motion=1`, `rst 26→29`, `win20 +32%`, FA `12/508`).
  - *결론:* 전역 최강 Shi-Tomasi 코너(`gftt.n=800, min_dist=8`)를 약한 코너로 대체하면 블러·시점 변화·MIH 재방문 재현성이 일관되게 저하됨. 순수 Shi-Tomasi 균등 추출이 국소 최적이며 단안+IMU+Wheel 파레토 경계 최종 확정.

### 포어그라운드 15-state ESKF (IMU + 휠/NHC + 시각) 구현 · UGV `track.eskf=3` 채택 · UAV 검증 (2026-12-30)
- [x] **구현 및 단위 테스트 (`slam/eskf.{h,cpp}`, `slam/CMakeLists.txt`, `slam/system{,_params,_vi,_track,_async,_reloc}.cpp`, `slam/system.h`, `tests/test_m3.cpp` `test_eskf()`, `ctest 7/7`):**
  - *구조:* 15-DoF error-state `[δθ, δp, δv, δba, δbg]` 중점 IMU 전파 + 휠 속도/NHC(횡·수직 0속도) 업데이트(자이로-휠 요 슬립 게이트 + 3-DoF 마할라노비스 `chi2_wheel=12.84`) + 6-DoF 시각 포즈 업데이트(`chi2_vis=30.0`, `inl>=50` 영구 이탈 방지) + ZUPT + Joseph form 공분산 + `sys.async=1` `bg_handover()` `[kf->t, last_.t]` 재전파. 신규 옵션 `track.eskf` (`0`=off, `1`=prior+coast, `2`=모션 모델 포함, `3`=병렬 Coast/상태 추정 전용), `track.eskf_{wheel,prior_cov,output,vis_p,vis_r,chi2_wheel,chi2_vis}` (C++ 기본 `0`, 바이트 동일).
  - *단위 테스트 (`test_eskf`):* 원운동 해석해 `dp 5.30e-7 m / dr 1.11e-15 rad`; 가속도 바이어스 `0.44 m/s²` 2초 블라인드 코스트에서 IMU 단독 `dp 0.868 m / dv 0.861 m/s` → ESKF+휠 **`dp 0.028 m (31×↓) / dv 0.020 m/s (43×↓)`**; 요 슬립·속도 스파이크 거부 및 SPD 공분산 확인.
- [x] **채택 — `config/ugv_wheel_imu_mono.cfg`에 `track.eskf=3` 공식 채택 (`lidar`/`stereo`/`tof` 자식 3종 상속):**
  - **UGV 21종 (`OpenLORIS 14 + CID-SIMS 7`, `sys.async=1, sim_ms=150`, `val_eskf_base_a150 → val_eskf_m3_a150`):** `kf_traj.txt` **`21/21` 바이트 동일**(회귀 0: OpenLORIS 14 `rst 0`, CID 7 `rst 28`, `ALL 21 ate6 0.1246→0.1245 m`, `win20 0.1126→0.1125 m`, `Loop FA 7/953(0.73%)` 동일). **Intra-Coast 변위 드리프트(`n=381`):** **`p50 0.76→0.37 cm (−51%)` / `p90 3.41→1.49 cm (−56%)` / `max 10.67→3.03 cm (−72%)`**(`cid_floor13_1` `max 10.67→0.61 cm (−94.3%)`). 오버헤드 `~0.02 ms/frame`.
  - **`sys.async=0` (`home1-3`, `office1-4`, `cid_floor13_1`, `cid_apartment2_1`):** `kf_traj.txt` **`4/4` 바이트 동일**, Intra-Coast 드리프트(`n=169`) **`p50 0.56→0.41 cm (−27%)` / `p90 2.59→1.36 cm (−48%)` / `max 5.72→2.19 cm (−62%)`**.
  - **자식 프리셋 & 실스레드 30 Hz:** `ugv_wheel_imu_lidar.cfg` · `ugv_wheel_imu_stereo.cfg` (`office1-4`, `home1-3`) `kf_traj.txt` **`4/4` 바이트 동일**(전 지표 0 차이); 실스레드 `run.pace_hz=30, sys.async=1, sim_ms=0`에서 `home1-3 rst 0 / ate6 0.124 m / p50 9.17 ms`, `office1-4 rst 0 / ate6 0.035 m / p50 9.57 ms`.
- [x] **기각 / 미채택 (`opt-in` 유지):**
  - *`track.eskf=1` (UGV 21종 `a150`):* `ate6 0.1246→0.1120 m (−10.1%)`, CID `rpe1/5 −9.9%/−15.0%` 개선이나 `cid_office_3` 연쇄 `vi realign`으로 **Loop FA `0/385→44/356 (12.4%)`**(전체 `0.73→5.27%`) 및 `win20 +10.3%` 악화로 기각.
  - *`track.eskf=2` (UGV 4종 `s0`/`a150`):* 단안 스케일 드리프트 구간에서 휠 미터 속도와의 스케일 불일치가 KLT 초기 흐름 편향을 유발(`win20 0.205→0.324`, `apt2_1 FA 1→9`)해 기각.
  - *UAV (`config/uav_imu_mono.cfg`, 8종 `V1_03/V2_03/MH_03~05/indoor_forward_7,9,10`, `s0` & `a150`):* `m3`는 `kf_traj` 8/8 바이트 동일이나 휠 없는 환경에서 Intra-Coast 드리프트(`V2_03`: `s0 p90 3.11 cm`, `a150 p90 6.96 cm`)가 기본과 완전 동일(이득 0); `m1_a150`은 Loop FA `0/237(0%)`·`rst 5→4`이나 `win20 0.1381→0.1397 m`·`ate6 0.143→0.149 m` 혼재 → UAV는 `track.eskf=0` 유지.

### 전 플랫폼 무손실 백엔드 가속 (`FlatIdMap` + flat covis/cull/local_map/BA) & `klt.pred_fast_lvl=1` 전 플랫폼 검증 (2026-12-30)
- [x] **채택 (무손실 내장, 전 플랫폼 100% 바이트 동일) — `FlatIdMap` + flat 카운터 + `cull_keyframes` 2-pass early-exit (`slam/map.{h,cpp}`, `slam/system_track.cpp`, `slam/system_mapping.cpp`, `slam/optimizer.cpp`, `ctest 7/7`):**
  - *핵심 변경:* (1) `MapPoint::obs` 및 `KeyFrame::covis`를 `std::map`(`IdMap`)에서 id 정렬 `FlatIdMap<KeyFrame, int>`(선형 탐색 `<=12` / 이진 탐색, 노드 힙 할당 0)로 교체(`FlatIdMap::set` 단일 탐색 포함), (2) `Map::update_covis_one/batch`를 재사용 `CovisScratch`(`cnt[]` + flat `dirty_flag`/`dirty_list` + 정렬된 `covis` two-pointer 병합)로 교체, (3) `System::update_local_map` 및 `local_ba` `shared` 링을 `kf->id` 기반 flat 배열로 교체, (4) `System::cull_keyframes`에 flat `t_pos` + `live_after` 조기 종료 + 정확한 동치 2-pass early-exit 중복성 판정 적용, (5) `run_ba_kernel`에서 `mp->sorted_obs()` 복사 제거(`mp->obs` 직접 참조), `ci`/`is_free`/`vbi`/`imu_pred`를 `FlatIdMap`화, `ORef::pi_idx`로 `IdMap<MapPoint, size_t> pidx` 제거.
  - *100% 바이트 동일성 (`traj.txt` & `kf_traj.txt`, 7/7 전 플랫폼 기준선 대비 `True`):* `indoor_forward_7`(UAV Stereo), `V2_03_difficult`(UAV Stereo & UAV Mono), `MH_04_difficult`(UAV Stereo), `home1-3`(UGV Stereo · UGV Mono · UGV LiDAR).
  - *속도 향상 (vs `b069796`, 100% 동일 궤적):*
    - `indoor_forward_7` (UAV Stereo): **`fuse 191.69→19.35 s (9.91×↓)`**, **`kfcull 37.86→2.73 s (13.89×↓)`**, **`ba 89.37→56.11 s (1.59×↓)`**, **`lm 365.26→108.27 s (3.37×↓)`**, **`total 462.05→193.19 s (2.39×↓, −268.9 s)`**.
    - `V2_03_difficult` (UAV Stereo / Mono): Stereo **`fuse 5.20×↓, kfcull 7.81×↓, ba 1.25×↓, total 1.33×↓`**; Mono **`fuse 20.92→4.51 s (4.64×↓), kfcull 3.38→0.48 s (6.98×↓), ba 1.18×↓, total 1.22×↓`**.
    - `home1-3` (UGV Stereo / Mono / LiDAR): Stereo **`fuse 3.30×↓, kfcull 6.16×↓, ba 1.21×↓, total 1.21×↓`**; Mono **`fuse 8.93→1.83 s (4.87×↓), kfcull 1.12→0.17 s (6.46×↓), ba 40.83→22.13 s (1.84×↓), total 1.52×↓`**; LiDAR **`fuse 3.38×↓, kfcull 5.55×↓, ba 1.19×↓, total 1.12×↓`**.
- [x] **전 플랫폼 `klt.pred_fast_lvl=1` 검증 및 선택 채택 (`config/ugv_wheel_imu_lidar.cfg` 채택, 순수 Mono 기각):**
  - *채택 — `config/ugv_wheel_imu_lidar.cfg` (OpenLORIS 14, `p7_l2d_zt → all_ugv14_lidar_fl1`, `sys.async=0`):* **`rst 0→0`**, **`rpe1 8.14→7.98% (−2.0%)`**, `rpe5 3.84→3.84%`, **`ate6 0.0826→0.0803 m (−2.8%)`**, **`se3 0.1064→0.0966 m (−9.2%)`**, **`klt_s 180.9→115.7 s (1.56×↓)`**, **`frame_ms50 10.68→7.91 ms (−26%)`**, **Loop FA `0/31 (0.0%)`**.
  - *미채택 (기본 `0` 유지) — 순수 Mono 프리셋:*
    - `uav_imu_mono.cfg` (UAV 16, vs `cs_uav16/uav16_cmap`): `rst 4→6` (`V2_03 3→4`, `f5 0→1`), `ate6 0.1102→0.1339 m (+21.5%)`, `se3 0.1553→0.1849 m` (Loop FA `0/425`).
    - `ugv_wheel_imu_mono.cfg` (UGV 21, vs `ugv_base_sync`): OpenLORIS 14는 `rst 0, ate6 0.0940→0.0865 m, klt 1.76×↓`로 양호하나 CID-SIMS 7에서 `rst 26→28` (`apt1_1 0→2`), `ate6 0.1323→0.1743 m (+31.7%)`, Loop FA `6/433 (1.4%)` 악화.
  - *물리적 결론:* `klt.pred_fast_lvl=1`은 **메트릭 센서(Stereo · 2D LiDAR)로 3D 예측 오차가 ~12 px 이내에 고정되는 프리셋**에서만 정확도 동등/개선 + KLT 1.6~2.5× 가속이 성립하며, 순수 Mono 고기동/급회전에서는 2-level 축소가 트랙 소실·리셋을 유발함.

### Sparse Stereo 고도화 A1~A5 검증 · `a1r2_fl1` UAV 채택 · `klt.pred_fast_lvl=1` UGV 채택 (2026-12-30)
- [x] **구현 및 바이트 동일성 (`slam/system_stereo.cpp`, `system_track.cpp`, `system_vi.cpp`, `system.cpp`, `system.h`, `system_params.cpp`, `ctest 7/7`):**
  - **A2 `vi.stereo_init_s`**(기본 `0`, `stereo_on_` 단축 중력 초기화 창), **A3 `stereo.lost_bridge_s`**(기본 `0`, 1-KF 스테레오 IMU 브리지), **A4 `klt.pred_fast_lvl`**(기본 `-1`, `klt.predict` 활성 시 `max_level=fl, fb_levels=0` 고속 추적 후 미스 점만 풀 피라미드 폴백), **A5 `stereo.epi_dy_calib=2`**(2D KLT 대응점 기반 2-DoF Pitch/Roll `R_rl` Huber Gauss-Newton 온라인 보정 + `set_stereo` BA 반영).
  - 기본값(`off`)에서 `e67ceaa` 대비 `V1_01_easy`(`uav_imu_stereo`)·`office1-4`(`ugv_wheel_imu_stereo`) **100% 바이트 동일 (`traj=True, kf_traj=True`)**. 타깃 A/B 26런 전체 루프 FA **`0/1,060 (0.0%)`**.
- [x] **채택 — `config/uav_imu_stereo.cfg`에 `a1r2_fl1` 공식 채택 (`epi5 + epi_levels=3 + epi_dy_calib=2 + epi_klt(w21,j4,fb1) + ba_max_depth_b=0 + klt_gate=2 + klt.pred_fast_lvl=1`):**
  - *핵심 발견:* **A1**(`epi_klt=1`에서 불필요한 `ba_max_depth_b=30` 절단 해제) + **A5**(`epi_dy_calib=2`가 `V2_03` 외참 오차 `(+0.221°,+0.021°)` 검출·`epi_px 1.847→0.170 px (10.9×↓)`, 정상 리그 `applied=0` 무개입) + **A4**(`klt.pred_fast_lvl=1`) 결합으로 전 벤치마크에서 기존 `klt+c3` 완승:
  - **EuRoC 11 (`sys.async=0`, vs `c3`):** **`rst 1→0 (11/11 무리셋!)`**, `col 0(max 3.3%)`, **`cov 0.9745→0.9817`**, `rpe1 2.022→2.016%`, **`rpe5 1.259→1.222%`**, **`ate6 0.0440→0.0425 m`**, **`se3 0.0505→0.0488 m`**, **`rev90 0.0943→0.0835 m (−11.5%)`**, **`st 461.9→134.2 s (3.44×↓)`**, **`klt 442.6→211.2 s (2.10×↓)`**, **`ba 500.4→383.2 s (−23.4%)`**.
  - **UZH-FPV 5 (`sys.async=0`, vs `c3`):** `rst 0→1`, `col 0(max 1.7%)`, `cov 0.9979`, **`rpe1 1.902→1.773% (−6.8%)`**, **`rpe5 1.510→1.429% (−5.4%)`**, **`ate6 0.0773→0.0705 m (−8.8%)`**, **`se3 0.1389→0.1084 m (−22.0%)`**, **`st 256.2→84.4 s (3.04×↓)`**, **`klt 320.1→127.5 s (2.51×↓)`**, **`ba 438.3→270.8 s (−38.2%)`**. **UAV 16 Loop FA `0/415 (0.0%)`**.
  - **`V2_03` 섭동 20회 (`o0~o4 × s1~s4, drop=0.05`, vs `c3`):** **`rst 27→21 (−22.2%, zero_rst 3→8/20)`**, `col 0(max 2.76%)`, **`rpe1 1.959→1.891%`**, **`ate6 0.1022→0.0759 m (−25.7%)`**, **`se3 0.1031→0.0765 m (−25.8%)`**, **`rev90 0.2276→0.1664 m (−26.9%)`**, **`st 1,710.4→465.1 s (3.68×↓)`**, **`klt 635.0→328.6 s (1.93×↓)`**, **Loop FA `0/1,552 (0.0%, max 0.135 m)`**.
- [x] **채택 — `config/ugv_wheel_imu_stereo.cfg`에 `klt.pred_fast_lvl=1` 공식 채택 (OpenLORIS 14 전체, `ol14_e3 → ol14_fl1`):**
  - `rst` **`0→0`**, **`rpe1 6.161→6.110%`**, **`rpe5 2.766→2.741%`**, `ate6 0.0282 m`, **`se3 0.0474→0.0444 m (−6.3%)`**, `max_sd90(excl cafe1-2) 7.49→6.91%`, **`klt_s 253.0→123.8 s (2.04×↓)`**, **Loop FA `0/31 (0.0%, max rot 2.00°)`**.
- [x] **opt-in 유지 판정 (기본 `0`):**
  - **A2 `vi.stereo_init_s=1.5`:** `V2_03 o4_s1`(`c3`) `rst 6→1 (−83%), cov 0.85→0.94, FA 0/81`, `home1-3 cov 0.95→0.98, ate6 0.158→0.151 m` 유망하나 OpenLORIS 저속 `office1-*`에서 `se3 0.0444→0.0528 m` 소폭 트레이드오프로 opt-in 유지.
  - **A3 `stereo.lost_bridge_s=0.8`:** 정상 발동·FA `0`, `ek_o3s4 rst 4→3`이나 1 s 이상 암전 연쇄 리셋은 미해소 → opt-in 유지. *(A5 `mode=3` 3-DoF yaw 자유도는 비가관측으로 `V2_03 sc 1.071` 편향 확인 후 제거.)*

### Sparse Stereo 잔여 과제 일괄 해소 · `stereo.epi_levels=3` UGV 채택 · `klt_gate=2` / `feat_kernel` 고속화 (2026-12-29)
- [x] **KF 미채택 프레임 `stereo_depth()` 호출 비율 계측 (종결 — 지연 불필요 확정):**
  - 실제 KF 생성(`lm_ms > 0 || ba_ms > 0`) 기준 분리 집계: `baopt_eur_c3`(EuRoC 11) `nonkf 159/7,310(2.2%)` 중 `149`건이 `NotInit` 필수 호출 → 실제 낭비 **`10건(0.14%)`**; `dc_e5_b30dy`(UAV 16) 실제 낭비 **`17/11,697(0.15%)`**; `dc_ol_b30dy`(OpenLORIS 14) **`0/3,379(0.00%)`**; `st_c3_v203.p`(섭동 5회) **`45/5,571(0.81%)`**. 추적 중 `pose_only()`가 `f->kpr` 우안 잔차를 직접 사용하므로 현행 호출 위치 유지.
- [x] **구현 및 바이트 동일성 (`slam/system_stereo.cpp`, `slam/kernel/feat_kernel.{h,cpp}`, `slam/orb_features.{h,cpp}`, `slam/system.{h}`, `slam/system_params.cpp`, `tests/test_m7.cpp` #8b 추가, `ctest 7/7`):**
  - `stereo.klt_gate=2`(`epi` 1D ZNCC 게이트, `epi_ox_/oy_` 및 `st_pyr_r_` 공유)·`3`(KLT 게이트에 `stereo.fb_levels`/`stereo.max_iters` 연동), `stereo.epi_levels=3`(`2→1→0` 3단 coarse-to-fine + top-2 피크 전달), `stereo.epi_step`(최상단 스텝 폭), `feat_kernel` 자체 `FAST-9 + Shi-Tomasi`(`gftt.fast > 0`을 `own` 커널 지원으로 확장) 및 2× 다운샘플+원본 4×4 피크 스냅(`gftt.det_ds=1|2`).
  - 기본값(`epi_levels=2, epi_step=1.0, klt_gate=1, fast=0, det_ds=0`)에서 `d5897ec` 대비 `V2_03 o4_s1` `traj.txt`/`kf_traj.txt` **100% 바이트 동일 (`traj=True, kf_traj=True`)**.
- [x] **`stereo.klt_gate=2` (`epi` 게이트) & `stereo.epi_levels=3` A/B 검증:**
  - *`UZH indoor_forward_7` (`epi5` DSP 모드, 186k점 검사):* `klt_gate=1`(4레벨 KLT) `klt_s 50.74 s(p99 63.2 ms, 게이트 오버헤드 +26.40 s)` → `klt_gate=3` `40.99 s(−37%)` → **`klt_gate=2` `30.08 s(p99 31.2 ms −51%, 게이트 오버헤드 +5.74 s = 4.60×↓)`**, **`ate6 0.077→0.042 m (−45%)`**, `se3 0.088→0.046 m (−48%)`, `rev90 0.181→0.102 m`.
  - *`stereo.epi_levels=3` (`2→1→0`):* `MH_05` `rpe1 14.75→3.75%/2.92%(step=1.5), ate6 1.460→0.124/0.118 m, st_s −33%~−41%`; `V2_03` `nst 411→473 (+15%), ate6 0.132→0.041/0.038 m, st_s −18%~−28%`; `UZH f10` `rpe1 2.52→2.07%, rpe5 2.37→1.74%, se3 0.162→0.120 m, st p99 −28%`.
- [x] **채택 — `config/ugv_wheel_imu_stereo.cfg`에 `stereo.epi_levels=3` 공식 채택 (OpenLORIS 14 전체, `sys.async=0`, `ol14_base → ol14_e3`):**
  - `rst` **`0→0`** (14/14 무리셋), `cov 0.9274→0.9560`, `rpe1 6.119→6.161%`, **`rpe5 2.815→2.766%`**, **`ate6 0.0274→0.0264 m (−3.6%)`**, **`rev90 0.0900→0.0856 m (−4.9%)`**, **`scale [0.963,1.023]→[0.963,1.015]`**, **Loop FA `0/19 → 0/24 (0.0%, max rot 3.06→2.29°)`**.
- [x] **`feat_kernel` 고속화 검증 (`gftt.det_ds=2` 최우수 opt-in, `gftt.fast=15/20` opt-in):**
  - `V1_02` 300프레임 `f32c`: `ops_feat_det` `16.53 M` → `fast20 7.63 M (−53.8%)` / **`det_ds=2 7.67 M (−53.6%, feat_ms p50 13.26→7.01 ms)`**.
  - **OpenLORIS 14 (`ol14_e3_ds2`):** `rst 0`, **Loop FA `0/15 (0.0%, max 0.216 m / 1.53°)`**, `rpe5 2.815→2.703%`, **`se3 0.0466→0.0429 m (−7.9%)`**, **`feat_s 100.7→57.8 s (−42.6%, 1.74×↓)`**(`home1-3` `27.39→7.98 s` **3.43×↓**, `frame_ms p50 16.32→7.80 ms`), 단 `rev90 0.090→0.116 m` 상충으로 기본 `0` opt-in 유지.
- [x] **`V2_03` 섭동 `s1~s4` 20회 + UAV 16 전체 회귀 (`st_v203_p20`, `st_uav16_val`, `sys.async=0`):**
  - *`o4_s1` 과거 드리프트 규명:* 구 `st_c3_v203.p/o4_s1`은 `t=1413394956.7` 무리셋 통과 후 yaw 드리프트로 `loop reject yaw=87`(수락 `13`건) 발생.
  - *`V2_03` 섭동 20회 (`o0~o4 × s1~s4`, `drop=0.05`):* 현행 `c3` (`rst=27, zero_rst=3/20, col=0, ate6=0.1022 m, rev90=0.2276 m, st=1,710.4 s, klt=635.0 s, FA 0/1,920`) vs **`ekdy_e3kg2`** (`epi5+dy+b30+ek_w21_j4f1+epi_levels=3+klt_gate=2`: **`rst=23, zero_rst=7/20, col=0, rpe5 0.985→0.931%, ate6 0.1022→0.0652 m (−36.2%), se3 −33.9%, rev90 −35.5%, st 568.2 s (3.01×↓), klt 500.8 s (−21.1%), FA 0/1,902 (0.0%, max 0.142 m)`**).
  - *UAV 16 클린 전체 (`EuRoC 11 + UZH-FPV 5`):* 현행 `uav_imu_stereo.cfg`(`c3`)가 **EuRoC 11 `rst=1, col=0, ate6=0.0440 m, se3=0.0505 m` · UZH-FPV 5 `rst=0 (5/5), col=0, rpe1=1.902%, ate6=0.0773 m` · Loop FA `0/498 (0.0%, max 0.135 m)`**로 최강(`ekdy_e3kg2`는 `st 2.1~2.8×↓`이나 클린 `rst 1→3`, `1/415 FA 0.328 m`). **`uav_imu_stereo.cfg` 기본 `klt+c3` 유지 확정**, 주석 DSP opt-in 레시피를 `epi_levels=3, klt_gate=2, det_ds=2` 기반으로 갱신(`dsp_e3kg2_ds2` UZH 5종 `st 6.81×↓, klt 2.89×↓, feat −27%, FA 0/404`).

### Cold-start / 재정렬 한계 개선 · `tools/cold_start_eval.py` · Huber MAP & 정규화 MAP `vi check` UAV 채택 (2026-12-29)
- [x] **신규 분석 도구 — `tools/cold_start_eval.py` (`docs/cold_start.md` §13 #5 해소):**
  - `ep=0`(cold-start) vs `ep>=1`(post-reset 새 지도) 분리 집계(`aligned`, `qfail`, `delay_p50`, `|ls|_init`, `|ls|_seg`, `grav_init`, `realigns`, `BA_relax_p50`) 및 모든 `vi check`/`vi realign`의 GT 대비 감사(`|log(ck/gt)|`, 오중력 경보율, `helped/hurt/tie`).
  - 기준선 섭동 100회 감사에서 `ep>=1` 최악 10건(`10~42%`)이 모두 `cond≥20, rot_rms=0.43~0.70°`에서 L2 `vi.init_map_ba` 이상치 끌림임을, 비제약 `vi.check_ba=1`이 저여기 호버 구간에서 `gravity 30~56°`·`|ba|>0.5 m/s²` 폭주(오중력 경보 32건)를 유발함을 규명.
- [x] **채택 — `config/uav_imu_mono.cfg`에 `vi.init_map_huber=3.0` + `vi.check_map_ba=1` 공식 채택 (`build_snap/run_seq_cs1`, `ctest 7/7`, 신규 옵션 기본 `0`, off 시 `V1_01_easy`/`office1-4` 100% 바이트 동일):**
  - *구현 (`slam/vi_init.{h,cpp}`, `slam/system*.{h,cpp}`, `tests/test_m3.cpp` 단위 테스트 3종 추가):* `run_map_lm()`에 Huber IRLS + 초기 스케일 고정 2% 스텝 비례 시각 공분산 플로어(`vi.init_map_huber`) 및 가우시안 사전(`σ_ba=0.15 m/s²`, `σ_bg=0.02 rad/s`)·사후 Fisher 분산 기반 정규화 MAP `vi check`(`vi.check_map_ba=1|2`) 구현. 추가 opt-in(`vi.init_map_ba=3`, `vi.realign_max_sig`, `vi.realign_both_min`, `vi.realign_max_ba`)은 기본 `0` 유지.
  - *UAV 16 클린 (`sys.async=0`, `val_uav_m3` → `uav16_cmap`):* **`rst 6→4`**(`V2_03 5→3`, `health scale drift 1.584` 리셋 제거), `cov 0.961→0.963`, EuRoC 11 **`ate6 0.0746→0.0719 m (−3.6%)`**, `rpe1 2.91→2.84%`, `se3 0.0978→0.0960 m`, Loop FA **`0/417 (0.0%)`**, **`vi check` 오중력 경보 `4/3 → 0/0 (0.0%)`**, `|log(ck/gt)| p90 3.80→3.23% (−15.0%)`, `vi realign` 악화 **`2→0`**.
  - *UAV 섭동 50회 (`s1,s2`, `sys.async=0`, `pert_m3` → `pert_cmap`):* 붕괴 **`0→0`**, **`rst 36→33 (−8.3%, V2_03 28→24)`**, `rpe1 3.85→3.80%`, `rpe5 2.18→2.12%`, **`ate6 0.0946→0.0910 m (−3.8%)`**, **`ate6_se3 0.1233→0.1187 m (−3.7%)`**, **`rev90 0.165→0.152 m (−7.9%)`**, Loop FA **`0/1,981 (0.0%, max rot 3.65→2.85°)`**, `ep=0 cond≥20 |ls|_init p50 1.51→1.19% (−21.2%)`, **`vi check` 오중력 경보 `15/11 → 0/0 (0.0%, n=862)`**, `|log(ck/gt)| p90 4.84→3.91% (−19.2%)`, `>8% 33→21 (−36%)`, `vi realign` post `|ls| 4.65→3.66%` / grav `8W/4L → 11W/2L` (`p90 1.12→0.83°`).
  - *자식 프리셋 회귀 PASS:* `uav_imu_stereo.cfg`(`MH_01/05`, `V1_01`, `V2_03` 4/4 `rst 0`, 지표 동일, Loop FA `0/120`), `uav_imu_mono_tof.cfg`(`V1_01` 동일).
- [x] **UGV 21종 및 저가속 비휠 로봇 (§13 #4) 판정 (`docs/cold_start.md` §12.4):**
  - *UGV 21종 (`ugv_wheel_imu_mono.cfg`, `sys.async=0`):* `ugv_cmap`은 `vi check` `>8% 25.9→22.7%`·`cid_floor13_1 rst 4→2`이나 20/21 동일·`floor13_1 ate6 0.273→0.559 m`, `ugv_cmap_geo`(`realign_both_min=1`)는 OL14 `ate6 −4.0%`이나 `apt2_1 scale 0.439`·FA `3→24` 악화 → **`ugv_wheel_imu_mono.cfg` 현행 유지(신규 옵션 기본 `0`, `office1-4` 바이트 동일).**
  - *저가속 비휠 로봇 (`wheel.enable=0`, `office1-4`/`home1-3`/`cafe1-2`):* `vi.init_guard=1`은 `office1-4 rst 0→1, ate6 0.026→0.037 m` 악화 재현; 반면 `init_guard=0 + init_map_ba=1(min_cond=20) + huber=3.0 + check_map_ba=1`은 `office1-4 rpe1 −49%, ate6 −41%, scale 0.926→1.018`, `home1-3 rst 2→1`.
- [x] **Rolling-Start 단기 벤치마크 구축 (`tools/rolling_start_bench.py`) & 호버 `vi realign` 폭주 수정 (`config/uav_imu_mono.cfg`에 `vi.realign_max_sig=0.06` 채택):**
  - UAV 8종 + UGV 8종 × 25초 컷 82슬라이스(`offset 0..75 s`)에서 `vi.check_map_ba=1` 호버 구간 비가관측 해(`rel_sig 5.97, scale 6.57`)가 `vi.realign`으로 통과해 `MH_01_easy t=15s`를 폭파(`932.6%`)하는 버그를 적발. `vi.realign_max_sig=0.06` 채택 + low-obs 로깅으로 **`|ls|_e 932.6% → 1.07%, se3 0.0005 m (STRICT PASS)`** 복구(기존 UAV 66회 유효 재정렬 23/23건 전원 `rel_sig ≤ 0.0506`, 클린·자식 스테레오·UGV 100% 바이트 동일). UGV rolling 단기 후보 3종(`wheel.realign_agree_both`, `vi.init_bg_huber_deg`, `wheel.init_min_m`)은 상충/악화로 기각 후 코드 정리.

### 아키텍처·속도 도약 (`ba_kernel` 분해 역치환 캐시 · 4-DoF GBA · 스테레오 피라미드 캐시 · 기각 옵션 3종 버그 감사) (2026-12-29)
- [x] **채택 (무손실 내장) — `ba_kernel.cpp` Pass-2 `backsub_apply` 분해 야코비안 `(Jt, Jp)` 캐시 (`build_snap/run_seq_p8`, `ctest 7/7`, 100% 바이트 동일):**
  - *설계 및 수치 발견:* `use_bblk`(`!dogleg && pd==3 && 0<n_pf<=32`) Pass 1에서 `vis()`/`huber_sqrt_w()`/`Hpp`/`inv3_spd()` 결과를 재사용해 Pass-2 재선형화를 제거. 초기 외적 캐시(`bs_V = W·Hi` 및 `bs_W = Jt^T Jp`)는 저시차 포인트에서 조건수가 제곱되어 float32 상쇄 오차(`rel=0.6%, ed=6.25 cm` on `home1-3`)를 유발했으나, **동일 메모리(`72 B/obs`, `18 FMA/obs`)에 분해된 `(Jt 2×6, Jp 2×3)`와 `bs_Hi`(6 float/pt)를 저장**해 기존과 동일한 `u = Jt·dc` → `b -= Jp^T·u` → `dp = Hi·b` 순서로 계산하면 상쇄 오차가 0이 되며 **비트 단위 완전 일치**를 달성함.
  - *검증 (`run_seq_p7 → run_seq_p8`, `sys.async=0`, 5종 + UGV 무-GBA 8종 전원 `traj.txt`/`kf_traj.txt` **100% `BYTE_ID`**):* `V1_01_easy`(UAV 모노, 2,405 iters) **`BA_ms 12,923→11,084 ms (−14.2%)`**, `office1-4`(UGV 스테레오 `klt_gate=1`, 664 iters) **`3,060→2,600 ms (−15.0%)`**, `office1-4`(모노) **`−8.6%`**, `office1-2` **`−7.0%`**, `home1-3` **`−4.6%`**. DSP IDM 최대 **`219.3 KB`**(모노 `214.5 KB`, 예산 256 KB 이내 여유 36+ KB).
- [x] **채택 (무손실 내장) — Sparse Stereo 우안 피라미드 `st_pyr_r_` 프레임-ID 캐시 (`slam/system_stereo.cpp`, `System::ensure_stereo_pyr_r`):**
  - `set_right()`/`reset()` 시 무효화하고 `stereo_klt_gate()`와 `stereo_depth()`가 동일 프레임에서 `st_pyr_r_`를 공유해 중복 피라미드 생성 제거. `office1-4` 스테레오(`stereo.klt_gate=1`) 바이트 완전 일치 확인.
- [x] **opt-in 완료 — Full Global BA (`gba_kernel.cpp`) 4-DoF 경량화 (`loop.gba_dof=4`, 기본 `6` 유지):**
  - *구현:* `gba_solve_impl<T, CDOF>`(`CDOF=4|6`) 템플릿화. `CDOF=4`는 `[dt_xyz, world dtheta_z]`만 최적화해 카메라 블록 `6×6→4×4(−55.6%)`, `E` 블록 `6×3→4×3(−33.3%)`, PCG 벡터 `−33.3%` 축소. `test_m7` #13 4-DoF 단위 테스트 추가(`g_drift f64=3.13e-16 / f32=7.60e-09`, `f32_vs_f64=6.02e-07 m`).
  - *UGV 21종 전체 검증 (`sys.async=0`, `ugv_base_sync` vs `p8_clean_ugv21_gba4`, 무-GBA 8종 `BYTE_ID`):* GBA 70회 합계 **`48,471.6 → 24,304.3 ms (−49.9%, 2.00× 고속, 692.5 → 347.2 ms/launch)`**; OpenLORIS 14 `rpe1 8.13→7.84%, ate6 0.0940→0.0842 m (−10.4%), FA 0/15`, CID-SIMS 7 `rpe1 5.19→5.00%, kf_rpe1 6.96→5.66%` (`cid_office_1 ate6 0.129→0.089`, `cid_office_3 0.112→0.087`, `apt1_3 rst 15→13`). 단 `home1-3 rst 0→1`, `apt1_1 rst 0→2`, `apt2_1 ate6 0.101→0.386`, `apt1_3 FA 0→10`, `kf_ate6 0.1154→0.1538 m` 상충으로 기본 `6` 유지하고 고속·DSP GBA용 opt-in으로 제공. *(UAV EuRoC `V1_01/02/03`: GBA 호출당 −29~39%, `V1_01/02` 동등, `V1_03 ate6 0.122→0.156 m`.)*
- [x] **버그 감사 완료 — 기각 옵션 3종 (`TODO.md` §1 원인 점검 종료):**
  - *`klt.pred_distort`:* `camera.cpp`(`project_distorted`) 및 `system_track.cpp` 감사 결과 KB4/RADTAN 좌표계·수식 버그 없음 확인(M3 시기 회귀는 감도 변동) → 코드 변경 없음.
  - *`front.grav_brief`:* `atan2(-g_c.x(), g_c.y())` 부호는 정상이나, `feat_kernel.cpp`의 `max_off = opt.border - 2 (14)` 클리핑 결함(`[-15,15]` BRIEF 패턴 절단) 및 VI 초기화 전 이륙 가속도 편향 확인 → `max_off = opt.border - 1 (15)` 수정(`brief_angle==0` 바이트 동일) + `front.grav_brief=2`(VI 완료 후만 회전) opt-in 추가. EuRoC `V1_01/02/03, V2_03` (`sys.async=0`): 수정 후 `gb1`은 4종 평균 `ate6 0.0898→0.0808 m (−10.0%)`, `V2_03 rst 4→3`·루프 `30→48 (+60%)`, `gb2`는 `V1_01/02` 최고(`0.013/0.082 m`)·`V1_03` 루프 `86→104 (+21%)`. 기본 `0` 유지.
  - *`ba.point=invdepth` (`ba.inv_host_fix`, 기본 `0`):* `optimizer.cpp`에서 재투영 오차 미검증으로 아웃라이어 관측이 host KF로 선정돼 포인트 전체를 오염시키는 결함 확인 → 자유 KF 인라이어 선별 `ba.inv_host_fix=1` 추가. UGV 6종(`sys.async=0`): `inv_host_fix=1`은 CID 리셋 `inv0 31 → inv1 25` (`xyz 28`) 감소 및 `cov` 개선이나 `office1-4`/`floor13_1` ATE 악화, 그리고 `invdepth` 자체가 2-카메라 블록으로 `frame_ms p50`이 **3.5–5.5× 느림**(`15.5 → 54–88 ms`) → `ba.point=xyz`, `ba.inv_host_fix=0` 기본 유지.

### UGV 후속 아이디어 5종 검증 · `lidar2d` ZUPT/틸트 게이트 채택 · `cafe1-2` GT 지터 규명 (2026-12-29)
- [x] **opt-in 신규 기능 4종 구현 및 바이트 동일성 검증 (`build_snap/run_seq_p6`/`p7`, `ctest 7/7`, 신규 옵션 기본 `0`):**
  - *구현:* `sys.async_sync_vi`, `wheel.rel_aniso_{lat,z,rot_k}`(`KWheelRel::use_W=1` 활용), `track.wheel_bridge_{s,lap}`(무슬립 휠+자이로 SE(3) 코스트·주변 맵 재부착 + 2프레임 휠 미터 기선 삼각측량 브리지), `lidar2d.{zupt_gate,max_tilt_dps}`.
  - *바이트 동일성 (`sys.async=0`, 신규 옵션 기본 `0`, vs `ugv_base_sync`):* `office1-4`, `home1-3`, `cid_office_3` `traj.txt`·`kf_traj.txt` **100% 바이트 동일**.
- [x] **채택 — `config/ugv_wheel_imu_lidar.cfg`에 `lidar2d.zupt_gate=1`, `lidar2d.max_tilt_dps=15` 공식 채택 (OpenLORIS 14종, `sys.async=0`, `p7_l2d_base → p7_l2d_zt`):**
  - `rst` **`0→0`**, Loop FA **`0/15 (0.0%)`**, **`mean_ate6 0.0971 → 0.0826 m (−14.9%; BASE_mono 0.0940 m 대비 −12.1% 역전)`**, **`|s−1| 0.0471 → 0.0400 (−15.1%)`**, **`sim3 sdrift90 6.22 → 3.97% (−36.2%)`**.
  - 변화된 6종 중 5종 전승(`ate6`): `home1-3` **`rpe1 15.81→12.12% (−23%), ate6 0.247→0.140 m (−43%), se3 0.290→0.176 m, sc 1.173→1.051`**, `home1-1` **`rpe1 11.27→10.15%, ate6 0.196→0.132 m (−33%)`**, `home1-2` `rpe1 11.03→9.95%, ate6 0.165→0.148 m`, `home1-4` `rpe1 10.26→10.09%, ate6 0.116→0.109 m, sc 1.038→1.019`, `cafe1-2` `ate6 0.177→0.168 m`. *(단, `office1-2/4/5`의 `lidar2d.ba` 소폭 열화는 잔존 — `TODO.md` 참조.)*
- [x] **`cafe1-2` `sdrift90 ≈ 32.5%` 원인 규명 (GT 노이즈 하한 확정):**
  - OpenLORIS `cafe1-2` `groundtruth.csv` 정밀 계측 결과, `t+28~45s` 구간에 `v_max = 5.19 m/s` (`25 ms`당 `dp_max = 0.130 m`) 고주파 LiDAR-AMCL GT 지터가 존재해 5초 구간(`t+35s`)에서 실제 현거리 `0.56 m` / SLAM 경로 `0.60 m` 대비 GT 경로 길이가 `1.75 m`로 3× 부풀려짐. `mono(33.0%)`, `stereo(32.5%)`, `lidar(32.4%)`, `async(32.6%)` 전 프리셋이 동일한 ~32.5%에 수렴하는 이유는 SLAM 붕괴가 아닌 데이터셋 GT 하한임.
- [x] **UGV 휠+자이로 Kinematic Bridge (`track.wheel_bridge_s`) 초기 시험 (CID 3종):** `rst 26→14`, `cov 0.823→0.885`이나 `apt1_3 FA`·`ate6` 상충으로 opt-in 유지. 상세는 [`cid_tracking_lost.md`](cid_tracking_lost.md) §5.
- [x] **opt-in 유지 / 기본 채택 기각 — `sys.async_sync_vi` & 이방성 `wheel.rel`:**
  - *`sys.async_sync_vi=1/2` (실스레드 `sim_ms=0, -j 1` 3회 반복, `office1-4`/`home1-3`/`cid_office_3`):* `office1-4`는 3/3 `scale 0.96–0.98, rpe1 3.8–5.0%, ate6 0.008–0.017 m`로 스케일 이상치를 완전 제거했으나, `home1-3` 리셋 `1/3 → 2/3`, `cid_office_3` FA `10/465(2.2%) → sv1 48/829(5.8%) / sv2 34/706(4.8%, max 1.153 m)`로 악화 → 기본 `0` 유지.
  - *이방성 `wheel.rel` (`wheel.rel_aniso_lat=3.0, rot_k=0.5`, 6종 `sys.async=0`):* `home1-3`(`rpe1 15.27→13.72%, rpe5 8.09→5.17%, ate6 0.300→0.224 m`)과 `cid_office_3` FA(`3→1`)는 개선했으나 `apt1_3 FA 11/237(4.6%)`·`apt2_1 FA 5/38(13.2%)`·`floor13_1 ate6 0.273→0.473 m` 악화(`+rel_span_m=0.35` 추가 시 `home1-3 rst 0→1`) → 기본 `0` 유지.

### UGV / CID-SIMS Phase 0–5 체계적 개선 · `sys.async` 적응형 지연 채택 · 자식 프리셋 회귀 (2026-12-29)
- [x] **opt-in Phase 1–5 구현 및 바이트 동일성 검증 (`build_snap/run_seq_p25`, `ctest 7/7`, 신규 옵션 기본 `0`):**
  - *구현:* Phase 1(`wheel.rel_span_m/max_rot`, `wheel.check_min_m`, `vi.realign_damp_after`), Phase 2(`sys.async_defer_dt_k` + `bg_handover()` 상태 위생: `svo_sharp_valid_` 초기화, `klt.revive` 시 `klt_kf_X_` 좌표 변환, `klt_snap_X_/bo_` 정리), Phase 3(`klt.own_win` 상한 `21→27`, `klt.hi_wheel_pred`, `klt.decay_drop/flow_px`, `klt.own_win_hi2/hi2_flow_px/hi_levels`), Phase 4(`track.svo_sharp_anchor/max_streak/min_level`, `track.coast_min_inl` + 휠-자이로·2D 분산 게이트), Phase 5(`submap.reloc_unaligned`, `submap.merge_fuse`).
  - *바이트 동일성 (`sys.async=0`, 신규 옵션 기본 `0`, vs `HEAD 8774f0b` `ugv_base_sync`):* `office1-4`, `home1-3`, `cid_office_3` `traj.txt`·`kf_traj.txt` **100% 바이트 동일**.
- [x] **채택 — `config/ugv_wheel_imu_mono.cfg` 적응형 비동기 지연 (`sys.async_defer=5, adapt=1, ratio=0.65, dps=60, dt_k=1.8`; `sys.async=0` 영향 0):**
  - *4종 `sim_ms=150` (`home1-3`, `office1-4`, `cid_office_3`, `cid_apartment1_1`, `defer=0 → defer=5+adapt`):* `cid_office_3` `vi realign` **8→1**, Loop FA **`11/121(9.1%, max 1.573 m) → 0/385(0.0%, max 0.197 m)`**, `rpe1 5.76→4.65%`, `frame_ms p50 79.4→27.6 ms`; `home1-3` **`rst 1→0`**, `ate6 0.649→0.132 m (−80%)`, `p50 125.0→24.6 ms`; `office1-4` `rpe1 9.16→3.91%`, `ate6 0.099→0.010 m (−90%)`, `scale 0.909→0.980`; 4종 Loop FA **`11/352(3.1%) → 0/520(0.0%)`**.
  - *UGV 21종 `sim_ms=150` (`ugv_s150_ad5k`, OpenLORIS 14 + 현 호스트 CID-SIMS 7, vs `ugv_base_sync`):* `all21` `rst 26→28`(OL14 `0→0`, CID7 `26→28`: `apt1_1 2 / apt1_3 17 / apt2_1 6 / floor13_1 3`), `cov 0.8686→0.8734`(+0.48%p), `m.rpe1 6.184→6.057%`(−2.1%), `m.rpe5 3.248→3.038%`(−6.5%), `m.ate6 0.0664→0.0662 m`, `ate6_se3 0.0944→0.0884 m`(−6.4%), Loop FA **`7/953(0.7%)`**(`cid_office_3 0/385`, OL14 `0/34`, 유효 루프 `556→953`). **OpenLORIS 14종:** `rst 0`, `m.rpe1 7.038→6.265% (−11.0%)`, `m.rpe5 3.493→2.728% (−21.9%)`, `m.ate6 0.0500→0.0428 m (−14.4%)`, `ate6_se3 0.0736→0.0601 m (−18.3%)`, `cafe1-2 sd90 33.0→32.6%`.
  - *실스레드 `sim_ms=0, -j 1` 3회 반복 (`home1-3`, `office1-4`, `cid_office_3`, `a0 → ad5k`):* `home1-3` `rst` **3/3→1/3**, `ate6` 중앙값 `0.640→0.130 m (−80%)`, `p50 29→7 ms (−75%)`, `waits −85%`; `office1-4` `rpe1` 중앙값 `9.52→6.07%`, `waits −94%`; `cid_office_3` Loop FA **`63/838(7.5%, max 0.858 m, 9.28°) → 10/465(2.2%, −84% FA)`**, `p50 29→10 ms (−65%)`, `waits −40%`.
- [x] **Phase 1·3·4·5 13종 A/B (`sys.async=0`, 기준 `ugv_base_sync` UGV 21종 `rst 26`, `m.rpe1 6.184%`, `m.rpe5 3.248%`, `m.ate6 0.0664 m`, Loop FA `3/556=0.5%`) — 전부 기본 off(opt-in) 유지:**
  - *Phase 1 (스케일 수축·realign):* `wheel.rel_span_m=0.35, max_rot=0.35`는 CID 4종 파일럿에서 `office_3 FA 3/126→0/87`·`ate6 0.112→0.086`·`sd90 4.6→2.2%`, `office_1 ate6 0.129→0.083`, `floor13_1 rst 4→3` 개선이나 **UGV 21종 전체**에서 `rst 26→25`(`apt1_1 0→1`), `m.rpe5 3.248→3.541%`, `m.ate6 0.0664→0.0721 m`, `|s−1| 0.0346→0.0451`(`home1-3 1.019→1.177`), `cafe1-2 sd90 33.0→35.7%`, Loop FA `3/556(0.5%)→6/613(1.0%)`(`apt2_1 0→5`) → opt-in 유지. `rel_span_m=0.50`(FA 2.0%, `floor13_1 rpe1 11.90%`), `wheel.check_min_m=0.15`(FA 3.4%, `apt1_3 rst 15→17`), `vi.realign_damp=0.5+damp_after=1+cool_s=15`(FA 2.7%, `office_3 rpe1 4.73→6.02%`) 전부 기각.
  - *Phase 3 (선제 KLT 감쇠·대변위 확장, CID 리셋 3종):* `klt.hi_wheel_pred=1`(`floor13_1 rst 4→3`이나 `apt1_3 rpe1 6.96→7.66%`·`ate6 0.183→0.257`·`FA 0→4/71=5.6%`), `klt.decay_drop=0.25, flow=10`(`klt.kf_ratio=0.8` 선발동으로 기준과 동일), `klt.own_win_hi2=25, hi2_flow_px=20`(`apt1_3 rst 15→14`이나 `FA 18/242=7.4%`·`floor13_1 ate6 0.273→0.958`·`apt2_1 sd90 1.8→22.6%`), `klt.hi_levels=4`(`apt1_3 rst 15→16`, `apt2_1 sc 0.989→0.761`) 전부 기각.
  - *Phase 4 (선명 앵커 SVO·조건부 코스트 게이트, CID 리셋 3종):* `track.coast_min_inl=20`은 `rst 26→24`(`apt1_3 14, apt2_1 7, floor13_1 3`), **FA `0/217(0.0%, max 0.289 m)`**, `vi coast recovered 10/12/10`이나 `apt1_3 ate6 0.183→0.259`·`apt2_1 ate6 0.101→0.230`(`rpe5 2.61→4.63%`) → opt-in 유지. `svo_align=2+svo_sharp_anchor=1+max_streak=16+coast_min_inl=20`(`rst 26→24`, `svo 41 rec / 15 bridged`이나 `FA 9/262=3.4%`), `svo_align=1+svo_sharp_anchor=1`(`apt1_3 rst 15→13, rpe1 6.96→5.98%`이나 `FA 5/120=4.2%`, `floor13_1 rst 4→6`, `apt2_1 ate6 0.355`) 전부 기각.
  - *Phase 5 (서브맵 미정렬 재위치·병합 융합, CID 리셋 3종):* UAV 서브맵 번들(`submap.merge_into_larger=1, vi.reset_carry=1, bg_sigma=0.005, reloc.query_levels=8`, `rst 26→27, FA 5/257=1.9%, floor13_1 ate6 0.273→0.645`) 및 `submap.reloc_unaligned=1+merge_fuse=1`(`apt2_1 rst 7→6, cov 0.83→0.86, FA 0/36`이나 `apt1_3 rst 15→16, FA 4/83=4.8%`) 전부 기각.
  - *판정:* 단안 `sys.async=0`(`winhi21`)은 추적·BA 파레토 경계에 도달했으며, 근접 벽 블러(`20–37 px/frame, lapVar 14–36` 최대 19프레임 연속) 잔여 리셋은 다중 센서(Stereo/ToF) 영역으로 확인.
- [x] **자식 프리셋 최종 회귀 검증 PASS (`config/ugv_wheel_imu_mono.cfg` 채택 후, `sys.async=0`, `build_snap/run_seq_p25`):**
  - `ugv_wheel_imu_stereo.cfg` (OpenLORIS 14): `rst 0, cov 0.9274, m.rpe1 6.119%, m.rpe5 2.815%, ate6 0.0274 m, se3 0.0466 m, FA 0/19(0.0%, max 0.238 m), cafe1-2 sd90 32.5%` (회귀 0).
  - `ugv_wheel_imu_lidar.cfg` (OpenLORIS 14): `rst 0, cov 0.8539, m.rpe1 7.484%, m.rpe5 3.905%, ate6 0.0614 m, se3 0.0823 m, FA 0/16(0.0%, max 0.236 m), cafe1-2 sd90 32.4%` (회귀 0).
  - `ugv_wheel_imu_tof.cfg` (`office1-4`, `home1-3`, `cid_office_3`): `ugv_base_sync`와 **바이트 동일**.
  - `uav_imu_mono.cfg` (`V1_01_easy` 스모크): `rst 0, cov 0.9302, rpe1 1.060%, ate6 0.0133 m, sd90 0.8%`.

### UGV / CID-SIMS 대변위 KLT 완화 · `vi realign` 감쇠 · `winhi21` 채택 (2026-12-27 ~ 2026-12-28)
- [x] **CID-SIMS 잔여 `tracking lost` 조사 (2026-12-29, 미해결 · 상세 [`cid_tracking_lost.md`](cid_tracking_lost.md)):**
  - 기준 `async=0` CID 9종 `rst 32`, `cov 0.900`, `ate6 0.132 m`, FA `4/637`. 병목은 Lost 진입 시점의 맵 연결 KLT 트랙 고갈(중앙값 13개). 예측 포즈 오차는 병목 아님.
  - **채택:** `klt.own_win_hi=21`, `klt.hi_flow_px=12`(`rst 28→26`, FA·`rpe1` 개선; `winhi21`). 그 외 코스트·KLT 수락·Lost 유지·선제 KF·서브맵·삼각측량 완화·검출 증가 등 10여 개 계열은 모두 기각(기본 off).
  - **opt-in 후보:** `track.wheel_bridge_s=3.0` + `track.wheel_bridge_par=4.0` + `tri=35`. `async=0` 섭동 180런에서 리셋 `752→511`, `ate6` 동등, 붕괴 `0`이나 FA `+16%`, `async=1` 4회에서 창 ATE `+36%` 경향 → 기본 채택 보류.
  - 신규 도구 `tools/win_ate.py`(20 s 창 ATE, `ate6` 구간 길이 편향 보정), 신규 옵션 `track.wheel_bridge_{base,tri,noloop_s,par,zmax}`, `klt.retry_min/accept_*/lost_*`, `track.coast_*`, `vi.realign_damp_rep`는 [`options.md`](options.md).

### UAV 섭동 seed 3·4(통합 100회) 및 자식 프리셋 상속 검증 (2026-12-27)
- [x] **UAV 섭동 `seed 3·4` 추가 50회 (`val_uav_m3_s34`, `build_snap/run_seq_wg`, `config/uav_imu_mono.cfg --set sys.async=0`):**
  - `bed1fde` · `88a2ce9` · `1983c51` 및 `m3_all`(`f89f1e0`) 통합 회귀 통과(`8f513ea`는 `vi.gate_wheel_agree=0`으로 UAV 비활성).
  - **`s3·s4` (50회):** 붕괴 **`0/50`**(`sdrift90` p50 `4.00%` / max **`8.22%`**), 리셋 **`29 (14 runs)`**(전원 `tracking lost`, VI/스케일 리셋 **0건**; `MH_03` 1, `MH_05` 2, `V1_02` 1, `V1_03` **0**, `V2_03` 25), `cov 0.9236`, `rpe1 3.634%`, `rpe5 2.144%`, `ate6 0.1140 m`, `ate6_se3 0.1342 m`, `rev90 0.1550 m`, 루프 FA **`0 / 2,176 (0.0%, err_m p50 0.038 / max 0.228 m, err_deg p50 0.72° / max 3.06°)`**.
  - 이벤트 발동: `vi reset carry 59`, `gap rec 489`, `vi gate low-obs ignored 6`, `vi gate non-pos 1`, `submap merge 18`(스케일 **`[0.931, 1.162]`**, 조기 축소 병합 0건).
  - **`s1~s4` 통합 100회 (`val_uav_m3/m3_p` + `val_uav_m3_s34`):** 붕괴 **`0/100`**(`sdrift90` p50 `4.16%` / max **`10.36%`**), 리셋 **`65 (32 runs)`**(`MH_03` 2/20, `MH_05` 5/20, `V1_02` 3/20, `V1_03` 2/20, `V2_03` 53/20), `cov 0.9216`, `rpe1 3.692%`, `rpe5 2.152%`, `ate6 0.1123 m`, `ate6_se3 0.1347 m`, `rev90 0.1640 m`, 루프 FA **`0 / 4,104 (0.0%)`**(`clean 16` `0/419` 포함 총 **116회 `0 / 4,523 = 0.0%`**).
- [x] **자식 프리셋 상속 · 회귀 검증 (`val_child_presets`, OpenLORIS 14종, `sys.async=0`, `build_snap/run_seq_wg`):**
  - 정적 상속 diff 확인: `uav_imu_mono_tof.cfg`·`ugv_wheel_imu_tof.cfg`는 `hw.depth`만 변경, `stereo`/`lidar`는 각 센서 키만 오버라이드.
  - ToF 바이트 동일성: `ugv_wheel_imu_tof.cfg`(`office1-3`) ↔ `val_ugv_wg_span2`, `uav_imu_mono_tof.cfg`(`V1_01_easy`) ↔ `val_uav_m3/clean_m3` **바이트 동일**.
  - **`ugv_wheel_imu_stereo.cfg` (14종):** `rst 0`, `cov 0.927`(`mono` 대비 `+7.5%p`), `rpe1 6.348%`(기존 `ugv_st_epi5 7.349%` 대비 **−13.6%**), `rpe5 3.793%`(`4.042%` 대비 **−6.2%**), `ate6 0.0551 m`(`0.0574 m` 대비 **−4.0%**), `|s−1| 0.012`, 루프 FA **`0/19 (0.0%, max 0.238 m)`**.
  - **`ugv_wheel_imu_lidar.cfg` (14종):** `rst 0`(기존 `l2d14_s3 11→0`), `cov 0.854`, `rpe1 7.095%`(`10.896%` 대비 **−34.9%**), `rpe5 4.025%`(`4.896%` 대비 **−17.8%**), `ate6 0.0682 m`(`0.1277 m` 대비 **−46.6%**), `|s−1| 0.040`(`0.056→0.040`), 루프 FA **`0/16 (0.0%, max 0.236 m)`**, 6,832 스캔 / 6,079 `icp_ok` / 509 `prior_used` / 32 `pg_loops`. *(단, `mono` 대비 `office1-2/4/5`·`home1-3` 열화 잔존은 TODO `lidar2d` 항목에 기록. `cafe1-2` `sdrift90`: stereo `32.5%` / lidar `32.4%` / mono `33.0%`.)*

### 중복도 퇴출 IMU 인자 단절 결함 해소 · Dangling `vb` 수정 · UAV/Stereo `m3_all` 채택 (2026-12-27)
- [x] **원인 규명 및 1차 opt-in 구현 (`cba947e`, `c08a064`, 기본 `0`, `ctest` 7/7·바이트 동일):**
  - 중복도 퇴출 갭의 **74.5~100%**가 최근 15 KF 내부에서 발생; Local BA 탈락 IMU 인자의 **32~67%**가 `age > 5 s` 과거 재방문 KF(`old_fac`), 고정 경계(`bnd`)의 **24~75%**가 과거 경계.
  - 추가 옵션: `vi.ba_temporal_kfs`, `vi.ba_temporal_mode`(0=hybrid, 1=pure, 2=scope-only), `kfcull.active_keep_dt`, `kfcull.active_kfs`, `kfcull.red_oldest_first`, `vi.gate_max_sig`, `vi.gate_nonpos_consist`.
  - 초기 검증(`hyb10_ak05_of + vi.gate_max_sig=0.06 + vi.gate_nonpos_consist=2`, `build_snap/run_seq_c08a064`): UAV 클린 `ba_drop 4,562→75`(−98%), 섭동 50 `11,152→1,783`(−84%), `old_fac 32,402→337`(−99%); 단 `V1_03` 섭동 급선회 리셋 `2→8` 및 `V2_03` 루프 FA 발생.
  - 분리 실험(`val_hyb_tune`, `val_hyb_iso`, `val_min3`, `val_only_of`): `temporal_kfs` 축소(`hyb4`/`hyb6`) 반증; `only_of`(`red_oldest_first=1`)는 `clean 7→6, FA 0/421`·`pert 38→35`이나 `red_gap`/`ba_drop` 미해소 및 `pert V2_03 FA 47→88`.
- [x] **Dangling 9-DoF `vb` 버그 수정 (`6362e88`, `ctest` 7/7·`indoor_forward_5` 바이트 동일):**
  - *근본 원인:* `run_ba`/`run_ba_kern`에서 `imu_scope`를 `kj`만 검사하고 선행자 `ki`를 검사하지 않아, 범위 밖 `ki`가 `best_covis`로 `free_kfs`에 포함(`hyb10_m0_of o1_s2`의 `60/76=79%`, `hyb10_m2_of`의 `64/80=80%`)되면 선행 IMU 인자 없는 자유 `(v, ba, bg)` 블록이 생성·writeback됨.
  - *수정:* `fi = !is_free[ki] || (imu_scope && !imu_scope->count(ki))` + writeback `P.vbs[kv.second].free`(Ceres 경로 `!imu_scope || imu_scope->count(kv.first)`) 가드.
  - *검증 (`val_vbfix`, `V1_03` 섭동 4개 seed):* `hyb10_vg_p` 리셋 **`6→1`**(`27.5s`/`32.9s` 회귀 리셋 5건 전량 해소), `hyb16_vg_p` 리셋 `1`·FA `0/261`.
- [x] **서브맵 조기·역방향 Sim3 병합 결함 해소 (`3cb6038`, `e4d1c60`, `7b2efd3`):**
  - *근본 원인:* `clean_hyb_vg`·`val_vbfix`·`pert_base`(47건)·`pert_of`(88건)의 `V2_03` 루프 FA 100%가 `t≈80s` 미수렴 신규 맵(~30 KF, `scale_sig 0.10~0.22`)이 잘 수렴된 구 `submap 0`(267~315 KF)을 `0.41~0.81×` 축소 병합한 결과.
  - **`submap.merge_scale_ok=1` (`3cb6038`, `val_mok_solo`):** UAV 클린 16/16 바이트 동일, 섭동 50 리셋 `38→37`·루프 FA **`47/1,967(2.4%)→0/1,812(0.0%)`**.
  - **`submap.merge_into_larger=1` (`e4d1c60`·`7b2efd3`, `val_mil`):** 대형 구 서브맵 보존 방향 반전(`map_.transform_sim3` + `cands_`/상태 동기화 후 `merge_from(sm->map, SE3(), 1.0)`). `V2_03` `uav_p_o0s1_mil` FA **`7/26(26.9%)→0/34(0.0%)`**, `ate6 0.156→0.112 m`; 무가드 스트레스 `uav_h16_nomok_mil` FA **`21/39(53.8%)→0/62(0.0%)`**.
- [x] **`sdrift90` 원인 분리 · `vi.ba_temporal_mode=3` 구현 (`59643bc`) · UAV/Stereo `m3_all` 채택 (`f89f1e0`):**
  - *`val_sdrift_iso` (16건):* `val_uav_final`(`mode=0`)에서 `ba_drop −83~98%`·리셋 최저(`7→3`, `38→34`)였으나 `sdrift90`이 클린 `+15.1%` / 섭동 `+38.2%` 상승한 주범은 **`old_fac` 제거에 따른 재방문 KF 미터 스케일 앵커 소실**(부요인 `active_keep_dt=0.5`, `vi.gate_max_sig`는 클린 0회 발동으로 무관).
  - *`vi.ba_temporal_mode=3` (`59643bc`, `val_mode3`):* 시간축 10 KF 슬롯을 보장하되 `imu_scope` 마스크를 걸지 않아 건강한 `old_fac`를 스케일 앵커로 유지 → `m3_all` 6/6종 정확도·`sdrift90` 전면 회복(FA `0/159`).
  - *`val_uav_m3` (66건, `build_snap/run_seq_59643bc`, `sys.async=0`, `base → m3_all`):*
    - **루프 FA:** **`0 / 2,347 (0.000%)`** (클린 `0/419 max 0.189 m, 2.42°`, 섭동 `0/1,928 max 0.238 m, 3.65°`).
    - **클린 16:** `rst 7→6`(UZH `2→0`), `rpe1 −11.9%`(med `−25.8%`), `rpe5 −12.2%`, `rpe10 −14.2%`, `ate6 −7.2%`, `ate6_se3 −14.8%`, `rev90 −14.0%`, `sdrift90 +10.1%`(med `−6.5%`), **`ms −27.8%(16/0)`**, `red_gap 553→453`(−18%), `ba_drop 4,562→2,127`(−53%).
    - **섭동 50:** `rst 38(19)→36(18)`, `min cov 0.814→0.799`, `rpe1 −1.7%`(p90 `5.63→5.32`), `rpe1_t90 +4.3%`, `rpe5 −5.1%`, `rpe10 −5.2%`, `ate6 −2.4%`, `ate6_se3 −5.1%`, `rev90 −11.5%`, `sdrift90 p90 6.29→6.22%`, `red_gap 940→561`(−40%), `ba_drop 11,152→8,167`(−27%).
    - `vi.gate_max_sig=0.06` / `vi.gate_nonpos_consist=2`가 `val_uav_m3`에서 19건 보호 확인(`MH_01_easy`, `MH_02_easy`, `indoor_forward_7` 등).
  - *`config/uav_imu_mono.cfg` 채택 (`f89f1e0`):* `kfcull.active_keep_dt=0.5`, `kfcull.red_oldest_first=1`, `vi.ba_temporal_kfs=10`, `vi.ba_temporal_mode=3`, `vi.gate_max_sig=0.06`, `vi.gate_nonpos_consist=2` (+ `submap.merge_scale_ok=1`, `submap.merge_into_larger=1`). `sys.async=1` 스모크 통과(`V1_02`, `indoor_forward_7`, FA `0/113`).
  - *상속 프리셋 `uav_imu_stereo.cfg` 검증 (`val_stereo_m3`, `8563b72`):* 오버라이드 불필요 — 총 리셋 `2→1`(`V2_03 1→0`), `V1_03 sd90 2.2→1.2%`, FA `0/302 (0.0%)`.
  - *UGV 판정 (`val_ugv_m3`, `val_ugv_m3_novg`):* OpenLORIS `rst 2→0`이었으나 `m3` 자체 부작용(`home1-3 sc 1.281`, `apt1_3 FA 17/172`, `apt2_1 FA 14/28`)으로 **`ugv_wheel_imu_mono.cfg`에는 미채택 확정**.

### UGV / CID-SIMS 저높이 카메라 개선 · `vi.gate_wheel_agree` · `wg_span2` 채택 (2026-12-27)
- [x] **휠 미터 UGV rigid 4-DoF 병합 (`submap.merge_sim3 = 0`, `c7cfc3b`):**
  - `val_ugv_nosim3`: OpenLORIS 14 + 기타 CID 3종 merge 0건(17/21 바이트 동일). CID-SIMS 7 리셋 **`33→31`**(`apt1_3 17→15`), 루프 FA **`14/188(7.4%)→6/284(2.1%, 유효 루프 +51%)`**.
- [x] **CID-SIMS 표적 A/B · 스케일 바이어스 분리 분석 (`val_cid_klt`, `val_cid_wrel_vg`, `val_cid_wg_ab`):**
  - `val_cid_klt` 5종(단일): `revive`는 `apt2_1 ate6 0.255`, `svo2`/`win21`/`nodyn` 기각; `wrel`(`wheel.rel=1+adapt=1`)이 `apt1_3 sd90 8.1→2.6%`, `apt2_1 rst 7/sd90 1.7%`이나 `apt1_3 rst 15→19`(저관측 VI 체크 오탐 2건 + 약한 `reloc submap` 2건).
  - `val_cid_wrel_vg`: `vi.gate_max_sig=0.06 + nonpos_consist=2` 결합 시 CID-SIMS 4종 `rst 31→27`, 4종 모두 `cov` 상승, `floor13_1 ate6 0.487→0.147 / sd90 15.4→5.6%`, `apt1_3 wrel 19→16`.
  - *스케일 바이어스 원인:* CID-SIMS 7종 직진 `v_wh/v_gt = 0.972~0.991`(레버암 보정 `0.984~1.004`)으로 휠/`wrel` 수식은 정상; 인접 KF쌍 `wheel.rel`만으로는 `w_scale`이 `vi.realign_min=0.08` 데드밴드 안(`1.024~1.052`)에 머물러 `−4~−5%` 축소 맵을 복구하지 못함. (`vi.realign_min=0.05`는 `apt1_3 FA 9.0%`로 기각.)
- [x] **opt-in `vi.gate_wheel_agree` 구현 (`8f513ea`, 기본 `0`, `ctest` 7/7·`office1-4` 바이트 동일):**
  - 333쌍 `(vi, w_scale)` 분석(`p50=0.045, p90=0.142, p95=0.219`)에서 CID-SIMS VI/스케일 리셋 6건 100% 분리. `|log(w_scale)| < health.scale_hard`일 때 `|log(vi/w_scale)| > agree`인 오탐 체크 무시(`apt1_3` 잔존 VI 리셋 `3753.95` 제거, `floor13_1` 실제 붕괴 `w_scale 1.004→1.306 / vi 0.827→1.215` 정상 통과).
- [x] **`wheel.rel_span` A/B (`val_ugv_wg_span4`, `val_ugv_span_ab`) 및 `wg_span2` 21/21 검증 → `ugv_wheel_imu_mono.cfg` 채택 (`f698114`):**
  - `wg_span4`: `rst 33→25`(VI 리셋 0건)이나 `cid_office_3` 40~80s 축소(`0.847`)→`vi realign` 7회 연속(누적 `2.33×`) 탓으로 `FA 34/625(5.4%, max 1.103 m)` 상승.
  - **`wg_span2` (`wheel.rel=1, adapt=1, span=2, vi.gate_max_sig=0.06, nonpos_consist=2, gate_wheel_agree=0.20`) 21/21:**
    - **전체 21종 (`c7cfc3b → wg_span2`):** `rst` **`33→28(−5)`**, `cov` **`0.862→0.869`**, `rpe1` **`5.51→4.08%(−26.0%)`**, `rpe5` **`3.47→2.40%(−30.8%)`**, `ate6` **`0.093→0.084 m`**, `sdrift90` **`8.1→6.0%`**, Loop FA **`6/514(1.2%, max 0.385 m, max 3.90°)`**(19/21종 `0.0%`).
    - **OpenLORIS 14종:** `rst` **`2→0`**, `rpe1 6.93→6.39%`, `rpe5 4.44→3.58%`, `ate6` **`0.075→0.044 m(−41.3%)`**, FA **`0/10(0.0%)`**.
    - **CID-SIMS 7종:** `rst` **`31→28(−3)`**, `cov` **`0.886→0.902`**, `rpe1` **`5.15→3.99%(−22.5%)`**, `rpe5 2.78→1.84%`, `ate6 0.100→0.091 m`, `|scale−1|` **`0.056→0.042`**, `sdrift90` **`8.1→5.2%`**.
  - *`sys.async=1` 스모크 (`ugv_wheel_imu_mono.cfg` 기본값):* **FA `0/412(0.0%, max 0.249 m)`** — `home1-3`(`rst 1, rpe1 10.00%, ate6 0.104, sc 1.021, sd90 2.1%`), `cid_apartment1_1`(`rst 1, cov 0.97, FA 0/150, rpe1 2.76%, ate6 0.046, sc 0.998, sd90 2.2%`), `cid_office_3`(`rst 0, cov 0.97, FA 0/243, rpe1 3.36%, sc 1.007, sd90 4.2%`). 자식 프리셋(`stereo`/`tof`/`lidar`) 3종 충돌 없음 확인.

### Sparse Stereo 진단 · `stereo_ms` 최적화 · `uav_imu_stereo.cfg` 채택 (2026-12-25)
- [x] **원인 규명 (`st_cur_euroc`, `uav_imu_stereo.cfg`, `sys.async=0`, EuRoC 11종):**
  - **`MH_05`/`MH_04` coverage 하락:** `stereo.max_depth_b=40`(`4.4 m`)+`stereo.init_min=80` 때문에 `MH_05`가 초반 **`22.2 s` (444프레임)** 프리-init 대기(`med_nst_pre=7`, `max=81`, `cov 0.775`, `stereo_ms 126.8 s = 56.3%`). `MH_04`도 `9.3 s` (187프레임, `cov 0.877`).
  - **`V2_03` 비용 급증(`frame_ms p50=215.35 ms`):** `State::Lost`(`path=0`) 구간에서도 `stereo_depth`를 반복 실행(`1158/1922`프레임 호출, `100~275 ms/프레임`).
  - **전체 비용:** `total_s 3065.3 s` 중 `stereo_ms 892.1 s`(**29.1%**, GFTT+BRIEF `141.0 s`의 **6.3×**).
- [x] **코드 최적화 (`slam/system_stereo.cpp`, `system.cpp`, `system.h`, `system_params.cpp`, `ctest` 7/7):**
  - `klt_cur_own_pyr_` 무손실 자동 재사용 + opt-in `stereo.fb_levels`(기본 `-1`), `stereo.max_iters`(기본 `30`), `stereo.skip_lost`(기본 `0`). 기본값 off에서 `MH_05` `traj.txt`·`kf_traj.txt` **바이트 동일**.
- [x] **Opt-in 1D 에피폴라 ZNCC 스테레오 매처 & 유휴 1코어 DSP 연산 프로파일 (`stereo.method=epi`, 기본 `"klt"` 바이트 동일, `ctest` 7/7):**
  - **현행 유휴 1코어 기준 (`f32c`, `V1_02`/`MH_05`):**
    - `mono` `klt2`: `front_ms p50/p99 = 9.7/23.5 ms` (`V1_02`), `7.5/19.9 ms` (`MH_05`), `ops_klt = 31.2/53.8 M` (`V1_02`); `kf`: `24.5/56.1 ms` (`feat = 26.6 M/KF`).
    - `stereo` (`c3`, `klt`): `kf front_ms = 67.1/159.1 ms` (`V1_02`), `62.5/131.1 ms` (`MH_05`), **`ops_klt(kf) = 156.6/379.5 M`** (`V1_02`), **`153.0/321.4 M`** (`MH_05`) → `stereo_depth` 단독 **125~350 MOPS/KF**.
  - **`stereo.method=epi` (`slam/system_stereo.cpp`, `stereo.epi_{win,zncc,margin,min_z,min_var,refine}`, 기본 `"klt"` 바이트 동일):**
    - `epi5_v102` (유휴 1코어): `rst 1→0`, `cov 0.90→0.96`, `rpe1 3.49→3.41%`, `ate6 0.025 m`, `scale 1.006`, **`stereo_ms 39.3/123.3/max 194.6 → 8.2/20.5/max 29.0 ms`(4.8~6.7×↓)**, `ops_klt(kf) 156.6/379.5 → 52.8/105.2 M`.
    - `epi5_mh05` (유휴 1코어): `rst 0→0`, `cov 0.94→0.96`, `rpe1 2.86→2.39%`, `rpe5 1.63→1.12%`, `n_stereo 104→352`, **`stereo_ms 35.5/105.5/max 145.1 → 7.5/18.5/max 28.1 ms`(4.7~5.7×↓)** (`ate6 0.047→0.111 m`).
    - `min_var_r <= 1.0` + `epi_win=5`로 `V2_03` 해결(`epi7_v203 reset 8 → e5_v2 reset 2, cov 0.95, ate6 0.097 m, rev90 0.151 m`). `epi_refine=1`(`0.25 px` 추가 폴시)은 `V1_02`/`MH_05`/`V2_03`에서 `refine=0` 대비 전반 열세로 기본 `0` 유지.
    - **EuRoC 11 전체 (`st_opt_c3` → `epi5`):** `reset 2→2`, 붕괴 `0→0`, **`cov 0.9747→0.9779`**, `rpe1 gm 2.011→2.051%`, `rpe5 gm 1.234→1.250%`, `ate6 gm 0.0402→0.0524 m`, `se3 gm 0.0497→0.0609 m`, `rev90 gm 0.0925→0.1036 m`, **`st_sum 390.3→106.0 s` (3.68×↓; 유휴 정규화 시 ~5~7×↓)**, `p50 40.4~73.7 → 7.5~17.4 ms`, `p99 100.7~189.1 → 18.5~48.0 ms`. (정확도 우선 기본값은 `stereo.method=klt` 유지, DSP 고속 모드는 opt-in 레시피로 보관.)
    - *(참고: `e5_euroc` 8종은 `-P 4` 병렬 실행 중 CPU 부하로 `klt`/`ba`/`fuse` wall-clock이 ~1.5~1.8× 느렸고 `n_kf`는 11/11 완전 동일; 유휴 실행인 `MH_05`/`V1_02`는 총 시간도 `137.6→128.0 s` / `219.1→190.1 s` 감소.)*
  - **KLT 파레토 스윕 (`epi5` 조합, `V1_02` / `MH_05` / `V2_03`):**
    - `klt.fb_levels=0` 단독: `V2_03 rst 2→8`, `V1_02 ate6 0.025→0.126 m` → 단독 비권장.
    - `klt.own_win=11` 단독: `V2_03 rst 2→0, cov 1.00`, `V1_02 rpe1 3.39%, ate6 0.025 m, rev90 0.059 m` (`MH_05 rst 0→1`).
    - **`klt.own_win=11, klt.fb_levels=0, klt.iters=15` (`e5_klt_wf`, 최우수 DSP 파레토):** `V1_02 rst 0/cov 0.96/rpe1 3.48%/ate6 0.026 m` (`klt2 6.0/28.6 ms`), `MH_05 rst 1/rpe1 2.20%/ate6 0.061 m` (`5.2/25.7 ms`), `V2_03 rst 2/cov 0.94/rpe1 2.30%/ate6 0.106 m` (`4.0/22.9 ms`, `st 6.6/18.0 ms`).
  - **`e5_klt_wf` EuRoC 11 전체 (`epi5 + klt.own_win=11, klt.fb_levels=0, klt.iters=15` vs `st_opt_c3`):** `reset 2→3`(`V1_02 1→0`, `MH_05 0→1`, `V2_03 1→2`), 붕괴 `0→0`(max `sdrift90 3.6%`), `cov 0.9747→0.9736`, `rpe1 gm 2.011→2.091%`, `rpe5 gm 1.234→1.266%`, `ate6 gm 0.0402→0.0539 m`(`V1_03 0.038→0.166 m`), `se3 gm 0.0497→0.0624 m`, `rev90 gm 0.0925→0.1075 m`, **`klt2 p50 8.8~14.6 → 4.0~7.7 ms`(`klt_sum 382.8→245.6 s`, −35.8%)**, **`st_sum 390.3→94.4 s`(4.13×↓, `p50 6.6~16.4 ms`, `p99 18.0~51.8 ms`)**.
  - **OpenLORIS 14/14 전체 채택 (`config/ugv_wheel_imu_stereo.cfg`: `stereo.method=epi, stereo.epi_win=5, stereo.skip_lost=1`, `max_depth_b=40` 유지):**
    - **`ugv_st_cur → ugv_st_epi5` (T265 KB4 어안, `sys.async=0`):** `reset 0→0` (14/14 무리셋), 붕괴 `1→1`(`cafe1-2 sdrift90 32.8→31.8%`), **`rpe1 gm 6.282→6.249%`**, **`rpe5 gm 3.173→2.911%`(−8.3%)**, **`ate6 gm 0.0280→0.0266 m`(−5.0%)**, **`ate6_se3 gm 0.0530→0.0489 m`(−7.7%)**, **`stereo_ms 340.1→18.4 s`(18.5×↓, −94.6%!)**, **`p50 75.7~130.5 → 3.5~6.1 ms`(20~34×↓)**, 총 시간 `1217.1→1059.1 s`(−13.0%).
    - *(참고: `office1-3 cov 1.00→0.59`는 `vi init`이 `5.3→4.9 s`로 빨라져 `eval.py` 5 s 컷오프에 걸린 착시, 리셋 0 · 579 pts vs 502 pts 정상.)*
    - `ugv_st_spd` (`fb_levels=0, max_iters=15, skip_lost=1`): 4종 시험에서 절감 미미(`home1-3 83.2→73.4 s`) → `epi5` 채택.
  - **`feat_kernel.cpp` 고속화 (`slam/kernel/feat_kernel.{h,cpp}`, `orb_features.{h,cpp}`, `system_params.cpp`, `ctest` 7/7, `BYTE_IDENTICAL_FEAT_OFF`):**
    - **Arena flat-list NMS (항상 적용, 바이트 동일):** `V1_02` mono 유휴 1코어 `orb_ms 13.29/31.05→11.73/25.75 ms`(p99 **−17%**), `fe_kf 24.50/56.10→22.83/40.02 ms`(p99 **−29%**), `frame p50 14.37→12.32 ms`(−14%).
    - **`gftt.blur=3` (기본 `5`):** `ops_feat_desc 10.10→5.15 M`(−49%), `V1_02` 유휴 `orb_ms p99 25.75→21.50 ms`. **EuRoC 4종(`uav_imu_mono.cfg`):** `rst 4→4`, `cov 0.9276→0.9303`, `rpe1 3.815→3.744%`, `rpe5 2.707→2.492%`, `ate6 0.1164→0.1075 m`, `se3 0.1675→0.1489 m`. **OpenLORIS 4종(T265 KB4 어안, `ugv_wheel_imu_stereo.cfg`):** `orb_ms` −13~−31% 단축이나 **`home1-3`**에서 스테레오 매칭(`nst 484~526`)은 동일하고 **BRIEF `n_inliers`만 `180~234→36~70` 급감** 후 `health vel 3.08 m/s` 리셋(`ate6 0.145→0.980 m`). **CID-SIMS 2종(RealSense `640×480 radtan` 핀홀 UGV, `ugv_wheel_imu_mono.cfg`):** 리셋 증가는 없으나(`apt1_3 17→16`, `office_3 0→0`) **정확도 악화**(`apt1_3 ate6 0.123→0.225 m, rpe5 3.73→4.43%`; `office_3 ate6 0.103→0.144 m`)·`orb_ms` 무개선(`18.1→18.2`, `17.2→17.2 ms`) → `blur=5` 유지(리셋은 T265 어안 노이즈/BRIEF 민감도, 정확도 후퇴는 `radtan`/`KB4` 공통 `blur=3` 한계).
    - **`gftt.score=harris` (기본 `"shitomasi"` 유지 — 전체 검증 후 기각):** `ops_feat_det 16.53→11.27 M`(−32%). `quality=0.000025 (0.005²)`가 EuRoC 4종(`rst 4→1`)과 CID-SIMS 2종(`orb_ms −10~−21%`, `apt1_3 rst 17→15`)에서는 유망했으나, 전체 검증에서 기각:
      - **EuRoC 11종(`uav_imu_mono.cfg`, `fb_base → fb_hq25e6`):** `rst 5→5`(`V2_03 4→1`, `V1_03 0→2`, `V2_01 0→1`), `cov 0.9456→0.9420`, **`rpe1 gm 2.843→3.341%`(+17.5%)**, **`rpe5 gm 1.743→2.194%`(+25.9%)**, **`ate6 gm 0.0773→0.0985 m`(+27.4%)**, **`se3 gm 0.1024→0.1388 m`(+35.5%)**, `rev90 0.0827→0.1118 m`, `orb_s 147.2→141.1 s`(−4.1%).
      - **OpenLORIS 14종(T265 KB4 어안, `ugv_wheel_imu_stereo.cfg`, `epi5`):** `rst 0→0`, `col 1→1`, `rpe1 6.249→6.242%`, **`rpe5 2.911→3.182%`(+9.3%)**, `ate6 0.0266→0.0274 m`, `se3 0.0489→0.0503 m`, `orb_s 101.5→119.5 s`(실측 이득 없음; `office1-3 cov 0.59→1.00`은 5 s `vi init` 컷오프).
    - **`harris + blur=0`:** `tot_feat 26.63→11.36 M`(−57%, `ops_feat_desc 0.09 M`), `ate6 0.066 m, rev90 0.123 m` (`rst 1`).
  - **경량 KLT + `gftt.n=500` (`V1_02`, 유휴 1코어, `f32c`):**
    - `fast_mono_v102`: `klt2 front_ms 9.7/23.5 → 2.4/12.9 ms` (**4.0×↓**), `ops_klt 31.2/53.8 → 6.6/11.5 M` (**4.7×↓**), 단 `rst 0→1`, `rpe1 3.84→4.92%`.
    - `fast_st_epi_v102` (`+ epi5`): `klt2 front_ms 3.3/14.1 ms` (`ops_klt 9.0/29.5 M`), **`kf front_ms 23.4/61.8 ms`**, **`stereo_ms 5.0/15.2/max 16.7 ms` (7.9~11.7×↓)**, `rst 1, cov 0.89, rpe1 3.53%, ate6 0.038 m, scale 1.007`.
- [x] **단일 요인 A/B (`MH_05` / `V2_03`):**
  - `stereo.ba=0` **기각**(`stereo.ba=1` 유지): `MH_05` `rpe1 3.04→7.33%`, `ate6 0.076→0.330 m`; `V2_03` `rpe1 1.94→4.31%`, `ate6 0.055→0.114 m`.
  - `stereo.fb_levels=0` 단독: `MH_05` `cov 0.77→0.89`, `stereo_ms 104.3→45.4 s`(2.3×); `V2_03` `reset 4→1`, `cov 0.91→0.99`, `ate6 0.088 m`.
  - `stereo.max_depth_b=80`: `MH_05` `cov 0.77→0.97`, `rpe1 3.04→2.64%`, `ate6 0.076→0.061 m`, `tot 225.2→153.0 s`; `V2_03` `reset 4→1`, `cov 0.91→0.99`.
  - `stereo.win=15, stereo.levels=3`: `stereo_ms` `MH_05 16.7 s`(6.2×) / `V2_03 36.0 s`(3.3×) 단축이나 `V2_03` `reset 2`(vs `c3` `1`).
- [x] **`config/uav_imu_stereo.cfg` 채택 (`max_depth_b=80, fb_levels=0, max_iters=15, skip_lost=1, new_max=150, klt_gate=1`):**
  - **UZH-FPV 5종 (`uzh_st_c3`, `sys.async=0`):** `rst=2`(`f7:1, f9:1`), **붕괴 `0`(max `sdrift90 1.4%`)**, **`cov=0.9979`**, `rpe1 gm=1.816%`, `rpe5 gm=1.384%`, `ate6 gm=0.0716 m`, `se3 gm=0.1209 m`, `rev90 gm=0.1388 m`, `scale 0.999~1.025`, `st=260.5 s`(`p50 55.1~66.3 ms`). *(대조 **`uzh_st_epi5`**: `rst=2, col=0, cov=0.9979`, **`st=32.5 s`(8.0×↓, `p50 5.1~6.4 ms`)**이나 `f5/f9/f10`에서 `scale 1.061~1.102` 양의 편향으로 `rpe1 4.111%, rpe5 3.648%, ate6 0.2508 m` → `uav_imu_stereo.cfg`는 `stereo.method=klt` 유지.)*
  - **`uzh_st_epi5` 양의 스케일 편향 원인 규명 (`f10_e5_*` 6종 + `uzh_e5_ba0` UZH-FPV 5종):** `forward_10`에서 `b40`(`1.052`)·`z85`(`1.063`)·`w7`(`1.081`)는 완화, `r1`(`1.131`)는 악화, **`stereo.ba=0`(`f10_e5_ba0`)만 편향 완전 해소**(`rst 0, rpe1 1.76%, rpe5 1.23%, se3 0.078 m, scale 0.995, st 2.9 s`). **UZH-FPV 5종 `uzh_e5_ba0` (`epi5 + stereo.ba=0`):** `rst 2→1`, `col 0→0`, `cov 0.9979`, **`rpe1 4.111→2.376%`(−42%)**, **`rpe5 3.648→1.843%`(−49%)**, **`ate6 0.2508→0.1325 m`(−47%)**, `se3 0.3712→0.1864 m`, `scale 0.995~1.035`, **`st 33.1 s`(7.9×↓)**, **총 시간 `2423.1→1782.5 s`(−26.4%)**. 즉 `epi5`의 1D `kpr` 우측 잔차가 광각 KB4에서 `BA` 스케일을 양(+)으로 당기는 것이 원인이며, 정확도 최우선은 `klt+ba=1`(`uav_imu_stereo.cfg`) 유지.
  - **Opt-in `stereo.epi_klt=1` 검증 (`slam/system.h`, `system_params.cpp`, `system_stereo.cpp`, `ctest` 7/7, `BYTE_IDENTICAL_EKLT_OFF` → 기본 `0` opt-in 유지):** 수락된 `epi` 후보에만 level-0 2D IC-LK 폴시(`max_iters=8`, 변위 `>2 px` 및 OOB 차단, 기본 `epi_klt_win=11`) 적용.
    - **UZH-FPV 5종 (산술 평균, `sys.async=0`):** `uzh_st_c3` `rst=2, rpe1=1.896%, rpe5=1.496%, ate6=0.0942, se3=0.1408, scale=[0.999, 1.025], st=260.5 s` / `uzh_st_epi5` `rst=2, rpe1=5.292%, rpe5=4.844%, ate6=0.2990, se3=0.4274, scale=[0.997, 1.102], st=32.5 s` / **`uzh_eklt`(`w11`)** `rst=2, rpe1=3.080%, rpe5=2.694%, ate6=0.1442, se3=0.2284, scale=[1.007, 1.067], st=44.2 s`(`p50 8.8~9.9 ms`, `f6/f7/f9 scale 1.007/1.011/1.007` 해소, `f10 1.102→1.067`·`f5 1.083→1.038` 잔존) / `uzh_e5_ba0` `rst=1, rpe1=2.600%, rpe5=2.070%, ate6=0.1556, se3=0.2048, scale=[0.995, 1.035], st=33.1 s`.
    - **UZH-FPV 탐색 (`forward_10`/`forward_5`):** `eklt_w21`(`epi_klt_win=21`)는 `f10` `rst 1→0, scale 1.102→1.067→1.034, rpe1 9.32→6.85→3.61%, ate6 0.500→0.320→0.076 m, st p50 14.76 ms`(`c3 55.07 ms` 대비 3.7×↓), `f5` `scale 1.083→1.038→1.036, rpe1 3.59%, ate6 0.105 m, st p50 12.50 ms`. `eklt_ew7`(`epi_win=7, w11`)는 `f10` `rst 2, scale 1.053` 열세. `eklt_ba0`(`w11, stereo.ba=0`)는 `f10` `scale 1.021, rpe1 2.67%`로 `uzh_e5_ba0`(`0.995, 1.76%`) 대비 열세, `MH_05`도 `scale 0.935, rpe1 5.45%, ate6 0.344 m` 악화.
    - **EuRoC 4종 (`MH_03, MH_05, V1_02, V2_03`):** `eur_eklt`(`w11`) `scale 1.000/0.994/1.001/1.014`, `st_sum 151.3→50.6 s`(`p50 13.6~20.0 ms`, `c3` 대비 ~3×↓). 단 **`V2_03`**(`cam1` 밝기 ~0.5×)에서 초기 깊이 매칭이 `c3 546 (1.53 m)` → `epi5 263 (1.64 m)` → `eklt_w11 137 (3.38 m)` / `eklt_w21 134 (3.37 m)`로 급감(`n_st 445.2→284.2→152.8/136.0`, `rst 1→2/4`).
    - **OpenLORIS 2종 (T265 KB4 어안, `ugv_wheel_imu_stereo.cfg`):** `cafe1-2` `scale 1.035(epi5)→1.011(eklt), rpe1 7.35→6.41%, ate6_se3 0.209→0.151, st 1.86→2.96 s`(`p50 4.22→10.77 ms`); `home1-3` `scale 0.989→0.990, rpe1 12.40→12.39%, ate6 0.145→0.155, st 3.92→6.99 s`(`p50 3.81→9.88 ms`).
    - **판정:** `epi_klt`(`j2`, FB 없음)는 `V2_03`에서 `y +1.53 px` 에피폴라 오프셋 + `2 px` 점프 게이트 충돌로 근거리 `<2 m` 매칭을 `58%` 잃어 기본 `0` 유지.
  - **`stereo.epi_klt` 게이트 개선 · 전체 UAV 16 검증 (`slam/system.h`, `system_params.cpp`, `system_stereo.cpp`, `ctest` 7/7, `BYTE_IDENTICAL_EKLT_DEFAULT_GATE`):**
    - **`V2_03` 근거리 급감 원인 진단 (`LS_EPI_KLT_DEBUG` 계측 후 원복):** `klt_fail`(`8/263`), `max_iters=8`(`iters=15/30` 동일), `max_level=0`(`ml=1` 동일), 저조도(`mc<5: 5`)는 원인이 아니었다. `c3` 2D KLT 대비 **`epi - fb`** 평균 오프셋이 **`V2_03`에서만 `(-0.124, +1.526) px`**(`MH_03 -0.057`, `MH_05 -0.044`, `OL home1-3 -0.027`)로 어긋나 있어, 정상 위치로 복귀하는 것만으로 `2 px` 게이트(`dx²+dy²>4.0`)를 초과해 `121/263`(근거리 `78/135`)건이 탈락. (`UZH f10`도 `epi - fb = (-0.169, -0.117) px` 체계적 x-편향이 확인됐고 `eklt_w21`은 **`(-0.0003, -0.0008) px`**로 완전 제거.)
    - **opt-in 파라미터 추가:** `stereo.epi_klt_jump`(기본 `"2.0"`, `0`=비활성), `stereo.epi_klt_fb`(기본 `"0"`, `>0`=level-0 1-step 역방향 FB 체크).
    - **게이트 A/B (`V2_03` / `f10` / `f5`):** `j4` 단독(FB 없음)은 오매칭 유입으로 악화(`V2_03 ate6 0.436 m`, `f5 rst 1, scale 1.043`). **`j4 + fb1` 결합(`ek_w21_j4f1`)**이 `V2_03`(`rst 4→0, cov 0.91→0.99, rpe1 1.90%, ate6 0.099 m, scale 1.003, init 134→178 (1.91 m), st p50 16.4 ms`), `f10`(`rst 0, rpe1 2.88%, ate6 0.052 m, scale 1.028, rev90 0.081 m`), `f5`(`rst 0, rpe1 3.47%, scale 1.031, st p50 19.1 ms`) 모두 최우수. (`ek_w11_j4f1`은 `f10`/`f5` 우수하나 `V2_03 rst 4`.)
    - **전체 UAV 16 (`ek_w21_j4f1` vs `st_opt_c3` / `uzh_st_c3`, `sys.async=0`, 기하평균):**
      - **EuRoC 11:** **`rst 2→0` (11/11 무리셋: `V1_02 1→0`, `V2_03 1→0`)**, `col 0→0`(max `sdrift90 3.3%`), **`cov 0.9745→0.9836`**, `rpe1 2.010→2.021%`, **`rpe5 1.235→1.223%`**, `ate6 0.0401→0.0518 m`, `se3 0.0497→0.0567 m`, `rev90 0.0925→0.1134 m`, **`scale [0.989,1.014]→[0.994,1.014]`**, **`st 390.3→150.3 s` (2.60×↓, `p50 15.9~23.3 / p99 42.0~62.1 ms`)**.
      - **UZH-FPV 5:** `rst 2→2`, `col 0→0`(max `sdrift90 1.8%`), `cov 1.0000`, `rpe1 1.817→2.461%`(vs `epi5 4.111%` **−40.1%**), `rpe5 1.380→2.047%`(vs `epi5 3.647%` **−43.9%**), `ate6 0.0717→0.0883 m`(vs `epi5 0.2511 m` **−64.8%**), `se3 0.1208→0.1952 m`, `rev90 0.1392→0.1571 m`, **`scale [0.990,1.031]`**, **`st 260.5→78.1 s` (3.34×↓, `p50 15.3~20.2 / p99 35.6~56.3 ms`)**, **총 시간 `2423.1→1500.3 s` (−38.1%, `ba_ms 640.2→444.4 s`)**.
    - **반영:** `config/uav_imu_stereo.cfg`의 주석 DSP opt-in 레시피를 `ek_w21_j4f1`로 갱신. **기본값 `klt+c3` 유지 확정** (아래 섭동·OpenLORIS 검증).
    - **UZH-FPV 5 `--sim3` 분리 (`ek_w21_j4f1` vs `uzh_st_c3`):** `+0.64%p` 차이는 대부분 `+0.8~+1.5%` 전역 스케일 편차(`--sim3` `rpe1`: `f6 1.19→1.25%`, `f7 1.44→1.45%`, `f9 1.74→1.60%`, `f10 1.73→1.84%`, `f5 1.58→2.03%`).
    - **`V2_03` 섭동 (`drop=0.05`, `o0~o4`):** `s1`에서 `st_c3_v203.p` **`rst=9, cov=0.940`** vs **`ek_v203.p` `rst=21, cov=0.888`** (`2.3×` 악화, `col 0, max sdrift90 4.3%`). `s1~s4` 20런: `rst=64`(zero_rst 1), `col=0(max 4.3%)`, `cov=0.907`, `rpe1=1.950%`, `rpe5=1.003%`, `ate6=0.0675 m`. 클린 `V2_03` `rst 1→0`은 단일 시드 편차였으며, `+1.53 px` y-오프셋 환경에서 `klt+c3` 기본 유지 확정.
    - **OpenLORIS 14 (`ugv_ek_w21j4f1` vs `ugv_st_epi5`, T265 KB4 어안):** `rst 0→0`, `col 1→1`(`31.8→32.9%`), `cov 0.9271→0.9550`(`office1-3 0.59→1.00`), `rpe1 6.249→6.282%`, `rpe5 2.911→2.999%`, `ate6 0.0273→0.0274 m`, `se3 0.0485→0.0503 m`, `scale [0.960,1.036]→[0.965,1.007]`(`cafe1-1/1-2 1.036/1.035→1.002/1.007`), `st 18.4→55.6 s`(`p50 3.5~6.2→13.3~21.3 ms`), **`ba 434.6→337.7 s`, 총 시간 `1059.1→953.4 s` (−10.0%)**. 프론트엔드 지연 우선으로 `ugv_wheel_imu_stereo.cfg`는 `epi5` 유지 + `ek_w21_j4f1` 주석 opt-in 기록.
  - **`ba_kernel.cpp` `solve_streaming()` 최적화 (`slam/kernel/ba_kernel.cpp`, `ctest` 7/7 `1.59→1.20 s` −24.5%):**
    - **원인:** 기본 LM 솔버 `solve_streaming()`이 `factor_dogleg()`와 달리 동일 포즈 슬롯(`tc`) 중복을 병합하지 않아, 스테레오 `local_ba`(좌/우 관측이 같은 `ocam[j]` 공유)에서 `nl`이 최대 `2×`, Schur 보완(`O(nl²)`)이 최대 **`4×` 중복 연산**되고 있었음.
    - **수정:** `lcol[s] == tc` 슬롯 병합 + `pd==3`(`xyz`) 언롤 + `pd==1` 특화 + 행 오프셋 `ri += ca+i+1` 증분.
    - **유휴 프로파일 (`f32c`, `V1_02` / `MH_03`):**
      - **`V1_02` mono:** **`BYTE_IDENTICAL_MONO` (`max_dp=0.000000 m`)**, `ops_ba_schur 31.27→27.95 G`(−10.6%), **`ba 34.6→22.4 s` (1.54×↓, `p50 56.5→37.4 / p99 109.5→60.6 ms` 1.81×↓)**, `tot 114.5→90.6 s`(−20.9%).
      - **`V1_02` stereo (`epi5`):** **`ops_ba_schur 105.18→36.77 G` (2.86×↓, −65.0%)**, **`ba 97.2→39.4 s` (2.47×↓, `p50 151.1→63.5 / p99 316.2→99.3 ms` 3.18×↓)**, `tot 190.1→115.3 s`(−39.3%).
      - **`MH_03` stereo (`ek_w21_j4f1`):** **`ba 97.8→37.9 s` (2.58×↓, `p50 164.6→63.5 / p99 301.5→100.6 ms` 3.00×↓)**, `tot 242.2→133.8 s`(−44.8%).
    - **전체 회귀 (25런, `sys.async=0`, 기하평균):**
      - **EuRoC 11 (`uav_imu_stereo.cfg`, `c3`: `st_opt_c3 → baopt_eur_c3`):** `rst 2→2`, `col 0→0`(`max 4.0%`), `cov 0.9745→0.9745`, **`rpe1 2.010→1.981%`**, **`rpe5 1.235→1.213%`**, `ate6 0.0401→0.0456 m`, `se3 0.0497→0.0515 m`, `scale [0.989,1.014]→[0.991,1.014]`, **`ba 983.3→603.3 s` (1.63×↓, `p50 56.9~95.3 / p99 128.6~222.4 ms`)**, `tot 2502.9→2268.7 s`.
      - **OpenLORIS 14 (`ugv_wheel_imu_stereo.cfg`, `epi5`: `ugv_st_epi5 → baopt_ol_epi5`):** `rst 0→0`, `col 1→1`(`31.8→32.1%`), `cov 0.9271→0.9564`, **`rpe1 6.249→6.106%`**, **`rpe5 2.911→2.805%`**, `ate6 0.0273→0.0292 m`, **`se3 0.0485→0.0469 m`**, **`ba 434.6→232.7 s` (1.87×↓, `p50 42.5~72.9 / p99 70.9~162.8 ms`)**, **`tot 1059.1→820.5 s` (−22.5%)**.
  - **EuRoC 11종(`st_cur_euroc → st_opt_c3`):** `reset 4→2`(`V2_03 4→1`, `V1_02 0→1`은 초기 이륙 시점 재초기화로 `ate6 0.029→0.023 m`), 붕괴 `0→0`(max `sdrift90 2.9%`), `cov 0.9427→0.9747`(+3.20%p: `MH_04 0.88→0.95`, `MH_05 0.77→0.94`, `V2_03 0.91→0.99`), `rpe1 gm 2.053→2.011%`, `rpe5 gm 1.235→1.234%`, `ate6 gm 0.0423→0.0402 m`, `ate6_se3 gm 0.0505→0.0497 m`, **`stereo_ms 892.1→390.3 s`(2.29× 단축)**, `fuse_ms 265.3→220.5 s`(−16.9%), 총 시간 `3065.3→2502.9 s`(−18.3%).
  - **`V2_03` 섭동 5회(o0~o4, s1, `st_cur_v203.p → st_c3_v203.p`):** `reset 9→9`, 붕괴 `0→0`, `cov 0.930→0.940`, `rpe1 2.01→2.05%`, `ate6 0.090→0.118 m`(`o4_s1` `reset 2→1` 연속 구간 드리프트), `sdrift90` max `2.9→2.7%`, **`stereo_ms 930.8→452.3 s`(2.06× 단축)**, 총 시간 `2940.0→2403.8 s`(−18.2%).
  - **UGV OpenLORIS 4종(`ugv_wheel_imu_stereo.cfg`):** 현행 기준선 4/4 `reset 0`(`office1-2 ate6=0.004`, `office1-4=0.006`, `home1-3=0.156`, `cafe1-2=0.144 m` / `sdrift90=32.8%`). `c3`는 `stereo_ms` 2× 단축했으나 T265 6.4 cm 어안에서 `max_depth_b=80`이 `home1-3` `reset 0→1`로 **`ugv_wheel_imu_stereo.cfg`에는 미적용**(`TODO.md`에 속도 옵션 분리 A/B 이관).

### Sparse Stereo 추가 4종 테스트 · `ba_max_depth_b=30` + `epi_dy_calib=1` 채택 (2026-12-26)
- [x] **구현 및 바이트 동일성 (`slam/optimizer.{h,cpp}`, `system.h`, `system_params.cpp`, `system.cpp`, `system_stereo.cpp`, `ctest` 7/7):** `stereo.ba_max_depth_b`, `stereo.epi_dy_calib`, `stereo.klt_init_tp`, `stereo.new_bal` 추가(전부 기본 `0`, `BYTE_IDENTICAL_ST4_OFF_KLT`, `BYTE_IDENTICAL_ST4_OFF_EPI`).
- [x] **#1 `stereo.ba_max_depth_b=30` (`epi5` 대성공, `klt+c3` 기본 `0` 유지):**
  - `epi5`: `UZH f10` `rst 1→0, rpe1 9.32→2.33%(−75%), ate6 0.500→0.077 m(−85%), sc 1.102→1.020, ba 77.4→45.6 s(−41%)`; `UZH f5` `rpe1 7.99→2.95%(−63%), ate6 0.403→0.093 m(−77%), sc 1.083→1.030, ba 218.8→114.8 s(−48%)`; `OL cafe1-2` `rpe1 6.50→5.93%, rpe5 4.08→3.52%, ate6 0.156→0.143, sc 1.026→1.016`; `OL home1-3` `ba 45.6→37.2 s(−18%), sc 1.000`. (`b=20`은 `f10 rst 1` 과도.)
  - `klt+c3`: `V2_03` `ate6 0.069→0.241(b30)/0.200(b40)` 악화 → `uav_imu_stereo.cfg` 기본 `0` 유지.
- [x] **#2 `stereo.epi_dy_calib=1` (1회 온라인 수직 에피폴라 오프셋 중앙값 보정, 대성공):**
  - **검출 정확도:** EuRoC **V2 리그 3/3** 자동 검출(`V2_01 -1.538 px`, `V2_02 -1.552 px`, `V2_03 -1.570 px`), **잘 보정된 16/16 시퀀스**(`MH_01~05`, `V1_01~03`, `OL home1-1~5/cafe1-1~2`, `UZH f10`) **`(+0.000, +0.000) px` 무개입**.
  - **`V2_03` 클린 `s2_e5_dy` (`epi5`):** `init 263→498(+89%)`, `n_st 284→414`, `rst 2→1`, `cov 0.95→0.99`, `rpe1 2.35→1.89%`, `sc 1.021→1.000`, `st 13.5→11.2 s(p50 8.2 ms)`.
  - **`V2_03` 섭동 `s1` (`ek_w21_j4f1 + epi_dy_calib=1`):** **`rst 21→5` (1,1,1,1,1 — `c3`의 `9` 대비 −44%!)**, `cov 0.888→0.946`, `rpe1 1.90%`, `ate6 0.098 m`, `st 117.6 s`(`c3 452.3 s` 대비 **3.85×↓**).
- [x] **#3 `stereo.klt_init_tp=1,2` 기각 (기본 `0` 유지):** `tp1`은 실패 폴백 이중 비용(`MH_05 st 30.5→35.8 s, p99 156→252 ms, ate6 0.077→0.206`); `tp2`는 `st p50 −18~−28%`이나 `MH_05 p99 156→263 ms`, `V2_03 rst 1→7 (cov 0.99→0.91)` 악화.
- [x] **#4 `stereo.new_bal=1,2` 기각 (기본 `0` 최근접 우선 유지):** 시차 SNR이 높은 근거리 우선이 유리(`MH_03 rpe5 1.58→1.77/1.81%`, `V2_03 ate6 0.069→0.162/0.083`, `UZH f10 rpe1 2.02→2.38/3.55%, sc 1.014→1.020/1.037`).
- [x] **#1+#2 드림 콤보 전체 검증 & 채택 (`dc_ol_b30dy` OpenLORIS 14 → `ugv_wheel_imu_stereo.cfg`, `dc_e5_b30dy` UAV 16 → `uav_imu_stereo.cfg` DSP opt-in 레시피):**
  - **OpenLORIS 14 (`baopt_ol_epi5 → dc_ol_b30dy`, `sys.async=0`):** `rst 0→0`, `col 1→1`, `rpe1 6.106→6.070%`, `rpe5 2.805→2.824%`, **`ate6 0.0292→0.0272 m`(−6.8%)**, **`rev90 0.1177→0.0947 m`(−19.5%)**, **`sc [0.963,1.034]→[0.962,1.016]`**(`cafe1-1/1-2 1.034/1.026→1.010/1.016`), `st 17.1→20.7 s(p50 4.0~5.1 ms)` → **`config/ugv_wheel_imu_stereo.cfg` 채택**.
  - **UZH-FPV 5 (`dc_e5_b30dy` vs `uzh_st_c3`):** **`rst 2→1`**, **`col 0(max 1.7%)`**, `cov 1.000`, **`rpe1 1.817→1.875%`**, `rpe5 1.380→1.514%`, `ate6 0.0717→0.0882 m`, `se3 0.1208→0.1416 m`, `sc [1.000,1.030]`, **`st 260.5→25.9 s`(10.1×↓, `p50 4.4~4.9 ms`)**, **`ba 640.2→300.2 s`(2.13×↓)**, **`tot 2423.1→1339.5 s`(−44.7%)**.
  - **EuRoC 11 (`dc_e5_b30dy` vs `baopt_eur_c3`):** `rst 2→2`, **`col 0(max 1.8%)`**, `cov 0.9745`, `rpe1 1.981→2.157%`, `rpe5 1.213→1.328%`, `ate6 0.0456→0.0638 m`, `sc [0.978,1.013]`, **`st 419.8→75.2 s`(5.58×↓, `p50 7.6~10.1 ms, p99 18.9~31.2 ms`)**, **`ba 603.3→545.2 s`**, **`tot 2268.7→1884.3 s`(−17.0%)** → `config/uav_imu_stereo.cfg` DSP opt-in 레시피 교체(`klt+c3` 기본 유지).
- [x] **마무리 검증 A·B·C (2026-12-26):**
  - **A (`dc_e5_b30dy` `V2_03` 섭동 `s1`, `drop=0.05`):** **`rst = 29` (`9, 1, 9, 9, 1`)** (`st_c3_v203.p 9`, `ek_v203.p 21`, **`s2_ek_dy.p 5`**; `s2`도 `o0=1, o1=10, o2=0` 극단 편차로 조기 종료) → **`uav_imu_stereo.cfg` 기본값 `klt+c3` 유지 최종 확정**. (섭동 강건+고속이 필요하면 `epi_dy_calib=1 + ek_w21_j4f1` 조합이 `s1 rst=5`로 최우수.)
  - **B (`b=40`, `stereo.ba_weight_depth_b=20, 30`, `ctest` 7/7, `BYTE_IDENTICAL_BW_OFF`):** 연속 가중치는 원거리 `epi5` `kpr` 잔차를 남겨 `UZH f10` 편향 잔존(`w20: 1.105/9.33%/rst 1`, `w30: 1.095/8.66%`), `b=40`도 `V2_03 rst 7`·`f10 1.031/3.30%`로 열세 → **`ba_max_depth_b=30` 하드 컷오프 유지, `ba_weight_depth_b=0` 기본 유지**. (`MH_05`에서는 `w30`이 `rst 0, rpe1 2.46%, ate6 0.047, sc 1.003`으로 양호.)
  - **C (`OpenLORIS cafe1-2` `sdrift90 ≈ 32%` 원인 규명):** `gt_imu.csv` 고주파 지터 착시 확정(33 ms 프레임당 `max_step = 0.092 m` vs `est 0.020 m`). `t=30~50 s` 원시 호 길이비 `0.607~0.680` → **1초 간격 경로비 `0.945~0.961`**, 전 구간 10 m 직선 변위비 **`disp_r = 0.969~1.022`(±3%)**. 즉 **`ugv_wheel_imu_stereo.cfg`(`dc_ol_b30dy`)는 OpenLORIS 14/14 무리셋 · 실질 무붕괴**.

### `CID-SIMS 7` 순수 `radtan` 핀홀 UGV 단독 재평가 (KB4 어안 분리, 2026-12-26)
- [x] **OpenLORIS(T265 KB4 어안)에서 기각/보류된 비-KB4 옵션 7종을 `CID-SIMS 7` (`640×480 radtan` + IMU + 휠, `ugv_wheel_imu_mono.cfg`, `sys.async=0`, 56런)만으로 재평가:**
  - 대상 7종: 신규 `cid_apartment1_1`, `cid_apartment2_1`, `cid_apartment3_1`, `cid_floor13_1`, `cid_office_1` + 기존 `cid_apartment1_3`, `cid_office_3`.
  - | 설정 | `rst` | `col` (max `sd90`) | `cov` | `rpe1` | `rpe5` | `ate6` | `se3` | `rev90` | `|log s|` | `loop` | `rel` | `orb` | `tot` | 판별 |
    |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
    | **`cid7_base`** | 33 | 1 (`15.4%`) | 0.8771 | **4.669%** | **2.891%** | **0.1131** | **0.1441** | 0.1400 | 0.0452 | 551 | 0 | 276 s | 3035 s | **전 정확도 1위 (현행 유지)** |
    | `cid7_rev_c03` (`klt.revive=1, close_ratio=0.3`) | 31 | **0 (`6.2%`)** | 0.8829 | 5.474% | 3.468% | 0.1581 | 0.1869 | 0.1493 | 0.0483 | 522 | 1 | 253 s | 2830 s | 부분 KB4 차이(`col=0`), 정밀도 악화 기각 |
    | `cid7_fl_cp` (`floor.filter=1, cell_protect=1`) | 32 | 1 (`10.4%`) | 0.8743 | 5.830% | 3.946% | 0.1634 | 0.2041 | **0.1279** | 0.1003 | 368 | 3 | 280 s | 3041 s | 진짜 UGV 비적합(`|log s| 2.2×`, `loop −33%`) |
    | `cid7_wrel_sp2` (`wheel.rel=1, adapt=1, rot_k=0.08, span=2`) | 32 | 1 (`16.6%`) | 0.8786 | 5.015% | 3.392% | 0.1458 | 0.1817 | 0.1295 | 0.0626 | 552 | 2 | 275 s | 2965 s | 진짜 UGV 비적합(오피스 2종만 우세) |
    | `cid7_desc_ql8` (`desc_dist_ratio=1.8, query_levels=8`) | 33 | **0 (`9.2%`)** | 0.8700 | 5.199% | 3.205% | 0.1278 | 0.1609 | 0.1843 | **0.0370** | 507 | 3 | 263 s | 2897 s | 진짜 UGV 비적합(`rpe/ate/rev90` 악화) |
    | `cid7_rcarry` (`reset_carry=1, bg_sigma=0.005, realign_lineage=1`) | 33 | 2 (`17.6%`) | 0.8757 | 4.904% | 3.115% | 0.1294 | 0.1645 | 0.1447 | 0.0445 | 675 | 0 | 264 s | 2880 s | 진짜 UGV 비적합(`rst 33→33`, `col 1→2`) |
    | `cid7_harris` (`score=harris, q=0.000025`) | **29** | **0 (`6.5%`)** | **0.8886** | 5.838% | 3.705% | 0.1334 | 0.1718 | 0.2542 | 0.0633 | 467 | 1 | 254 s | 2914 s | 부분 KB4 차이(`rst −4, orb −8%`), 정밀도 악화 기각 |
    | `cid7_blur3` (`gftt.blur=3`) | 30 | **0 (`9.5%`)** | 0.8771 | 5.259% | 3.244% | 0.1335 | 0.1705 | 0.1609 | 0.0443 | 565 | 2 | 258 s | **2821 s** | KB4 BRIEF 리셋 없음, 정밀도 +12~18% 악화 기각 |
  - **결론:** 7종 모두 순수 `radtan` 핀홀 UGV에서도 `rpe1`/`rpe5`/`ate6`/`se3`가 기준선(`ugv_wheel_imu_mono.cfg`)보다 악화되어 **기존 기각 판정이 KB4 착시만으로 생긴 것은 아님**을 확인. 단 `rev_c03`·`harris`·`blur3`·`desc_ql8`의 붕괴(`col=0`) 및 T265 `home1-3` 리셋 여부는 KB4 특유 차이로 명확히 분리됨. *(참고: 기준선 `rst=33` 중 `25`건이 저높이 아파트 `apt1_3`(17)·`apt2_1`(8)에 집중; `apt3_1`/`office_1`/`office_3`은 모두 `rst=0`.)*

### `reloc_submap`/`reloc_prev` 복구 확장 (`1983c51`, 2026-12-25)
- [x] **`vi.ba_gap_rec_reloc=1` → `config/uav_imu_mono.cfg` 채택** (`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 상속, [`docs/reset_imu.md` §18.4](reset_imu.md)):
  - **동작:** `reloc_prev`/`reloc_submap` 복원 KF에서도 `vi.ba_gap_rec_s=15`(`vi.ba_bnd_wa_k=20`) 타이머를 무장.
  - **클린 `V2_03_difficult` (`LS_BA_IMU_SHADOW`):** `ep=4` `dba_eff`가 `@5 s 0.306→0.168`, `@10 s 0.431→0.107`, `@15 s 0.303→0.100`, `@20 s 0.182→0.043`(**−45~−76%**) 감소(단 `88a2ce9` 대비 후반 `reset 3→4`, `ate6 0.110→0.131 m`, `rpe5 2.91→2.50%`).
  - **UAV 섭동 50회(seed 1,2) 발동 5건(전부 `V2_03_difficult`):** `ate6 0.122→0.110 m`(**−10.1%**, 5W/0T/0L), `ate6_se3` **−6.3%**(4W/1T/0L), `rpe1 3.56→3.28%`(**−8.0%**, 4W/0T/1L), `reset 17→17` · `cov` 5T 동일. 클린 15/16·섭동 45/50은 미발동으로 동일.
  - **미검증 범위:** 섭동 seed 3·4(추가 50회), `stereo`/`mono_tof` 상속 프리셋은 `TODO.md`에 남김.

### Cold-Start 고도화: UGV 휠 구동 · UAV `vi_imu_` 수정 · `vi.init_map_ba` 채택 (`7117c7d` ~ `a4e31bb`, 2026-12-25)
- [x] **UGV 휠 구동 cold-start + 비대칭 휠-VI realign 가드 → `config/ugv_wheel_imu_mono.cfg` 채택** (`7117c7d`, `9b95557`, [`docs/cold_start.md` §12.1](cold_start.md)):
  - **버그 수정:** `slam/system.cpp` `vi_imu_` 트리밍 조건이 `sfm_win_`을 누락해 `init.sfm=1` 수집 중 앞쪽 KF/정지 IMU가 잘리던 문제와 `slam/system_init.cpp`의 `vi_static_ref_`/`vi_static_end_` 초기화 버그 수정(`cid_apartment1_3` `4.83 s`, `cid_office_3` `2.70 s` 정지 초기화 복구).
  - **반영 옵션:** `init.sfm=1`, `init.sfm_wheel_ds=0.04`, `init.sfm_wheel_min_m=0.06`, `wheel.init_robust=1`, `wheel.realign_mode=2`, `wheel.realign_agree=0.08`(+ `slam/system_vi.cpp` 비대칭 가드: 같은 부호에서 `|log(w/vi)| <= 0.08` 또는 `|log w| > |log vi| >= vi.realign_min`).
  - **UGV 16종(`ugv_cs_base → ugv_r4_asym`, `sys.async=0`):** `quick_reset 24→0`, `reset 39(6)→19(2)`, `rpe5 4.64→3.87%`(OL14 `4.83→3.92%`), `ate6 0.0637→0.0559 m`(OL14 `0.0557→0.0505 m`), `|log s| 0.0495→0.0355`(OL14 `0.0492→0.0329`), `rpe1 6.81→6.94%`, `ate6_se3 0.0809→0.0837 m`, `cov 0.875→0.850`.
  - **UGV 기각:** `vi.realign=0`, `wheel.realign_mode=1`, `vi.static_bg_sigma=0.005`·`vi.static_no_g=1`(플래그 제거), UGV `vi.reset_carry=1, bg_sigma=0.005, vi.realign_lineage=1`(`cid_apartment1_3` 단독 악화: `reset 33→38`, `ate6 0.142→0.234 m`, `rpe1 8.01→9.16%`).
- [x] **UAV `vi_imu_` 트리밍 버그 수정 + `vi.init_map_ba=1, min_cond=20` → `config/uav_imu_mono.cfg` 채택** (`7117c7d`, `90c91ac`, `2f88a6b`, `e20d5cc`, `88a2ce9`, `a4e31bb`, [`docs/cold_start.md` §12.2](cold_start.md)):
  - **`vi_imu_` 트리밍 수정 (`bed1fde → 7117c7d`, UAV 16종):** `cov 0.9499→0.9599`(+1.00%p), `rpe1 3.494→3.213%`(−8.1%), `rpe5 2.372→2.140%`(−9.8%), `ate6 0.1037→0.0953 m`(−8.1%), `ate6_se3 0.1675→0.1547 m`(−7.6%), `|log s| 0.0321→0.0285`(−11.2%), `reset 6→7`.
  - **`vi.init_map_ba=1, vi.init_map_ba_min_cond=20` (`7117c7d → 88a2ce9`, UAV 16종):** `rpe1 3.213→3.026%`(−5.8%), `rpe5 2.140→2.083%`(−2.7%), `ate6 0.0953→0.0918 m`(−3.7%), `ate6_se3 0.1547→0.1379 m`(−10.9%), `|log s| 0.0285→0.0232`(−18.6%), `reset 7→6`, `cov 0.9599→0.9584`. EuRoC 11 발동 **7/7 전승**(`reset 6→4`, `rpe1 3.261→2.844%`, `rpe5 1.955→1.768%`, `ate6 0.0833→0.0761 m`, `ate6_se3 0.1241→0.1010 m`, `|log s| 0.0312→0.0217`).
  - **UAV 섭동 50회 PASS (`bed1fde → 88a2ce9`, seed 1,2):** 붕괴 `0→0`, `reset 38(17)→38(19)`, `cov 0.9114→0.9187`(35W/14T/1L), `rpe1 gm 4.020→3.985%`, `rpe5 gm 2.363→2.413%`, `ate6 gm 0.0991→0.0989 m`, `ate6_se3 gm 0.1303→0.1355 m`, `|log s| 0.0358→0.0341`.
  - **UAV 기각/제거:** `vi.init_ba_rec=1`(5/8 악화)·`init.sfm_rot_comp=1`(8/8 무변화) 플래그 제거(`90c91ac`), EuRoC 11 `vi.static=1`·`bg`-only soft prior 기각(`2f88a6b`, `vi.static=0` 유지 확정), `vi.init_map_ba=1` 무조건 적용(저조건수 4종 과적합) 기각.
  - **미검증 범위:** 섭동 seed 3·4(추가 50회), `uav_imu_{stereo,mono_tof}.cfg`·`ugv_wheel_imu_{stereo,tof,lidar}.cfg` 상속 프리셋은 `TODO.md`에 남김.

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
  - **`[GT 검증 완료·기각]` 조기 종료 기준(`ba_std < 0.015` + `dba_3s < 0.06`, `K=3/4/5`, `dt ∈ [5,25] s`):** `MH_03/o0_s3`에서 `6.15/6.35/6.50 s`에 종료됐고, `o3_s2` K3는 `5.60/7.00 s` 종료 후 RPE5 `1.96→3.15%`·ATE `0.037→0.057 m`로 악화됐다. `MH_05`도 K3/4는 `6.75 s`, K5는 `20.40 s`에 종료되어 `timer15` 대비 RPE1 `+2.1~3.0%`, ATE `+8.6~24.0%` 악화됐다. 동일 시드 GT shadow 재검증에서 K3 실제 종료 5/5가 엄격 기준(`dba_eff<0.05 m/s²`와 `dv_GT<0.08 m/s`, 3 BA 연속)을 실패했고, timer15의 9개 terminal episode도 3 pass/6 fail이라 타이머는 수렴 증명이 아니다. 단 `timer25`는 `MH_05` ATE `0.216→0.291 m`로 악화해 공식 운영은 **조기 종료 없이 15초 dwell/cap 유지**가 결론([판정 보고서 §8~9](../results/M7/judge_gap_rec_20261224_report.md)).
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
- [x] **`g103~g105` 판정 (`build_base_src/judge_g103.sh`, `judge_c1.sh`, `judge_kd2.sh`, 2026-12-21):**
  - `g101→g103` 바이트 불일치 원인 규명: `3018f02` `fuse_neighbors`가 `kf->mps` 대신 스냅샷 `kf_pts`로 융합(되돌리면 동일 확인) → **유지**.
  - `kfcull.cell_keep_dt`(기본 `0`, 중복도·면적 퇴출 모두 보호) **기각**: 보호 시 local BA IMU 인자 탈락 3,807/949 → 442/114로 줄지만 UAV 리셋 `8→11`·`forward_7` `sdrift90 17.7%`, UGV `ate6 +8.5%`, CID 섭동 10회 루프 FA `3.0%→2.7%`·리셋 `387→394`(클린 FA `24→1`은 분산). 중복도 퇴출이 IMU 인자를 끊는 결함 자체는 [`TODO.md`](TODO.md)에 남김.
  - `uav_b_g103`(`combo_b` 이전 기준선) UAV 섭동 100 붕괴 4건(`V1_02 ×2, MH_05, V1_03`): `vi.gap_propagate=3`·`vi.ba_gap_rec_s=15` 도입(`uav_imu_mono.cfg`)으로 붕괴 `0` 해소 완료.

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
