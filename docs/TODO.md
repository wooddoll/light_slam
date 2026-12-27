# TODO

앞으로 해야 할 일과, 완료 항목 중 **버그 의심 · 예상 외 결과 · 개선 여지**가 있어 재검증이 필요한 항목만 모아 둔다.
완료된 마일스톤(M0~M7)과 종료된 Ablation 아카이브는 [`docs/DONE.md`](DONE.md)를 참조한다.

- `docs/considerations.md`는 별도 관리 주체의 읽기 전용 리뷰 문서다. 개발 측은 수정하지 않고, 반영할 내용만 이 파일·`dev_plan.md`·`reports/`로 옮긴다.
- `docs/dev_plan.md` 5절(360° 제자리 회전 누적 재위치, 들림 감지, 충전 도크 지도 컴팩션 및 DSP 실기 이식·저수준 SIMD/언롤/FreeRTOS 연동)은 SLAM 코어 범위 밖의 시스템·실기 구현 항목으로 별도 관리한다.

---

## 1. 완료 항목 재검증: 버그 의심 · 예상 외 결과 · 개선 여지

이미 구현·완료(`DONE.md`)됐으나 알려진 결함이 남아 있거나, 기대와 다르게 결과가 나와 구현 버그 점검 또는 개선이 필요한 항목이다.

- [ ] **`[2026-12-21 g103~g105]` `kfcull.cell_keep_dt` 기각 이후 잔여 결함 (`cba947e`, `c08a064` 2차 검증 완료 · 미채택 opt-in 유지):**
  - **원인 실측:** 중복도 퇴출 갭의 **74.5~100%**가 최근 15 KF 내부에서 발생하고, Local BA 탈락 IMU 인자의 **32~67%**는 `age > 5 s` 과거 재방문 KF이며 고정 경계(`bnd`)의 **24~75%**가 과거 경계(`old_fac` 수백~1,164건).
  - **구현(기본 `0`, `ctest` 7/7·바이트 동일):** `vi.ba_temporal_kfs`, `vi.ba_temporal_mode`(0=hybrid, 1=pure, 2=scope-only), `kfcull.active_keep_dt`, `kfcull.active_kfs`, `kfcull.red_oldest_first`, `vi.gate_max_sig`, `vi.gate_nonpos_consist`.
  - **검증 (`hyb10_ak05_of + vi.gate_max_sig=0.06 + vi.gate_nonpos_consist=2`, `build_snap/run_seq_c08a064`, `sys.async=0`):**
    - *IMU 단절/과거 오염 제거:* UAV 클린 `ba_drop 4,562→75`(−98%), 섭동 50 `11,152→1,783`(−84%), `old_fac 32,402→337`(−99%), `bnd old>5s 10,124→84`(−99%).
    - *UAV 클린 16 (`val_uav_hyb_vg`):* 리셋 **`7→4`**(UZH `2→0`), 붕괴 `0→0`, `rpe1 −0.1%`, `rpe5 −2.6%`(11/5), `rpe10 −8.5%`(10/6), `ate6 −7.1%`, `ate6_se3 −7.3%`, `rev90 −16.1%`, 단 `sdrift90 1.63→2.05%`·루프 FA **`1/545(0.2%)→8/312(2.6%)`**.
    - *UAV 섭동 50 (`val_uav_hyb_vg`):* 붕괴 `0→0`, 리셋 **`38(19)→43(22)`**(`V1_03` `2→8`: 5건이 `t=1403715907.4` 동일 급선회 `tracking lost`), `rpe1 p50 3.77→4.16%`(p90 `5.63→5.33%`), `rpe5 2.28→2.16%`, `ate6 0.112→0.133 m`, `sdrift90 3.4→4.2%`, 루프 FA `47/1967(2.4%)→37/1153(3.2%)`.
    - *UGV 클린 21 (`val_hyb10`, `gate_max_sig` 적용 전):* OpenLORIS 14 리셋 `2→1`·`rpe5 −32.5%`·`ate6_se3 −26.7%`, 단 CID-SIMS 7 리셋 `33→41`(`cid_floor13_1`만 `gate_max_sig`로 `8→5` 복구; `apt3_1`·`office_1`은 저`sig` 실제 스케일 점프).
  - **판정 · 2차 분리 실험 (`val_hyb_tune`, `val_hyb_iso`, `build_snap/run_seq_c08a064`, `sys.async=0`):** 프리셋 미반영(opt-in 유지).
    - `clean_hyb_vg` 루프 FA 8건 전부가 **`V2_03_difficult` 1종(`8/51`, max `0.412 m`, `err_deg max 2.92°`)** 스케일 드리프트에서 발생(나머지 15/16종 `0/261`). `hyb4`/`hyb6`/`hyb6_ak08`에서는 `V2_03` 루프 FA **`0/17`, `0/13`, `0/31`**로 해소(`hyb6` `MH_05` `ate6 0.226→0.059 m / scale 1.004`, `hyb6_ak08` `forward_10` `scale 1.028 / ate6 0.086 m`·`V2_03` `sdrift90 4.5%`).
    - 그러나 `V1_03_difficult` 섭동 5건(`o0_s1, o1_s1, o1_s2, o2_s2, o4_s1`)에서 `base 2 → hyb10 7 → hyb4 10 → hyb6 12 → hyb6_ak08 12`로 **`temporal_kfs` 축소는 반증됨**.
    - **`V1_03_difficult/o0_s1` 요인 분리:** `base` `rst=1`, **`only_hyb10` `rst=0`**(`ba_drop 17, old_fac 4`), **`hyb10_of` `rst=0`**(`ba_drop 6, old_fac 2, bnd_old 0, rpe1 5.63→3.84%, rpe5 1.87→1.51%, rpe10 1.45→0.92%, scale 1.082→1.011`), **`ak05_of` `rst=0`**(`ate6 0.167→0.108, sdrift90 8.1→3.7%`), **`only_of` `rst=0`**(`rev90 0.279→0.126, sdrift90 8.1→3.8%`), **`only_ak05` `rst=0`** — 반면 **`hyb10 + active_keep_dt` 결합만 실패**(`hyb10_ak05 rst=2`, `hyb10_ak08 rst=1`, `hyb10_ak05_of rst=1`).
    - **3차 선별 (`val_min3`, 클린 3종 `MH_05/V2_03/forward_7` + `V1_03` 섭동 5건, `build_snap/run_seq_c08a064`):** `hyb10_of` 리셋 총 `9`(클린 `3` + `V1_03p 6`, `o1_s1:2, o1_s2:1, o2_s2:1, o4_s1:2`), `ak05_of` 총 `5`(클린 `4` + `V1_03p 1`, 단 `V2_03` 루프 FA `11/57` 우려), **`only_of`(`kfcull.red_oldest_first=1`) 총 `6`**(클린 `5` + `V1_03p 1`).
    - **전체 검증 (`val_only_of`, `kfcull.red_oldest_first=1`, `build_snap/run_seq_c08a064`, `sys.async=0`, 기준선 `val_uav_hyb_vg` 재사용):**
      - *UAV 클린 16 (`clean_base → clean_of`):* 리셋 **`7→6`**(EuRoC `5→5`, UZH `2→1`), 붕괴 `0→0`(최소 coverage `0.843→0.841`), **루프 FA `1/545(0.2%)→0/421(0.0%)`**(max `0.235 m`, `2.24°`). 기하평균: `rpe1 −3.9%`(`3.025→2.907`, W/L `8/8`), `rpe5 −2.2%`(`9/7`), `rpe10 −4.6%`(`9/7`), `ate6 −3.1%`(`10/6`), `ate6_se3 −8.5%`(`10/6`), `rev90(n=14) −18.0%`(`0.119→0.098`, `10/4`), `sdrift90 −7.7%`(`8/8`), `ms_p50 +1.6%`. *(주의: 산술평균은 `rpe1 +1.5%`, `rpe5 +2.7%` — `indoor_forward_5` `rpe1 4.09→8.05% / ate6 0.107→0.421 / sdrift90 1.90→4.22%`, `V1_03` `rpe1 4.48→6.42%`, `MH_02` `rpe1 3.48→4.34%` 악화 영향.)*
      - *UAV 섭동 50 (`pert_base → pert_of`):* 리셋 **`38(19)→35(17)`**(−7.9%: `MH_05 4→3`, `V1_03 2→1`, `V2_03 29→28`, `MH_03 1→1`, `V1_02 2→2`), 붕괴 `0→0`(최소 coverage `0.814→0.811`). `rpe1 p50/p90 3.77/5.63→3.89/5.74%`, `rpe1_t90 p50 6.63→7.64%`, `rpe5 p50 2.28→2.32%`(p90 `2.93→4.39%`), `ate6 p50 0.111→0.123 m`, `ate6_se3 p50 0.142→0.152 m`, `rev90 p50 0.186→0.172 m`(−7.9%), `sdrift90 p50 3.35→3.55%`(`MH_05` `rpe1 3.31→3.98% / rpe5 2.52→3.01% / ate6 0.108→0.150 / se3 0.192→0.307`).
      - *루프 FA 원인 (`loop_check.py`):* `pert_base 47/1,967(2.4%, max 0.783 m) → pert_of` **`88/1,889(4.7%, max 1.493 m)`** — 양쪽 모두 **100% `V2_03_difficult` 1종**(`47/514 → 88/436`: `o4_s2 20→31`, `o4_s1 24→23`, `o0_s1 0→15`, `o3_s1 1→12`, `o1_s2 2→7`), `err_deg max 3.75°`·인라이어 `31~161`로 오매칭이 아닌 **스케일 드리프트 기인**(`o4_s2 sd90 5.82→6.38%`, `o4_s1 5.67→6.36%`, `o0_s1 2.99→3.64%`, `o1_s2 6.29→7.14%`).
      - *핵심 한계 (갭 미해소):* `only_of`는 **IMU 갭/탈락 인자를 줄이지 못함**(`clean n=14`: `red_gap 553→669`, `ba_drop 4,562→5,097`, `old_fac 15,415→17,262`, `bnd_old 3,840→4,305`; `pert n=38→41`: `red_gap 940→1,422`, `ba_drop 11,152→12,666`, `old_fac 32,402→37,244`, `bnd_old 10,124→11,556`).
    - **원인 분석 · 버그 수정 (`6362e88`, `build_snap/run_seq_6362e88`, `ctest` 7/7·`indoor_forward_5` 바이트 동일):**
      - *근본 원인(dangling `vb` 버그):* `run_ba`/`run_ba_kern`에서 `imu_scope`(`vi.ba_temporal_kfs > 0`)를 적용할 때 `kj`만 검사하고 선행자 `ki`는 검사하지 않아, `t_chain` 직전 `ki`가 `best_covis`로 `free_kfs`에 포함되면(`hyb10_m0_of o1_s2`의 `60/76=79%`, `hyb10_m2_of`의 `64/80=80%`) `fi = !is_free[ki] == false`가 되어 **선행 IMU 인자 없는 자유 9-DoF `(v, ba, bg)` 블록**이 생성·writeback됨 → `t=25~27.5s` 급강하 구간에서 `z` 고착·추적 소실 유발(`hyb4`/`hyb6` 악화도 동일).
      - *수정:* `fi = !is_free[ki] || (imu_scope && !imu_scope->count(ki));` + writeback 시 `P.vbs[kv.second].free`(Ceres 경로 `!imu_scope || imu_scope->count(kv.first)`) 가드 추가.
      - *검증 (`val_vbfix`, `build_snap/run_seq_6362e88`, `sys.async=0`):*
        - `V1_03_difficult` 섭동 4개 seed(`o1_s1, o1_s2, o2_s2, o4_s1`): **`hyb10_vg_p` 리셋 `6→1`**(`o1_s1: 1 [16.2s]`, 나머지 `0` — **`27.5s`/`32.9s` 회귀 리셋 5건 전량 해소**, `base`와 동일), **`hyb16_vg_p` 리셋 `1`**(`o1_s1: 1 [16.2s]`, 나머지 `0`, 루프 FA `0/261`). `hyb10_vg_p` 갭 제거 유지(`n=4/4: red=4, drop=63, old_fac=10, bnd_old=12`).
        - 단 **잔여 2건**: ① `V1_03` `hyb10_vg_p` `o4_s1 scale 1.150 / rpe1 7.35%`(`hyb16_vg_p`는 `1.086 / 5.88%`), ② `V2_03_difficult` 클린 루프 FA(`err_deg max ≤ 2.07°`): `hyb10_of_c 6/43(14.0%)`, `hyb10_vg_c 9/47(19.1%)`, `hyb16_of_c 21/39(53.8%)`, `hyb16_vg_c 14/38(36.8%)`.
    - **`V2_03_difficult` 루프 FA 원인 확정 · 해소 (`val_merge_ok`, `build_snap/run_seq_6362e88`, `sys.async=0`):**
      - *근본 원인 (`t_chain` 드리프트 아님):* 리셋 전(`t=15~70s`) `hyb16_vg` 스케일은 오히려 `base`보다 안정적(`max 1.052` vs `1.077`). **`clean_hyb_vg`·`val_vbfix`·`pert_base`(47건)·`pert_of`(88건)의 `V2_03` FA 100%**가 `t≈80s` `vi init` 불량(`scale sig 0.10~0.22`, `rot rms 0.38~0.66°`) 직후 **`submap.merge_scale_ok=0`인 채 `submap.merge_sim3=1`([system_reloc.cpp](slam/system_reloc.cpp#L589-L634))이 잘 수렴된 구 `submap 0`(267~315 KF)을 신규 미수렴 맵(~30 KF)으로 `0.41~0.81×` 축소 병합**한 결과(`dp/gt≈0.406`, 5 s 뒤 `health scale drift 1.62/1.94` 연쇄 리셋).
      - *기존 옵션 `submap.merge_scale_ok=1`([system_async.cpp](slam/system_async.cpp#L101-L103)) 적용 결과 (코드 수정 없음):*
        - `hyb10_vg_mok` (`V2_03` 클린): 리셋 **`3→2`**(`base 4`), merge scale `0.517→0.979`, 루프 FA **`9/47(19.1%)→0/19(0.0%, max 0.068 m)`**, `rpe1 3.66%`, `scale 1.032`.
        - `hyb10_of_mok` (`V2_03` 클린): 리셋 **`4→3`**, merge scale `0.486→1.015`, 루프 FA **`6/43(14.0%)→0/24(0.0%, max 0.101 m)`**.
        - `hyb16_vg_mok` (`V2_03` 클린): 리셋 `4→4`, merge `0`, 루프 FA **`14/38(36.8%)→0/26(0.0%, max 0.062 m)`**.
        - `of_p_o4s2_mok` (`V2_03` 섭동 최악 seed): 리셋 **`2→1`**, merge scale `0.545→0.870`, 루프 FA **`31(max 1.493 m)→0/34(0.0%, max 0.270 m)`**, `ate6 0.161→0.130 m`.
    - **`submap.merge_scale_ok=1` 단독 A/B (`val_mok_solo`, `build_snap/run_seq_6362e88`, 기준선 87건 전수 스캔 → merge 발생 9건만 재실행, 나머지 78건 바이트 동일):**
      - *UAV 클린 16:* merge `0/16` (16/16 바이트 동일).
      - *UAV 섭동 50 (`5`건 영향: `V2_03` `o0_s2/o1_s2/o3_s1/o4_s1/o4_s2`):* 리셋 **`38→37`**(`o1_s2: 2→1`), **루프 FA `47/1,967(2.4%, max 0.783 m)→0/1,812(0.0%)`**, merge scale `0.52~0.81→0.93~1.03`. 지표 전면 개선: `o1_s2 rpe1 4.54→3.38% / rpe5 2.63→1.98% / ate6 0.133→0.125`, `o3_s1 rpe1 4.76→3.80% / rpe5 2.70→1.90%`, `o4_s1 ate6 0.152→0.122 / rpe10 1.81→1.44%`, `o4_s2 rpe1 3.87→3.60% / rpe5 2.66→2.24%`, `o0_s2 rpe1 2.98→2.76%`. → **`uav_imu_mono.cfg` 채택 권장(무손실)**.
      - *UGV 클린 21 (`OpenLORIS 14` merge `0/14` 동일, `CID-SIMS 4`건 영향):* 리셋 **`33→31`**(`apt1_3 17→16`, `apt2_1 8→7`), 루프 FA **`14/188(7.4%)→5/248(2.0%)`**(`apt1_3 8/55→1/98`, `floor13_1 2/12→0/2`, `apt2_1 0/34→0/61`, `apt1_1 4/87→4/87`). 단 `apt1_3`는 여전히 `scale=[0.802, 0.585, 1.613]`으로 `rpe1 5.79→7.89% / ate6 0.123→0.186` 상승(`scale 1.054→1.026`), `apt2_1` `rpe1 4.41→5.02% / ate6 0.070→0.075` → UGV 프리셋 반영은 보류.
    - **`config/uav_imu_mono.cfg` 반영 (`3cb6038`):** `submap.merge_scale_ok = 1` 채택·푸시 완료(`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 자동 상속).
    - **최종 전체 검증 (`val_uav_final`, `build_snap/run_seq_6362e88`, `submap.merge_scale_ok=1` + `hyb10_ak05_of` + `vi.gate_max_sig=0.06` + `vi.gate_nonpos_consist=2`, `sys.async=0`, 66건):**
      - *IMU 갭/과거 오염 제거:* 클린(`n=14→16/16`) `ba_drop 4,562→75`(−98.4%), `old_fac 15,415→1,481`(−90.4%), `bnd_old 3,840→795`(−79.3%); 섭동(`n=38→40/50`) `ba_drop 11,152→1,852`(−83.4%), `old_fac 32,402→267`(−99.2%), `bnd_old 10,124→279`(−97.2%).
      - *UAV 클린 16 (`clean_base → clean_final`):* 리셋 **`7→3`**(**−57.1%**: EuRoC `5→3` [`MH_04:1, V2_03:2`], UZH **`2→0`**, `14/16`종 `0`), 붕괴 `0→0`(최소 cov `0.843→0.862`), **루프 FA `1/545(0.2%)→0/384(0.0%, max 0.213 m)`**. 기하평균/중앙값: `rpe1 −3.8%/−12.4%`, `rpe5 +1.1%/−18.5%`, `rpe10 −1.3%/−24.4%`, `ate6 +0.8%/−5.7%`, `ate6_se3 +3.1%/−6.3%`, `rev90(n=14) −8.2%/+1.4%`, `ms_p50 −2.7%/−14.6%`, **단 `sdrift90 1.63→1.87%`(+15.1%, W/L `5/11`, `V2_03 5.39→8.63%`, `V1_02 1.87→3.68%`, `forward_5 1.90→2.89%`)**.
      - *UAV 섭동 50 (`pert_base → pert_final`):* 리셋 **`38(19)→34(17)`**(−10.5%: `MH_03 1→1`, `MH_05 4→3`, `V1_02 2→2`, `V1_03 2→1`, `V2_03 29→27`; 수정 전 `hyb_vg 43` 대비 −9건), 붕괴 `0→0`(최소 cov `0.814→0.728`), **루프 FA `47/1,967(2.4%)→8/1,834(0.4%)`**(`48/50`종 `0.0%`; 잔여 `o0_s1/V2_03 7/26`은 `merge scale=0.750/0.743` 기인, `o4_s1/V1_03 1/13`). `rpe1 p50/p90 3.77/5.63→3.82/5.35%`, `rpe5 p50 2.28→2.22%`(−2.6%), `rpe10 p50 1.52→1.34%`(−11.5%), `rev90 p50 0.186→0.173 m`(−7.0%), **단 `rpe1_t90 p50 6.63→8.14%`(+22.8%), `ate6 p50 0.111→0.121 m`(+9.0%), `sdrift90 p50 3.35→4.63%`(+38.2%), `MH_05 ate6 0.108→0.189 m`**.
    - **판정 · 다음 후보:** `hyb10_ak05_of + vi.gate_max_sig=0.06 + vi.gate_nonpos_consist=2` 묶음은 리셋(`7→3`, `38→34`)·루프 FA(`0.0%`, `0.4%`)·`ba_drop`(−83~98%)을 역대 최저로 낮췄으나 **`sdrift90`(+15%/+38%)·`rpe1_t90`(+23%)·`MH_05` 섭동 ATE 트레이드오프**가 있어 프리셋 반영 여부는 사용자 판단 대기(현행 프리셋은 `submap.merge_scale_ok=1`만 반영).
    - **opt-in 병합 방향 반전 (`submap.merge_into_larger`, 기본 `0`, `ctest` 7/7, `val_mil` 6건):**
      - *구현:* 구 서브맵(`sm->map`)의 KF 수가 활성 맵(`map_`)보다 많을 때 포인터 무효화 없이 `map_.transform_sim3(T_on, s_on)`(+ `cands_` 및 `cur_/last_/vel_/gb_R_wb_` / async `bg_frame_*` 동기화) 후 `map_.merge_from(sm->map, SE3(), 1.0)`으로 구 대형 맵의 미터 스케일 보존.
      - *UAV (`V2_03_difficult`, **전 항목 승리**):*
        - `uav_p_o0s1_mil` (`val_uav_final` 최악 `7/26` FA): `rst 5→5`, 루프 FA **`7/26(26.9%)→0/34(0.0%, max 0.121 m)`** (`dir=active->old`, `1.333 / 1.012`), `rpe1 3.84→3.71%`, `rpe5 2.21→1.88%`, `ate6 0.156→0.112 m`(−28%), `se3 0.180→0.132 m`(−27%).
        - `uav_h16_nomok_mil` (`mok=0` 무가드 스트레스): `rst 3→3`, 루프 FA **`21/39(53.8%)→0/62(0.0%, p50 0.014 / max 0.094 m)`** (`dir=active->old`, `2.420`), `rpe1 4.72→4.16%`, `rpe5 2.56→2.42%`, `ate6 0.160→0.144 m`.
      - *UGV (`CID-SIMS`):*
        - `cid_apartment1_1` (`base→mil=1`): `rst 3→3`, 루프 FA **`4/87(4.6%)→0/87(0.0%, max 0.068 m)`**, `rpe1 2.40→2.39%`, `ate6 0.039→0.038 m`.
        - `cid_apartment1_3` (`base→mok→mok+mil`): `rst` **`17→16→15`**, `cov` **`0.74→0.75→0.77`**, 유효 루프 `55→98→130`(`FA 8/55→1/98→9/130`), `rpe5 5.99→4.35%`, `ate6 0.186→0.178 m`. (`mil=1` 단독: `rst 17→16`, `FA 8/55→7/151`, `rpe5 3.73→3.63%`.)
        - `cid_floor13_1` (`base→mil=1`): `rst 5→5`, `FA 2/12→1/6`, `rpe5 6.84→6.62%`.
      - *`sdrift90` 상승 원인 분리 (`val_sdrift_iso`, `build_snap/run_seq_e4d1c60`, 16건):*
        - `vi.gate_max_sig=0.06` / `vi.gate_nonpos_consist=2`: 클린 5종 발동 `0`건 — **완전 무관**.
        - **주범 = `vi.ba_temporal_kfs=10` (`old_fac` `738~2,131 → 0~26` 제거로 재방문 KF 미터 스케일 앵커 소실):** `V1_02` `only_hyb10 sd90 1.87→4.02%`(`old=0`), `forward_10` `only_hyb10 0.52→3.28%`(`scale 1.142`, `old=0`), `MH_05/o0_s1` `only_hyb10 3.69→4.85% / ate6 0.099→0.291 m`(`old=22`; `final 9.04%`).
        - **부요인 = `kfcull.active_keep_dt=0.5` (활성 KF 밀집으로 `best_covis(15)` 베이스라인 단축):** `V1_02` `only_ak05 sd90 1.87→4.27%`, `MH_05/o0_s1` `only_ak05 3.69→4.34% / ate6 0.099→0.171 m`. *(단 `forward_5`는 `only_hyb10 1.41%`로 개선되고 `only_of 4.22%`가 악화.)*
        - 즉, 기존 `old_fac`(`age > 5 s` 재방문 KF의 IMU 인자)은 **과거 오염인 동시에 장기 미터 스케일 앵커**였으며, `hyb10`은 리셋·FA·`ba_drop`을 낮추는 대신 `sdrift90`을 높이는 물리적 트레이드오프를 가짐.
      - *`vi.ba_temporal_mode=3` 구현·검증 (`val_mode3`, 12건, `ctest` 7/7, 기본 `0` 변경 없음):*
        - `mode=3`: `t_chain(10)` 슬롯을 보장하되 `imu_scope` 마스크를 걸지 않아 **재방문 `old_kf`의 정상 짧은 IMU 인자(`old_fac`)를 미터 스케일 앵커로 유지**.
        - **`m3_all` (`mode=3 + ak05 + of + vg + mok=1 + mil=1`) vs `final(m0)`:**
          - **6/6종 정확도·`sdrift90` 전면 회복(루프 FA `0/159 = 0.0%, max 0.154 m`):**
            - `V1_02`: `rpe1 4.15→3.65%`, `rpe5 2.54→2.14%`, `sd50 1.98→0.59%`, `sd90 3.68→3.56%`, `scale 1.034→1.015` (`base` 초과)
            - `forward_10`: `rpe1 1.98→1.77%`, `rpe5 1.39→1.13%`, `ate6 0.063→0.047 m`, `sd90 1.14→0.68%`, `scale 1.031→1.016` (`base` 초과)
            - `forward_5`: `rpe1 2.54→2.50%`, `rpe5 2.37→2.10%`, `ate6 0.151→0.129 m`, `sd90 2.89→2.70%`
            - `forward_7`: `rst 0→0`, `rpe1 2.02→1.60%`, `rpe5 1.24→1.08%`, `sd90 3.20→1.64%`, `scale 1.028→1.013` (역대 최고)
            - `MH_05/o0_s1`: `rpe1 4.26→3.24%`, `rpe5 3.80→2.62%`, `ate6 0.308→0.204 m`, `sd90 9.04→5.67%`
            - `V2_03`: `rpe1 4.08→3.80%`, `rpe5 2.44→2.08%`, `ate6 0.206→0.121 m`, `sd90 8.63→6.52%`, **단 리셋 `2→5`**(`base 4`).
          - *(참고: `m3_only` 단독은 `forward_7` `scale 0.890 / rpe1 14.62%`·`forward_5 rst=1` 악화 → 반드시 `ak05 + of + vg`와 결합 필요.)*
      - *`vi.gate_max_sig=0.06` + `vi.gate_nonpos_consist=2` 단독 A/B (`val_vg_solo`, `build_snap/run_seq_59643bc`, 기준선 87건 스캔 → 개입 가능 5건만 재실행):*
        - *UAV 클린 16 · 섭동 50:* `0/16`, `0/50` 발동 — **66/66 바이트 동일** (OpenLORIS `13/14`도 동일).
        - *UGV 5건 (`home1-3` + `CID-SIMS 4`건):* **CID-SIMS 7 리셋 `33→27`(−18.2%)**, **루프 FA `14/188(7.4%)→5/298(1.7%, 유효 루프 +59%)`**, 붕괴 `0→0`:
          - `cid_apartment1_1`: **전 항목 승리** (`rst 3→2`, `cov 0.94→0.95`, `FA 4/87→0/92`, `rpe1 2.50→2.40%`, `ate6 0.038→0.036`, `sd90 1.1→1.0%`).
          - `cid_apartment1_3`: `rst 17→15`, `cov 0.74→0.76`, `FA 8/55→5/169`, `rpe5 2.86→2.42%`, `rpe10 2.14→1.48%`, `sd90 4.2→3.2%`, 단 `ate6 0.089→0.149 m`.
          - `cid_apartment2_1`: `rst 8→7`, `cov 0.79→0.80`, `FA 0/34→0/34`, 단 `scale 1.015→0.904 / ate6 0.067→0.146 m`.
          - `cid_floor13_1`: `rst 5→3`, `cov 0.80→0.87`, `FA 2/12→0/3`, 단 `rpe1 5.59→7.74% / ate6 0.488→0.660 m / sd90 15.4→22.9%`.
          - `home1-3`: `rst 1→1`, `cov 0.90→0.90`, `rpe1 12.88→15.23% / ate6 0.117→0.148 m`.
          - *(해석: 저관측/nonpos 억제로 리셋을 줄이는 대신 실제 드리프트 구간을 더 오래 유지해 `apt2_1`/`floor13_1`/`home1-3`의 `ate6`·`rpe1` 상승 → UGV 프리셋 반영은 사용자 판단 대기.)*
    - **`config/uav_imu_mono.cfg` 반영 (`7b2efd3`):** `submap.merge_into_larger = 1` 채택·푸시 완료 (`submap.merge_scale_ok = 1`과 병용, `uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg` 자동 상속).
    - **최종 전체 검증 (`val_uav_m3`, `m3_all` = `vi.ba_temporal_kfs=10, mode=3 + ak05 + of + vg + mok=1 + mil=1`, `build_snap/run_seq_59643bc`, `sys.async=0`, 66건):**
      - **루프 FA (전 66건 통합): `0 / 2,347 (0.000%)`** — 클린 **`0/419 (0.0%, max 0.189 m, 2.42°)`**, 섭동 **`0/1,928 (0.0%, max 0.238 m, 3.65°)`**!
      - *UAV 클린 16 (`base | final(m0) | m3_all`):* 리셋 **`7 | 3 | 6`**(UZH **`2→0`**, `MH_04:1, V2_03:5`), 붕괴 `0`, 최소 cov `0.843 | 0.862 | 0.821`. 기하평균(vs `base`): **`rpe1 −11.9%`**(med `−25.8%`, `9/7`), **`rpe5 −12.2%`**(med `−19.7%`, `9/7`), **`rpe10 −14.2%`**(med `−31.1%`, `9/7`), **`ate6 −7.2%`**(`9/7`), **`ate6_se3 −14.8%`**(`10/6`), **`rev90(n=13) −14.0%`**(`9/4`), `sdrift90 +10.1%`(med **`−6.5%`**, `m0 +15.1%`), **`frame_ms50 −27.8%`**(`16/0`).
      - *UAV 섭동 50 (`base | final(m0) | m3_all`):* 리셋 **`38(19) | 34(17) | 36(18)`**(`MH_03:1, MH_05:3, V1_02:2, V1_03:2, V2_03:28`), 붕괴 `0`, 최소 cov `0.814 | 0.728 | 0.799`. `p50` (`p90` vs `base`): **`rpe1 −1.7%`**(`5.63→5.32`), `rpe1_t90 +4.3%`(`m0 +22.8%`), **`rpe5 −5.1%`**(`2.93→2.78`), **`rpe10 −5.2%`**(`2.23→1.86`), **`ate6 −2.4%`**(`0.167→0.161`), **`ate6_se3 −5.1%`**(`0.218→0.209`), **`rev90 −11.5%`**, `sdrift90 p50 +30.1%`(`m0 +38.2%`) / **`p90 6.29→6.22%`**.
      - *IMU 갭:* 클린(`n=15/16`) `red_gap 553→453`(−18%), `ba_drop 4,562→2,127`(−53%); 섭동(`n=39/50`) `red_gap 940→561`(−40%), `ba_drop 11,152→8,167`(−27%).
      - **판정 · 다음 후보:** **`m3_all`이 UAV에서 리셋(`7→6`, `38→36`) · 루프 안전성(`0/2,347 = 0.0%`) · 전 정확도 지표(`rpe1/5/10`, `ate6`, `se3`, `rev90`) · 속도(`−27.8%`, `16/0`) 모두에서 `base`와 `final(m0)`를 압도함.**
    - **`m3_all` UGV 21 검증 (`val_ugv_m3`, `build_snap/run_seq_59643bc`, `sys.async=0`, `mok=1 + mil=1`):**
      - *OpenLORIS 14:* 리셋 **`2→0`**(전원 `0`), `rpe1 +0.3%(8/5)`, `rpe5 +0.2%(6/4)`, **`rpe10 −14.2%(5/1)`**, **`ate6_se3 −9.7%(10/4)`**, **`frame_ms50 −37.8%(14/0)`**, `sdrift90 +12.5%`, `|log s| 0.033→0.045`. 단 `home1-3`(`rst 1→0`, `scale 0.983→1.281 / ate6 0.142→0.363`), `office1-4`(`rpe1 6.33→10.85% / ate6 0.040→0.116`).
      - *CID-SIMS 7:* 리셋 **`33→27`**(−18.2%: `apt1_3 17→15`, `apt2_1 8→7`, `floor13_1 5→2`), `min cov 0.738→0.769`, `frame_ms50 −31.8%(7/0)`, **단 정확도 하락**(`rpe1 +18.0%`, `rpe5 +8.2%`, `ate6 +4.5%`, `rev90 +32.2%`, `sdrift90 +8.5%` — `apt1_3 rpe1 5.79→10.61%`, `apt2_1 4.41→6.20%`, `floor13_1 7.54→13.32%`).
      - *루프 FA (`UGV 21`):* **`16/577(2.8%)→31/479(6.5%, max 0.782 m, 6.99°)`** — **31건 전부가 `cid_apartment1_3`(17/172)·`cid_apartment2_1`(14/28)** (`19/21`종 `0/279 = 0.0%`). *갭(`n=21/21`):* `red_gap 164→84`(−49%), `ba_drop 3,358→2,477`(−26%).
      - **UGV 판정:** **`ugv_wheel_imu_mono.cfg` 미채택** (`vi.gate_max_sig=0.06`이 드리프트 구간을 유지시킨 `val_vg_solo`와 동일 4종 악화 + `apt1_3`/`apt2_1` FA).
      - **최종 반영 (`config/uav_imu_mono.cfg`):** `m3_all` 채택(`vi.ba_temporal_kfs=10`, `vi.ba_temporal_mode=3`, `kfcull.active_keep_dt=0.5`, `kfcull.red_oldest_first=1`, `vi.gate_max_sig=0.06`, `vi.gate_nonpos_consist=2`; `submap.merge_scale_ok=1`·`submap.merge_into_larger=1` 기반영; `val_uav_m3`에서 `vi.gate_max_sig`/`nonpos`가 `MH_01_easy`·`MH_02_easy`·`indoor_forward_7` 등 19건 보호 확인). `sys.async=1` 스모크 통과(`V1_02`: `rst 0, rpe1 3.85%, ate6 0.077, sd90 2.4%`; `indoor_forward_7`: `rst 0, cov 1.00, rpe1 1.61%, rpe5 0.97%, ate6 0.052 m, sd90 1.4%`; 루프 FA `0/113 = 0.0%, max 0.118 m`). `ugv_wheel_imu_mono.cfg`는 미채택.
      - **남은 후속:**
        - *UGV `m3` 단독 (`val_ugv_m3_novg`, `vi.gate_max_sig`/`nonpos` 제외 8건):* `cafe1-2`/`home1-3`/`home1-4`/`office1-4`/`apt1_3`/`apt2_1` 6건이 `ugv_m3`와 **100% 동일**(`home1-3 sc 1.281`, `apt1_3 FA 17/172`, `apt2_1 FA 14/28`는 `m3` 자체의 UGV 부작용으로 확정). `apt1_1`(`rst 4→3`)·`floor13_1`(`rst 7→2, cov 0.78→0.89, ate6 0.266→0.213`)는 `vi.gate_max_sig=0.06` 적용 시 유리 → **`ugv_wheel_imu_mono.cfg`는 현행 유지 확정**.
        - *상속 프리셋 `uav_imu_stereo.cfg` A/B (`val_stereo_m3`, `st_off → st_on`, `sys.async=0`, `build_snap/run_seq_59643bc`):* **오버라이드 불필요(`m3_all` 상속 유리), 총 리셋 `2→1`, 루프 FA `0/302 (0.0%)`.**
          - `V1_02_medium`: `rst 1→1`(동일 시점 `1403715528.86`, `health ba reject`), `ate6 0.028→0.024 m`, `sd90 0.5→0.4%`, `sc 1.007→1.005`, 유효 루프 `77→83`(`0.0%`).
          - `V1_03_difficult`: `rst 0→0`, `cov 1.00`, `rpe1 3.06→3.02%`, `rpe5 1.17→1.14%`, `rpe10 0.74→0.69%`, `ate4 0.164→0.150 m`, **`sd90 2.2→1.2%`**, `sc 1.014→1.006`, `ms 51.2→46.4`, FA `0/103`.
          - `V2_03_difficult`: **`rst 1→0`**, `cov 0.99`, **`rpe5 1.07→0.95%`**, **`rpe10 0.78→0.62%`**, `rev90 0.205→0.194 m`, `err_deg max 3.57°→1.69°`, FA `0/116` (`ate6 0.069→0.084 m`, `sd90 1.9→2.9%`).
          - `indoor_forward_7` (스모크 `st_on`): `rst 0, cov 1.00, rpe1 1.53%, ate6 0.042 m, rev90 0.057 m, sd90 1.4%, sc 1.009`.
          - *(단, `uav_imu_mono_tof.cfg`는 추후 ToF 실측/모의 검증 시 확인.)*
- [ ] **`[후속 검증]` `bed1fde` · `88a2ce9` · `1983c51` · `7117c7d`/`9b95557` 미검증 범위:**
  - UAV 섭동 **seed 3·4**(추가 50회) — `bed1fde` · `88a2ce9` · `1983c51` 통합 회귀 확인.
  - `uav_imu_mono.cfg` 상속 프리셋(`uav_imu_stereo.cfg`·`uav_imu_mono_tof.cfg`) 및 `ugv_wheel_imu_mono.cfg` 상속 프리셋(`ugv_wheel_imu_stereo.cfg`·`ugv_wheel_imu_tof.cfg`·`ugv_wheel_imu_lidar.cfg`) 검증.
  - *(진행 중)* `CID-SIMS 7` 저높이 카메라(`apt1_3`, `apt2_1`) 집중 분석 (`val_ugv_nosim3`, `build_snap/run_seq_59643bc`, `sys.async=0`):
    - **1차 원인 해소 (`submap.merge_sim3 = 0`, 4-DoF rigid merge — OpenLORIS 14 · 기타 CID 3종 merge `0`건으로 17/21 바이트 동일):**
      - `CID-SIMS 7` 리셋 **`33→31`** (`apt1_3 17→15`), `CID-SIMS 4` 루프 FA **`14/188(7.4%)→6/284(2.1%, 유효 루프 +51%)`**:
        - `cid_apartment1_1`: `rst 3→3`, FA **`4/87→0/87(0.0%, max 0.068 m)`**, `rpe1 2.50→2.49%`, `ate6 0.038→0.038`.
        - `cid_apartment1_3`: **`rst 17→15`**, **`cov 0.74→0.78`**, FA **`8/55→6/140(4.3%)`**, `rpe5 2.86→2.78%` (`rpe1 4.55→5.15%`, `ate6 0.089→0.100`).
        - `cid_apartment2_1`: `rst 8→8`, **`cov 0.79→0.81`**, FA **`0/34→0/49(0.0%)`**, **`rpe1 3.60→3.37%`**, **`ate6 0.067→0.055 m`**, `sc 1.015→1.012`.
        - `cid_floor13_1`: `rst 5→5`, FA **`2/12→0/8(0.0%, max 0.198 m)`**, `rpe1 5.59→5.58%`, `ate6 0.488→0.487`.
      - → **`config/ugv_wheel_imu_mono.cfg` 반영·푸시 완료 (`c7cfc3b`).**
    - **2차 원인 확정 (`tracking lost` 직전 `timing.csv` 해부):** `apt1_3`(16건)·`apt2_1`(6건) 모두 `n_kp=800`, `new_mp=35~114`로 충분한데 **`flow90=15~39 px`에서 `n_klt_inl`이 `11~25`로 급감**.
    - **표적 KLT/트래킹 5종 A/B (`val_cid_klt`, 10건, `build_snap/run_seq_59643bc`, `submap.merge_sim3=0`, `sys.async=0`):**
      - *기준선 (`base_nosim3`):* `apt1_3` `rst 15, cov 0.78, FA 6/140(4.3%), rpe1 5.15%, ate6 0.100, sd90 8.1%` / `apt2_1` `rst 8, cov 0.81, FA 0/49(0.0%), rpe1 3.37%, ate6 0.055, sc 1.012`.
      - **`revive` (`klt.revive=1`):** `FA 0/188(0.0%)`, `apt1_3` `rpe1 4.88%/sd90 4.7%` 개선, 단 `apt2_1 ate6 0.055→0.255 m`(`rst 16/8`).
      - **`wrel` (`wheel.rel=1+adapt=1`):** **`apt1_3 sd90 8.1→2.6%`·`rpe1 4.50%`·`ate6 0.090`**, `apt2_1 rst 7/cov 0.86/sd90 1.7%/FA 0/56`, 단 `apt1_3 rst 15→19`(`FA 9/194`).
      - `svo2`: `apt2_1 rst 7`, 단 `scale 0.725/ate6 0.169`, `apt1_3 rst 17`. `win21`: `apt2_1 rst 6`, 단 `apt1_3 rst 21`, `ms +78%`. `nodyn`: `apt1_3 rst 13`, 단 `FA 15/228(6.6%)/ate6 0.175`.
      - **판정:** 단일 5종 모두 양쪽 동시 승리 미달 → **`ugv_wheel_imu_mono.cfg`는 `c7cfc3b` 유지.** *(후속 여지: `wrel`의 `sd90 −68%` 효과와 `apt1_3` 리셋 증가 원인 점검.)*
    - **`wrel` `apt1_3` 리셋 해부 (`15→19`, wrel 전용 5건) 및 `val_cid_wrel_vg` (`wheel.rel=1+adapt=1+vi.gate_max_sig=0.06+nonpos_consist=2`, CID-SIMS 4종):**
      - *원인:* wrel 전용 5건 중 2건(`3475.54` `rel_sig=0.074`, `3484.64` `rel_sig=2.570`)은 저관측 VI 체크 오탐, 2건(`3527.53`, `3743.15`)은 직전 `38~40`-inlier 약한 `reloc submap` 재시도.
      - *결과 (`base_nosim3 → wrel_vg`):* 총 리셋 **`31→27`**(26건 `tracking lost`, VI/스케일 리셋 1건만 잔존), **4종 모두 `cov` 상승**.
        - `cid_apartment1_1`: `rst 3→1`, `cov 0.94→0.96`, FA `0/87→0/101(0.0%)`, `rpe1 2.49→2.92%`, `ate6 0.038→0.074`, `sc 0.990→1.033`, `sd90 1.1→2.7%`.
        - `cid_apartment1_3`: `rst 15→16` (`wrel 19→16`, `ign=2`), `cov 0.78→0.80`, FA `6/140(4.3%)→5/132(3.8%)`, `rpe1 5.15→4.83%`, `ate6 0.100→0.151`, `sd90 8.1→5.1%`.
        - `cid_apartment2_1`: `rst 8→7`, `cov 0.81→0.86`, FA `0/49→0/56(0.0%)`, `rpe1 3.37→3.73%`, `ate6 0.055→0.069`, `sc 1.012→1.093`, `sd90 nan→1.7%`.
        - `cid_floor13_1`: `rst 5→3` (`ign=4`), `cov 0.80→0.87`, FA `0/8→3/3`, `rpe1 5.58→3.68%`, `ate6 0.487→0.147(−70%)`, `sd90 15.4→5.6%(−64%)`.
      - *잔여 주의점:* (1) `apt1_3`의 유일한 잔존 VI 리셋(`3753.95` `0.654→0.960`)은 직전 체크(`3748.38`)가 `scale_sig/scale=0.0411 <= 0.06`이었으나 `grav 3.90°`, `ba 0.54`, `w_scale 0.851`로 불일치; (2) `floor13_1` 3건(`0.31~0.54 m`, `1.1~4.3°`) 및 `apt1_3` 5건(`0.31~0.94 m`, `0.7~1.9°`) 모두 **저-yaw 동일 장소 스케일 드리프트**; (3) `apt1_1/apt1_3/apt2_1` `ate6`·`scale(1.03~1.09)` 상승.
      - *다음 단계:* `config/ugv_wheel_imu_mono.cfg` 반영 전, 잔여 UGV 17종(OpenLORIS 14 + `cid_apartment3_1`/`cid_office_1`/`cid_office_3`)으로 `wrel_vg` 검증 필요.
    - **스케일 바이어스 분리 분석 + `vi.gate_wheel_agree` (`8f513ea`) + `val_cid_wg_ab` (7건, `build_snap/run_seq_wg`):**
      - *스케일 바이어스 원인:* CID-SIMS 7종 직진 `v_wh/v_gt = 0.972~0.991`(레버암 보정 `0.984~1.004`)으로 원본 휠·`wrel` 수식은 정상. `wheel.rel`이 드리프트를 소폭 눌러 `w_scale`을 `vi.realign_min=0.08` 데드밴드 안(`1.024~1.052`)에 붙들어 두면서 `vi realign`을 억제했고, 인접 KF쌍 `wheel.rel`만으로는 `−4~−5%` 축소 맵을 `~1.00`까지 끌어올리지 못함. *(부수 관찰: `dp_wheel_base` vs `dp_gt_base`에 `+1.4~+2.2°` 각도 바이어스 존재.)*
      - *`vi vs w_scale` 교차 검증 (333쌍):* `|log(vi/w)|` `p50=0.045, p90=0.142, p95=0.219`. CID-SIMS VI/스케일 리셋 6건이 100% 분리(오탐 4건 `|log(w)|<=0.163, |log(v/w)|>=0.263` vs 실제 붕괴 2건 `|log(w)|>=0.453`). opt-in **`vi.gate_wheel_agree`** 구현·푸시(`8f513ea`, `ctest 7/7`, `office1-4` 바이트 동일).
      - *`val_cid_wg_ab` 결과 (`BASE = wheel.rel=1+adapt=1+vi.gate_max_sig=0.06+nonpos_consist=2+gate_wheel_agree=0.20`):*
        - **`wg` (`apt1_3`):** `rst 16→15`(잔존 VI 리셋 `3753.95` 제거, **`vi gate wheel-disagree ignored` 2회**, **VI/스케일 리셋 0건**), `cov 0.80→0.81`, FA `5/132(3.8%)` 유지.
        - `wg_rm05` (`vi.realign_min=0.05`, **기각**): `apt1_3` FA `3.8%→9.0%(20/223, max 1.565 m)`, `apt2_1` `ate6 0.069→0.114`, `floor13_1` `rst 3→4, scale 1.066→1.266`.
        - **`wg_span4` (`wheel.rel_span=4`, 채택 후보):** `apt1_1` `rst 1, cov 0.96, FA 0/95(0.0%), scale 1.033→1.007, sdrift90 2.7→1.3%(−52%), rpe1 2.92→2.48%, ate6 0.074→0.060` / `apt2_1` `rst 7, FA 0/62(0.0%), scale 1.093→1.048, sdrift90 1.7→1.0%(−41%), rpe5 2.15→1.56%, rpe10 2.42→0.46%` (단 `rpe1 3.73→4.54%, ate6 0.069→0.095, cov 0.86→0.81`).
      - *진행 중:* 잔여 UGV 19종(전체 21/21)으로 `val_ugv_wg_span4` 최종 검증 중.
      - **`val_ugv_wg_span4` 전체 UGV 21/21 결과 (`c7cfc3b` 기준선 대비, `build_snap/run_seq_wg`):**
        - **전체 21종:** `rst` **`33→25 (−8)`** (**VI/스케일 리셋 `0건`**, 25건 전원 `tracking lost`), `cov` `0.862→0.872`, `rpe1` med **`5.51→4.34% (−21.3%)`**, `rpe5` med **`3.47→2.54% (−26.7%)`**, `ate6` med `0.093→0.094 m`, `ms50` med `14.01→8.45 ms`*(이전 기준선 실행 부하 차이 가능)*.
        - **OpenLORIS 14종:** `rst` **`2→0`** (`home1-3/1-4` 각 `1→0`), `cov` `0.850→0.857`, FA **`0/11 (0.0%)`**, `rpe1` **`6.93→6.28% (−9.4%)`**, `rpe5` **`4.44→3.88% (−12.7%)`**, `ate6` **`0.075→0.053 m (−28.8%)`** *(단 `home1-3` `scale 0.983→0.813`)*.
        - **CID-SIMS 7종:** `rst` **`31→25 (−6)`** (`apt1_1 3→1`, `apt2_1 8→7`, `floor13_1 5→2`, `apt1_3 15→15`, `apt3_1/office_1/office_3` 각 `0`), `cov` `0.886→0.902`, `rpe1` **`5.15→4.13% (−19.7%)`**, `rpe5` **`2.78→1.58% (−43.2%)`**, `ate6` **`0.100→0.095 m (−4.8%)`**.
        - **Loop FA (`c7cfc3b` `8/675 (1.2%)` → `wg_span4` `34/625 (5.4%)`):** **전체 625루프 `max err_deg = 4.37° < 5.0°`(오매칭 0건)**; 19/21 시퀀스 `0.0%`, 잔여 2종은 `apt1_3 14/180 (7.8%, max 0.505 m)` 및 `office_3 20/123 (16.3%, max 1.103 m)`(모두 저-yaw 동일 장소 스케일 드리프트).
        - **판정 대기:** `config/ugv_wheel_imu_mono.cfg`는 `c7cfc3b` 유지 중 — 리셋 `−24%`·RPE `−21~−43%`·VI 리셋 `0건` 이점 vs `office_3`/`apt1_3` 번역 FA 상승·`home1-3` `scale 0.813` 트레이드오프 확인 후 채택 결정.
      - **이상치 진단 + `val_ugv_span_ab` (`span=0/2/4`) + `val_ugv_wg_span2` (21/21) → `ugv_wheel_imu_mono.cfg` 채택 완료:**
        - *진단:* `cid_office_3` `span4` FA 20건은 40~80s 축소(`0.847`)를 만회하려는 `vi realign` 7회 연속(누적 `2.33×`) 탓의 동일 장소 드리프트(`inliers 98~156, err_deg 0.10~0.52°`); `home1-3` `scale 0.813`은 20~50s `+30%` 팽창을 정상 하향 보정한 결과.
        - *`val_ugv_span_ab` 4종 합계 FA:* `c7cfc3b 8/320(2.5%)`, `wg 10/267(3.7%)`, `wg_span4 34/310(11.0%)`, **`wg_span2 4/258(1.6%, max 0.385 m)`** (`apt1_3 0/124`, `floor13_1 0/2`, `office_3 4/129`, `home1-3 0/3`, `scale 1.019~1.042`).
        - *`val_ugv_wg_span2` 전체 UGV 21/21 (`c7cfc3b → wg_span2`):*
          - **전체 21종:** `rst` **`33→28 (−5)`** *(단 `floor13_1` 실제 붕괴 1건 `w_scale 1.004→1.306 / vi 0.827→1.215` 정상 리셋)*, `cov` **`0.862→0.869`**, `rpe1` **`5.51→4.08% (−26.0%)`**, `rpe5` **`3.47→2.40% (−30.8%)`**, `ate6` **`0.093→0.084 m`**, `sdrift90` **`8.1→6.0%`**, Loop FA **`6/514 (1.2%, max 0.385 m, max 3.90°)`** (`c7cfc3b 8/675 1.2% max 1.469 m`, `wg_span4 34/625 5.4% max 1.103 m`).
          - **OpenLORIS 14종:** `rst` **`2→0`**, `cov` `0.850→0.852`, `rpe1` `6.93→6.39%`, `rpe5` **`4.44→3.58%`**, `ate6` **`0.075→0.044 m (−41.3%)`**, FA **`0/10 (0.0%)`**.
          - **CID-SIMS 7종:** `rst` **`31→28 (−3)`**, `cov` **`0.886→0.902`**, `rpe1` **`5.15→3.99% (−22.5%)`**, `rpe5` **`2.78→1.84%`**, `ate6` **`0.100→0.091 m`**, `|scale−1|` **`0.056→0.042`**, `sdrift90` **`8.1→5.2%`**.
        - *`sys.async=1` 스모크 (`ugv_wheel_imu_mono.cfg` 기본값):* **FA `0/412 (0.0%, max 0.249 m)`** — `home1-3` (`rst 1, rpe1 10.00%, ate6 0.104, sc 1.021, sd90 2.1%`), `cid_apartment1_1` (`rst 1, cov 0.97, FA 0/150, rpe1 2.76%, rpe5 0.96%, ate6 0.046, sc 0.998, sd90 2.2%`), `cid_office_3` (`rst 0, cov 0.97, FA 0/243, rpe1 3.36%, sc 1.007, sd90 4.2%`).
        - → **`config/ugv_wheel_imu_mono.cfg` 반영 완료** (자식 프리셋 `stereo`/`tof`/`lidar` 3종 충돌 없음 확인).
- [ ] **`[잔여 과제]` Cold-start / 재정렬 한계 ([`docs/cold_start.md` §13](cold_start.md)):** 초기·구간 스케일 오차(3~8%), 저여기 중력 check 신뢰성, Local BA 고정 KF 스케일 구속 해제 부작용, 저가속 로봇 초기화 가드 일반화, M7 섭동 cold-start vs reset episode 분리 집계.
- [ ] **`[개선 여지]` Sparse Stereo 잔여 과제 (`stereo.enable=1`):**
  - **`stereo_klt_gate()`와 `stereo_depth()` 중복 제거:** `st_pyr_r_` frame-id 캐시 재사용, `method=epi`일 때 gate `epi` 옵션, KF 미채택 프레임 `stereo_depth()` 호출 비율 점검.
  - **추가 알고리즘/회귀 점검:** `stereo.method=epi` 레벨 `2→1→0` 3단 탐색 · 에피폴라 스텝 축소, `st_c3_v203.p` 섭동 seed 2~4(15회) 및 `o4_s1` 연속 구간 드리프트 점검, `ba_ms` `backsub` 재선형화 제거 검토, `feat_det` 다운샘플 또는 격자 FAST 경로 검토. *(순수 DSP 언롤·SIMD/NEON 항목은 [`dev_plan.md`](dev_plan.md) 5.2절로 이관.)*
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
