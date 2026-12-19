# `light_slam` 전체 옵션 레퍼런스

본 문서는 `light_slam`에 선언된 모든 설정 옵션의 기본값, M7 공식 프리셋 적용값, 구현 위치, 그리고 M1–M7 마일스톤 A/B 실험 결과 및 채택·비적용 근거를 정리한 통합 레퍼런스입니다.

---

## 1. 개요 및 범례

- **총 선언 옵션 수:** **304개** (섹션 4에서 `#001`–`#304` 고유 인덱스로 전수 수록)
  - `slam/system_params.cpp` (`SystemParams::declare`): **297개** (`kf.decouple`·`kf.dc_*` 5개, HW 구성 키 `hw.*` 5개, `loop.gba*` 8개, `klt.revive` 1개, `stereo.klt_gate*` 3개, `lidar2d.*` 11개, `fuse.second_nbrs`/`asym`/`min_cos` 3개, `vi.check_max_kfs` 1개, `vi.ba_acc_dt_k` 1개 포함; `Config::requires()`/`ignored_when()` 선언적 검증 연동)
  - `apps/run_seq.cpp` (`declare_options`): **7개** (`run.mode`, `run.max_frames`, `run.load_images`, `run.cv_threads`, `gt.scale`, `gt.kf_every`, `imu.td`)
- **M7 프리셋 상속 구조:** 상위 프리셋이 하위 마일스톤 프리셋을 `include` 체인으로 상속하며, 동일 키는 가장 마지막에 선언된 값이 최종 적용됩니다.
  - **`config/m7_euroc.cfg`** (드론/고동적 VIO + 100% 자체 커널):
    `m7_euroc.cfg` → `m6_euroc.cfg` → `m4_euroc.cfg` → `m3p_euroc.cfg` → `m3_euroc.cfg` → `m2_gftt.cfg`
  - **`config/m7_robot.cfg`** (지상 로봇 VIO + ZUPT/정지 초기화 + 자체 커널):
    `m7_robot.cfg` → `m6_robot.cfg` → `m5_robot.cfg` → `m4_robot.cfg` → `m3p_robot.cfg` → `m3_robot.cfg` → `m3_euroc.cfg` → `m2_gftt.cfg`
  - **`config/m7_robot_wheel.cfg`** (지상 로봇 VIO + 휠 오도메트리 약결합 + 자체 커널):
    `m7_robot_wheel.cfg` → `m6_robot_wheel.cfg` → `m5_robot_wheel.cfg` → `m5_robot.cfg` → `m4_robot.cfg` → `m3p_robot.cfg` → `m3_robot.cfg` → `m3_euroc.cfg` → `m2_gftt.cfg`
- **표기 규칙:** `M7 (EuRoC / Robot / Wheel)` 열에서 코드 기본값과 다른 프리셋 오버라이드 값은 **굵게** 표시합니다.

### 상태 범례

| 상태 | 의미 |
|---|---|
| `채택(M7)` | 3종 M7 프리셋(`m7_euroc.cfg`, `m7_robot.cfg`, `m7_robot_wheel.cfg`) 모두에서 채택·활성화된 값 |
| `채택(로봇)` | 지상 로봇 프리셋(`m7_robot.cfg`, `m7_robot_wheel.cfg`)에서만 활성화되고 EuRoC(`m7_euroc.cfg`)에서는 비활성인 값 |
| `채택(휠)` | 휠 오도메트리 장착 로봇 전용 프리셋(`m7_robot_wheel.cfg`)에서만 활성화된 값 |
| `opt-in` | 기본값은 off(또는 표준값)이지만 특정 하드웨어·환경·요구사항에서 조건부 활성화가 검증되어 권장되는 옵션 |
| `기각` | A/B 실험 결과 정확도·안정성·비용 트레이드오프로 비적용 결정된 옵션 (바이트 동일성 비교 또는 하위 호환용 기본 off로 잔존) |
| `실험적` | 기능은 구현·부분 검증되었으나 판별 로직 또는 실기 페이싱 조건 재튜닝이 필요해 보류된 옵션 |
| `기본(인프라)` | 기본값이 이미 시스템 표준이거나, 실행/진단/출력 제어 및 상위 기능의 튜닝 하위 파라미터로 쓰이는 옵션 |

---

## 2. 상황별 권장 Opt-in 조합 (Quick Recipe)

기본 M7 프리셋 위에 운용 환경이나 타깃 DSP 제약에 맞춰 아래 옵션을 추가 설정합니다.

| 운용 상황 / 목표 | 권장 옵션 조합 | 핵심 효과 및 주의사항 | 근거 |
|---|---|---|---|
| **장기 반복 주행 (O(Area) 예산)** | `kfcull.cell_m=0.5`, `kfcull.cell_yaw_deg=60`, `kfcull.cell_max=2` | 장기 주행 피크/최종 KF −63~−84%, `total_ms` −40~−54%, `V2_01_03` `ate6` −89.9%. 단 `cid_office_3` 리셋 0→1·루프 FA 7/274(2.6%) 트레이드오프 | M7 §8.9 |
| **256 KB IDM 완전 상주 / 초저지연 BA** | `ba.max_pts_grid=600`, `ba.max_free=12` (또는 균형형 `ba.max_pts_grid=800`) | 8×6 격자 균형 상한. `600+free=12` 시 `ba_arena` max 205.4 KB(<256 KB DMA 없이 완전 상주), `ba_ms` p50 63.0→35.5 ms. 무손실 Streaming Schur(`0`)도 `ba_idm_kb` max 202.3 KB(<256 KB) 충족 | M7 §7.3 |
| **저RAM 임베디드 MIH (루프/재위치)** | `loop.mih_bits=14` | MIH 테이블 메모리 8.0 MB → 2.25 MB(3.56× 절감), EuRoC 정확도·리셋 0 손실(`ate6 0.118 m` 동일, `rpe1 3.35→3.01%`, `loop_ms 7.23→8.41 ms`). `12`비트는 리셋·오차 악화로 비권장 | M7 §8.2–8.4 |
| **KB4 어안(Fisheye) 카메라 가속** | `cam.kb4_lut=1` | 4 KB float32 1024-entry LUT + 1-step branchless Newton. `test_m7` 1.66e-8 px 오차, `office1-4` `ate6` 동일하며 `total_ms` p50 −4.4% / p90 −9.8% | M7 §8.7 |
| **고속 실내 드론 + 어안 (UZH-FPV)** | `config/m7_uzh.cfg` = `m7_euroc.cfg` + EuRoC 통합 조합(`init.sfm`, `vi.init_guard`, `loop.mih_bits=14`, `ba.max_pts_grid=800`) + `cam.kb4_lut=1` + `kfcull.cell_m=0.5/60/2` + `health.max_vel=20`, `health.max_dp=3` | 10 m/s 속도 게이트 오탐 리셋 제거(`f6`/`f7` stereo 21/12→0). 단 KF 과다 생성으로 `forward_7`이 프레임당 1~2 s까지 느려지는 문제는 남음(`kf.decouple` 실험 중) | `docs/datasets.md` 4b, M7 §8.28 |
| **동적 환경 지상 로봇** | `track.dyn_mask=1` | 8×6 격자 3프레임 연속 outlier ≥70% 셀 마스킹. 로봇 `office1-4` cov 0.83→0.99, `cid_office_3` `sdrift90` 18.4→4.4%. 드론 고속 블러(EuRoC)에서는 오탐 리셋 증가(4→9)로 금물 | M7 §8.8 |
| **연산/메모리 제약 지상 로봇** | `map.two_tier=1` (`tier_min_obs=3`, `tier_max_age=3`), `map.max_desc=1` | `two_tier=1`: 단기 점 75~86% 차단, `ba_ms` −53~−71%, `office1-4` cov 0.83→1.00(EuRoC 고속 환경엔 리셋 급증). `max_desc=1`: 로봇 `loop_ms` −28%·FA 0(EuRoC는 루프 수 반감) | M7 §8.2–8.4, §8.11 |
| **고동적 VIO 초기화 강화** | `init.sfm=1`, `vi.init_guard=1` | KLT 다중 뷰 SfM 초기화 + 유효 이동 스팬/조건수(`vi.init_max_cond=80`) 가드. EuRoC 5종 `ate6` −23.2%·리셋 8→6·`0 FA`. 저가속 평면 로봇(`office1-4`)에서는 편향 발생으로 비권장 | M7 §8.6 |
| **다중 세션 지도 저장·재사용** | `map.save=<path>` → `map.load=<path>` | `LSMAP001` 경량 바이너리. `MH_01→MH_02` `ate6` −58%, `V1_01→V1_02` `rev_t90` −30%(교차 오수락 0/41), 미겹침(`office1-1→1-2`) 안전 폴백 | M5 §3.1–3.2 |
| **스테레오 카메라 (cam1 보유)** | `stereo.enable=1` (`hw.camera=stereo`) | 1-KF metric 초기화 + 깊이 점 + 오른쪽 잔차 BA, 좌우 매칭은 자체 KLT + `klt.photo`. EuRoC 리셋 9→2·`ate6` gm ×0.36, OpenLORIS 리셋 7→0·×0.43, 섭동 리셋 172→57. KF 비용 증가(`stereo_ms` ~65 ms@EuRoC) | M7 §8.26–8.27 |
| **비동기 Full Global BA (FreeRTOS Low-priority)** | `loop.gba=1`, `loop.gba_kernel=f32`, `loop.gba_sim_ms=2000` *(+ `kfcull.cell_m=0.5`)* | 자체 `float32` Matrix-Free Schur-PCG(Ceres 대비 4.1–6.2× 고속, `cell_m=0.5` 시 0.4–1.1 s). KF 경계 $k_0$ 4-DoF 무점프 commit + `gba_epoch_` 무효화. `V1_01` `ate6` −47%, `V1_02` −39%, `V2_01` −26%, 붕괴 0 | `dev_plan` 2.8 |
| **KLT 탈락 랜드마크 부활 (블러/가림 대응)** | `klt.revive=1` | `last-KF` 피라미드 기반 예측 투영 부활(부활률 24–80%). KF −5~−14%, `V1_03` p50 `115.7→31.3 ms`(3.7×↑), `office1-4` cov `0.83→0.99`·`ate6` −41% | `4b57c16` |
| **30 Hz 카메라 + 10 Hz 2D LiDAR 결합** | `hw.lidar=2d`, `lidar2d.enable=1`, `lidar2d.rate_hz=10` | 2D Point-to-Line ICP + 이방성 Hessian $\Lambda_{xy}$ `RelPoseCost` + 지연 스케일 재정렬 + 4-DoF PG 2D 루프. OpenLORIS 14종(휠 없음) 붕괴 **1→0**(`cafe1-2` 34.4→17.1%), `home1-3` `kf_ate6` −66%(`0.338→0.114 m`), `kf_ate6` gm 0.983, `frame_ms` p50 7.8→9.6 ms | `dev_plan` 2.7 |
| **부가 조건부 Opt-in** | `init.multi=3` (`keep=0, par=0`) / `tri.floor_z=0.4` / `tri.bearing_only=1` / `klt.own_win=11` / `ba.max_ops` | `init.multi=3`: EuRoC `ate6` −8.5%·리셋 8→4. `floor_z=0.4`·`bearing_only=1`: 광택 바닥/평면 로봇 전용(FA 트레이드오프). `own_win=11`: 1 GOPS DSP에서 KLT 연산 ~46% 추가 절감 | M7 §7.2, §8.1–8.5, §8.10 |
| **통합 검증 조합 (EuRoC 11)** | `m7_euroc.cfg` + `init.sfm=1`, `vi.init_guard=1`, `loop.mih_bits=14`, `ba.max_pts_grid=800` | 리셋 **10→5 (−50%)**, `ate6` `0.123→0.118 m`, `ba_ms` **−40.7%**, `total_ms` **−20.7%**, `ba_idm_kb` max `152.3 KB` | M7 §8.12 |
| **통합 검증 조합 (로봇 16 정확도/경량)** | `m7_robot_wheel.cfg` + `track.dyn_mask=1`, `cam.kb4_lut=1`, `kfcull.cell_m=0.5/60/2` *(+ 경량: `map.two_tier=1`, `map.max_desc=1`, `loop.mih_bits=14`, `ba.max_pts_grid=800`)* | 정확도형: 리셋 **51→45**, `cov 0.858→0.881`, `ate6` **−8.9%**, `total_ms` **−44.2%**. 경량형: **붕괴 0·FA 0/438**, `ba_ms` **−57.8%**, `total_ms` **−58.2%** (단 제자리 회전 극한 환경엔 `two_tier` 제외 권장) | M7 §8.12 |

---

## 3. 커널 조건부 / 그림자 옵션 및 암묵적 결합 주의사항

코드 구현상 특정 커널·모드 선택에 따라 하위 옵션이 무시(no-op)되거나 암묵적으로 강제 덮어쓰기되는 결합 사항입니다.

1. **자체 커널 치환에 따른 조건부 무효화 (M7 프리셋 기준)**
   - **`klt.gain` 및 `klt.gain_max` 우회:** `m7_*.cfg`가 `klt.kernel=own`과 `klt.photo=mean_norm`을 함께 설정하므로, `System::klt_track`에서 `klt.photo == "none"`일 때만 적용되는 `klt.gain=1` (M2 상속)과 `klt.gain_max`는 실제 실행 시 우회(`ko.gain = 1.0`)됩니다.
   - **`klt.win` vs `klt.own_win`:** `klt.win=21`은 `klt.kernel=opencv` 경로(및 `System::initialize_sfm`의 OpenCV KLT)에서만 사용됩니다. `klt.kernel=own`인 M7 프리셋의 `System::klt_track`은 `klt.own_win=15`를 사용합니다.
   - **`gftt.fast` OpenCV 전용:** `slam/orb_features.cpp`의 `extract_gftt` 중 `front.feat_kernel == "opencv"` 분기에서만 동작합니다. `front.feat_kernel=own` (`feat_extract_gftt_brief`)에서는 `fast` 필드가 없어 무시됩니다.
   - **`front.grav_brief` 자체 커널 전용:** `front.feat_kernel=own` 경로에서만 중력 방향 BRIEF 회전을 적용하며, `opencv` 분기에서는 무시됩니다.
   - **`ba.model_stop`, `ba.max_ops`, `ba.cull_sigma`, `ba.dogleg` 자체 BA 커널 전용:** `ba.kernel`이 `f64`/`f32`/`f32c` (`run_ba_kern` / `ba_solve`)일 때만 동작하며, `ba.kernel=ceres`에서는 무시됩니다.
   - **`orb.n_features`, `orb.fast_th`, `orb.fast_min` 미사용:** `front.detector=gftt`에서는 `extract_orb`가 호출되지 않아 위 3개는 미실행됩니다. 단, `orb.scale`과 `orb.levels`는 공용 `Pyramid pyr_` 및 `gftt` 옥타브 검증에 계속 사용됩니다.
2. **암묵적 결합 및 자동 오버라이드 (`SystemParams::from`)**
   - `front.detector=gftt` 지정 시 `front.klt`가 `0`이라도 내부 `p.klt = true`가 강제 활성화됩니다.
   - `ba.kernel=f32c` 또는 `track.pose_kernel=f32c` 지정 시 `gftt_p.count_ops = true` 및 KLT 피라미드/추적(`klt_build_pyr`, `klt_track_fb`)의 연산량 카운팅이 자동 활성화됩니다.
   - `track.vi_pred` 파싱 시 모드 정수(`track_vi_pred_mode`: `0|1|2`)와 불리언(`track_vi_pred`: `mode != 0`)이 동시에 설정됩니다.
3. **비선언 하드코딩 상수 및 TODO 상태 옵션**
   - `SystemParams::declare`로 노출되지 않은 하드코딩 상수: `init_min_kps = 100`, `init_window = 100.0`, `local_kf_max = 80`, `OrbParams::cell_px = 40`, `GfttParams::block = 3`, `MatchParams::{th_high=100, ratio_init=0.9, check_orientation=true}`, `BaParams::{iters1=5, iters2=10, huber2=5.991}`, `PoseGraphParams::{nseq=2, sp_per_m=0.02, sp_min=0.005, sth_min_deg=0.05, gn_iters=10}`.
   - `map.replace_clean`은 코드 내 `TODO L94`로 표기되어 있으며 M7 A/B 기각 후 기본 `0` 유지.
   - `run.mode`의 코드 기본값은 `gt`이나 모든 SLAM 프리셋(`m2_gftt.cfg` 상속)이 `slam`으로 덮어씁니다.

---

## 4. 서브시스템별 전체 옵션 레퍼런스 (301개 전수 수록, `#001`–`#301`)

### 빠른 인덱스 목차 (옵션 번호 `#001`–`#301`)

질의 시 옵션 이름 대신 인덱스 번호(예: `#128`, `#205`)로 바로 참조할 수 있습니다.

| 섹션 | 인덱스 범위 | 개수 | 포함 프리픽스 / 주제 |
|---|---|---:|---|
| 4.1 실행·출력·진단·스레딩 | `#001`–`#012` | 12 | `run.*`, `gt.*`, `out.*`, `diag.*`, `sys.*` |
| 4.2 영상·카메라·프론트엔드 | `#013`–`#055` | 43 | `img.*`, `cam.*`, `front.*`, `orb.*`, `gftt.*`, `klt.*` |
| 4.3 매칭·추적·건강 게이트 | `#056`–`#092` | 37 | `match.*`, `track.*`, `health.*` |
| 4.4 초기화 | `#093`–`#105` | 13 | `init.*` |
| 4.5 키프레임·삼각측량·컬링·맵 | `#106`–`#143` | 38 | `kf.*`, `tri.*`, `fuse.*`, `cull.*`, `kfcull.*`, `map.*` |
| 4.6 Local/Global BA 및 솔버 커널 | `#144`–`#156` | 13 | `ba.*` |
| 4.7 관성(IMU) 및 휠 오도메트리 | `#157`–`#220` | 64 | `imu.*`, `vi.*`, `wheel.*` |
| 4.8 재위치·루프 클로저·Pose Graph·서브맵 | `#221`–`#272` | 52 | `reloc.*`, `loop.*`, `pg.*`, `submap.*` |
| 4.9 스테레오 | `#273`–`#284` | 12 | `stereo.*` |
| 4.10 하드웨어 구성 키 및 추가 프론트엔드 | `#285`–`#290` | 6 | `hw.*`, `klt.revive` |
| 4.11 2D LiDAR 이종 결합 | `#291`–`#301` | 11 | `lidar2d.*` |


### 4.1 실행·출력·진단·스레딩 (`run.*`, `gt.*`, `out.*`, `diag.*`, `sys.*` — 12개, `#001`–`#012`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `001` | `sys.async` | `0` | `0` / `0` / `0` | `실험적` | 비동기 KF 백엔드 스레드 활성화 (전경 KLT+pose-only wait-free 실행, `0`=동기 결정론적) | `slam/system.cpp`: `System::System`, `track`; `slam/system_track.cpp`: `klt_seed`, `klt_track`; `slam/system_async.cpp`: `run_kf_backend`, `launch_bg`, `bg_handover`, `bg_sync`, `wait_bg`; `slam/system_vi.cpp`: `vi_frame_predict`, `vi_frame_update`, `vi_step` | **M7 §8.7** (EuRoC 3+로봇 2): 비키프레임 6.6–10.7 ms wait-free 달성했으나 오프라인 무대기 재생 시 `wait_bg()` 블로킹으로 KLT 비율 반감(`V1_03` 825→398), `sdrift90` 51~54% 붕괴, `cid_office_3` FA 13건. **2026-12-14 원인 수정 (hand-over):** 백엔드가 `cur_`/`last_`/`vel_`/`fr_*`를 직접 덮어쓰고(`cur_.T_cw = kf->T_cw`, `vi_apply`), BA 종료 순간부터 BA 이후 점을 BA 이전 포즈로 투영하던 결함. 이제 백엔드는 지도만 갱신하고, 전경이 다음 프레임(또는 KF 프레임 대기 직후)에 `T' = (T·T_kf0⁻¹, 병진×s)·T_kf_new`로 KLT 프레임 포즈를 넘겨받는다(world change는 hand-over 프레임에 `frame change at` 기록). 섭동 없는 5개(`V1_01/03`, `V2_03`, `cid_office_3`, `office1-4`, m7 cfg): 기존 구현 리셋 `3/10/9/8/0`·`sdrift90` 최대 49% → 수정 후 실스레드 `0/0/5/0/0`·`sdrift90` 0.9–10.4%(동기 `0/0/4/1/0`, 0.6–8.4%). `async=0` 바이트 동일. **판정 세트(M7 §8.13, `sim_ms=150`)**: EuRoC 11 `sim3` mean 0.089→0.095, Robot 16 0.073→0.185(`home1-3` 4.8×), 섭동 100 붕괴 0 → 실제 150 ms 지연에서 동기보다 나쁨, 기본 `0` 유지. |
| `002` | `sys.async_sim_ms` | `0` | `0` / `0` / `0` | `실험적` | `sys.async` 결정적 단일 스레드 모의: 백엔드를 KF 시점에 바로 돌리고 결과는 `kf.t + 지연` 이후 프레임에서 hand-over (`0`=실제 스레드) | `slam/system_async.cpp`: `launch_bg`, `bg_running`, `wait_bg` | 2026-12-14: 재실행 바이트 동일(5/5). `1 ms`면 KF 수·정확도가 동기와 같음(KF `484/1172/1181/2386/74` vs 동기 `470/1177/1191/2417/74`). `150 ms`(지연 보류 없음)는 KF가 +20~70% 늘고 `V1_03` `sim3 0.118→0.243`. 오프라인 실스레드는 병렬 부하에서 대기 수백 ms라 지연 판정에는 이 모의를 쓴다. |
| `003` | `sys.async_defer` | `0` | `0` / `0` / `0` | `실험적` | `sys.async`: 백엔드가 바쁠 때 KF가 필요한 프레임을 최대 N프레임까지 KLT 프레임으로 유지 (KLT inlier ≥ `klt.min`일 때만; `0`=대기) | `slam/system.cpp`: `track` | 2026-12-14 (`sim_ms=150`, `defer=5`): KF 수가 동기 수준으로 복귀(`454/618/657/1501/116`), `V1_01` `sim3 0.018`(동기 0.016), `V1_03` 0.116(0.118), `cid_office_3` 리셋 1→0, 단 `V2_03` 리셋 4→6·`ate6 0.188→0.296`, `office1-4` `ate6 0.045→0.053`. **판정 세트(M7 §8.13)**: EuRoC 11 `sim3` mean 0.089→**0.072**이지만 Robot 16 0.073→0.117(`home1-3` `sdrift90` 35%), 섭동 100 리셋 199→231·**붕괴 2**(`MH_03`) → 기각(`0` 권장). |
| `004` | `diag.map_dump` | `0` | `0` / `0` / `0` | `기본(인프라)` | 매 리셋 및 종료 시 `map_dump.csv` 기록 (KF 포즈, 기술자, 맵 포인트 ID; M4 revisit recall 게이트용) | `slam/system_output.cpp`: `System::dump_map` | 진단 전용 덤프 플래그(`tools/revisit_recall.py` 검증용). 런타임 비활성 유지. |
| `005` | `diag.points` | `0` | `0` / `0` / `0` | `기본(인프라)` | GT 깊이 검증용 `points.csv` 출력 (신규 점 및 최종 관측 기록) | `slam/system_mapping.cpp`: `System::create_points`; `slam/system_output.cpp`: `dump_points` | 진단 전용 출력 플래그. 일반 주행/벤치마크에서는 비활성. |
| `006` | `out.state` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 프레임별 `state.csv` 기록 (추적 상태 플래그, `submap_id`, `coast_s`, 포즈, 6-DoF 표준편차) | `slam/system.cpp`: `System::track` | **M6 §2–3**: 추적 실패 방어 계층 상태 관측성 확보를 위해 `m6_*.cfg`에서 채택. |
| `007` | `run.mode` | `gt` | **`slam`** / **`slam`** / **`slam`** | `채택(M7)` | 실행 모드 선택 (`gt` \| `slam`) | `apps/run_seq.cpp`: `main` | `gt` 모드는 I/O 및 평가 자가 점검용 기본값; `m2_gftt.cfg`~`m7_*.cfg`에서 `slam` 지정. |
| `008` | `run.max_frames` | `0` | `0` / `0` / `0` | `기본(인프라)` | 지정 프레임 수 이후 조기 종료 (`0`=전체 시퀀스) | `apps/run_seq.cpp`: `main` | 디버깅·단축 실행용 CLI/설정 파라미터. |
| `009` | `run.load_images` | `1` | `1` / `1` / `1` | `기본(인프라)` | 매 프레임 이미지 디코딩 여부 (`gt` 모드에서 I/O 비용 측정 겸용) | `apps/run_seq.cpp`: `main` | 기본값 `1` 유지. |
| `010` | `run.cv_threads` | `1` | `1` / `1` / `1` | `기본(인프라)` | OpenCV 내부 스레드 수 (`1`=결정론적 실행 보장) | `apps/run_seq.cpp`: `main` | 재현성 및 DSP/단일 스레드 기준선 유지를 위해 `1` 고정. |
| `011` | `gt.scale` | `1.0` | `1.0` / `1.0` / `1.0` | `기본(인프라)` | `gt` 모드에서 첫 포즈 기준 위치 스케일링 (평가 스크립트 자가 점검용) | `apps/run_seq.cpp`: `main` | 평가 파이프라인 검증용 인프라 옵션. |
| `012` | `gt.kf_every` | `10` | `10` / `10` / `10` | `기본(인프라)` | `gt` 모드에서 N프레임마다 `kf_traj.txt` 기록 | `apps/run_seq.cpp`: `main` | `gt` 모드 기준선 생성용 인프라 옵션. |

---

### 4.2 영상·카메라·프론트엔드 (`img.*`, `cam.*`, `front.*`, `orb.*`, `gftt.*`, `klt.*` — 43개, `#013`–`#055`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `013` | `orb.n_features` | `1000` | `1000` / `1000` / `1000` | `기본(인프라)` | 프레임당 추출 ORB 특징점 수 | `slam/orb_features.cpp`: `extract_orb` | M1 ORB 모드 기본값. M7 프리셋에서는 `front.detector=gftt` 사용으로 미호출. |
| `014` | `orb.scale` | `1.2` | `1.2` / `1.2` / `1.2` | `기본(인프라)` | 이미지 피라미드 스케일 인자 (`gftt_p.scale` 공유) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt`, `extract_orb`; `slam/system.cpp` | `Pyramid pyr_` 및 `gftt` 옥타브 검증에서도 공용으로 사용. |
| `015` | `orb.levels` | `8` | `8` / `8` / `8` | `기본(인프라)` | 피라미드 옥타브 레벨 수 | `slam/orb_features.cpp`: `extract_orb`; `slam/system.cpp`: `System::System` | 공용 `Pyramid pyr_` 초기화에 사용. |
| `016` | `orb.fast_th` | `20` | `20` / `20` / `20` | `기본(인프라)` | ORB 1차 FAST 코너 임계값 | `slam/orb_features.cpp`: `extract_orb` | M1 ORB 모드 기본값(`front.detector=gftt` 시 미사용). |
| `017` | `orb.fast_min` | `7` | `7` / `7` / `7` | `기본(인프라)` | ORB 특징점 부족 시 재시도 FAST 임계값 | `slam/orb_features.cpp`: `extract_orb` | M1 ORB 모드 기본값(`front.detector=gftt` 시 미사용). |
| `018` | `klt.kernel` | `opencv` | **`own`** / **`own`** / **`own`** | `채택(M7)` | KLT 추적기 커널 선택 (`opencv` \| `own` float32 IC-LK + Arena) | `slam/kernel/klt_kernel.cpp`: `klt_build_pyr`, `klt_track_fb`; `slam/system_reloc.cpp`: `finish_reloc_prev`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system.cpp`: `kernel_report`, `track`; `slam/system_track.cpp`: `klt_track` | **M7 §7.1–7.2**: OpenCV 대비 `pyr_ms` 8×(`0.580→0.073 ms` EuRoC, `1.029→0.131 ms` Robot), `lk_ms` 13–23% 단축, EuRoC `sim3 ate6` −12~13% 개선으로 채택. |
| `019` | `klt.photo` | `none` | **`mean_norm`** / **`mean_norm`** / **`mean_norm`** | `채택(M7)` | 자체 KLT 패치 광도 불변 모드 (`none` \| `mean_norm` \| `affine`) | `slam/kernel/klt_kernel.cpp`: `track_one_level`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system_track.cpp`: `klt_track` | **M7 §7.1, TODO §M7 2차**: `test_m7` 1.7× 노출 점프 오차 `mean_norm 0.022 px` vs `affine 0.034 px`. `mean_norm`이 노출 변화 강건성과 연산 효율에서 최선이라 채택. |
| `020` | `klt.own_win` | `11` | **`15`** / **`15`** / **`15`** | `채택(M7)` | 자체 KLT 홀수 패치 폭 (`5..21`) | `slam/kernel/klt_kernel.cpp`: `klt_track_points`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system_track.cpp`: `klt_track` | **M7 §7.2**: 풀스택(2 GOPS 내 여유 34%) 기준 `15` 채택. `11`은 1 GOPS 타깃 시 `KLT_TRACK` 연산 ~46% 추가 절감 가능한 opt-in 대안. |
| `021` | `front.feat_kernel` | `opencv` | **`own`** / **`own`** / **`own`** | `채택(M7)` | GFTT+BRIEF 추출기 커널 (`opencv` \| `own` float32/Arena active-octave) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt`; `slam/system.cpp`: `kernel_report` | **M7 §7.1–7.2**: `orb_ms` 3.0–4.9× 단축(`V1_01` 36.9→11.6 ms, `office1-4` 105.3→21.3 ms), `V1_01 sim3 0.019→0.014 m`, 붕괴 0·FA 0으로 채택. |
| `022` | `front.grav_brief` | `0` | `0` / `0` / `0` | `기각` | 자체 `feat_kernel`에서 중력 정렬 BRIEF 패치 회전 적용 (`0`=upright) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt`; `slam/system.cpp`: `track` | **M7 §8.8** (EuRoC 3 + 로봇 2): EuRoC 루프 수 197→63(−68%) 감소 및 `V1_03` 2 FA 발생; 로봇 `cid_office_3` 리셋 0→1. upright BRIEF가 일관되게 우월해 기각. |
| `023` | `cam.kernel` | `opencv` | **`own`** / **`own`** / **`own`** | `채택(M7)` | 카메라 왜곡 보정 커널 (`opencv` \| `own` 순수 `cmath` RADTAN/KB4 Newton) | `slam/camera.cpp`: `PinholeCamera::init`, `undistort`; `slam/system.cpp`: `System::System` | **M7 §7.2**: OpenCV 런타임 의존 제거 풀스택에서 `0` 회귀·수치 동등성 검증되어 채택. |
| `024` | `cam.kb4_lut` | `0` | `0` / `0` / `0` | `opt-in` | KB4 어안 카메라 1D 1024-entry float32 왜곡 보정 LUT (4 KB, `1`=on) | `slam/camera.cpp`: `PinholeCamera::init`, `undistort`; `slam/system.cpp`: `System::System` | **M7 §8.7**: `test_m7` `1.66e-8 px` 오차. `office1-4` `ate6 0.041 m` 동일, `total_ms` p50 −4.4% / p90 −9.8%, `klt_ms` −2.8%. KB4 카메라용 opt-in. |
| `025` | `front.detector` | `orb` | **`gftt`** / **`gftt`** / **`gftt`** | `채택(M7)` | 특징점 검출기 (`orb` \| `gftt` + upright BRIEF; `gftt` 시 `front.klt` 강제 활성) | `slam/system_reloc.cpp`: `finish_reloc_prev`; `slam/system_track.cpp`: `klt_seed`, `klt_track`, `search_local_points`; `slam/system.cpp`: `track` | **M2 §5.2**: EuRoC 11 clean에서 3레벨 GFTT 적용 시 M1 ORB 대비 ATE −43%, RPE 1 m −42%, sdrift90 −48%, 붕괴 0 달성. `m2_gftt.cfg` 채택. |
| `026` | `gftt.n` | `400` | **`800`** / **`800`** / **`800`** | `채택(M7)` | 이미지당 목표 GFTT 키포인트 수 (트랙 + 신규 코너) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt` | **M2 §5.3, §6.1**: `400`은 저텍스처 붕괴(4초 만에 스케일 30배 축소), `1200`은 `V1_03` 섭동 붕괴 5/10 발생. `800`에서 안정성 최적. |
| `027` | `gftt.min_dist` | `12` | **`8`** / **`8`** / **`8`** | `채택(M7)` | 신규 코너 간 및 기존 트랙 주변 최소 거리 (px) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt` | **M2 §5.2–5.3**: 800점 균일 확보를 위해 `12`에서 `8` px로 완화(`m2_gftt.cfg`). |
| `028` | `gftt.keep_tracks` | `1` | **`0`** / **`0`** / **`0`** | `채택(M7)` | KLT 트랙을 KF 키포인트로 재사용 여부 (`0`=신규 코너 추출 후 기술자로 맵점 재탐색) | `slam/system_track.cpp`: `klt_seed`, `klt_track`; `slam/system.cpp`: `track` | **M2 §5.3** (`V1_01`): `keep_tracks=1` ATE 0.251 m / RPE1 6.9% vs `0` **0.045 m / 2.3%**. `keep=0`이 서브픽셀 드리프트 누적을 차단해 채택. |
| `029` | `gftt.levels` | `1` | **`3`** / **`3`** / **`3`** | `채택(M7)` | GFTT 검출 피라미드 레벨 수 (`1`=단일 레벨, `>1`=옥타브 `0, step, ...`) | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt` | **M2 §5.2**: 1레벨 대비 3레벨({0,2,4}) 적용 시 `MH_01` 붕괴 해소, 리셋 50→18, ATE −43%로 채택. |
| `030` | `gftt.level_step` | `2` | `2` / `2` / `2` | `기본(인프라)` | `gftt.levels > 1`일 때 검출 옥타브 간 스텝 | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt` | M2 §5.2 3레벨 구성({0, 2, 4} 옥타브)의 기본 스텝 `2` 유지. |
| `031` | `gftt.radius` | `1.0` | **`2`** / **`2`** / **`2`** | `채택(M7)` | `gftt` 모드 로컬 맵 투영 탐색 반경 배율 | `slam/system_track.cpp`: `System::search_local_points` | **M2 §5.2**: 단일 레벨 대비 `radius=2` 적용 시 리셋 59→50, RPE 1 m +7%→−6% 개선(`m2_gftt.cfg`). |
| `032` | `gftt.quality` | `0.01` | **`0.005`** / **`0.005`** / **`0.005`** | `채택(M7)` | Shi-Tomasi 최소 고유값 상대 임계값 | `slam/kernel/feat_kernel.cpp`: `feat_extract_gftt_brief`; `slam/orb_features.cpp`: `extract_gftt` | **M2 §5.2–5.3**: 저텍스처 구간 800점 확보를 위해 `0.01→0.005` 채택(`m2_gftt.cfg`). |
| `033` | `gftt.fast` | `0` | `0` / `0` / `0` | `기각` | `>0`일 때 FAST 임계값으로 후보 추출 후 Shi-Tomasi 순위화 (OpenCV 분기 전용) | `slam/orb_features.cpp`: `extract_gftt` | **M2 §5.5**: 추출 20.1→8.8 ms 단축되나 clean 11 ATE +67%, `V1_03`/`V2_03` 붕괴, 섭동 리셋 40→137로 기각. 자체 커널(`own`)에서는 미지원. |
| `034` | `front.klt` | `0` | `0` / `0` / `0` | `기각` | ORB 키프레임 + 비키프레임 KLT 브리지 (`1`=on; `detector=gftt` 시 내부 강제 on) | `slam/system_reloc.cpp`: `finish_reloc_prev`; `slam/system.cpp`: `track` | **M2 §5.1**: ORB+KLT 조합(`front.klt=1`)은 상위 옥타브 FAST가 LK에 부적합해 리셋 증가로 기각. GFTT 모드에서 내부 강제 활성. |
| `035` | `klt.fb_px` | `0.5` | `0.5` / `0.5` / `0.5` | `기본(인프라)` | KLT 전방-후방(FB) 일관성 허용 오차 (px; `0`=후방 패스 생략) | `slam/kernel/klt_kernel.cpp`: `klt_track_fb`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system_track.cpp`: `klt_track` | 아웃라이어 트랙 차단용 기본 FB 임계값 `0.5 px` 유지. |
| `036` | `klt.win` | `21` | `21` / `21` / `21` | `기본(인프라)` | OpenCV KLT 탐색 윈도우 크기 (px) | `slam/system_init.cpp`: `initialize_sfm`; `slam/system_track.cpp`: `klt_track`; `slam/system.cpp`: `track` | **M2 §8**: `15`+`fb_levels=1` 시 `V2_03 sdrift90` 58%로 기각, OpenCV 기준 `21` 유지. M7(`klt.kernel=own`)에서는 `klt.own_win=15` 사용. |
| `037` | `klt.fb_levels` | `-1` | `-1` / `-1` / `-1` | `기본(인프라)` | KLT 후방 패스 피라미드 레벨 (`-1`=`klt.levels`) | `slam/kernel/klt_kernel.cpp`: `klt_track_fb`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system_track.cpp`: `klt_track` | **M2 §8**: `1`로 축소 시 RPE 악화 및 `V2_03` 붕괴로 `-1`(전체 레벨) 유지. |
| `038` | `klt.iters` | `30` | `30` / `30` / `30` | `기본(인프라)` | 피라미드 레벨당 KLT 최대 반복 횟수 | `slam/kernel/klt_kernel.cpp`: `track_one_level`; `slam/system_track.cpp`: `klt_track` | KLT 수렴 상한 기본값 유지. |
| `039` | `klt.levels` | `3` | `3` / `3` / `3` | `기본(인프라)` | 기저 이미지 위 KLT 피라미드 레벨 수 | `slam/kernel/klt_kernel.cpp`: `klt_build_pyr`, `klt_track_fb`, `klt_track_points`; `slam/system.cpp` | 고속 프레임 간 큰 픽셀 변위 대응 기본값 `3` 유지. |
| `040` | `klt.kf_ratio` | `0.7` | **`0.8`** / **`0.8`** / **`0.8`** | `채택(M7)` | KLT 인라이어가 시드 트랙 × 비율 미만일 때 KF 생성 트리거 | `slam/system_track.cpp`: `System::klt_track` | **M2 §6.1, §8**: `0.7`은 clean ATE +12%·리셋 20→33, `0.9`는 `V1_03` 섭동 붕괴 8/10. 균형점인 `0.8` 채택(`m2_gftt.cfg`). |
| `041` | `klt.min` | `50` | `50` / `50` / `50` | `기본(인프라)` | KLT 인라이어 수가 이 미만이면 즉시 키프레임 전환 | `slam/system_track.cpp`: `System::klt_track`; `slam/system.cpp`: `track` | KLT 최소 트랙 수 기본 하한 `50`. |
| `042` | `klt.keep_fallback` | `0` | `0` / `0` / `0` | `기각` | KLT 포즈 유지 중 KF 기술자 재탐색 실패 시 KLT 위치를 키포인트로 재추출 (`1`=on) | `slam/system.cpp`: `System::track` | **M2 §6.2, §8**: quick fail은 감소하나 전체 섭동 `V2_03` 붕괴 1건 발생해 기각. |
| `043` | `klt.motion_map` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | KLT 손실 후 모션모델 포즈 주변에 직전 프레임 맵점 투영 복구 (`1`=on) | `slam/system.cpp`: `System::track` | **M2 §6.1**: `starved=0`과 결합 시 `V1_03`/`V2_03` 섭동 붕괴 0/10·0/10 달성, clean `sdrift90` 42%/27% → 5.3%/5.5%로 채택. |
| `044` | `klt.fallback_min` | `0` | `0` / `0` / `0` | `기각` | `klt.fallback` 시 포즈 유지에 필요한 최소 KLT 인라이어 (`0`=`klt.min`) | `slam/system.cpp`: `System::track` | **M2 §6.2**: `30` 시험 시 quick fail 개선 효과 없음(89 vs 93)으로 기각. |
| `045` | `klt.blur_dps` | `0` | `0` / `0` / `0` | `기각` | 자이로 각속도가 이 값(deg/s) 초과 시 KLT 프레임의 KF 생성을 유예 (`0`=off) | `slam/system.cpp`: `System::track` | **M2 §6.2, §8**: `40`/`60` deg/s 시험 시 quick fail 93→136/101로 악화되어 기각. |
| `046` | `klt.seed_local` | `0` | `0` / `0` / `0` | `기각` | KF 기술자 재탐색 실패 시 포기 전 전체 로컬 맵 탐색 시도 (`1`=on) | `slam/system.cpp`: `System::track` | **M2 §6.2**: quick fail 93→93으로 개선 효과 없어 기각. |
| `047` | `klt.seed_radius` | `1.0` | `1.0` / `1.0` / `1.0` | `기각` | KF의 KLT 맵점 기술자 재탐색 반경 배율 | `slam/system_track.cpp`: `System::track_seeded` | **M2 §6.2**: `2.0` 시험 시 quick fail 93→95로 효과 없어 기본 `1.0` 유지. |
| `048` | `klt.gain` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | KLT 밝기 이득 보정 (이전/현재 평균 3% 이상 차이 시 4×4 서브샘플 스케일링) | `slam/kernel/klt_kernel.cpp`: `klt_track_fb`, `track_one_level`; `slam/system_track.cpp`: `klt_track` | **M2 §6.4**: clean ATE gm 0.079→0.071 m, 섭동 100 붕괴 2→1. **주의**: M7 `klt.kernel=own` + `klt.photo=mean_norm`에서는 우회됨(§3 참조). |
| `049` | `klt.gain_max` | `0` | `0` / `0` / `0` | `기각` | `\|gain - 1\|` 초과 시 밝기 보정 건너뜀 (`0`=무제한) | `slam/system_track.cpp`: `System::klt_track` | **M2 §6.4** (`V1_03`+`V2_03` 40회): `0.3` 설정 시 붕괴 2회(`klt.gain` 단독 1회 대비 악화)로 기각. |
| `050` | `img.eq` | `0` | `0` / `0` / `0` | `기각` | 검출·KLT 전 밝기 정규화 (`0`=없음, `1`=`equalizeHist`, `2`=지연 히스토그램 LUT) | `slam/system.cpp`: `System::normalize_brightness` | **M2 §6.4**: `1`/`2` 모두 clean ATE 0.079→0.124/0.128 m, 리셋 20→30, 섭동 `V1_03`/`V2_03` 다수 붕괴로 기각. |
| `051` | `img.eq_ema` | `0.5` | `0.5` / `0.5` / `0.5` | `기본(인프라)` | `img.eq=2` 사용 시 이전 프레임 히스토그램 EMA 가중치 | `slam/system.cpp`: `System::normalize_brightness` | `img.eq=2` 종속 파라미터(`img.eq=0`으로 비활성). |
| `052` | `klt.fallback` | `0` | `0` / `0` / `0` | `기각` | KF 추적 실패 시 KLT 포즈가 유지되면(`>= klt.min`) KF 없이 KLT 포즈 유지 (`1`=on) | `slam/system.cpp`: `System::track` | **M2 §6.2**: `MH_05` 리셋 1→3, `MH_01` ATE 0.024→0.088 m 악화로 기각. |
| `053` | `klt.carry` | `1` | `1` / `1` / `1` | `기본(인프라)` | ORB KF에서 재매칭 안 된 KLT 트랙 중 포즈에 부합하는 트랙 유지 (`1`=on; `gftt` 미사용) | `slam/system_track.cpp`: `System::klt_seed` | **M2 §5.1**: ORB+KLT 브리지(`front.klt=1`) 경로에서 혼재된 결과로 `front.klt`와 함께 사실상 비사용. |
| `054` | `klt.predict` | `1` | `1` / `1` / `1` | `채택(M7)` | 모션 모델 포즈로부터 KLT 초기 픽셀 흐름 예측 (`1`=on) | `slam/system_track.cpp`: `System::klt_track` | M2부터 코드 기본 `1`로 채택되어 고속 회전 시 KLT 탐색 반경 부담 경감. |
| `055` | `klt.pred_distort` | `0` | `0` / `0` / `0` | `기각` | `klt.predict` 시 KB4/어안 왜곡 재투영으로 초기 LK 흐름 계산 (`1`=on) | `slam/system_track.cpp`: `System::klt_track` | **M3 §16.2** (로봇 16): ATE4 0.177→0.201 m, RPE1 7.98→8.38% 악화로 기각. |

---

### 4.3 매칭·추적·건강 게이트 (`match.*`, `track.*`, `health.*` — 37개, `#056`–`#092`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `056` | `match.ratio_local` | `0.8` | `0.8` / `0.8` / `0.8` | `기본(인프라)` | 로컬 맵 투영 탐색 Lowe 비율 테스트 임계값 | `slam/matcher.cpp`: `Matcher::search_local` | 표준 0.8 비율 테스트 유지. |
| `057` | `match.ratio_tri` | `0.8` | `0.8` / `0.8` / `0.8` | `기본(인프라)` | 삼각측량 매칭 Lowe 비율 테스트 임계값 | `slam/matcher.cpp`: `Matcher::search_triangulation` | 표준 0.8 비율 테스트 유지. |
| `058` | `match.level_win` | `1` | `1` / `1` / `1` | `기각` | 투영 탐색 옥타브 윈도우 `[lvl - w, lvl + w - 1]` (`1`=ORB 기본) | `slam/matcher.cpp`: `fuse`, `search_local`; `slam/system_mapping.cpp`: `promote_candidates` | **M2 §6.3**: `2` 설정 시 clean 리셋 20→27·ATE 0.079→0.086 m, 섭동 50회 붕괴 0→5건 발생으로 기각(`1` 유지). |
| `059` | `match.th_low` | `50` | `50` / `50` / `50` | `기본(인프라)` | 키프레임·삼각측량·초기화 BRIEF/ORB 해밍 거리 상한 | `slam/matcher.cpp`: `fuse`, `search_init`, `search_keyframe`, `search_triangulation`; `slam/system.cpp` | 256-bit 기술자 표준 매칭 임계값 `50` 유지. |
| `060` | `track.pose_kernel` | `ceres` | **`f32`** / **`f32`** / **`f32`** | `채택(M7)` | 프레임별 Pose-Only BA 솔버 (`ceres` \| `f64` \| `f32` \| `f32c`) | `slam/kernel/ba_kernel.cpp`: `pose_solve`; `slam/optimizer.cpp`: `optimize_pose`, `optimize_pose_kern`, `set_pose_kernel`; `slam/system.cpp` | **M7 §3.2–3.3**: Ceres 대비 `track_ms` p90 3.88→2.13 ms, EuRoC/Robot 리셋 −22%/−18% 감소 및 `sim3 ate6` −10.5%/−6.6% 향상으로 `f32` 채택. |
| `061` | `track.pose_passes` | `2` | `2` / `2` / `2` | `기각` | Pose-Only 아웃라이어 재분류 반복 패스 수 (`2` vs ORB-SLAM3 `4`) | `slam/optimizer.cpp`: `optimize_pose`, `optimize_pose_kern`; `slam/system_vi.cpp`: `opt_pose` | **M7 §8.1–8.4** (EuRoC 3): `4` 설정 시 `ate6` 0.118→0.141 m, 리셋 4→6, 루프 197→101(1 FA)로 악화되어 기본 `2` 유지. |
| `062` | `track.dyn_mask` | `0` | `0` / `0` / `0` | `opt-in` | 8×6 격자 군집 아웃라이어 기반 동적 객체 마스킹 (`1`=on) | `slam/system_mapping.cpp`: `System::create_points`; `slam/system_track.cpp`: `track_local_map` | **M7 §8.8**: 로봇 `office1-4` cov 0.83→0.99, `cid_office_3` `sdrift90` 18.4→4.4%. 단 EuRoC 고속 블러에서 오탐 리셋 4→9 악화로 동적 로봇 전용 opt-in. |
| `063` | `track.cov_radius` | `0` | `0` / `0` / `0` | `기각` | 포즈 공분산 비례 `search_local` 탐색 반경 스케일링 (`1`=on) | `slam/system_track.cpp`: `System::search_local_points` | **M7 §8.8**: EuRoC `V2_03` 리셋 4→6, 로봇 `office1-4` `ate6` 0.041→0.083 m·`rpe1` 3.95→6.23% 대폭 악화로 기각. |
| `064` | `track.svo_align` | `0` | `0` / `0` / `0` | `opt-in` | SVO식 Coarse-to-Fine 6-DoF Sparse Image Alignment 블러 폴백 (`0`=off, `1`=특징점 검증 복구, `2`=+선명 기준 프레임 고정 + IMU prior 최대 8프레임 블러 브리징) | `slam/kernel/svo_align.cpp`: `svo_align_pose`, `slam/system_svo.cpp`: `System::try_svo_align`; `slam/system.cpp`: `track` | **M7 §8.15–8.15c** (`g80` v2, 127회 전수 회귀 PASS): EuRoC 11 붕괴 0·리셋 9·FA 0/403, Robot 16 리셋 **51→37 (−27.5%)**·`cov 0.858→0.871`, 섭동 100 붕괴 **0/100**·리셋 199→193·최악 `sdrift90 24.5→16.8%`. 블러/고속회전 환경 권장 opt-in(기본 `0`). **M7 §8.19 (g82 같은 바이너리)**: robot 리셋 32→32로 −27.5%는 기준선 차이였음, EuRoC `rpe5` ×0.92(`MH_05`·`V2_03`)만 이득 → opt-in 유지, robot 프리셋 미적용. |
| `065` | `track.th_motion` | `15` | `15` / `15` / `15` | `기본(인프라)` | 모션 모델 투영 탐색 반경 (레벨 0 px) | `slam/system_track.cpp`: `System::track_motion` | 표준 탐색 반경 기본값. |
| `066` | `track.min_inliers` | `30` | `30` / `30` / `30` | `기본(인프라)` | 로컬 맵 추적 포즈 수락에 필요한 최소 인라이어 수 | `slam/system_track.cpp`: `klt_track`, `track_local_map`; `slam/system.cpp`: `track` | 추적 성패 판정 하한 기본값 `30`. |
| `067` | `track.lost_frames` | `20` | `20` / `20` / `20` | `기본(인프라)` | 연속 추적 실패 후 맵 리셋까지 허용 프레임 수 | `slam/system.cpp`: `System::track` | `State::Lost` 유예 윈도우(20 Hz 기준 1초). |
| `068` | `track.reloc_kfs` | `0` | `0` / `0` / `0` | `기각` | `Lost` 시 공시성/최근 KF 대상 M1 재위치 시도 개수 (`0`=off) | `slam/system_track.cpp`: `System::relocalize`; `slam/system.cpp`: `track` | **M1 §5.4**: `10` 적용 시 EuRoC 11 리셋 5→9, `V2_01`/`V1_02` 붕괴로 기각. M4 `reloc.prev`·M6 `submap`이 대체. |
| `069` | `track.vel_dt` | `0` | `0` / `0` / `0` | `기각` | 프레임 간격 비례 모션 모델 속도 스케일링 (`1`=on; 드롭 프레임 대응) | `slam/system_track.cpp`: `System::predict` | **M1 §5.7** (섭동 40회): 붕괴 합 6 → **10** (`V1_03` 붕괴 1→7) 악화로 기각. |
| `070` | `track.jump_ratio` | `0` | `0` / `0` / `0` | `기각` | 모션모델 대비 스텝 급변 의심 포즈 게이트 (`0`=off) | `slam/system.cpp`: `System::track` | **M1 §5.7**: `2`/`3` 시험 시 리셋 폭증(`V1_03` 24→38) 및 clean `V1_02`/`V2_01` 붕괴, ATE gm ×1.66 악화로 기각. |
| `071` | `track.jump_floor` | `0.005` | `0.005` / `0.005` / `0.005` | `기본(인프라)` | `track.jump_ratio` 발동에 필요한 최소 기준 KF 중앙 깊이 대비 스텝 비율 | `slam/system.cpp`: `System::track` | `track.jump_ratio` 종속 파라미터(`jump_ratio=0`으로 비활성). |
| `072` | `track.jump_max` | `3` | `3` / `3` / `3` | `기본(인프라)` | `track.jump_ratio` 연속 의심 프레임 허용 상한 | `slam/system.cpp`: `System::track` | `track.jump_ratio` 종속 파라미터(`jump_ratio=0`으로 비활성). |
| `073` | `track.gyro_pred` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 자이로 적분으로 모션 모델 회전 예측 (`1`=on) | `slam/system_track.cpp`: `System::predict` | **M2 §6.3**: GFTT+KLT에서 `gyro_pred=0`은 섭동 50회 `V1_03`/`V2_03` 각 1회 붕괴(켬=0/0), `V2_03` 리셋 118→133으로 `1` 채택. |
| `074` | `track.gyro_gate_deg` | `0` | `0` / `0` / `0` | `기각` | 추적 회전과 자이로 적분 간 허용 오차 상한 (deg; `0`=off) | `slam/system.cpp`: `System::track` | **M2 §3**: 단안 ORB에서 `1.5°` 적용 시 `V1_03` 붕괴 2→3, 리셋 23→28 악화로 기각. |
| `075` | `track.vi_pred` | `0` | **`2`** / **`2`** / **`2`** | `채택(M7)` | `vi.init` 후 IMU 사전적분 예측 모드 (`1`=모션모델 대체, `2`=약한 프레임 prior 전용) | `slam/system_track.cpp`: `klt_track`, `predict`; `slam/system_vi.cpp`: `vi_frame_predict`, `vi_frame_update` | **M3 §12, §15, §17**: `1`+전프레임 prior는 섭동 붕괴 0→1~4. `2`+`weak=50`(`m5g`)는 섭동 리셋 263→189(−28%), clean `V2_03` 리셋 7→4로 채택. |
| `076` | `track.vi_prior_r` | `0` | **`0.5`** / **`0.5`** / **`0.5`** | `채택(M7)` | `track.vi_pred` Pose-Only IMU 사전 인자 회전 표준편차 (deg; `0`=off) | `slam/system_vi.cpp`: `vi_frame_predict`; `slam/system.h`: `vi_prior` | **M3 §15, §17**: `m3p_*.cfg`의 약한 프레임(`weak=50`) IMU 회전 prior 표준편차로 채택(`0.2°` 강결합은 기각). |
| `077` | `track.vi_prior_weak` | `0` | **`50`** / **`50`** / **`50`** | `채택(M7)` | `>0`일 때 무-prior 인라이어가 N 미만인 약한 프레임에만 IMU prior 적용 | `slam/system.cpp`: `System::finish`; `slam/system_vi.cpp`: `opt_pose` | **M3 §15, §17**: 정상 프레임의 `vi.check` 게이트 독립성을 보존하면서 약한 프레임만 구제해 붕괴 0·리셋 −28% 달성(`0`=전프레임은 기각). |
| `078` | `track.vi_prior_p` | `0.02` | `0.02` / `0.02` / `0.02` | `기본(인프라)` | `track.vi_pred` Pose-Only IMU 사전 인자 카메라 중심 위치 표준편차 (m) | `slam/system_vi.cpp`: `System::vi_frame_predict` | **M3 §15, §17**: `m5g` 약한 프레임 prior 조합의 기본 위치 표준편차(`0.01 m` 강결합은 기각). |
| `079` | `track.vi_coast_s` | `0` | **`0.6`** / **`0.6`** / **`0.6`** | `채택(M7)` | `vi.init` 후 추적 손실 시 로컬 맵 투영 복구용 IMU 포즈 전파 최대 시간 (s) | `slam/system.cpp`: `finish`, `track`; `slam/system_vi.cpp`: `vi_frame_predict`, `vi_frame_update` | **M3 §17 + M6 §3**: M3 `0.5 s` 채택 후 M6에서 20 Hz 0.5 s 암전 복귀(0.55 s) 커버를 위해 `0.6 s`로 확장. |
| `080` | `track.vi_motion_map` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | `vi.init` 후 KLT 실패 시 `track_motion_map`이 IMU 예측 포즈 사용 (`1`=on) | `slam/system.cpp`: `track`; `slam/system_track.cpp`: `track_motion_map`; `slam/system_vi.cpp`: `vi_frame_predict`, `vi_frame_update` | **M3 §17**: `m5g` 코스트/복구 패키지로 채택되어 `V2_03` 리셋 및 로봇 저질감 구간 복구율 개선. |
| `081` | `track.wheel_pred` | `0` | `0` / `0` / `0` | `실험적` | `vi.init` 후 모션 모델을 휠-자이로 추측항법으로 (`1`=on; `wheel.enable` 필요, 실패 시 등속 모델) | `slam/system_track.cpp`: `predict`, `wheel_predict`, `klt_track` | **M7 §8.16**: Robot 16 리셋 50→43, `rpe1` 8.85→8.78%, 단 `home1-3` `ate6` 0.25→0.74 m. |
| `082` | `track.vi_bg` | `0` | `0` / `0` / `0` | `기각` | 자이로 예측에 최신 KF의 IMU BA/정렬 자이로 바이어스 반영 (`1`=on) | `slam/system_async.cpp`: `System::run_kf_backend` | **M3 §11**: 섭동 100 리셋 263→267, clean `MH_02`/`05` 혼돈성 악화로 RPE gm +13%, 로봇 차이 없음으로 기각. |
| `083` | `track.gyro_bias_ema` | `0` | `0` / `0` / `0` | `기각` | 추적 회전 기반 온라인 자이로 바이어스 EMA 가중치 (`0`=off) | `slam/system_async.cpp`: `run_kf_backend`; `slam/system.cpp`: `track` | **M2 §6.4**: `0.1` 설정 시 clean ATE 0.079→0.094 m, clean `V1_03` 및 섭동 3건 붕괴 유발로 기각. |
| `084` | `track.reloc_min_inliers` | `50` | `50` / `50` / `50` | `기본(인프라)` | `track.reloc_kfs` 모드에서 재위치 수락에 필요한 로컬 맵 인라이어 수 | `slam/system_track.cpp`: `relocalize`; `slam/system.cpp`: `track` | `track.reloc_kfs=0` 비활성 경로의 기본 파라미터. |
| `085` | `track.vi_pred_stale` | `0` | `0` / `0` / `0` | `기본(인프라)` | VI 정렬 후 기준 KF에 IMU 상태가 없으면 프레임 IMU 예측(`fr_ok_`)을 끔 (`1`=on) | `slam/system_vi.cpp`: `vi_frame_update` | **M7 §8.27** (`g100`): 단독 적용 시 mono 섭동 40개 `ate6` gm ×0.98, `rpe1` ×1.009로 중립. 기본 `0`. |
| `086` | `track.coast_output` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | `State::Lost` 중 `track.vi_coast_s` 이내 프레임에 IMU 전파 포즈 출력 | `slam/system.cpp`: `System::finish`, `track` | **M6 §3 + M7 §4**: 0.5 s 암전(48회) 붕괴 1→0. M7에서 `fr_v_ <= health.max_vel` 및 변위 가드 추가 후 `MH_05` 섭동 붕괴 완전 해소. |
| `087` | `health.max_vel` | `0` | **`10.0`** / **`3.0`** / **`3.0`** | `채택(M7)` | M6 건강 게이트: VI 바디 최대 속도 (m/s; `0`=off) | `slam/system_async.cpp`: `run_kf_backend`; `slam/system.cpp`: `track` | **M6 §2–4**: 폭주 속도 조기 차단 및 M7 `coast_output` 속도 가드 기준. 드론(`10.0`)과 지상 로봇(`3.0`) 차등 적용. |
| `088` | `health.max_ba` | `0` | **`10.0`** / **`10.0`** / **`10.0`** | `채택(M7)` | M6 건강 게이트: 가속도계 바이어스 노름 상한 (m/s^2; `0`=off) | `slam/system_async.cpp`: `System::run_kf_backend` | **M6 §4**: 초기 `3.0`/`6.0`은 `V1_01`(4.98 m/s²), `V2_02`/`V2_03`(6.51/6.19 m/s²) 착지 충격에서 오탐 발생 → `10.0` 확정 채택. |
| `089` | `health.max_bg` | `0` | **`0.5`** / **`0.5`** / **`0.5`** | `채택(M7)` | M6 건강 게이트: 자이로 바이어스 노름 상한 (rad/s; `0`=off) | `slam/system_async.cpp`: `System::run_kf_backend` | **M6 §2–3**: 비정상 자이로 바이어스 발산 조기 탐지 리셋용으로 `m6_*.cfg` 채택. |
| `090` | `health.max_dp` | `0` | **`1.5`** / **`1.5`** / **`1.5`** | `채택(M7)` | M6 건강 게이트: `dt < 0.5 s`일 때 단일 프레임 최대 위치 점프 (m; `0`=off) | `slam/system.cpp`: `System::track` | **M6 §2–3 + M7 §4**: 비정상 포즈 점프 및 `coast_output` 변위 가드용으로 `m6_*.cfg` 채택. |
| `091` | `health.scale_hard` | `0` | **`0.45`** / **`0.45`** / **`0.45`** | `채택(M7)` | M6 건강 게이트: 중력과 무관한 하드 `\|log(scale/prev)\|` 급변 임계값 (`0`=off) | `slam/system_vi.cpp`: `System::vi_step` | **M6 §3.1**: `bo05` 암전 `cid_office_3` `sdrift90` 52.0%→27.2%, `ate6` 0.633→0.351 m 개선·붕괴 1→0 달성에 결정적 기여. |
| `092` | `health.max_ba_reject` | `0` | **`3`** / **`3`** / **`3`** | `채택(M7)` | M6 건강 게이트: 연속 로컬 BA 거부 시 맵 리셋 임계 횟수 (`0`=off) | `slam/system_mapping.cpp`: `System::local_mapping` | **M6 §2–3**: 로컬 BA 가드 연속 실패 상태에서의 고착 방지용으로 `m6_*.cfg` 채택. |

---

### 4.4 초기화 (`init.*` — 13개, `#093`–`#105`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `093` | `init.min_matches` | `100` | `100` / `100` / `100` | `기본(인프라)` | 2뷰 초기화에 필요한 최소 특징점 매칭 수 | `slam/system_init.cpp`: `System::initialize` | 표준 단안 2뷰 초기화 기본 임계값. |
| `094` | `init.min_tri` | `50` | `50` / `50` / `50` | `기각` | 초기화 수락에 필요한 최소 삼각측량 포인트 수 | `slam/system_init.cpp`: `initialize`, `initialize_sfm` | **M2 §6.2**: `80`/`100` 상향 시 구간 quick fail은 줄었으나 clean `MH_01` 악화, `V1_03` sdrift90 33% / 섭동 붕괴 2/10 발생으로 기본 `50` 유지. |
| `095` | `init.gyro_gate_deg` | `0` | `0` / `0` / `0` | `기각` | 2뷰 회전해와 자이로 적분 차이 상한 (deg; `0`=off) | `slam/system_init.cpp`: `initialize`, `initialize_sfm` | **M2 §6.4**: `4°` 시험 시 초기화 지연으로 득실이 없어 비적용(`0` 유지). |
| `096` | `init.multi` | `0` | `0` / `0` / `0` | `opt-in` | 다중 프레임 초기화: 2뷰 사이 중간 프레임 N개를 PnP+BA로 공동 검증 (`0`=2뷰만) | `slam/system_init.cpp`: `initialize`; `slam/system.cpp`: `reset`; `slam/system_async.cpp`: `run_kf_backend` | **M7 §8.5** (`multi=3, keep=0, par=0` + 자체 PnP/VI): EuRoC 5종 `ate6` 0.153→0.140 m(−8.5%), `rpe1` −12.5%, 리셋 8→4(qf 4→1). `MH_05` 소폭 트레이드오프로 opt-in. |
| `097` | `init.multi_min` | `2` | `2` / `2` / `2` | `기본(인프라)` | `init.multi` 시 PnP 인라이어 등록을 통과해야 하는 최소 중간 프레임 수 | `slam/system_init.cpp`: `System::initialize` | `init.multi` 하위 파라미터. |
| `098` | `init.multi_keep` | `1` | `1` / `1` / `1` | `기본(인프라)` | `init.multi` 시 중간 프레임을 초기 맵 키프레임으로 유지(`1`) 또는 검증·BA 후 제거(`0`) | `slam/system_init.cpp`: `System::initialize` | **M7 §8.5**: 시간 균등 샘플(`par=0`)에서는 `keep=0`이 권장 조합이며, `par=1, keep=1`은 `MH_05` 0.537 m+리셋 악화. |
| `099` | `init.multi_parallax` | `0` | `0` / `0` / `0` | `기각` | `init.multi` 시 시간 균등 대신 중앙 픽셀 시차 증분으로 중간 프레임 선택 (`1`=on) | `slam/system_init.cpp`: `System::initialize` | **M7 §8.5**: EuRoC `ate6` 0.191 m·7 FA, 로봇 **20 FA(6.1%)**, `MH_05` 정지 시작 퇴화 정렬(`cond=107`, `0.813 m`) 유발로 기각. |
| `100` | `init.sfm` | `0` | `0` / `0` / `0` | `opt-in` | VINS-Mono 스타일 다중 뷰 슬라이딩 윈도우 KLT SfM 초기화 (`1`=on) | `slam/system.cpp`: `System::track` | **M7 §8.6**: `vi.init_guard=1`과 결합 시 EuRoC 5종 `ate6` 0.153→0.118 m(−23.2%), 리셋 8→6, 0 FA; `cid_office_3` `sdrift90` 18.4→4.76%. 저가속 평면 로봇 회귀로 고동적 VIO opt-in. |
| `101` | `init.sfm_min_frames` | `5` | `5` / `5` / `5` | `기본(인프라)` | `init.sfm` 시도 최소 윈도우 프레임 수 (최대 `10`) | `slam/system_init.cpp`: `System::initialize_sfm` | `init.sfm` 하위 파라미터(M7 §8.6 기본 검증값 `5`). |
| `102` | `init.sfm_min_px` | `20.0` | `20.0` / `20.0` / `20.0` | `기본(인프라)` | `init.sfm` 앵커와 최신 프레임 간 최소 중앙 픽셀 시차 | `slam/system_init.cpp`: `System::initialize_sfm` | `init.sfm` 하위 파라미터(M7 §8.6 기본 검증값 `20.0`). |
| `103` | `init.sfm_max_kfs` | `5` | `5` / `5` / `5` | `기본(인프라)` | `init.sfm` 시 초기 맵으로 승격할 최대 KF 수 | `slam/system_init.cpp`: `System::initialize_sfm` | `init.sfm` 하위 파라미터(M7 §8.6 기본 검증값 `5`). |
| `104` | `init.reuse_s` | `0` | `0` / `0` / `0` | `기각` | 리셋 후 최근 S초의 KF 프레임으로 다음 초기화 시드 (`0`=off) | `slam/system.cpp`: `reset`; `slam/system_async.cpp`: `run_kf_backend` | **M2 §6.4**: M2 단안 초기화 실험에서 효과 불충분으로 비적용(`0` 유지). |
| `105` | `init.min_parallax_deg` | `1.0` | `1.0` / `1.0` / `1.0` | `기각` | 초기화 수락용 50번째로 작은 점의 최소 시차 각도 (deg) | `slam/system_init.cpp`: `initialize`, `initialize_sfm` | **M2 §6.2**: `1.5°` 상향 시험 시 초기화 지연·효용 부족으로 기본 `1.0°` 유지. |

---

### 4.5 키프레임·삼각측량·컬링·맵 (`kf.*`, `tri.*`, `fuse.*`, `cull.*`, `kfcull.*`, `map.*` — 38개, `#106`–`#143`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `106` | `map.max_desc` | `4` | `4` / `4` / `4` | `채택(M7)` | 맵 포인트당 저장할 최대 다중 시점 기술자 수 (`dev_plan 2.2`) | `slam/map.cpp`: `add_descriptor`, `replace` | **M7 §8.2–8.4**: `K=2`/`1`은 EuRoC 루프 수 절반 감소(197→110/111) 및 리셋 4→5로 기본 `4` 채택. 단 로봇 평면 주행에서는 `1`이 `loop_ms` −28%·FA 0으로 opt-in. |
| `107` | `map.desc_angle_deg` | `30` | `30` / `30` / `30` | `기본(인프라)` | 기존 기술자 대비 시점 각도 차이(deg) 초과 시 신규 기술자 추가 | `slam/map.cpp`: `add_descriptor`, `replace` | `map.max_desc` 다양성 조건의 기본 각도 임계값. |
| `108` | `map.desc_hamming` | `35` | `35` / `35` / `35` | `기본(인프라)` | 저장된 모든 기술자와의 해밍 거리가 이 값 초과 시 신규 기술자 추가 | `slam/map.cpp`: `add_descriptor`, `replace` | `map.max_desc` 다양성 조건의 기본 해밍 거리 임계값. |
| `109` | `map.replace_clean` | `0` | `0` / `0` / `0` | `기각` | `Map::replace` 시 기술자 다양성 강제 및 법선/깊이 재계산 (`TODO L94`, `1`=on) | `slam/map.cpp`: `Map::replace` | **M7 §8.1–8.4** (EuRoC 3): `V2_03` 리셋 4→6·cov 0.85→0.80 및 루프 1 FA 발생으로 기각(`0` 유지). |
| `110` | `kf.sync_mps` | `0` | `0` / `0` / `0` | `기각` | 로컬 매핑 후 새 KF의 맵점을 현재 프레임 매치에 동기화해 KLT 추적 (`1`=on) | `slam/system.cpp`: `System::track` | **M2 §6.3**: `1` 시 clean 리셋 20→35·`V1_03` 붕괴(75%), 섭동 `V2_03` 붕괴 7/10으로 기각. `0`의 1-KF 지연이 2계층 안전장치 역할. |
| `111` | `kf.min_frames` | `0` | `0` / `0` / `0` | `기각` | 연속 키프레임 간 최소 프레임 간격 | `slam/system_track.cpp`: `System::need_keyframe` | **M1 §5.4**: `2`/`3` 시험 시 EuRoC 11 리셋 5→9, `V2_01`/`V1_02` 붕괴, ATE gm 0.162→0.316 m 악화로 기각. |
| `112` | `kf.min_baseline` | `0` | `0` / `0` / `0` | `기각` | 직전 KF 대비 기선/중앙 깊이 비율이 이 미만이면 KF 생성 억제 (`0`=off) | `slam/system_track.cpp`: `System::need_keyframe` | **M1 §5.5**: `0.05`에서 clean `V1_02` 붕괴(81.6%); `0.02`에서 섭동 `V1_02` 붕괴 5→8로 기각. |
| `113` | `kf.young_kfs` | `0` | `0` / `0` / `0` | `기각` | `kf.min_frames`가 적용되기 시작하는 최소 맵 KF 수 | `slam/system_track.cpp`: `System::need_keyframe` | **M1 §5.4**: `kf.min_frames`와 함께 시험 후 전체 clean/섭동 악화로 기각. |
| `114` | `kf.weak_ratio` | `0` | `0` / `0` / `0` | `기각` | 인라이어가 기준 KF 점 × 비율 미만이면 `kf.min_frames` 우회 (`0`=off) | `slam/system_track.cpp`: `System::need_keyframe` | **M1 §5.4**: `0.5`로 `kf.min_frames`와 병행 시험 후 기각. |
| `115` | `kf.max_frames` | `20` | `20` / `20` / `20` | `기본(인프라)` | 키프레임 생성 간 최대 허용 프레임 간격 | `slam/system_track.cpp`: `klt_track`, `need_keyframe` | 정적/안정 구간에서의 기본 KF 최대 간격(`20` 프레임). |
| `116` | `kf.ref_ratio` | `0.9` | `0.9` / `0.9` / `0.9` | `기본(인프라)` | 인라이어가 기준 KF 점 × 비율 미만일 때 새 키프레임 생성 | `slam/system_track.cpp`: `System::need_keyframe` | ORB-SLAM 계열 표준 키프레임 삽입 비율(`0.9`). |
| `117` | `kf.decouple` | `0` | **`1`** / `0` / `0` | `채택(M7, EuRoC)` | KLT가 요구한 ORB 프레임이 BRIEF 재탐색(포즈 + KLT 재시드)에 성공하면 KF를 강제하지 않고 `kf.dc_*`·`kf.max_frames`로 KF 결정 (VI 정렬 뒤, `1`=on) | `slam/system.cpp`: `System::track`; `slam/system_track.cpp`: `need_keyframe_dc` | **M7 §8.28** (`g102`): 총 처리 시간 −27~−82%, KF −8~−67%. **2026-12-19 보강 (`kf.dc_max_s=0.3, kf.dc_min_cells=20`, `m7_euroc.cfg` 채택):** 클린 EuRoC 11 총 KF **`7,994→5,473` (−31.5%)**·`ate6` **`0.0868→0.0724 m` (−16.6%)**·`rpe1 3.20→3.12%`·리셋 `10→10`·붕괴 0. **섭동 25회(`5 seq×o0..o4×s1`):** 총 KF **`20,842→14,899` (−28.5%)**·리셋 **`40→38`**(run `18→16`)·붕괴 0·`rpe1 4.13→4.08%`·`rpe5 2.45→2.33%`(`ate6 0.118→0.142 m`, `V1_02` `sd 5.1→17.7%`). `UZH indoor_forward_6` 리셋 `1→0` 해소·총 시간 **`141.9→71.6 s` (−49.5%, 2.0×↑)**. |
| `118` | `kf.dc_ratio` | `0.75` | `0.75` / `0.75` / `0.75` | `기본(인프라)` | `kf.decouple`: 지역 지도 inlier < 비율 × 기준 KF 추적 점이면 KF | `slam/system_track.cpp`: `need_keyframe_dc` | M7 §8.28 시험: `0.60`은 UZH stereo `f7` 스케일 0.54로 붕괴. |
| `119` | `kf.dc_min` | `80` | `80` / `80` / `80` | `기본(인프라)` | `kf.decouple`: 지역 지도 inlier가 이 값 미만이면 KF | `slam/system_track.cpp`: `need_keyframe_dc` | M7 §8.28 시험: `150`은 UZH `f7` mono `ate6` 1.05 m로 악화. |
| `303` | `kf.dc_max_s` | `0` | **`0.3`** / `0` / `0` | `채택(M7, EuRoC)` | `kf.decouple`: 마지막 KF 이후 경과 시간이 이 값(s) 이상이면 KF (`0`=off) | `slam/system_track.cpp`: `need_keyframe_dc` | **2026-12-19**: `0.3 s` + `kf.dc_min_cells=20` 조합으로 클린 EuRoC 11 KF −31.5%·`ate6` −16.6%·리셋 `10→10`, 섭동 25 KF −28.5%·리셋 `40→38`·`rpe1`/`rpe5` 개선, `UZH forward_6` 리셋 `1→0`·시간 2.0× 단축(`m7_euroc.cfg` 채택). |
| `304` | `kf.dc_min_cells` | `0` | **`20`** / `0` / `0` | `채택(M7, EuRoC)` | `kf.decouple`: 추적 인라이어의 8×6 격자 점유 셀 수가 이 값 미만이면 KF (`0`=off, `uint64_t` 비트마스크) | `slam/system_track.cpp`: `need_keyframe_dc` | **2026-12-19**: `20` + `kf.dc_max_s=0.3` 조합으로 전진 비행·회전 시 점 군집을 감지해 `V2_03` 리셋 `5→4`·섭동 25 리셋 `40→38`·`UZH forward_6` 리셋 `1→0` 해소(`m7_euroc.cfg` 채택). |
| `120` | `tri.neighbors` | `20` | `20` / `20` / `20` | `기본(인프라)` | 신규 점 삼각측량 및 융합 시 탐색할 공시성 이웃 KF 수 | `slam/system_mapping.cpp`: `create_points`, `fuse_neighbors` | 로컬 매핑 표준 공시성 탐색 개수 `20`. |
| `121` | `fuse.max_targets` | `0` | `0` / `0` / `0` | `기각` | 새 KF와 맵점 융합할 이웃 KF 최대 수 (`0`=무제한) | `slam/system_mapping.cpp`: `System::fuse_neighbors` | **M2 §6.3, M5 §3.5**: `20`/`30` 붕괴·리셋 증가로 기각. **2026-12-19 재판정 (`m7_euroc.cfg`, 클린 EuRoC 11):** `update_covis_batch`·`kf.decouple` 이후 붕괴는 사라졌으나 `30`은 리셋 `10→11`·`ate6 0.0724→0.0796 m`·`sd 7.76→11.45%` 악화, `20`은 `fuse_ms p90` 단축(`52.25→37.94 ms`, avg −24.8% vs `30`)·리셋 `10`(run `4→3`)·`rpe1 3.12→3.07%`이나 `ate6 +3.9%`·`se3 +5.2%`·`MH_05` 리셋 `4→5`로 기본 `0` 유지. |
| `122` | `fuse.second_nbrs` | `5` | `5` / `5` / `5` | `opt-in` | `fuse_neighbors`에서 1차 공시 이웃당 탐색할 2차 공시 이웃 수 (`5`=기본) | `slam/system_mapping.cpp`: `System::fuse_neighbors` | **2026-12-18 (UZH-FPV/EuRoC A/B)**: `second_nbrs=3 + asym=1 + min_cos=0.0` 조합이 `indoor_forward_5`에서 `fuse_ms` −34%(57.6→37.9 ms)·`ATE_SE3` 0.546→0.477 m 개선했으나 EuRoC `V1_03_difficult`에서 `cov` 0.91→0.36·`rpe1` 7.03→16.23% 저하로 기본 `5` 유지(고속 밀집 FPV 전용 opt-in). |
| `123` | `fuse.asym` | `0` | `0` / `0` / `0` | `opt-in` | `fuse_neighbors` 방향 1(`kf->mps`→이웃) 투영을 1차 공시 이웃으로만 제한하고 2차 이웃은 방향 2(`cand`→`kf`)만 수행 (`0`=대칭) | `slam/system_mapping.cpp`: `System::fuse_neighbors` | **2026-12-18**: `fuse.second_nbrs=3`·`fuse.min_cos=0.0`과 병용 시 `indoor_forward_5` `fuse_ms` −34% 절감, 단 EuRoC `V1_03_difficult` 추적 저하(`cov` 0.36)로 전역 기본값은 `0` 유지. |
| `124` | `fuse.min_cos` | `-1.0` | `-1.0` / `-1.0` / `-1.0` | `opt-in` | 2차 공시 이웃 후보와 현재 KF 카메라 광축 내적 하한 (`-1`=비활성, `0.0`=90° 이내) | `slam/system_mapping.cpp`: `System::fuse_neighbors` | **2026-12-18**: 반대 방향 2차 이웃 사전 제외용 opt-in. `fuse.second_nbrs=3`·`fuse.asym=1`과 병용 시 `V1_03_difficult` 저하로 기본 `-1.0` 유지. |
| `125` | `tri.min_baseline` | `0.03` | `0.03` / `0.03` / `0.03` | `채택(M7)` | 신규 점 삼각측량 최소 (KF 쌍 기선 / 이웃 중앙 깊이) 비율 | `slam/system_mapping.cpp`: `create_points`, `local_mapping` | **M1 §5.2–5.3, §6**: `0.01` 대비 clean ATE −30%, 섭동 40회 붕괴 11→6 감축으로 코드 기본값(`0.03`) 채택. |
| `126` | `tri.starve_points` | `150` | **`0`** / **`0`** / **`0`** | `기각` | 추적 점 수가 이 미만일 때 완화된 기선(`tri.min_baseline_starved`) 허용 | `slam/system_mapping.cpp`: `System::create_points` | **M1 §5.3 vs M2 §6.1**: M1에선 유효했으나 M2 GFTT에서 `V1_03` 섭동 붕괴 8/10 주원인으로 판명되어 `m2_gftt.cfg`부터 `0` 전환 기각. |
| `127` | `tri.min_baseline_starved` | `0.01` | `0.01` / `0.01` / `0.01` | `기본(인프라)` | `tri.starve_points` 조건 발동 시 적용되는 완화된 최소 기선 비율 | `slam/system_mapping.cpp`: `System::create_points` | `tri.starve_points=0`으로 인해 M2–M7에서 미발동. |
| `128` | `tri.min_parallax_deg` | `1.0` | `1.0` / `1.0` / `1.0` | `채택(M7)` | 신규 삼각측량 포인트 최소 시차 각도 (deg) | `slam/system_mapping.cpp`: `create_points`, `local_mapping` | **M1 §5.2**: `2°`/`3°` 상향 시 `V1_03` 리셋 1→3~4 증가로 기각, 기본 `1.0°` 유지. |
| `129` | `tri.floor_z` | `0` | `0` / `0` / `0` | `opt-in` | VI 정렬 후 카메라 바닥(`cam_z - floor_z`) 아래 반사점 제거 필터 (m; `0`=off) | `slam/system_mapping.cpp`: `create_points`, `local_mapping` | **M7 §8.1, §8.3–8.4**: `0.4 m` 설정 시 `cid_office_3` `sdrift90` 18.4%→8.3% 개선, 단 루프 FA 0→4(`0.47–0.82 m`) 증가로 광택 바닥 로봇 전용 opt-in. |
| `130` | `tri.rot_comp_px` | `0` | `0` / `0` / `0` | `기각` | 회전 보상 후 삼각측량 최소 픽셀 시차 (px; `0`=off) | `slam/system_mapping.cpp`: `System::create_points` | **M7 §8.8**: `5.0 px` 시험 시 EuRoC 3 및 `cid_*`에서 비트 동일(`tri.min_baseline`이 이미 차단), `office1-4` `rpe1` 소폭 악화로 기각. |
| `131` | `tri.bearing_only` | `0` | `0` / `0` / `0` | `opt-in` | 원거리/저시차 점을 시차 확보 전까지 방위각 전용 회전 제약으로 유지 (`0`=off) | `slam/system_mapping.cpp`: `create_points`, `local_mapping`; `slam/system.cpp`: `finish` | **M7 §8.10**: 로봇 2종 `ate6`·`sdrift90` 개선(`cid` 5.5→3.2%), 단 EuRoC `V1_03` FA 4.1%·`V2_03` 리셋 4→5 악화로 평면 로봇 전용 opt-in. |
| `132` | `map.two_tier` | `0` | `0` / `0` / `0` | `opt-in` | 2계층 점 승격: 2뷰 삼각측량 점을 후보로 보류 후 다중 KF 관측 시 승격 (`0`=off) | `slam/system_mapping.cpp`: `create_points`, `local_mapping`; `slam/system.cpp`: `finish` | **M7 §8.11**: 로봇 2종 `ba_ms` −53~−71%, `cid_office_3` 리셋 1→0. 단 EuRoC `V2_03` 리셋 4→11·`sdrift90` 8.4→22.4% 악화로 저연산 로봇 opt-in. |
| `133` | `map.tier_min_obs` | `3` | `3` / `3` / `3` | `기본(인프라)` | `map.two_tier`에서 정식 `MapPoint` 승격에 필요한 최소 KF 관측 수 | `slam/system_mapping.cpp`: `System::promote_candidates` | `map.two_tier` 하위 파라미터(M7 §8.11 검증 기본값 `3`). |
| `134` | `map.tier_max_age` | `3` | `3` / `3` / `3` | `기본(인프라)` | `map.two_tier`에서 미승격 후보를 폐기하기까지의 최대 KF 경과 수 | `slam/system_mapping.cpp`: `System::promote_candidates` | `map.two_tier` 하위 파라미터(M7 §8.11 검증 기본값 `3`). |
| `135` | `cull.min_obs` | `3` | `3` / `3` / `3` | `기본(인프라)` | 맵 포인트 생성 2 KF 후 유지에 필요한 최소 관측 수 | `slam/system_mapping.cpp`: `System::cull_points` | ORB-SLAM 표준 단기 포인트 컬링 기준 `3`. |
| `136` | `cull.found_ratio` | `0.25` | `0.25` / `0.25` / `0.25` | `기본(인프라)` | 맵 포인트 최소 (`found / visible`) 관측 비율 | `slam/system_mapping.cpp`: `System::cull_points` | ORB-SLAM 표준 가시성 대비 매칭률 하한 `0.25`. |
| `137` | `cull.max_miss` | `0` | `0` / `0` / `0` | `opt-in` | M5 포인트 노후화: 가시 범위 내 N프레임 연속 미매칭 시 삭제 (`0`=off) | `slam/system_mapping.cpp`: `System::cull_points` | **M5 §3.5**: `ba.max_pts=400` 병합 시 리셋 증가로 기각. **2026-12-19 단독 재판정 (`m7_euroc.cfg`):** 클린 11은 무회귀(`rst 10→10`, `kf −4.8%`, `ate6 0.072→0.071`), 그러나 **섭동 25회**에서 리셋 **`38→43`**(run `16→17`, `V2_03 23→29`·`cov 0.84→0.82`)·`rpe1 4.08→4.18%`·`rpe5 2.33→2.50%` 악화(`ate6 0.142→0.123 m`, `MH_03 3→2`·`MH_05 7→6`·`V1_02 sd 17.7→6.4%`) → 장기/동적 환경 opt-in, 기본 `0` 유지. |
| `138` | `kfcull.redundant` | `0.9` | `0.9` / `0.9` / `0.9` | `채택(M7)` | 중복 KF 컬링: 관측 점 중 ≥3개 타 KF가 보는 비율 임계값 | `slam/system_mapping.cpp`: `System::cull_keyframes` | **M1–M7 기본값**: 표준 중복 KF 제거 정책(0.9) 유지. |
| `139` | `kfcull.cell_m` | `0` | `0` / `0` / `0` | `opt-in` | 면적 기반 KF 예산: 바닥 격자 셀 크기 (m; `0`=off) | `slam/system_mapping.cpp`: `cull_keyframes`; `slam/system.cpp`: `finish` | **M7 §8.9** (`0.5 m`): 장기 반복 3종에서 최종/피크 KF −63~−84%, `total_ms` −40~−54%, `V2_01_03 ate6` −89.9%. `cid_office_3` FA 2.6%로 장기주행 opt-in. |
| `140` | `kfcull.cell_yaw_deg` | `60` | `60` / `60` / `60` | `기본(인프라)` | 면적 기반 KF 예산: 방위각(yaw) 빈 크기 (deg) | `slam/system_mapping.cpp`: `cull_keyframes`; `slam/system.cpp`: `finish` | `kfcull.cell_m` 하위 파라미터(M7 §8.9 검증 기본값 `60°`). |
| `141` | `kfcull.cell_max` | `2` | `2` / `2` / `2` | `기본(인프라)` | 면적 기반 KF 예산: `(x, y, yaw)` 셀당 최대 유지 KF 수 | `slam/system_mapping.cpp`: `cull_keyframes`; `slam/system.cpp`: `finish` | `kfcull.cell_m` 하위 파라미터(M7 §8.9 검증 기본값 `2`). |
| `142` | `map.save` | `""` | `""` / `""` / `""` | `opt-in` | 종료 시 경량 지도 바이너리(`LSMAP001`) 저장 경로 (빈 문자열=off) | `slam/system.cpp`: `System::finish` | **M5 §3.1–3.2**: 다중 세션 지도 저장용 opt-in (`MH_01` 17 MB, `V1_01` 16 MB, `office1-1` 4.4 MB). |
| `143` | `map.load` | `""` | `""` / `""` / `""` | `opt-in` | 시작 시 재세션 재위치용 경량 지도 바이너리 로드 경로 (빈 문자열=off) | `slam/system.cpp`: `System::System` | **M5 §3.1–3.2**: `MH_01→02` `ate6` −58%, `V1_01→02` `rev_t90` −30%(교차 FA 0/41), 미겹침 `office1-1→1-2` 안전 폴백. |

---

### 4.6 Local/Global BA 및 솔버 커널 (`ba.*` — 13개, `#144`–`#156`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `144` | `ba.point` | `xyz` | `xyz` / `xyz` / `xyz` | `채택(M7)` | 로컬 BA 맵 포인트 매개변수화 (`xyz` \| `invdepth` 자유 KF host 역깊이) | `slam/kernel/ba_kernel.cpp`: `ba_eval_vis`, `ba_solve`; `slam/optimizer.cpp`: `run_ba`, `run_ba_kern` | **M1 §6, M7 §3.1**: `invdepth`는 M1 섭동 붕괴 10 vs 6, M7 EuRoC+로봇에서 GFTT 노이즈로 BA 아웃라이어 2.5×·총 연산 +23%·`cid rev_t90` 5× 악화되어 `xyz` 채택. **M7 §8.18 (g82 재판정)**: 스트리밍 Schur 이후 BA 1회 IDM은 거의 같고(`invdepth` −1~3%, 둘 다 80%+가 128 KB 초과), `invdepth`는 EuRoC 정확도가 낫지만 robot 리셋 32→56·KF +58%·DMA 트래픽 +36%라 `xyz` 유지. |
| `145` | `ba.max_free` | `15` | `15` / `15` / `15` | `채택(M7)` | 로컬 BA에서 최적화할 자유 공시성 키프레임 수 (신규 KF 제외) | `slam/optimizer.cpp`: `local_ba`; `slam/system_mapping.cpp`: `cull_keyframes` | **M1 §5.2, M7 §3.2**: `40`은 `V1_02` 붕괴 6회 악화, `10`(`m7o_cap`)은 `V1_03` 리셋 0→1 발생으로 `15` 유지. |
| `146` | `ba.max_fixed` | `20` | `20` / `20` / `20` | `채택(M7)` | 로컬 BA에서 게이지 고정용 공시성 키프레임 수 | `slam/optimizer.cpp`: `local_ba` | **M1 §8, M7 §8.2**: `40`, `10`, `15`, `8` 모두 `ate6`·리셋 악화(리셋 4→5, 루프 197→107~153) 및 IDM 실익 부재로 `20` 유지. |
| `147` | `ba.max_pts` | `0` | `0` / `0` / `0` | `기각` | 로컬 BA 포함 최대 맵 포인트 수 상한 (`0`=무제한) | `slam/optimizer.cpp`: `local_ba` | **M5 §3.5, M7 §3.2**: `400`(`V2_01_03` concat)은 리셋 5→13, `500/600`은 `V1_03` 리셋 0→1. 공간 균형은 `ba.max_pts_grid`가 대체. |
| `148` | `ba.outlier_px` | `3.0` | `3.0` / `3.0` / `3.0` | `기본(인프라)` | 로컬 BA 재투영 아웃라이어 판정 임계값 (레벨 0 px) | `slam/optimizer.cpp`: `run_ba`, `run_ba_kern` | 표준 3.0 px 기준(2차 패스 아웃라이어 제거). |
| `149` | `ba.guard_move` | `0.3` | `0.3` / `0.3` / `0.3` | `기본(인프라)` | BA 안전 가드: 1회 BA당 KF 최대 이동 / 중앙 깊이 비율 | `slam/optimizer.cpp`: `run_ba`, `run_ba_kern` | 비정상 발산 스텝 롤백 가드 기본값 `0.3`. |
| `150` | `ba.guard_rot_deg` | `10` | `10` / `10` / `10` | `기본(인프라)` | BA 안전 가드: 1회 BA당 KF 최대 회전 변화 (deg) | `slam/optimizer.cpp`: `run_ba`, `run_ba_kern` | 비정상 회전 스텝 롤백 가드 기본값 `10°`. |
| `151` | `ba.kernel` | `ceres` | **`f32`** / **`f32`** / **`f32`** | `채택(M7)` | 로컬/글로벌 BA 솔버 커널 (`ceres` \| `f64` \| `f32` \| `f32c`) | `slam/kernel/ba_kernel.cpp`: `ba_solve`; `slam/optimizer.cpp`: `run_ba`, `run_ba_kern`; `slam/system.cpp` | **M7 §3.2–3.3**: `V1_01` `ba_ms` p50 155.5→52.7 ms(3.0×), 27개 통합에서 EuRoC 2.3×·Robot 1.9× 가속, 리셋 −22%/−18%, `sim3` −10.5%/−6.6%. |
| `152` | `ba.model_stop` | `0` | **`2e-4`** / **`2e-4`** / **`2e-4`** | `채택(M7)` | 자체 BA 커널 LM 조기 종료 기준 (`pred_dec <= model_stop * cost`; `0`=off) | `slam/kernel/ba_kernel.cpp`: `ba_solve`; `slam/optimizer.cpp`: `run_ba_kern` | **M7 §3.2**: `0` 대비 `2e-4`는 반복 10.0→6.9회, `ops_ba` 116→83.6 Mops, DSP 77.8%→55.4% 절감. `1e-3`은 `V1_01` 스케일 악화로 기각. |
| `153` | `ba.max_ops` | `0` | `0` / `0` / `0` | `opt-in` | 자체 BA 커널 패스당 연산량 예산 상한 (`0`=무제한) | `slam/kernel/ba_kernel.cpp`: `ba_solve`; `slam/optimizer.cpp`: `run_ba_kern` | **M7 §3.2**: 엄격한 프레임별 연산 상한이 필요한 임베디드 DSP 환경용 opt-in. |
| `154` | `ba.cull_sigma` | `0` | `0` / `0` / `0` | `기각` | 자체 BA 커널에서 관측 ≤3개 점 중 Schur 불확실성 `sqrt(tr(Hpp^-1)) > sigma` (m) 제거 (`0`=off) | `slam/kernel/ba_kernel.cpp`: `T::backsub_apply`; `slam/optimizer.cpp`: `run_ba_kern` | **M7 §7.1**: `0.5 m` 시험 시 `V1_01` cov 0.96→0.90, `V1_03` 리셋 0→1 발생으로 기각(`0` 유지). |
| `155` | `ba.max_pts_grid` | `0` | `0` / `0` / `0` | `opt-in` | 로컬 BA 포인트 8×6 공간 균형 격자 상한 (`0`=무제한) | `slam/optimizer.cpp`: `local_ba` | **M7 §7.3** (EuRoC 4): `800`에서 `ba_ms` 63→47.6 ms·`ba_idm_kb` 202→152 KB; `600+free=12`에서 `ba_arena` 205.4 KB(<256 KB 완전 상주)·35.5 ms. **2026-12-19 (`m7_euroc.cfg`, 클린 EuRoC 11):** `800`에서 `arena_max` **`391.9→271.0 KB` (−30.9%)**이나 리셋 `10→11`·`ate6 0.0724→0.0841 m`·`rpe1 3.12→3.21%`·`sd 7.76→13.07%` → IDM 제약용 opt-in, 기본 `0` 유지. |
| `156` | `ba.dogleg` | `0` | `0` / `0` / `0` | `기각` | 자체 BA 커널 Powell Dogleg 신뢰영역 솔버 (`0`=LM) | `slam/kernel/ba_kernel.cpp`: `ba_solve`; `slam/optimizer.cpp`: `run_ba_kern` | **M7 §8.7**: `ba_ms` −25~40% 단축되나 저시차 점 고정 `mu_gn=1e-6`에서 `Hpp` 특이로 `ba_reject` 폭증(0→78), 리셋 4→42·`V2_03` cov 0.85→0.21로 기각. **M7 §8.20**: 버그 3개(분해 실패 반복, SD/혼합 모델 식, 점 스텝 비제한) 수정 후 리셋 robot 32→42·EuRoC 9→8, `rpe1` +3~5%. 같은 문제 shadow 비교에서 카메라 공간은 구조적으로 점 스텝이 반경 밖, 전체 공간(`2`, Ceres 방식)도 LM보다 꼬리 비용이 크고 분해 수 이득 3~5%뿐 → 기각 유지 (`0`=LM, `1`=카메라 공간, `2`=전체 공간). |

---

### 4.7 관성(IMU) 및 휠 오도메트리 (`imu.*`, `vi.*`, `wheel.*` — 64개, `#157`–`#220`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `157` | `vi.init` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 시각-관성 정렬: `vi.init_s`초 후 맵을 중력 정렬 및 미터 스케일 복원 (`1`=on) | `slam/system.cpp`: `finish`, `reset`, `track`; `slam/system_init.cpp`: `initialize_sfm`; `slam/system_async.cpp`: `run_kf_backend` | **M3 §5**: EuRoC 9/11에서 Sim3 스케일 0.91~1.09, 중력 1~2° 정렬 달성(`m3_euroc.cfg` 채택). |
| `158` | `vi.init_s` | `4` | `4` / `4` / `4` | `기본(인프라)` | `vi.init` 수행 전 최소 맵 경과 시간 (s, 첫 KF~현재) | `slam/system.cpp`: `track`; `slam/system_reloc.cpp`: `try_merge_submaps`, `try_reloc_prev`, `try_reloc_submap`; `slam/system_vi.cpp`: `vi_step` | 가속도 여기(excitation) 확보를 위한 기본 4초 대기 창. |
| `159` | `vi.min_kfs` | `10` | `10` / `10` / `10` | `기본(인프라)` | `vi.init` 수행에 필요한 최소 키프레임 수 | `slam/system_vi.cpp`: `System::vi_step` | 관성 정렬 선형시스템 과소결정 방지를 위한 최소 KF 하한 `10`. |
| `160` | `vi.max_g_ratio_err` | `0.1` | `0.1` / `0.1` / `0.1` | `기본(인프라)` | 비제약 정렬의 `\|G\| / 9.81`이 `1 ± tol` 이내일 때만 수락 | `slam/system_vi.cpp`: `vi_step`; `slam/vi_init.cpp`: `vi_init_align` | 초기 정렬 중력 크기 건전성 검사 기본값 `0.1`. |
| `161` | `vi.check_s` | `0` | **`5`** / **`5`** / **`5`** | `채택(M7)` | `vi.init` 후 매 N초마다 최근 KF 관성 정렬 상태 주기 점검 (`0`=off) | `slam/system.cpp`: `track`; `slam/system_reloc.cpp`: `try_merge_submaps`, `try_reloc_prev`, `try_reloc_submap`; `slam/system_vi.cpp`: `vi_apply`, `vi_step` | **M3 §6, §8**: `vi.gate`와 `vi.realign`의 입력 점검 주기(`5 s`)로 `m3_euroc.cfg` 채택. |
| `162` | `vi.check_window` | `10` | `10` / `10` / `10` | `기본(인프라)` | `vi.check_s` 점검에 사용할 최근 키프레임 시간 창 (s) | `slam/system.cpp`: `track`; `slam/system_vi.cpp`: `vi_step` | 10초 슬라이딩 점검 윈도우 기본값. |
| `163` | `vi.check_max_kfs` | `30` | `30` / `30` / `30` | `기본(인프라)` | 일반 `vi.check_s` 10초 창 KF 수 상한 — 초과 시 시작/끝 유지 균등 서브샘플링 (`0`=무제한) | `slam/system_vi.cpp`: `System::vi_step` | **2026-12-18 (UZH-FPV `indoor_forward_5`)**: 고속 비행 시 10초 창 KF가 70~105개로 늘어 밀집 `JacobiSVD`($O(n^3)$)가 최대 1,793 ms 스파이크를 유발하던 문제 해결. `30` 상한 적용 시 `vi_ms` 최대 1,793→130–189 ms(−89%, ~9×) 절감, `vi check` 스케일·중력 동등(`scale 1.0903→1.0922`, `gravity 0.50°→0.52°`). |
| `164` | `vi.ba` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | `vi.init` 후 로컬 BA에 IMU 사전적분 인자(속도, 공유 바이어스) 통합 (`1`=on) | `slam/system_reloc.cpp`: `finish_reloc_prev`; `slam/system_mapping.cpp`: `local_mapping`; `slam/system.cpp`: `track` | **M3 §7**: 섭동 100 리셋 366→271(`V1_03` 75→18), clean `V1_03` 리셋 3→0, 붕괴 0 달성으로 채택. |
| `165` | `vi.ba_max_dt` | `1.0` | `1.0` / `1.0` / `1.0` | `기본(인프라)` | `vi.ba`에서 IMU 인자를 연결할 최대 KF 시간 간격 (s) | `slam/optimizer.cpp`: `run_ba`, `run_ba_kern`; `slam/system.cpp` | 장시간 암전/저프레임률 구간에서 노이즈 누적 방지 상한 `1.0 s`. **주의(M7 §8.27):** 이 간격을 넘으면 `vi_propagate`가 IMU 체인을 끊고 리셋 전까지 VI BA가 사실상 꺼진다. |
| `166` | `vi.gap_propagate` | `0` | `0` / `0` / `0` | `실험적` | KF 간격이 `vi.ba_max_dt`를 넘어도 `has_imu` 체인 유지 (`0`=체인 단절+이벤트 로그, `1`=간격 너머 IMU 적분 전파, `2`=시각 포즈 차 `Δp/Δt` 속도 재초기화+`ba`/`bg` 승계; 간격 자체의 IMU 인자는 미생성) | `slam/system_vi.cpp`: `vi_propagate` | **M7 §8.27** (`g100`): `1`은 mono 섭동 `MH_03`/`MH_05` 40개 `ate6` gm ×1.32, `rpe1` ×1.21 악화. **2026-12-19 (`9186b66`)**: `2`+`vi.ba_acc_dt_k=5.0` 추가 검증 — `ba_imu==0` 비율 `49.8%→0.2%`, `MH_03`/`MH_05`/`V1_02` 30회 `gp2` 단독은 리셋 `14→12`·`sdrift90_max 6.55→5.57%`이나 이동 오차 상승(`ate6 +29.9%`). `gp2+dt5`는 클린 EuRoC 11 `ate6 0.0868→0.0716 m` (−17.5%, `MH_02 0.167→0.039`, `V1_03 0.226→0.134`), 섭동 25 `rpe1 4.13→3.99%`·`rpe5 2.45→2.40%`이나 저조도 `MH_04`/`MH_05` 클린 RPE 악화(`3.5~4.0%→6.4%`)·`V2_03` 섭동 리셋 `25→27`로 기본 `0` 유지. |
| `167` | `vi.imu_keep_s` | `15` | `15` / `15` / `15` | `기본(인프라)` | `vi.init` 이후 메모리에 유지할 최근 IMU 샘플 버퍼 시간 (s) | `slam/system.cpp`: `System::track` | `vi.check_window`(10 s) 및 루프/재위치 마진을 덮는 `15 s` 버퍼. |
| `168` | `vi.realign` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 안정적으로 신뢰된 `vi.check_s` 정렬 해를 전체 맵에 반영 (스케일, 중력, 속도, 바이어스) | `slam/system_vi.cpp`: `System::vi_step` | **M3 §8, §14**: 초기 정렬 오차를 교정해 `MH_01` 0.508→0.095 m(acc_k=5 시 0.421→0.046 m), `MH_02` 0.279→0.124 m 개선으로 채택. |
| `169` | `vi.realign_min` | `0.08` | `0.08` / `0.08` / `0.08` | `기본(인프라)` | `vi.realign` 불필요 판정 최소 `\|log scale\|` (점검 노이즈 p90 `0.054` 회피) | `slam/system_vi.cpp`: `System::vi_step` | 불필요한 잦은 전역 스케일 재조정 방지 데드밴드 `0.08`. |
| `170` | `vi.realign_agree` | `0.05` | `0.05` / `0.05` / `0.05` | `기본(인프라)` | `vi.realign` 연속 두 점검의 `\|log scale\|` 일치 허용 오차 | `slam/system_vi.cpp`: `System::vi_step` | 일관된 스케일 드리프트일 때만 재정렬하도록 검증하는 기본값 `0.05`. |
| `171` | `vi.realign_keep_g` | `0` | `0` / `0` / `0` | `기각` | `vi.realign` 시 기존 중력 유지 후 속도·스케일만 재해석 (`1`=on, `2`=일치 조건부) | `slam/system_vi.cpp`: `System::vi_step` | **M3 §13**: EuRoC `MH_02` 개선되나 섭동 `MH_05`·로봇 악화로 보류. **2026-12-19 (`m7_euroc.cfg`)**: 거부 시 `vi_last_check_`/`vi_prev_check_` 무조건 초기화 버그(`if (applied)`) 수정 후 클린 4종(`kg2`: `rpe1 −6.2%`, `rpe5 −8.6%`, `cov +0.012`, `V2_01` 리셋 방지) 확인했으나, **섭동 25회**에서 `rpe1 4.08→4.27%`·`rpe5 2.33→2.51%`·`ate6 0.142→0.154 m`(`MH_05 0.219→0.332 m`) 악화로 기본 `0` 유지. |
| `172` | `vi.realign_grav` | `5` | `5` / `5` / `5` | `기각` | `vi.realign` 허용 최대 점검 중력 오차 (deg) | `slam/system_vi.cpp`: `System::vi_step` | **M3 §14**: `2°` 축소 시 재정렬 지연으로 EuRoC `MH_02` 0.124→0.238 m 악화되어 기본 `5°` 유지. |
| `173` | `vi.static` | `0` | `0` / **`1`** / **`1`** | `채택(로봇)` | 정지 초기 구간에서 IMU 평균으로 중력·자이로 바이어스 추정 (`1`=on) | `slam/system_init.cpp`: `initialize`, `initialize_sfm`; `slam/system_vi.cpp`: `vi_step` | **M3 §9**: 드론 EuRoC은 진동·혼재 결과로 `0`. 로봇 16개에서는 정지 시작 4개 시퀀스 작용해 리셋 48→44, `cafe1-2` 0.268→0.219 m로 채택. |
| `174` | `vi.static_px` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | `vi.static` 정지 판정 기준 트랙 변위 상한 (px; EuRoC 모터 가동 정지 ~1.4 px) | `slam/system_init.cpp`: `initialize`, `initialize_sfm` | `vi.static` 하위 파라미터. |
| `175` | `vi.static_min_s` | `0.5` | `0.5` / `0.5` / `0.5` | `기본(인프라)` | `vi.static` 평균 추정에 사용할 최단 정지 구간 (s) | `slam/system_vi.cpp`: `System::vi_step` | `vi.static` 하위 파라미터. |
| `176` | `vi.ba_acc_k` | `15` | **`5`** / **`5`** / **`5`** | `채택(M7)` | `vi.ba` 가속도계 백색잡음 배율 (EuRoC 데이터시트 `2.0e-3` 기준) | `slam/system_mapping.cpp`: `System::local_mapping` | **M3 §9**: `15`→`5` 축소 시 섭동 100 리셋 279→263, 최악 ATE `MH_05` 1.23→0.49 m, 로봇 16 평균 0.199→0.169 m 개선으로 채택. |
| `302` | `vi.ba_acc_dt_k` | `0` | `0` / `0` / `0` | `opt-in` | `vi.ba` IMU 인자별 `dt` 비례 가속도계 잡음 완화 (`acc_n *= 1 + k * dt`; `0`=off) | `slam/optimizer.h`, `slam/optimizer.cpp`: `run_ba`, `run_ba_kern`; `slam/system_mapping.cpp`: `local_mapping` | **2026-12-19 (`9186b66`)**: `vi.gap_propagate=2`와 병용(`k=5.0`) 시 상시 `acc_k=15/30` 대비 `MH_05` `ate6` 악화 대폭 완화(`0.304→0.229 m`), `V1_02` 전 지표 개선(`sdrift90_max 5.08→1.70%`), 클린 EuRoC 11 `ate6` −17.5%. 단 저조도 `MH_04`/`MH_05` 클린 RPE 악화·`V2_03` 섭동 리셋 `25→27`로 기본 `0` 유지. |
| `177` | `vi.ba_gyr_k` | `7` | `7` / `7` / `7` | `기본(인프라)` | `vi.ba` 자이로 백색잡음 배율 (EuRoC 데이터시트 `1.6968e-4` 기준) | `slam/system_mapping.cpp`: `System::local_mapping` | 기본 관성 인자 자이로 잡음 배율 `7` 유지. |
| `178` | `vi.ba_fixed_max` | `-1` | `-1` / `-1` / `-1` | `기각` | `vi.ba` 시 `local_ba` 고정 KF 수 상한 (`-1`=`ba.max_fixed`, `1`=게이지 앵커만) | `slam/optimizer.cpp`: `local_ba`; `slam/system_mapping.cpp`: `local_mapping` | **M5 §3.3, §3.6**: `1` 설정 시 `cid_office_3` `ate6` 1.106→0.329 m이나 로봇 16 전체 `ate6` +80.6%·`sdrift90` +89.8% 폭증으로 기각. **M7 §8.21** 재판정(휠 프리셋, `1`/`5`): `1`은 robot `rpe1` +14%·리셋 32→44, `5`는 robot 중립·리셋 +12, EuRoC 이득은 소수 seq 편차. `ba_ms` −0~15%, IDM 변화 없음 → 기각 유지. |
| `179` | `vi.init_ba_prior` | `0` | `0` / `0` / `0` | `기각` | `vi_init_align` 가속도계 바이어스 추정 시 MAP 사전 표준편차 (`0`=off; `estimate_ba` 조건상 `vi check`/`vi realign`에서만 적용) | `slam/system_vi.cpp`: `vi_step`; `slam/vi_init.cpp`: `vi_init_align` | **2026-12-19 (`m7_euroc.cfg`, 4종×`{1.0, 0.5, 0.2}`):** `MH_04` 리셋 `1→0`·`V2_03` `cov 0.84→0.89`·`rpe1 4.10→3.55%` 개선, `MH_05` 바이트 동일. 단 `MH_02` `ate6` 3~4.7× 악화(`0.0255→0.0808~0.1191 m`), 4종 `ate6` `0.102→0.146 m`(+43%)로 기본 `0` 유지. |
| `180` | `vi.zupt` | `0` | `0` / **`1`** / **`1`** | `채택(로봇)` | ZUPT: 정지 판정 시 불필요 KF 억제 + 0-속도 사전 인자 부여 (필요: `vi.ba`) | `slam/system_track.cpp`: `klt_track`; `slam/system_mapping.cpp`: `local_mapping`; `slam/system.cpp`: `track` | **M3 §9 vs M5 §3.4**: 구형 시각 ZUPT는 저속 오판(`cid_office_3` 0.224→0.731 m) 기각; M5 IMU 조건 결합 ZUPT가 로봇 16 `rpe1_t50` −6.2%·`office1-7` 0.065→0.024 m로 채택(EuRoC `0`). |
| `181` | `vi.zupt_px` | `0.3` | `0.3` / `0.3` / `0.3` | `기본(인프라)` | `vi.zupt` 정지 판정 프레임당 KLT 흐름 임계값 (px) | `slam/system_track.cpp`: `System::klt_track` | M5 재설계 ZUPT의 시각 정지 기준 `0.3 px`. |
| `182` | `vi.zupt_q` | `0.5` | `0.5` / **`0.9`** / **`0.9`** | `채택(로봇)` | `vi.zupt_px`와 비교할 KLT 흐름 분위수 (`0.5`=중앙값, `0.9`=상위 90%) | `slam/system_track.cpp`: `System::klt_track` | **M5 §3.4**: 동적 객체 일부 포함 환경에서도 정지 오판 방지용 `0.9` 채택(`m5_robot.cfg`). |
| `183` | `vi.zupt_s` | `0.3` | `0.3` / `0.3` / `0.3` | `기본(인프라)` | `vi.zupt` 정지 조건이 연속 유지되어야 하는 최소 시간 (s) | `slam/system_track.cpp`: `System::klt_track` | ZUPT 최소 정지 유지 시간 `0.3 s`. |
| `184` | `vi.zupt_sigma` | `0.01` | `0.01` / **`0.1`** / **`0.1`** | `채택(로봇)` | `vi.zupt` 0-속도 사전 인자 표준편차 (m/s) | `slam/kernel/ba_kernel.cpp`: `cost`, `factor_dogleg`, `solve_streaming`; `slam/optimizer.cpp`; `slam/system.cpp` | **M5 §3.4**: 과강결합 방지를 위해 `0.01`에서 약결합 `0.1 m/s`로 완화 채택(`m5_robot.cfg`). |
| `185` | `vi.zupt_acc_std` | `0` | `0` / **`0.05`** / **`0.05`** | `채택(로봇)` | `vi.zupt` 최근 창 축별 가속도 표준편차 상한 (m/s^2; `0`=off) | `slam/system_track.cpp`: `System::klt_track` | **M5 §3.4**: 구형 ZUPT의 저속 주행 오판(`cid_office_3` 스케일 점프 3회) 완전 차단을 위해 `0.05` 채택. |
| `186` | `vi.zupt_gyr_max` | `0` | `0` / **`0.03`** / **`0.03`** | `채택(로봇)` | `vi.zupt` 최근 창 자이로 노름 상한 (rad/s; `0`=off) | `slam/system_track.cpp`: `System::klt_track` | **M5 §3.4**: 제자리 회전·저속 주행 중 ZUPT 오작동 방지용 `0.03 rad/s` 채택. |
| `187` | `vi.zupt_huber` | `0` | `0` / **`3.0`** / **`3.0`** | `채택(로봇)` | `vi.zupt` `ZeroVelCost` Huber 손실 임계값 (`0`=off) | `slam/kernel/ba_kernel.cpp`: `cost`, `solve_streaming`; `slam/optimizer.cpp`; `slam/system.cpp` | **M5 §3.4**: 미세 진동/출발 경계 아웃라이어 완화용 `3.0` 채택(`m5_robot.cfg`). |
| `188` | `vi.gate` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | `vi.check_s` 기반 건강 게이트: 스케일 급변 또는 음수 전환 시 맵 리셋 (`1`=on) | `slam/system_vi.cpp`: `System::vi_step` | **M3 §6**: 섭동 100회 붕괴 **2 → 0**(기준 1→0) 완전 해소, 오탐 1건으로 `m3_euroc.cfg` 채택. |
| `189` | `vi.gate_jump` | `0.3` | `0.3` / `0.3` / `0.3` | `기본(인프라)` | `vi.gate` 연속 점검 간 `\|log(scale_ratio)\|` 허용 상한 | `slam/system_vi.cpp`: `System::vi_step` | `vi.gate` 기본 스케일 급변 허용치 `0.3`. |
| `190` | `vi.gate_grav` | `10` | `10` / `10` / `10` | `기본(인프라)` | `vi.gate` 시 중력 오차가 이 값(deg) 초과 점검은 비신뢰(저여기 바이어스 교환 회피) | `slam/system_vi.cpp`: `System::vi_step` | `vi.gate` 중력 일관성 필터 기본값 `10°`. |
| `191` | `vi.init_guard` | `0` | `0` / `0` / `0` | `opt-in` | `vi.init` 시 유효 IMU 이동 스팬 ≥ `vi.init_s` 및 조건수(`vi.init_max_cond`) 요구 (`1`=on) | `slam/system_vi.cpp`: `System::vi_step` | **M7 §8.6**: `init.multi`의 `MH_05` 퇴화 0.5 s 정렬 차단(`ate6` 0.813→0.265 m), `init.sfm=1`과 조합 시 EuRoC 최고 성능. `office1-4` 편향으로 고동적 VIO opt-in. |
| `192` | `vi.init_max_cond` | `80` | `80` / `80` / `80` | `기본(인프라)` | `vi.init_guard`에서 `2*vi.init_s` 타임아웃 전 허용하는 최대 조건수 | `slam/system_vi.cpp`: `System::vi_step` | `vi.init_guard` 하위 파라미터(M7 §8.6 검증 기본값 `80`). |
| `193` | `vi.init_excite` | `0` | `0` / `0` / `0` | `실험적` | 지도 나이 `vi.init_s` 전에 움직임(KF 구간 평균 가속도 표준편차, 시차)이 충분하면 이른 VI 정렬을 시도하고 `rot_rms ≤ 1°`·상대 `scale_sig ≤ vi.init_excite_sig`일 때만 받음. `vi.init_s`부터는 기본 경로 (`1`=on) | `slam/system_vi.cpp`: `System::vi_step` | **M7 §8.14** (`g77`) 기각 사유(로봇 리셋·스케일 발산, 섭동 붕괴)는 창 길이 하한 없음(0.6 s 창 초기화)과 출구 없는 거부 루프 두 결함. **M7 §8.22** (`g90`) 수정 후: EuRoC 11 `rpe1` −15%(대부분 `MH_01`·`MH_02`), 섭동 100 붕괴 0·`rpe1` +4%, robot `rpe5` +9%·리셋 32→40 → 기본 off. |
| `194` | `vi.init_excite_min_s` | `1.5` | `1.5` / `1.5` / `1.5` | `실험적` | `vi.init_excite`: 이른 시도의 최소 KF 창 길이 (s) | `slam/system_vi.cpp`: `System::vi_step` | M7 §8.22. |
| `195` | `vi.init_excite_sig` | `0.05` | `0.05` / `0.05` / `0.05` | `실험적` | `vi.init_excite`: 이른 시도의 스케일 상대 표준편차 상한 (`0`=off; 휠 스케일이 있으면 적용 안 함) | `slam/system_vi.cpp`: `System::vi_step` | M7 §8.22 (§8.14: `MH_01` 2.6%, 로봇 9~38%). |
| `196` | `vi.init_sig` | `0` | `0` / `0` / `0` | `실험적` | `vi.init_s` 대신 창 ≥ `vi.init_sig_min_s`부터 KF마다 정렬해 스케일 상대 표준편차 ≤ 이 값·`rot_rms ≤ 1°`이면 수락, 지도 나이 `vi.init_sig_max_s`부터 무조건. 휠 스케일 창은 `vi.init_s` (`0`=off) | `slam/system_vi.cpp`: `System::vi_step` | **M7 §8.23** (`g91`): `0.05`에서 EuRoC `rpe1` −16%(`MH_01`·`MH_02`만), robot 바이트 동일, 섭동 `rpe1` +2%·`V1_02` +31%. 1.5 s 창 `scale_sig` 1.7%에서 스케일 13배 오답 → 4 s 기본 유지. |
| `197` | `vi.init_sig_min_s` | `1.5` | `1.5` / `1.5` / `1.5` | `실험적` | `vi.init_sig`: 최소 KF 창 길이 (s) | `slam/system_vi.cpp`: `System::vi_step` | M7 §8.23. |
| `198` | `vi.init_sig_max_s` | `10` | `10` / `10` / `10` | `실험적` | `vi.init_sig`: 이 지도 나이(s)부터 성공한 정렬을 무조건 수락 | `slam/system_vi.cpp`: `System::vi_step` | M7 §8.23: `4`이면 EuRoC clean이 `vi.init_excite=1`과 바이트 동일. |
| `199` | `vi.init_min_acc` | `0.08` | `0.08` / `0.08` / `0.08` | `기각` | `vi.init_excite`: KF 구간 평균 가속도의 표준편차 하한 (m/s²) | `slam/system_vi.cpp`: `System::vi_step` | 로봇 실측 0.08~0.13 m/s². `0.25`에서는 로봇이 한 번도 통과하지 못함(M7 §8.14 파일럿). |
| `200` | `vi.init_min_par_deg` | `3.0` | `3.0` / `3.0` / `3.0` | `기각` | `vi.init_excite`: 창 첫 KF와 이후 KF가 공유한 점의 시선 시차 중앙값 하한 (deg) | `slam/system_vi.cpp`: `System::vi_step` | `vi.init_excite` 하위 파라미터. |
| `201` | `vi.init_agree` | `0` | `0` / `0` / `0` | `기각` | `vi.init_excite`: 최신 KF를 뺀 창과의 스케일 `\|log\|` 일치 허용치 (`0`=off) | `slam/system_vi.cpp`: `System::vi_step` | **M7 §8.14** 파일럿(`0.05`): `MH_01` 0.060→0.134 m·리셋 +1, `V1_01` 0.035→0.085 m 악화. 스케일 자체 일관성은 판별력 없음. |
| `202` | `vi.scale_prov` | `0` | `0` / `0` / `0` | `실험적` | 잠정 스케일: 초기 정렬의 스케일 상대 표준편차가 `vi.scale_prov_sig`보다 크면 잠정으로 두고, `vi.check_s`마다 초기화 이후 전체 KF로 누적 정렬해 연속 두 점검이 일치하면 재정렬, 확정 전에는 스케일 급변 리셋 안 함 (`1`=on) | `slam/system_vi.cpp`: `System::vi_step`; `slam/vi_init.cpp`: `scale_sig` | **M7 §8.14** (`run_seq_g79` 파일럿 10): `cid_office_3` 잘못된 초기 스케일 2.23 감지·리셋 1→0, `home1-1` `rpe1` 11.8→9.0%. 단 `home1-3`은 주행 중 지도 스케일 드리프트(누적 스케일 1.00→1.74)를 전역 스케일 하나로 맞춰 `rpe5` 21.8→28.5%, `cid_apartment1_3` `rpe5` 7.5→13.1% 악화. 정속 로봇의 주 문제는 초기 스케일이 아니라 주행 중 드리프트 → 판정 세트 생략, 휠 결합 우선. |
| `203` | `vi.scale_prov_sig` | `0.05` | `0.05` / `0.05` / `0.05` | `실험적` | `vi.scale_prov`: 초기 정렬 스케일 상대 표준편차(잔차 분산 × `(MᵀM)⁻¹`) 잠정 판정 문턱 | `slam/system_vi.cpp`: `System::vi_step` | 초기 정렬에서는 판별력 있음(`MH_01` 2.6%, 로봇 9~38%). 누적 점검의 값은 실제 오차를 과소평가(0.5~2%)하여 확정 기준으로는 쓰지 않음. |
| `204` | `vi.scale_prov_agree` | `0.03` | `0.03` / `0.03` / `0.03` | `실험적` | `vi.scale_prov`: 연속 누적 점검 스케일 `\|log\|` 일치 허용치 (재정렬·확정 조건) | `slam/system_vi.cpp`: `System::vi_step` | `run_seq_g78`의 단일 점검 재정렬은 `V1_01` `rpe1` 1.07→3.36% 악화 → 연속 일치 조건으로 해소(1.06%). |
| `205` | `vi.scale_prov_min_s` | `20` | `20` / `20` / `20` | `실험적` | `vi.scale_prov`: 확정에 필요한 누적 창 길이 (s) | `slam/system_vi.cpp`: `System::vi_step` | `vi.scale_prov` 하위 파라미터. |
| `206` | `vi.scale_prov_max_s` | `60` | `60` / `60` / `60` | `실험적` | `vi.scale_prov`: 이 시간이 지나면 수렴과 무관하게 확정 (s) | `slam/system_vi.cpp`: `System::vi_step` | `vi.scale_prov` 하위 파라미터. |
| `207` | `vi.scale_prov_kfs` | `40` | `40` / `40` / `40` | `실험적` | `vi.scale_prov`: 누적 정렬에 쓰는 KF 수 (균등 추출) | `slam/system_vi.cpp`: `System::vi_step` | 누적 정렬 비용 상한. |
| `208` | `vi.check_ba` | `1` | `1` / `1` / `1` | `기본(인프라)` | `vi.check_s` 점검 시 가속도계 바이어스(`b_a`) 공동 추정 여부 | `slam/system_vi.cpp`: `System::vi_step` | 주기적 정렬 점검의 기본 `b_a` 추정 활성화(`1`). |
| `209` | `wheel.enable` | `0` | `0` / `0` / **`1`** | `채택(휠)` | 지상 로봇 휠 오도메트리 약결합(속도/비홀로노믹/초기 스케일) 활성화 (`1`=on) | `slam/system.cpp`: `finish`, `track`; `slam/system_mapping.cpp`: `local_mapping`; `slam/system_vi.cpp`: `vi_step` | **M5 §3.6**: 로봇 16개 `sim3 ate6` −6.0%, 루프 FA **0/275(0.0%)**, `cid_office_3 ate6` 0.237→0.163 m(−31%), `rev_t90` −74% 달성. |
| `210` | `wheel.sigma_v` | `0.05` | `0.05` / `0.05` / **`0.15`** | `채택(휠)` | 휠 전진 속도 인자 표준편차 (m/s) | `slam/kernel/ba_kernel.cpp`: `cost`, `factor_dogleg`, `solve_streaming`, `ba_eval_wheel`; `slam/optimizer.cpp`; `slam/system.cpp` | **M5 §3.6**: `0.05` 강결합은 `home1-3 ate6` 0.350→0.742 m 악화로 기각; `0.15` 약결합이 `m7_robot_wheel.cfg` 채택. |
| `211` | `wheel.sigma_nh` | `0.05` | `0.05` / `0.05` / **`0.15`** | `채택(휠)` | 휠 비홀로노믹 제약(`vy, vz ≈ 0`) 표준편차 (m/s) | `slam/kernel/ba_kernel.cpp`: `cost`, `factor_dogleg`, `solve_streaming`, `ba_eval_wheel`; `slam/optimizer.cpp`; `slam/system.cpp` | **M5 §3.6**: `0.05` 강결합 기각, 약결합 `0.15 m/s` 채택(`m5_robot_wheel.cfg`). |
| `212` | `wheel.huber` | `2.0` | `2.0` / `2.0` / `2.0` | `채택(휠)` | `WheelVelCost` Huber 손실 임계값 (`0`=off) | `slam/optimizer.cpp`: `run_ba`, `run_ba_kern`; `slam/system_mapping.cpp`: `local_mapping` | **M5 §3.6**: 미끄러짐/노이즈 완화용 약결합(`m5_w_soft`) 표준 `2.0` 유지. |
| `213` | `wheel.slip_w` | `0.3` | `0.3` / `0.3` / `0.3` | `채택(휠)` | 슬립/리프트 거부 임계값: `\|wz_wheel - wz_imu\|` 상한 (rad/s; `0`=off) | `slam/system.cpp`: `System::track` | **M5 §3.6**: 휠-자이로 각속도 불일치 시 휠 인자 차단(`0.3 rad/s`). |
| `214` | `wheel.slip_v` | `0.5` | `0.5` / `0.5` / `0.5` | `채택(휠)` | 슬립 거부 임계값: `\|v_est_x - v_wheel_x\|` 상한 (m/s; `0`=off) | `slam/system.cpp`: `System::track` | **M5 §3.6**: 추정 속도 대비 휠 속도 이상치 차단(`0.5 m/s`). |
| `215` | `wheel.init` | `1` | `1` / `1` / `1` | `채택(휠)` | `vi_init` 시 휠 적분 거리로 즉시 미터 스케일 보정 (`1`=on) | `slam/system_vi.cpp`: `System::vi_step` | **M5 §3.6**: 저가속 평면 로봇의 초기 스케일 불관측성 해소(`wheel.enable=1` 시 활성). |
| `216` | `wheel.calib_scale` | `0` | `0` / `0` / `0` | `기각` | 저주파 온라인 바퀴 반경 스케일 EMA 보정 (`1`=on) | `slam/system_mapping.cpp`: `System::local_mapping` | **M5 §3.6**에서 채택(`m5`/`m6_robot_wheel.cfg`는 `1`). **M7 §8.17** (`g82`): BA 속도 기준 보정이 시각 스케일 드리프트를 따라가 휠 스케일 1.00→0.91, 휠/GT 0.94 (끄면 0.99). `m7_robot_wheel.cfg`에서 `0`: Robot 16 `rpe5` 5.47→4.99%, 리셋 50→32, \|log s\| 0.056→0.045. |
| `217` | `wheel.rel` | `0` | `0` / `0` / `0` | `실험적` | IMU 연결 KF 쌍의 휠-자이로 추측항법 상대 위치를 local BA 인자로 (`1`=on; `wheel.enable` 필요, 커널 BA 전용) | `slam/imu.h`: `wheel_gyro_delta`; `slam/optimizer.cpp`: `run_ba_kern`; `slam/kernel/ba_kernel.cpp`: `wrel` | **M7 §8.16**: Robot 16 `rpe1` 8.85→9.06%, 리셋 50→48. 단독으로는 개선 없음. |
| `218` | `wheel.rel_sigma0` | `0.02` | `0.02` / `0.02` / `0.02` | `실험적` | `wheel.rel` 위치 표준편차 상수항 (m) | `slam/optimizer.cpp`: `run_ba_kern` | **M7 §8.16**: 스윕 미실시. |
| `219` | `wheel.rel_sigma_k` | `0.03` | `0.03` / `0.03` / `0.03` | `실험적` | `wheel.rel` 위치 표준편차의 경로 길이 비례항 | `slam/optimizer.cpp`: `run_ba_kern` | **M7 §8.16**: 스윕 미실시. |
| `220` | `imu.td` | `auto` | `auto` / `auto` / `auto` | `채택(M7)` | 카메라–IMU 시간 오프셋 (`t_imu = t_cam + td` s; `auto`=EuRoC `0`, OpenLORIS T265 `0.0071`) | `apps/run_seq.cpp`: `main`; `slam/dataset.cpp`: `Sequence::open_single` | **M3 §2**: OpenLORIS T265 10개에서 6.3~7.9 ms(중앙 7.1 ms) 검출. `home1-4` `sdrift90` 48%→15%, EuRoC는 0으로 바이트 동일. |

---

### 4.8 재위치·루프 클로저·Pose Graph·서브맵 (`reloc.*`, `loop.*`, `pg.*`, `submap.*` — 52개, `#221`–`#272`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `221` | `reloc.pnp_kernel` | `opencv` | **`own`** / **`own`** / **`own`** | `채택(M7)` | 6-DoF 재위치 PnP RANSAC 커널 (`opencv` \| `own` Lambda Twist P3P + MSAC) | `slam/kernel/pnp_kernel.cpp`: `pnp_ransac_6dof`; `slam/system.cpp` (7개 함수) | **M7 §7.2**: OpenCV `solvePnPRansac` 완전 대체 후 27개 풀스택 통합에서 FA 0·정확도 향상으로 채택. |
| `222` | `reloc.prev` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 리셋 시 직전 맵 동결 후 MIH+PnP로 재위치 (`0`=off, `1`=`NotInit` 중, `2`=`vi.init` 전 KF 포함) | `slam/system.cpp`: `System`, `finish`, `reset`, `track` | **M4 §3**: `1` 적용 시 섭동 100 리셋 189→149(−21.2%), 로봇 `cid_apartment1_3` cov 0.66→0.72. `2`는 `cid_apartment1_3` ATE 0.299→0.526 m 악화로 기각. |
| `223` | `reloc.lost` | `0` | **`2`** / `0` / `0` | `채택(M7, EuRoC)` | `State::Lost` 중 리셋 전 현재 맵에 대해 MIH+PnP 재위치 시도 (`1`=on, `2`=`vi.init` 뒤에만) | `slam/system_reloc.cpp`: `System::try_reloc_lost`; `slam/system.cpp`: `track` | **M4 §3**: 4-DoF PG 전 과거 KF 점프로 `V2_03` sdrift90 28.1%, `cid_apartment1_3` 64.1% 붕괴·BA 거부 20회로 기각. **M7 §8.24** (`g91`/`g92`, 4-DoF PG·`reloc.pnp4` 켜진 프리셋): `1`은 섭동 100 리셋 199→156이나 VI 전 재위치로 `MH_05` `rpe1` 2.9→6.9%. `2`는 섭동 리셋 199→172·`rpe1`/`ate6` 동일, EuRoC clean 변화는 `MH_04` `ate6` 0.261→0.274 m뿐 → EuRoC 채택. robot은 `cid_apartment1_3` 리셋 25→37(재위치 5 s 뒤 스케일 0.248 health 리셋) → off. |
| `224` | `reloc.prev_min_kfs` | `10` | `10` / `10` / `10` | `기본(인프라)` | `reloc.prev`를 위해 리셋 시 맵을 동결할 최소 KF 수 | `slam/system.cpp`: `finish`, `reset`, `track` | 소규모 불안정 맵 동결 방지 하한 `10`. |
| `225` | `reloc.prev_min_inl` | `20` | `20` / `20` / `20` | `기본(인프라)` | 재위치 히트당 최소 양의 깊이 PnP/포즈 인라이어 수 | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | 재위치(prev/submap) 공통 최소 인라이어 기준 `20`. |
| `226` | `reloc.prev_consist` | `2` | `2` / `2` / `2` | `기본(인프라)` | 재위치 수락에 필요한 연속 일관 히트 수 | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | 단일 프레임 오인식 방지 2연속 검증. |
| `227` | `reloc.prev_pos` | `0.15` | `0.15` / `0.15` / `0.15` | `기본(인프라)` | 연속 재위치 히트 간 위치 일관성 기본 허용 오차 (m) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | M4/M6 재위치 시간 일관성 위치 게이트. |
| `228` | `reloc.prev_deg` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | 연속 재위치 히트 간 자이로 대비 회전 일관성 허용 오차 (deg) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | M4/M6 재위치 회전 게이트. |
| `229` | `reloc.prev_max_dt` | `0.35` | `0.35` / `0.35` / `0.35` | `기본(인프라)` | 연속 재위치 히트 간 최대 허용 시간 간격 (s) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | M4/M6 재위치 일관성 타임아웃. |
| `230` | `reloc.mih_stop` | `128` | `128` / `128` / `128` | `기본(인프라)` | 재위치 MIH 정지 버킷 상한 (`0`=무제한) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | **M4 §3**: 다빈도 버킷 과다 탐색 방지 상한 `128`. |
| `231` | `reloc.mih_votes` | `10` | `10` / `10` / `10` | `기본(인프라)` | 재위치 후보 KF 선별 최소 MIH 투표 수 | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | 재위치 MIH 후보 필터링 하한 `10`. |
| `232` | `loop.enable` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 증분 MIH 루프 탐지 + 2-pt 4-DoF PnP + 경쟁 가설 + 4-DoF Pose Graph (`vi.init` 필요) | `slam/system_output.cpp`: `dump_keyframes`; `slam/system.cpp`: `finish`; `slam/system_reloc.cpp`: `finish_reloc_prev`, `try_merge_submaps`; `slam/system_async.cpp`: `run_kf_backend`; `slam/system_vi.cpp`: `vi_apply` | **M4 §5.2, §5.4**: EuRoC 11 `kf_traj ate6` −7.8%, `rev_t90` −17%, 섭동 `MH_05` ATE 0.242→0.132 m. GT 오수락 EuRoC **0/261**, 섭동 **0/2,755**. |
| `233` | `loop.min_kf_gap` | `20` | `20` / `20` / `20` | `기본(인프라)` | 루프 후보 간 최소 Pose Graph 키프레임 간격 | `slam/system_loop.cpp`: `loop_init_from_map`, `loop_step` | 인접 KF 자기-루프 방지 최소 간격 `20`. |
| `234` | `loop.min_time_gap` | `10.0` | `10.0` / `10.0` / `10.0` | `기본(인프라)` | 루프 후보 간 최소 경과 시간 간격 (s) | `slam/system_loop.cpp`: `loop_init_from_map`, `loop_step` | 최근 주행 구간과의 시간 분리 기준 `10.0 s`. |
| `235` | `loop.mih_stop` | `64` | **`32`** / **`32`** / **`32`** | `채택(M7)` | 루프 증분 MIH 정지 버킷 상한 (`0`=무제한) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | **M4 §5.2**: MIH 속도 최적화(`optC`) 패키지로 채택되어 `loop_ms` idle 46–51 ms → 1.7–6.7 ms 단축. |
| `236` | `loop.mih_votes` | `15` | `15` / `15` / `15` | `기본(인프라)` | 루프 후보 KF 선별 최소 MIH 투표 수 | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 루프 MIH 1차 후보 선별 하한 `15`. |
| `237` | `loop.mih_vote_ham` | `50` | **`40`** / **`40`** / **`40`** | `채택(M7)` | 질의 기술자가 MIH 투표에 반영되기 위한 최대 해밍 거리 | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | **M4 §5.2**: `optC` 속도/정밀도 개선 패키지로 `50→40` 채택(`m4_*.cfg`). |
| `238` | `loop.mih_rep_desc` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 대표 기술자 모드 (`0`=K≤4 전체, `1`=MIH 색인 1개/이웃매칭 전체, `2`=양쪽 모두 1개) | `slam/system.cpp`: `System`, `reset`; `slam/system_loop.cpp`: `loop_init_from_map`, `loop_step` | **M4 §5.2**: `1`(`optC`)은 `loop_ms` 1.66–6.72 ms 달성. `2`(`optD`)는 4.1–4.3 ms이나 `V1_02` 루프 67→61·`rev_t90` 악화로 `1` 채택. |
| `239` | `loop.mih_query_kps` | `0` | **`350`** / **`350`** / **`350`** | `채택(M7)` | 코너 응답순으로 제한할 MIH 질의 키포인트 최대 수 (`0`=전체) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps`, `try_reloc_submap` | **M4 §5.2**: `optC` 패키지로 `350` 채택해 질의 연산량 대폭 절감. |
| `240` | `loop.mih_bits` | `16` | `16` / `16` / `16` | `채택(M7)` | MIH 청크 비트 폭 (`12`=672 KB, `14`=2.25 MB, `16`=8.0 MB) | `slam/system.cpp`: `System`, `reset`; `slam/system_loop.cpp`: `loop_init_from_map`; `slam/system_reloc.cpp`: `try_reloc_lost` | **M7 §8.2–8.4**: `16` 기본 채택(최고 리콜). **`14`는 3.56× RAM 절감·동등 정확도로 저RAM opt-in**. `12`는 `V2_03` 리셋 4→5·`ate6` 0.152 m 악화로 기각. |
| `241` | `loop.every` | `1` | `1` / `1` / `1` | `기본(인프라)` | N번째 적격 KF마다 루프 탐색 실행 (후보 확인 중엔 매 KF 실행) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | **M4 §5.2**: `optC` 적용 후 `loop_ms` < 7 ms로 매 KF(`1`) 탐색 유지. |
| `242` | `loop.top_k` | `1` | `1` / `1` / `1` | `기본(인프라)` | KF당 기하 검증을 수행할 최대 MIH 후보 KF 수 | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 최고 득표 후보 1개 검증 기본값. |
| `243` | `loop.min_inl` | `30` | `30` / `30` / `30` | `기본(인프라)` | 루프 클로저 4-DoF PnP 최소 인라이어 수 | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | **M4 §4–5**: 0 FA 달성을 위한 4-DoF PnP 인라이어 하한 `30`. |
| `244` | `loop.max_dp` | `1.5` | `1.5` / `1.5` / `1.5` | `기본(인프라)` | 앵커 KF 대비 허용 상대 평행이동 노름 상한 (m; `0`=무제한) | `slam/system_loop.cpp`: `System::loop_step` | **M4 §4–5**: 원거리 가짜 매칭 차단 기하 게이트 `1.5 m`. |
| `245` | `loop.pnp_px` | `4.0` | `4.0` / `4.0` / `4.0` | `기본(인프라)` | 4-DoF PnP 인라이어 재투영 오차 임계값 (px) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 4-DoF PnP 표준 재투영 허용치 `4.0 px`. |
| `246` | `loop.rival_ratio` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | 경쟁 가설 거부: `rival_inliers * ratio > best_inliers` 시 거부 (`0`=off) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps`, `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | **M4 §4**: 복도/반복 패턴 환경 모호 가설 차단용 경쟁 비율 `2.0`. |
| `247` | `loop.max_tilt_deg` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | 6-DoF 정제 후 최대 중력 기울기 오차 허용치 (deg) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | IMU 중력 방향 불일치 거짓 루프 차단 `2.0°`. |
| `248` | `loop.min_spread_px` | `30.0` | `30.0` / `30.0` / `30.0` | `기본(인프라)` | 인라이어 2D 공간 분산 `sqrt(var_u+var_v)` 최소치 (px; `0`=off) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 좁은 영역 집중 오인식 차단 게이트 `30.0 px`. |
| `249` | `loop.consist` | `2` | `2` / `2` / `2` | `기본(인프라)` | 루프 수락에 필요한 연속 일관 탐지 횟수 | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 시간 일관성 2연속 확인 게이트. |
| `250` | `loop.consist_s` | `5.0` | `5.0` / `5.0` / `5.0` | `기본(인프라)` | 연속 일관 루프 탐지 간 최대 시간 간격 (s) | `slam/system_loop.cpp`: `loop_step`; `slam/system_reloc.cpp`: `try_merge_submaps` | 일관성 검증 타임아웃 `5.0 s`. |
| `251` | `loop.consist_pos` | `0.15` | `0.15` / `0.15` / `0.15` | `기본(인프라)` | 연속 탐지 간 루프 위치 일치 허용 오차 (m) | `slam/system_loop.cpp`: `System::loop_step` | 연속 탐지 위치 합의 임계값 `0.15 m`. |
| `252` | `loop.consist_yaw_deg` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | 연속 탐지 간 루프 yaw 일치 허용 오차 (deg) | `slam/system_loop.cpp`: `System::loop_step` | 연속 탐지 yaw 합의 임계값 `2.0°`. |
| `253` | `loop.yaw_gate_deg` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | 현재 Pose Graph 추정 대비 최대 yaw 혁신(innovation) 허용치 (deg; `0`=off) | `slam/system_loop.cpp`: `System::loop_step` | Pose Graph 일관성 기반 극단적 yaw 오차 차단 `2.0°`. |
| `254` | `loop.pg_loop_sp` | `0.05` | `0.05` / `0.05` / `0.05` | `기본(인프라)` | 4-DoF Pose Graph 루프 엣지 위치 표준편차 (m) | `slam/pose_graph.cpp`: `add_loop_edge`; `slam/system_loop.cpp`: `pg_params` | **M4 §4–5**: 4-DoF PG 기본 루프 위치 가중치. |
| `255` | `loop.pg_loop_sth_deg` | `3.0` | `3.0` / `3.0` / `3.0` | `기본(인프라)` | 4-DoF Pose Graph 루프 엣지 yaw 표준편차 (deg) | `slam/pose_graph.cpp`: `add_loop_edge`; `slam/system_loop.cpp`: `pg_params` | **M4 §4–5**: 4-DoF PG 기본 루프 yaw 가중치. |
| `256` | `loop.pg_seq_sth_deg` | `0.1` | `0.1` / `0.1` / `0.1` | `기본(인프라)` | 4-DoF Pose Graph 순차 오도메트리 엣지 yaw 표준편차 (deg/m) | `slam/pose_graph.cpp`: `add_node`; `slam/system_loop.cpp`: `pg_params` | **M4 §4–5**: 4-DoF PG 순차 오도메트리 강성 기본값. |
| `257` | `loop.pg_huber` | `3.0` | `3.0` / `3.0` / `3.0` | `기본(인프라)` | 4-DoF Pose Graph 루프 엣지 Huber 손실 임계값 (sigma) | `slam/pose_graph.cpp`: `optimize`; `slam/system_loop.cpp`: `pg_params` | **M4 §4–5**: 루프 엣지 강건 손실 기본값 `3.0`. |
| `258` | `loop.fuse` | `0` | `0` / `0` / `0` | `기각` | 수락된 루프 접합부에서 양측 맵 포인트 직접 융합 (`1`=on) | `slam/system_loop.cpp`: `System::loop_step` | **M4 §5.3**: `map→odom` 분리 훼손으로 `cid_apartment1_3` 리셋 36→40·odom RPE +82%, `home1-2` RPE +87%, `V2_03 kf_ate6` +21% 악화로 기각. |
| `259` | `loop.gba` | `0` | `0` / `0` / `0` | `opt-in` | 루프 클로저 후 스냅샷 Full Global BA + 지연 4-DoF $k_0$ 무점프 commit (`loop.enable` 필요; `1`=on) | `slam/system_loop.cpp`: `loop_launch_gba`, `loop_try_commit_gba`; `slam/kernel/gba_kernel.cpp` | `dev_plan` 2.8 (`fb2e63c`): 자체 `f32` Matrix-Free Schur-PCG. `V1_01` `kf_ate6` 0.017→0.009 m, `V1_02` 0.059→0.036 m, `V2_01` 0.019→0.014 m, 붕괴 0. |
| `260` | `loop.gba_kernel` | `f32` | `f32` / `f32` / `f32` | `기본(인프라)` | `loop.gba` 솔버 커널 (`f32`=자체 Matrix-Free Schur-PCG float32 \| `f64` \| `ceres`) | `slam/optimizer.cpp`: `solve_snapshot_gba`; `slam/kernel/gba_kernel.cpp` | `f32`는 Ceres 대비 4.1–6.2× 고속(`0.4–1.1 s` @ `kfcull.cell_m=0.5`), `test_m7` #13 `1.16 µm` 일치. |
| `261` | `loop.gba_sim_ms` | `0` | `0` / `0` / `0` | `기본(인프라)` | `loop.gba` FreeRTOS 저우선순위 지연 모의(ms; `0`=즉시 commit) | `slam/system_loop.cpp`: `loop_launch_gba`, `loop_try_commit_gba` | `2000 ms` 지연에서도 무점프 4-DoF commit 및 `gba_epoch_` 무효화 검증 완료. |
| `262` | `loop.gba_min_obs` | `3` | `3` / `3` / `3` | `기본(인프라)` | GBA 포함 `MapPoint` 최소 KF 관측 수 | `slam/system_loop.cpp`: `loop_launch_gba` | 2-view 단기 점 제외용 성숙 점 필터. |
| `263` | `loop.gba_iters` | `10` | `10` / `10` / `10` | `기본(인프라)` | GBA 최대 LM 반복 횟수 | `slam/optimizer.cpp`: `solve_snapshot_gba` | 4-DoF PG 초기값 기준 10회 내 수렴. |
| `264` | `loop.gba_cooldown_s` | `10.0` | `10.0` / `10.0` / `10.0` | `기본(인프라)` | 연속 루프 시 GBA 재실행 최소 간격 (s) | `slam/system_loop.cpp`: `loop_launch_gba` | 루프 연속 프레임 과다 재실행 방지. |
| `265` | `loop.gba_prior_r` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | GBA 자유 KF의 PG 포즈 soft prior 회전 표준편차 (deg; `0`=off) | `slam/optimizer.cpp`: `solve_snapshot_gba` | 중력 roll/pitch 유지. |
| `266` | `loop.gba_prior_p` | `0.5` | `0.5` / `0.5` / `0.5` | `기본(인프라)` | GBA 자유 KF의 PG 포즈 soft prior 위치 표준편차 (m; `0`=off) | `slam/optimizer.cpp`: `solve_snapshot_gba` | 미터 스케일 유지. |
| `267` | `reloc.pnp4` | `0` | **`1`** / **`1`** / **`1`** | `채택(M7)` | 원시 IMU 중력 벡터(`up_c`) 기반 2-pt 4-DoF PnP + 경쟁 가설 재위치 (`1`=on) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | **M6 §3.1**: 암전(`bo30`) 재위치 5/5(100%) 복구, `ate6` −5.8%, `kf_ate6` −10.4% 개선으로 `m6_*.cfg` 채택. |
| `268` | `reloc.pnp4_tilt_deg` | `6.0` | `6.0` / `6.0` / `6.0` | `기본(인프라)` | 원시 IMU 기반 4-DoF PnP 재위치 최대 허용 기울기 오차 (deg) | `slam/system_reloc.cpp`: `try_reloc_lost`, `try_reloc_prev`, `try_reloc_submap` | `reloc.pnp4` 하위 파라미터(`6.0°`). |
| `269` | `submap.max_count` | `0` | **`4`** / **`4`** / **`4`** | `채택(M7)` | Atlas 다중 서브맵: 리셋 시 보관할 비활성 서브맵 최대 수 (`0`=단일 `prev_map`) | `slam/system.cpp`: `System`, `finish`, `reset`, `track`; `slam/system_mapping.cpp`: `local_mapping`; `slam/system_loop.cpp`: `loop_init_from_map`; `slam/system_async.cpp`: `run_kf_backend`; `slam/system_vi.cpp`: `vi_step` | **M6 §3.1–3.2**: 납치(`kid08`/`kid15`) 붕괴 0/12 및 서브맵 병합 성공(`kid15 ate6` −13.2%), `cid_apartment1_3` 다중 동결/재위치 완주. |
| `270` | `submap.max_kfs` | `400` | `400` / `400` / `400` | `채택(M7)` | Atlas 비활성 서브맵 전체의 최대 총 KF 수 (초과 시 최구 서브맵 퇴출) | `slam/system.cpp`: `System::reset` | **M6 §3.2**: `cid_apartment1_3`에서 5회 퇴출·4회 병합 메모리 상한 제어 동작 검증. |
| `271` | `submap.merge` | `1` | `1` / `1` / `1` | `채택(M7)` | VI 정렬된 KF에서 타 서브맵 재방문 탐지 시 활성 맵으로 병합 (`1`=on) | `slam/system_async.cpp`: `System::run_kf_backend` | **M6 §3.1–3.2**: `kid08`/`kid15` 3건 및 `cid_apartment1_3` 4건 교차 서브맵 병합 성공(0 FA). |
| `272` | `submap.merge_scale_ok` | `0` | `0` / `0` / `0` | `기각(M7)` | `submap.merge`를 VI 점검이 활성 맵 스케일을 확인한 뒤에만 수행 (\|log s\| < `vi.realign_min`, 중력 < `vi.realign_grav`; `1`=마지막 (재)정렬 뒤 한 번, `2`=가장 최근 점검) | `slam/system_vi.cpp`: `vi_step`, `vi_apply`; `slam/system_async.cpp`: `run_kf_backend` | **M7 §8.25** (`g93`/`g94`): `cid_apartment1_3` 병합 뒤 `vi realign`이 병합된 옛 KF까지 스케일하는 문제 대응. 점검 스케일이 1.05~1.31로 흔들려 게이트가 열린 순간 병합되고 realign은 그대로 따라옴. EuRoC 11·robot 15·섭동 91/100 동일, `cid_apartment1_3` `rpe5` 5.76→5.95(`1`)/7.74(`2`) → 기각. |

---

### 4.9 스테레오 (`stereo.*` — 12개, `#273`–`#284`)

모두 cam1이 있는 시퀀스에서만 동작한다(`apps/run_seq.cpp`가 `set_stereo_camera`, `set_right` 호출). cam1이 없으면 mono로 동작한다.

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `273` | `stereo.enable` | `0` | `0` / `0` / `0` | `opt-in` | sparse stereo: KF 추출 프레임 키포인트에 좌→우 KLT 깊이, 1-KF metric 초기화, 깊이 점 생성, VI 스케일 고정 (`1`=on) | `slam/system_stereo.cpp`: `set_stereo_camera`, `set_right`, `stereo_depth`, `create_stereo_points`, `initialize_stereo`; `slam/system.cpp`: `track`; `slam/system_mapping.cpp`: `local_mapping`, `cull_points`; `slam/system_vi.cpp` | **M7 §8.26** (`g98`, OpenCV LK): EuRoC 11 리셋 9→2, gm `ate6` ×0.42; OpenLORIS 리셋 7→0, ×0.45; 섭동 리셋 172→47. **M7 §8.27** (`g101`, 자체 KLT + `klt.photo`): `V2_03` 오른쪽 영상이 왼쪽의 ~0.4배 밝기라 LK가 KF 추출 프레임 27%에서 깊이 0개 → 0%. EuRoC 리셋 2, `ate6` gm ×0.36(vs `rl2_g92`), OpenLORIS 리셋 0, ×0.43(vs `cal0_g82`), 섭동 리셋 57(전부 `V2_03`)·`ate6` gm ×0.37, `MH_03 o3_s2` 5.17 m 이상치 해소. `0`은 바이트 동일. |
| `274` | `stereo.min_depth` | `0.1` | `0.1` / `0.1` / `0.1` | `기본(인프라)` | 받는 최소 깊이 (m) | `slam/system_stereo.cpp`: `stereo_depth` | `stereo.enable` 하위 파라미터. |
| `275` | `stereo.max_depth_b` | `40` | `40` / `40` / `40` | `기본(인프라)` | 받는 최대 깊이 (baseline 배수; EuRoC 0.11 m → 4.4 m) | `slam/system_stereo.cpp`: `stereo_depth` | `stereo.enable` 하위 파라미터. |
| `276` | `stereo.fb_px` | `1.0` | `1.0` / `1.0` / `1.0` | `기본(인프라)` | 좌→우→좌 자체 KLT(`klt_track_fb`, 광도 보정은 `klt.photo`) 왕복 허용 오차 (px) | `slam/system_stereo.cpp`: `stereo_depth` | `stereo.enable` 하위 파라미터. |
| `277` | `stereo.win` | `21` | `21` / `21` / `21` | `기본(인프라)` | 스테레오 KLT 윈도우 (px) | `slam/system_stereo.cpp`: `stereo_depth` | `stereo.enable` 하위 파라미터. |
| `278` | `stereo.levels` | `4` | `4` / `4` / `4` | `기본(인프라)` | 스테레오 KLT 피라미드 레벨 수 | `slam/system_stereo.cpp`: `stereo_depth` | `stereo.enable` 하위 파라미터. |
| `279` | `stereo.ba` | `1` | `1` / `1` / `1` | `기본(인프라)` | 자체 커널 local BA·pose-only에 오른쪽 카메라 잔차 추가 (`1`=on) | `slam/optimizer.cpp`: `set_stereo`, `run_ba_kern`, `optimize_pose_kern`; `slam/kernel/ba_kernel.cpp` | **M7 §8.26**: `MH_03 o3_s2` 재실행에서 `0`은 drop 뒤 이탈 1.5 m(`1`은 11 m). 전체 세트 A/B는 미실시. |
| `280` | `stereo.init_min` | `80` | `80` / `80` / `80` | `기본(인프라)` | 1-KF 초기화에 필요한 깊이 있는 키포인트 수 | `slam/system_stereo.cpp`: `initialize_stereo` | `stereo.enable` 하위 파라미터. |
| `281` | `stereo.new_max` | `0` | `0` / `0` / `0` | `기본(인프라)` | KF당 깊이로 만드는 점 수 상한, 가까운 순 (`0`=전부) | `slam/system_stereo.cpp`: `create_stereo_points` | BA 비용 절감 후보. 미판정. |
| `282` | `stereo.klt_gate` | `0` | `0` / `0` / `0` | `실험적` | 예측 대비 의심 KLT 점(`> stereo.klt_gate_px`)만 cam1 깊이 검증(소수 불일치 제거, 다수 불일치 시 3D–3D Kabsch RANSAC; `stereo.enable` 필요) | `slam/system_stereo.cpp`: `stereo_klt_gate`; `slam/system_track.cpp`: `klt_track` | `8753d55`: `V2_03` 리셋 2→1·cov 0.95→0.99(RANSAC 121회), 단 정적 EuRoC에서는 기존 2-pass Huber가 충분하고 우측 피라미드 비용 추가 → 동적/심한 드롭용 기본 `0` 유지. |
| `283` | `stereo.klt_gate_px` | `4.0` | `4.0` / `4.0` / `4.0` | `기본(인프라)` | `stereo.klt_gate`: cam1 깊이 검사를 트리거하는 예측 2D 잔차 임계 (px) | `slam/system_stereo.cpp`: `stereo_klt_gate` | `stereo.klt_gate` 하위 파라미터. |
| `284` | `stereo.klt_gate_id` | `0.15` | `0.15` / `0.15` / `0.15` | `기본(인프라)` | `stereo.klt_gate`: 허용 최대 상대 역깊이 불일치 `\|1/Zs - 1/Zp\|/(1/Zp)` | `slam/system_stereo.cpp`: `stereo_klt_gate` | `stereo.klt_gate` 하위 파라미터. |

---

### 4.10 하드웨어 구성 키 및 추가 프론트엔드 (`hw.*`, `klt.revive` — 6개, `#285`–`#290`)

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `285` | `hw.camera` | `auto` | `auto` / `auto` / `auto` | `기본(인프라)` | HW 카메라 구성 (`auto` \| `mono` \| `stereo`). `mono` 지정 시 `stereo.enable=1` 거부 | `slam/system_params.cpp`; `slam/config.cpp`: `validate` | `8753d55`: 선언적 HW 게이트. `auto`는 하위 호환 유지. |
| `286` | `hw.imu` | `auto` | `auto` / `auto` / `auto` | `기본(인프라)` | HW IMU 유무 (`auto` \| `0` \| `1`). `0` 지정 시 `vi.init`, `track.gyro_pred` 등 거부 | `slam/system_params.cpp`; `slam/config.cpp`: `validate` | `8753d55`: 선언적 HW 게이트. |
| `287` | `hw.wheel` | `auto` | `auto` / `auto` / `auto` | `기본(인프라)` | HW 휠 엔코더 유무 (`auto` \| `0` \| `1`). `0` 지정 시 `wheel.enable` 등 거부 | `slam/system_params.cpp`; `slam/config.cpp`: `validate` | `8753d55`: 선언적 HW 게이트. |
| `288` | `hw.depth` | `none` | `none` / `none` / `none` | `기본(인프라)` | HW 능동 깊이 센서 (`none` \| `tof` \| `rgbd`, 향후 확장용) | `slam/system_params.cpp` | ToF/RGB-D 착탈식 결합 대비 예약 키. |
| `289` | `hw.lidar` | `none` | `none` / `none` / `none` | `기본(인프라)` | HW LiDAR 센서 (`none` \| `2d` \| `3d`, 향후 확장용) | `slam/system_params.cpp` | `dev_plan` 2.7절 2D/3D LiDAR 결합 대비 예약 키. |
| `290` | `klt.revive` | `0` | `0` / `0` / `0` | `opt-in` | KLT 추적 중 탈락한 `last-KF` 랜드마크 중 예측 투영이 화면 안인 점을 `last-KF → cur` KLT로 부활 (`1`=on) | `slam/system_track.cpp`: `klt_seed`, `klt_track` | `4b57c16`: 부활률 24–80%, KF −5~−14%, `V1_03` p50 115.7→31.3 ms(3.7×↑), `office1-4` cov 0.83→0.99·`ate6` −41%(단 `cid_office_3` mono 스케일 표류). 기본 `0` opt-in 유지. |

---

### 4.11 2D LiDAR 이종 결합 (`lidar2d.*` — 11개, `#291`–`#301`)

`hw.lidar=2d`가 설정되어 있어야 활성화할 수 있다(`Config::requires`). OpenLORIS 원본 rosbag에서 `tools/extract_openloris_lidar.py`로 추출한 `.l2d` 바이너리를 입력받는다.

| # | 옵션 | 기본값 | M7 (EuRoC / Robot / Wheel) | 상태 | 목적 | 구현 위치 | 데이터셋별 A/B 결과 및 적용/비적용 이유 |
|---:|---|---|---|---|---|---|---|
| `291` | `lidar2d.enable` | `0` | `0` / `0` / `0` | `opt-in` | 10 Hz 2D LiDAR 결합 활성화 (`hw.lidar=2d` 필요; `1`=on) | `slam/lidar2d.{h,cpp}`; `slam/system.cpp`; `slam/system_vi.cpp`; `slam/system_loop.cpp`; `apps/run_seq.cpp` | `dev_plan` 2.7 (OpenLORIS 14종, `m7_robot.cfg` 대비): 붕괴 **1→0**(`cafe1-2` `sdrift90` 34.4→17.1%), `home1-3` `kf_ate6` 0.338→0.114 m(−66%)·`scale` 1.397→1.063, `kf_ate6` gm 0.983, `frame_ms` p50 7.8→9.6 ms. 단 `office1-2/3/4` `odom_ate6` 소폭 상승(초기 정지 노이즈) → 기본 `0` opt-in 유지. |
| `292` | `lidar2d.file` | `""` | `""` / `""` / `""` | `기본(인프라)` | `.l2d` 바이너리 경로 (비어 있으면 `data/openloris_lidar/<seq>.l2d` 자동 탐색) | `apps/run_seq.cpp`: `main` | `lidar2d.enable` 하위 파라미터. |
| `293` | `lidar2d.rate_hz` | `10.0` | `10.0` / `10.0` / `10.0` | `기본(인프라)` | 다운샘플링 목표 스캔 주기 (Hz; 40 Hz 원본 → 10 Hz 모의) | `apps/run_seq.cpp`: `main` | `lidar2d.enable` 하위 파라미터. |
| `294` | `lidar2d.prior_weak` | `80` | `80` / `80` / `80` | `기본(인프라)` | 시각 inlier가 이 값 미만인 약한 프레임에 2D ICP `PosePrior` 주입 (`0`=매 스캔 적용) | `slam/system_vi.cpp`: `opt_pose` | `lidar2d.enable` 하위 파라미터. |
| `295` | `lidar2d.prior_p` | `0.05` | `0.05` / `0.05` / `0.05` | `기본(인프라)` | 2D ICP `PosePrior` 위치 표준편차 (m) | `slam/system.cpp`: `track` | `lidar2d.enable` 하위 파라미터. |
| `296` | `lidar2d.prior_r` | `1.0` | `1.0` / `1.0` / `1.0` | `기본(인프라)` | 2D ICP `PosePrior` 회전 표준편차 (deg) | `slam/system.cpp`: `track` | `lidar2d.enable` 하위 파라미터. |
| `297` | `lidar2d.init_scale` | `1` | `1` / `1` / `1` | `기본(인프라)` | 2D LiDAR ICP 누적 이동 거리로 `vi_init` 초기 스케일 및 지연 재정렬(`lidar2d realign`) 수행 (`1`=on) | `slam/system_vi.cpp`: `vi_step` | `home1-3` 스케일 `1.397→1.063` 교정 핵심 경로. |
| `298` | `lidar2d.ba` | `1` | `1` / `1` / `1` | `기본(인프라)` | 자체 `ba_kernel` Local BA에 이방성 2D ICP Hessian $\Lambda_{xy}$ `RelPoseCost` 주입 (`1`=on) | `slam/kernel/ba_kernel.{h,cpp}`; `slam/optimizer.cpp`; `slam/system_mapping.cpp` | z축 개방, 복도 퇴화 방향 고유값 자동 감쇠. |
| `299` | `lidar2d.ba_sigma` | `0.05` | `0.05` / `0.05` / `0.05` | `기본(인프라)` | `lidar2d.ba` 고유방향별 최소 위치 표준편차 상한 (m) | `slam/optimizer.cpp`: `run_ba_kern` | `lidar2d.ba` 하위 파라미터. |
| `300` | `lidar2d.ba_huber` | `2.0` | `2.0` / `2.0` / `2.0` | `기본(인프라)` | `lidar2d.ba` Huber 손실 임계값 (sigma) | `slam/optimizer.cpp`: `run_ba_kern` | `lidar2d.ba` 하위 파라미터. |
| `301` | `lidar2d.loop` | `1` | `1` / `1` / `1` | `기본(인프라)` | 시각 MIH 미검출 시 과거 KF ±3 2D 서브맵 ICP로 4-DoF PG 기하 루프 클로저 수행 (`1`=on) | `slam/system_loop.cpp`: `loop_step` | `home1-1`(15건)·`home1-2`(11건) 등 반대 방향(160–178°) 재방문 루프 검출. |
