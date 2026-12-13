# TODO

`dev_plan.md` 마일스톤 진행 중에 생긴 할 일과 ablation 백로그. 끝난 항목은 `[x]`로 표시하고 결과 위치(`reports/M<n>.md`, `results/...`)를 적는다.

- 설계 판단·리뷰·실패 원인 분석은 `considerations.md`(별도 관리 주체)에 있다. 개발 측은 읽기만 한다. 이 문서는 갱신 때 초기화될 수 있으므로 반영할 내용은 이 파일·`dev_plan.md`·`reports/`로 옮긴다(2026-12-07판: `fefc10a`, 아래 M2 "종료 전 점검"·M3·M5에 반영). `vio_test`의 문서(`considerations.md` 포함)와 결과는 참고 자료일 뿐 구속력은 없다. 근거가 있으면 다르게 판단해도 된다.
- `vio_test`는 `/home/wooddoll/Workspace/vio_test`를 말한다.

## 시작 전 결정·확인 (2026-12-05)

- [x] `vio_test` 자산 재사용 방식: **필요할 때 소스 복사**(복사 시 출처 파일·커밋 hash 기록, 2026-12-05 결정). 후보: `core/`(`imu`, `ransac2pt`, `hamming`, `pose_only`, `triangulate`, `arena`, `opcount`), `pipeline/posegraph.cpp`
- [x] 평가 도구: `tools/eval_rpe.py` → `tools/eval.py`로 복사·수정 (reports/M0.md 3절). `loop_check.py`, `covis_check.py`는 M4/M1에서 필요 시 복사
- [x] 의존성: Eigen 3.4, OpenCV 4.5.4, Ceres 2.2.0 (`vio-ros2:humble` 이미지, reports/M0.md)
- [x] 기준선 고정: `vio_test` `7c6288e` E8 runs → `scripts/import_baselines.sh`, 표 `results/M0/baseline_table.md`

## M0. 프로젝트 골격 · 기준선 · 평가 하네스 ✅ (reports/M0.md)

- [x] CMake 골격 (`slam/`, `apps/`, `tests/`, `tools/`, `scripts/`, `docker/`)
- [x] 결정적 오프라인 실행기 `run_seq` (단일 스레드, 섭동 옵션), 결정성 바이트 일치 확인
- [x] 로더: EuRoC(`gt_openvins.csv`), OpenLORIS(`calib.yaml`, `gt_imu.csv`)
- [x] 출력 규약: `traj.txt`, `kf_traj.txt`, `map_odom.txt`, `events.log`, `timing.csv`, `run.txt`
- [x] 평가: ATE, RPE 1/5/10 m, 재방문, 리셋, coverage, 시간 (`tools/eval.py`, `summarize.py`, `check_m0.py`)
- [x] 섭동 세트: 오프셋 0~4 s × 시드 1,2 × 드롭 5% (110회)
- [x] 기준선 표: E8 VIO / E8 PG(인과적·최종) / ORB-SLAM3 stereo(인과적·최종·루프 끔)
- [x] OpenLORIS 시간 동기(카메라-IMU td, GT 지연) 확인 — M3에서 완료 (`results/M3/td_check.md`, t265 `td = 7.1 ms`, `imu.td=auto`)
- [ ] (여유 있을 때) KAIST urban32 → EuRoC 형식 변환: Bayer BGGR 디베이어, `/imu/data_raw`, 휠 엔코더. 캘리브 `~/Workspace/open_vins/config/kaist`, GT `vio_data/kaist_urban/urban32.txt`(IMU 기준, ov_data와 같음). 다른 데이터셋 캘리브·GT도 `open_vins/config`, `ov_data` 참고
- [x] 이어 붙인 시퀀스 실행기 — M5에서 완료 (`Sequence::open_concat()`, `reports/M5.md` 3.1절)

## M1. 순수 시각 ORB-SLAM MVP (IMU 없음) ✅ 완화 조건으로 종료 (reports/M1.md 1절)

- [x] `Map` / `Keyframe` / `MapPoint` 자료구조 (점당 descriptor `K ≤ 4` + 관측 방향 `n_k` + 거리 범위)
- [x] 다중 descriptor 추가 규칙 (관측 각도 `> 25–30°` 또는 해밍 `> 35`), 시선 근접 1~2개 비교, 점 간 ratio test
- [x] 공시 그래프 (가중치 = 공유 MapPoint 수), 1·2차 이웃 조회
- [x] `SearchLocalPoints`: 투영 + 시야각·거리 필터 + 좁은 반경 매칭
- [x] 공시 삼각측량: 에피폴라·시차·재투영 검사, 최소 깊이·시차 하한, 다중 뷰 일관성
  - [ ] 참고: 잔여 검출점 장거리(`n-2..n-5`) 억지 매칭은 E8에서 스케일 수축을 일으켰다 (`vio_test/considerations.md` 1절)
  - [x] 진단: 생성 점 깊이 분포 (추적 점 대비 비 `new_depth_ratio`). GT 대비 `Z_est / Z_true`는 5.6절(편향 없음)
- [x] Ceres 6-DoF 공시 Local BA: 자유 KF + 고정 고리 전체 관측, Huber, 2-pass 3 px drop, BA 후 `R` 정규직교화
  - [x] 점 파라미터화 옵션: `1/d`(자유 KF host) / XYZ — 같은 바이너리 플래그
- [x] MapPoint Culling (3 KF 내 관측 `< 3`, `found/visible < 0.25`), KF Culling (90% 중복)
- [x] BA 발산 가드(cost 비유한·이동 0.3 × 깊이·회전 10° → 갱신 거부)와 1/d NaN 결함 수정 + 회귀 검사 (reports/M1.md 4절)
- [x] 스케일 수축 1차: `tri.min_baseline 0.03` + `tri.starve_points 150` 기본값 채택 (섭동 붕괴 11 → 6, reports/M1.md 5~6절)
  - [ ] 대가: 리셋 +6, MH ATE +37~44% — 원인 확인
- [ ] 스케일 수축 2차 기제: 빠른 회전(45~70°/s) + 작은 이동 구간(V1_03 14~23 s, V1_02 섭동 실행) 원인 규명
  - [ ] 후보: ~~KF 생성 정책~~(5.4·5.5 기각), KF culling, ~~GT 대비 새 점 깊이 비~~(5.6 편향 없음), 약한 추적의 포즈 점프(5.6). Local BA 창 확대(free 40)는 기각(V1_02 섭동 붕괴 6 vs 5)
- [x] ORB-SLAM3 순수 단안 기준선 11개 (reports/M1.md 7절). V1_02를 버티므로 V1_02 붕괴는 이 구현의 결함
  - [ ] 한가한 머신에서 재실행(이번은 섭동 세트와 동시)
- [x] 판정: `1/d` vs XYZ — 동등하지 않음, 기본 XYZ 유지 (MH 이득 / V1 악화·붕괴 10 vs 6·KF 시간 +10~50%, reports/M1.md 6절). 붕괴 수정 후 재판정
- [x] KF 정책: 시간 기반 KF 간격(`kf.min_frames`) + 재위치(`track.reloc_kfs`) + `kf.young_kfs` — V1_02 섭동 붕괴 0이지만 깨끗한 11개에서 악화, 기각 (reports/M1.md 5.4절)
- [x] KF 정책: 기하 기반 KF 조건(`kf.min_baseline`) — 0.02는 V1_02 섭동 붕괴 5 → 8, 0.05는 깨끗한 V1_02 붕괴, 기각 (reports/M1.md 5.5절)
- [ ] KF culling을 ORB-SLAM3에 맞추기 (최근 KF 보호, 다른 KF 4개 이상) + 삼각측량·fuse 이웃 수(30 / 2차 20) ablation
- [x] GT 새 점 깊이 검사(`diag.points`, tools/depth_check.py) — 생성 시점 깊이 편향 없음, 붕괴는 약한 추적의 포즈 점프에서 시작 (reports/M1.md 5.6절)
- [x] 포즈 점프 대책: `track.vel_dt`(V1_03 섭동 붕괴 1 → 7), `track.jump_ratio`(리셋 증가, 깨끗한 실행 악화) — 기각 (reports/M1.md 5.7절). M2/M3에서 자이로·IMU 일관성 게이트로 재시도
- [x] M1 완료 조건(2026-12-06 완화): BA 발산 0, MH 섭동 붕괴 0, `1/d` vs XYZ 판정. V1 섭동 붕괴(V1_02 5/10)는 알려진 한계 → M2·M3에서 재검증
- 남은 M1 항목(KF culling 정렬, 이웃 수 ablation, MH 회귀 원인, ORB-SLAM3 재실행)은 백로그로 둔다

## M2. 비키프레임 KLT 브리지 & 3종 특징점

진행 기록: `reports/M2.md`

- [x] 결정성 결함 수정: 포인터 키 map 순회 → id 순서 (f7e77b6)
- [x] 재검증: V1_02·V1_03 섭동 세트 + 자이로 예측·게이트 → 기본값 기각, 옵션 유지 (M2 3절)
- [x] 특징점 설계 1단계: ORB·GFTT 위치 중복률 (중간값, 판정 불가) → 2단계 GT 매칭 비교: upright = oriented, GFTT 점당 1.3~1.6배 (M2 4절)
- [x] KLT 브리지 1차 (ORB 시드, `front.klt`): 트랙 감소·리셋 증가, 비교용으로만 유지
- [x] 통합 검출기 (`front.detector=gftt`): 3레벨 + 반경 2배에서 깨끗한 11개 ATE −43%, RPE 1 m −42%, 리셋 18 (M1 5)
  - [x] KLT 좌표를 KF 관측으로 쓰면 정확도 악화 → KF에서 새로 검출 (`gftt.keep_tracks=0`)
- [x] 섭동 세트 판정: GFTT V1_02 붕괴 0 (M1 6/10), V1_03 8/10 → 원인은 starved 모드 (M2 6절)
- [x] ORB-SLAM3 대조: 삼각측량·culling·KF 기준은 사실상 같음, ORB-SLAM3 값 이식(`d_o3t`)은 악화 (M2 7절)
- [x] KLT 실패 후 모션 모델 투영 탐색 `klt.motion_map` (f7353fb)
- [x] **M2 후보 `config/m2_gftt.cfg`: 섭동 5개 시퀀스 × 10 붕괴 0, 깨끗한 11개 ATE −51% (M2 6.1절)**
- [x] gftt 구성에서 `track.gyro_pred` 끔 비교: 효과 작음, 기각 판정 유지
- [x] 기각: LK 창 15 + fb 1레벨, `klt.fallback`, starved 중간값, GFTT 1200, `klt.kf_ratio` 0.9 / 0.7, `init.min_tri` 100, `track.reloc_kfs` 10
- [x] 비용 정밀 측정 (단독 실행): 프레임 평균 −22~36%, p50 절반, 프론트엔드는 거의 그대로 (M2 5.5절)
- [ ] **비용 목표 미달:** GFTT 추출 19~21 ms (ORB 12 ms) → BRIEF용 피라미드 재사용, KF 프레임 비율 34% 축소, 국소 매핑(fuse, BA 반복) 축소. 자체 검출기·BRIEF 작성은 하지 않는다(dev_plan 1.1절, 호출 횟수·문제 크기로만)
- [ ] 리셋: 깨끗한 실행 20회 (M1 5), V2_03 섭동 실행당 약 12회. 절반은 초기화 직후 손실 → 아래 "종료 전 점검" 1
- [ ] 후보 구성을 기본값으로 올릴지 결정 (starved 모드는 M1 ORB 경로와 공유하므로 detector별 기본값 필요)
- [x] dev_plan 2.1절 공용점 KF 관측 좌표: KF 새 검출 좌표로 변경 (사용자 확인, 2026-12-07)
- [ ] Local BA 관측 가중치 차등 (KLT/ORB 구분이 없어져 재검토 필요)

### M2 종료 전 점검 (2026-12-07, `considerations.md` `fefc10a` 반영)

정리되면 M2를 끝내고 M3로 넘어간다(dev_plan M2 "종료 판단"). 순수 단안의 V1_03/V2_03 리셋·KF 비율 완전 해소는 목표가 아니다.

1. [x] **초기화 직후 손실 원인과 수정** (2026-12-07, `reports/M2.md` 6.2절)
   - 단위 테스트: `scripts/run_seg.sh` + `config/seg_init.txt` + `tools/seg_summary.py`(7개 구간 × 10회, 세트당 약 6분)
   - quick fail은 초기화 점 수와 강하게 연관된다(50–70점 85%, 100점 이상 15%). `init.min_tri` 80/100은 구간 테스트에서 quick fail이 93 → 20/12건이었다.
   - 하지만 전체 검증에서는 붕괴(V1_03 깨끗한 33% / 섭동 2/10)와 정확도 악화가 생겨 기각했다. quick fail은 빨리 재초기화하므로 대체로 무해하고, 약한 초기화가 살아남는 쪽이 해롭다.
   - 기각: `klt.keep_fallback`, `klt.fallback_min`, `klt.blur_dps`, `klt.seed_local`, `init.min_tri` 80/100, `init.gyro_gate_deg`(보류)
   - 초기화 품질 판정은 M3 IMU 2단계 초기화(정렬 잔차)에서 다시 본다. `map_.n_keyframes() <= 5`이면 한 번의 실패가 곧 리셋이 되는 설계는 유지한다.
2. [x] **코드 리뷰 잠재 버그** (모두 코드 대조·단위 테스트·A/B 판정 완료)
   - [x] (높음) `local_mapping(kf)` 뒤 `kf->mps`가 `cur_.mps`에 반영되지 않는다. 새 삼각측량 점이 KLT 시드에 안 들어가고, fuse로 교체된 점은 `replaced`가 있는데도 탈락하며, BA outlier는 남는다. 높은 KF 비율·빠른 트랙 감소의 원인 후보 → `kf.sync_mps` 옵션 → **기각**(`reports/M2.md` 6.3): 동기화하면 V2_03 섭동 붕괴 7/10. 새 점이 다음 KF에서 다시 찾혀야 추적에 쓰이는 지연이 사실상 2계층 승격 역할을 한다. 동작은 유지하고 의도를 주석으로 남긴다
   - [x] (높음) `Matcher::fuse` 옥타브 필터: `level_step=2` 창 문제는 `match.level_win`으로 시험 중. `single_level` 예외 누락은 수정(기본 적용, 단일 레벨 구성에만 영향) → `match.level_win` 2 **기각**(섭동 붕괴 V1_03 3, V2_03 2)
   - [x] (중간) `Matcher::search_local`에 `Xc.z() <= 0` 검사 없음(`track_seeded`·`track_motion_map` 경로) → 수정, 기본 적용
   - [x] (중간) `pyr_` 레벨 수가 GFTT 최대 옥타브와 연동되지 않는다. `(gftt.levels-1)*gftt.level_step >= orb.levels`면 `pyr_.s[oct]` 범위 초과(현재 후보는 최대 옥타브 4라 해당 없음) → 시작 시 설정 검사로 거부(2026-12-07)
   - [x] (낮음) `Map::replace`: `map.replace_clean` 옵션(기본 `0`) 구현 및 단위 테스트(`tests/test_m1.cpp`), A/B 판정(`reports/M7.md` 8절): `V2_03` 리셋 4→6·cov 하락으로 기본 off 유지
   - [x] (낮음) `RotHist::add`: 음수(`-1`) 무시 및 `fmod(..., 360)` 범위 클램핑 수정(기본 적용, 유효 입력 비트 동일, `tests/test_m1.cpp` 검증)
3. [x] **후보 설정 정합성:** `config/m2_gftt.cfg`에 `track.gyro_pred=1`이 있지만 M2 3절은 기각 판정이다(GFTT 끔 비교는 starved 0·motion_map 이전 구성에서만 했다). 현재 후보에서 끔 비교 후 근거와 설정을 일치시킨다. detector별 기본값(`tri.starve_points` 등) 반영도 함께 확정 → 현재 후보에서 끄면 섭동 붕괴 V1_03 1, V2_03 1(켬 0). `track.gyro_pred=1` 유지, `reports/M2.md` 3절에 재판정 추가
4. [→ M4] **재방문 매칭 재현율을 실제 지도로 확인 (M4 전제):** 오프라인 `tools/desc_match.py`는 시야각 25° 이내 쌍만 봤다. 실제 지도에서 시야각 변화가 큰 재방문 쌍(로봇청소기 반대 방향 주행 포함)에 GFTT 3레벨 + 점당 다중 descriptor(`K ≤ 4`) 재현율이 충분한지 본다
5. [x] (선택) **fuse 대상 KF 상한:** `fuse.max_targets` 옵션(기본 0 = 상한 없음). `fuse_neighbors`가 1차 이웃 20 + 각 2차 이웃 5로 최대 약 120 KF까지 커진다(MH_03 fuse 프레임당 40 ms). 총 상한 20~30이 정확도 손실 없이 비용을 줄이는지 확인(문제 크기 제한이라 1.1절 범위 안) → **기각**: KF p90 비용 −15~22%지만 30은 V1_03 섭동 붕괴 1, 20은 깨끗한 V2_03 붕괴

6. [x] **영상 밝기 전처리** (`considerations.md` `305a0f6` 1-1, ablation 백로그에서 당김): 1프레임 지연 LUT 평활화(`vio_test` `HISTLAG_S4E`: 4×4 subsample 히스토그램 + EMA 0.5, LUT 256 B). OpenCV `equalizeHist`와 비교하고, 기본 꺼짐 옵션으로 깨끗한 11개 + 섭동 세트에서 판정
   - OpenVINS에서는 기하평균 ATE −22%(V1_03 0.535 → 0.074)였지만 V2_03·MH_05는 전처리 없음이 최선이었다
   - light_slam은 BRIEF(단조 변환 불변)와 상대 임계 GFTT라 이득이 작을 수 있고, 프레임마다 LUT가 바뀌면 KLT 밝기 일정 가정을 해칠 수 있다
   - 같은 판정에 KLT 직전 전역 밝기 비 보정도 넣는다(considerations `dd66c53` 2.1-4, DSO/Basalt식): 서브샘플 평균·중앙값 비로 이전 영상 대비 이득만 맞춘다. OpenCV LK는 밝기 이득 불변이 아니므로 AE 점프에 직접 효과가 있을 수 있다. `convertTo` 한 번이라 1.1절 범위 안
   - → **평활화 기각, `klt.gain=1` 채택** (M2 보고서 6.4): `img.eq` 1·2는 섭동 붕괴 V1_03 2~5, V2_03 3~5. `klt.gain`은 깨끗한 ATE −10%, 섭동 붕괴 0, sdrift90 최대 V1_03 27.8 → 14.9%. 시드 1~4 섭동 100회에서는 기준 붕괴 2(V2_03), `klt.gain` 1(V1_03, 큰 노출 점프에서 KLT가 약하게 통과). 보고서 6.4
8. [ ] **섭동 100회 붕괴 (시드 3, 4에서 발견):** 기준 V2_03 o0_s4·o3_s4, `klt.gain` V1_03 o3_s3. 시드 1, 2 50회의 "붕괴 0"은 표본이 작았다. 이후 구성 판정은 시드 1~4 100회로 한다
   - `klt.gain_max=0.3`(큰 노출 점프에서 보정 생략) → **기각**: V1_03·V2_03 40회 붕괴 2(기준 2, `klt.gain` 1). 세 구성 모두 1~2회라 이득 처리 문제가 아니다
   - [ ] 침묵 붕괴를 리셋으로 바꾸는 건강 게이트(10 s 창 스케일 급변, 추적 점 깊이 중앙값 급변 등). 순수 단안에서도 쓸 수 있는지 먼저 본다. M3 IMU 뒤에는 IMU-시각 스케일 불일치로 대체
   - 남은 붕괴가 KLT 약한 통과 패턴이면 KLT 수락 기준(inlier 수·비율)을 지도 탐색 전환과 함께 다시 본다
7. [x] (작은 ablation) **pose-only outlier 재분류 패스 수** (`track.pose_passes` 기본 `2` vs `4`, `reports/M7.md` 8절): `4`패스는 전 지표 악화(`ate6 0.118→0.141 m`, 리셋 4→6, 루프 197→101, 오수락 1) → **기각(기본 2 유지)**

**M2 종료 (2026-12-08, 사용자 승인):** `reports/M2.md` 10절. 4번은 M4 시작 게이트로, 7번은 백로그로 옮긴다. 섭동 100회의 남은 붕괴 1회(8번)는 M3(IMU 스케일·건강 게이트)에서 다룬다.

## M3. IMU 통합 & 2단계 초기화

- [x] (M3 진입 전, 오프라인) **IMU 신뢰도·적분 신뢰도를 GT로 평가** → `results/M3/imu_check.md` (2026-12-07): bias 0.08 rad/s라 bias 없는 자이로는 초기화 검사에 부족하다. datasheet 공분산은 0.5 s에서 10~25배 과신하고 배율이 Δt와 함께 커진다(bias형 오차) → M3 사전적분은 bias 불확실도로 모델링한다. coast 0.5 s 위치 오차는 1~2 cm (`tools/imu_check.py`, vio_test에는 없던 분석)
  - 원시 신호: GT 자세 미분 각속도 vs 자이로(GT bias 제거) 잔차 → 노이즈 밀도·bias 안정성을 캘리브 값(gyro 1.70e-4 rad/s/√Hz, random walk 1.94e-5)과 비교. 가속도는 GT 위치 2차 미분이 노이즈를 키우므로 평활 후 참고만
  - 시간 정렬: 자이로 노름과 GT 각속도 노름 상호상관으로 IMU–GT 오프셋 추정(OpenLORIS `td` 확인의 사전 연습)
  - 적분 신뢰도: GT 상태(R, v, p, bias)에서 시작해 Δt = 0.05/0.1/0.5/1/2 s 사전적분 → GT 대비 ΔR·Δv·Δp 오차의 Δt 성장 곡선과, 전파 공분산 대비 NEES·3σ 포함률(과신·과소신 판정, E4 depth seed 과신 사례와 같은 검사)
  - bias를 GT 값 / 0 / 시퀀스 상수 추정으로 바꿔 bias 오차의 기여 분리
  - 쓰임: 사전적분 가중치(노이즈 파라미터 팽창 계수), coast-through 0.5 s 상한, Health Gate 임계, 최대 KF 간격, ZUPT 판정 근거
  - 알려진 것(재확인 생략): 오차 성장 차수(Woodman 2007), 연속↔이산 노이즈 변환·Allan variance(Kalibr IMU noise model, IEEE 952), 사전적분 공분산(Forster 2017). 실제 설정은 datasheet 값을 그대로 쓰는 쪽(ORB-SLAM3, OpenVINS)과 크게 키우는 쪽(VINS-Fusion `gyr_n 0.01`, `acc_n 0.1`)으로 갈린다. 따라서 범위는 "우리 Δt에서 몇 배가 일관적인가"와 GT 시간 정렬로 좁힌다
  - 주의: EuRoC GT의 bias·속도는 추정값이고 MH(Leica)는 자세 정확도가 V(Vicon)보다 낮다. 시퀀스 그룹별로 따로 본다
- **M3 진행 순서 (2026-12-08 합의):** 예측 개선만 먼저 넣지 않는다(M2 3절·6.4: 스케일이 묶이지 않은 채 예측만 좋아지면 리셋이 침묵 붕괴로 바뀐다). IMU는 스케일 정렬·BA 통합과 한 묶음으로 켠다
  1. [x] 입력 정리: IMU 로더 확인, 시간 오프셋(`tools/td_check.py`), `imu_check` GT를 `gt_openvins.csv`로 (2026-12-08)
  2. [x] (2026-12-08, `reports/M3.md` 3절) 사전적분: `vio_test` `core/include/vio/imu_impl.h`(`7c6288e`, 템플릿)를 `double`로 복사. 단위 테스트는 `vio_test` `core/tests/test_imu.cpp`를 옮긴다. 노이즈는 `imu_check` 일관성 배율로
  3. 2단계 초기화: 시각 초기 지도 → 자이로 bias(KF 회전 최소제곱) → 중력·스케일·속도 선형 정렬 → inertial-only 정밀화. 초기화 검증 구간과 건강 게이트를 같이 넣는다
  4. Local BA에 IMU 잔차(Ceres 비용 함수, `factor_eval` 해석 야코비안을 옮김)·속도·공유 bias, 그다음 ZUPT
     - [x] 4a Local BA IMU 인자 (`vi.ba`, 2026-12-08, `results/M3/vi_ba.md`): 섭동 리셋 366 → 271, 붕괴 0. 고정 KF가 초기 스케일 오차를 붙잡는 문제가 남았다(MH_01 1.13, V1_03 1.29)
     - [x] 4b 지연 재정렬 (`vi.realign`, 2026-12-08): 안정·신뢰 check를 지도 전체에 적용. 스케일 보정 없는 ATE MH_01 0.508 → 0.095, V1_03 0.389 → 0.224 m, 섭동 MH_05 p50 1.33 → 0.26 m, 붕괴 0
       - [x] MH_02 재정렬 악화 → **종결** (2026-12-10, `reports/M3.md` 14절): 지금 구성에서는 재정렬이 MH_02를 0.279 → 0.124 m로 좋게 만든다(재정렬 끈 대조 `nora`). "악화"는 `vi.ba_acc_k` 15 시절 비교였다
         - [x] 5c `vi.realign_keep_g` 1·2 (재정렬 때 중력 고정) → **보류** (2026-12-10, `reports/M3.md` 13절): MH_02·V1_03은 좋아지지만 섭동 MH_05와 로봇 office1-4·1-7이 나빠진다
         - [x] `vi.realign_grav` 5° → 2° (`m5d`) → 기각: 재정렬이 늦어져 MH_02 0.124 → 0.238 m
         - [ ] (보류) check 중력 신뢰 판별(가속도 여기 등)이 생기면 keep_g를 그 경우에만 다시 시험(MH_02 0.091 m 여지)
     - [x] 4c 정지 시작 IMU 초기화 + ZUPT + 플랫폼별 설정 (2026-12-09, `results/M3/vi_ba.md`, `results/M3/imu_k.md`): `config/m3_robot.cfg`(제품 기본: 정지 시작 on, ZUPT off), `config/m3_euroc.cfg`. `vi.ba_acc_k` 5로 섭동 리셋 279 → 263, 로봇 세트 ATE 평균 0.199 → 0.169. ZUPT 재설계는 M5 항목으로
     - [x] 5a 추적에 VI 자이로 bias 연동 (2026-12-09, `track.vi_bg`, reports/M3.md 11절: 섭동 중립(리셋 263 → 267), 로봇 세트 변화 없음 → 설정에 넣지 않음) (considerations `6c64222` 2.1-1, 확인함): `gyro_delta()`의 `gyro_bias_`는 `track.gyro_bias_ema`(M3 설정에서 0)로만 갱신되어, VI 정렬·Local BA의 `b_g`(EuRoC 약 0.08 rad/s)가 추적 회전 예측에 남는다. 정렬·BA 뒤 최신 KF의 `bg`를 `gyro_bias_`에 넣는다. 리셋 뒤 유지 여부도 함께. 섭동·로봇 세트로 판정
     - [x] 5b → **기각** (2026-12-09, `reports/M3.md` 12절): `track.vi_pred` + `track.vi_prior_r/p`(기본 off). 섭동 붕괴 0 → 1(0.5°/2 cm), 4(0.2°/1 cm), MH_03·MH_05 미터 ATE p50 악화. 원인: prior가 추적 포즈를 IMU 적분 쪽으로 끌어 check(건강 게이트)가 지도 스케일 오류를 못 본다. 원래 항목: 추적 포즈 초기값을 IMU 사전적분(R, v, p)으로 예측하고 `optimize_pose()`에 IMU prior 결합 (considerations 2.1-2): 약한 시각 프레임의 포즈 점프·추적 손실 억제. 섭동 리셋 263, CID apartment1_3 리셋 37~45가 대상. 5a 뒤에
       - [x] 게이트 독립성을 지키는 prior 재설계 → **채택 후보** (2026-12-10, `reports/M3.md` 15절): `track.vi_prior_weak=50` + `track.vi_pred=2`(예측은 prior에만). 섭동 붕괴 0, 리셋 263 → 242, 로봇 ATE 0.169 → 0.149, 로봇 리셋 44 → 49. 설정 반영은 사용자 확인 대기. 원래 후보: (1) 약한 프레임에서만 prior(구현), (2) check를 prior 없는 포즈로(미구현), (3) prior 속도 대조(미구현)
       - [ ] 게이트 보강: 중력 신뢰가 낮은 check라도 스케일 급락(예: |log| > 0.7)은 리셋 근거로 (15절 `m5e` V1_02 사례). MH_05 저여기 오탐 여부를 `tools/vi_check_gt.py`로 먼저 확인
       - [ ] prior σ(`track.vi_prior_r`, `track.vi_prior_p`) 값 찾기: 하드웨어(IMU 노이즈, 카메라-IMU 동기, 프레임률)에 따라 달라지므로 제품 센서에서 정한다. 근거 후보: `tools/imu_noise_k.py`로 잰 프레임 간격 예측 오차 분포. 시범(대표 6개)에서 0.5°/2 cm는 ATE, 0.2°/1 cm는 리셋 쪽이 나았다
     - [x] 5d **`State::Lost` 0.5 s IMU coast-through + `track_motion_map` IMU 포즈 폴백** (2026-12-10, M6에서 앞당김, `reports/M3.md` 16.3절): `track.vi_coast_s`(기본 `0`, 테스트 `0.5`) + `track.vi_motion_map`(기본 `0`, 테스트 `1`) 구현(`slam/system.{h,cpp}`, `ctest` 3/3, V1_01 바이트 동일). A/B 결과: **붕괴 0**, EuRoC clean 11 리셋 12 → **9 (−25%)**(V1_03/V2_01 리셋 0, cov 0.87→0.92 / 0.92→0.97), V1_03+V2_03 섭동 ×20 리셋 110 → **88 (−20%, V2_03 100→79)**, 로봇 16 리셋 44→44(중립). 기본 off 옵션 유지
       - [x] `m5f`(`track.vi_prior_weak=50`, `track.vi_pred=2`) + `track.vi_coast_s=0.5` 결합 시드 1~4 섭동 100회 최종 판정 및 설정 반영 (2026-12-10, `reports/M3.md` 17절): `m5g` 붕괴 0, 섭동 리셋 263 → 189, 깨끗한 EuRoC 리셋 12 → 7, 로봇 ATE 0.169 → 0.144 m. **채택 → `config/m3p_euroc.cfg`, `config/m3p_robot.cfg`(제품 기본)**
       - [ ] V2_03 섭동 sdrift90 p50 2.1 → 6.7%(`m5g`): 실제 스케일 드리프트인지 구간 길이 효과(리셋 200 → 121)인지 같은 구간 길이로 잘라 분리 (17절)
- [x] IMU preintegration 연결 (`vio_test` core), 공시 Local BA에 IMU 잔차·속도·공유 bias (2단계·4a)
  - 노이즈: datasheet 백색잡음만 키우지 말고 bias 불확실도(초기 σ, random walk 확대)를 `results/M3/imu_check.md` 일관성 배율로 정한다. 자이로 bias 초기 추정(시각 KF 회전 대비 최소제곱, VINS식)은 2단계 초기화 맨 앞에 둔다
- [ ] 2단계 초기화: 시각 초기 지도 → 중력/스케일/bias 정렬 (전환 조건: dev_plan 2.5절)
  - [x] 3a 오프라인 정렬 모듈·평가 (`slam/vi_init`, `apps/vi_init_eval`, `results/M3/vi_init.md`, 2026-12-08): 4 s 창 스케일 오차 중앙값 4.5%, 중력 0.8°, 꼬리 p90 10~35%. 일관성·여기 조건은 꼬리를 못 거른다 → 꼬리는 4단계(VI BA, 재정렬, 스케일 급변 게이트)에서
  - [x] 3b System 연결 (`vi.init`, 기본 꺼짐, 2026-12-08, `reports/M3.md` 5절): EuRoC 9/11에서 Sim3 스케일 0.91~1.09, 중력 1~2°. check 스케일이 남은 스케일 오차를 0.02 안으로 다시 잡는다. 섭동 100회 붕괴 기준 1 대 vi 2(셋 다 V1_03)
  - [x] 3c 건강 게이트 (`vi.gate`, 기본 꺼짐, 2026-12-08, `reports/M3.md` 6절): check 스케일 |log| 점프 > 0.3(check 중력 < 10°) 또는 음수 스케일이면 리셋한다. 섭동 100회 붕괴 1(기준) → 0, 리셋 366 → 379. check 스케일은 GT 국소 스케일과 p90 5%로 맞고, check 중력은 저여기에서 신뢰할 수 없다
  - [x] (4a·4b로 해소, considerations 2.3) 정렬 스케일 오차(MH_03, V1_02, MH_04 27~43%)를 check 결과로 재정렬해 고칠지, 4단계 VI BA에 맡길지 판단한다. 깨끗한 V2_03 ate6 0.52(c_kg 0.133)의 원인도 함께 본다
    - 좌표계 변경 시 `odom`이 Sim3로 점프한다(스케일은 `map → odom` 4-DoF로 흡수할 수 없다). 평가는 "frame change at" 구간 절단으로 처리한다. 실제 출력은 VI 정렬 전에는 `odom`을 내지 않거나 미정렬 플래그를 단다. 정렬 후 재정렬·지연 정밀화의 보정분은 `map → odom`으로 보낸다 (considerations `55a37c5` 2.1 점프 처리)
  - [ ] 전환 조건 튜닝: KF 수, 성숙점 수, 시차 20 px, 가속도 여기 0.25 m/s², 정렬 잔차
  - [ ] 시각 초기 구간 KF 간 거리 비율(GT Sim3) 0.95~1.05 감시
- [x] 정지 ZUPT: M5에서 재설계·채택 완료 (`vi.zupt`, `vi.zupt_acc_std`, `vi.zupt_gyr_max`, `vi.zupt_sigma`, `reports/M5.md` 3.4절)
- [ ] 관성 정렬에 bias 사전 분산을 넣은 MAP 형태 (considerations 2.2-3): 저가속 구간에서 가속도 bias가 중력과 섞여 발산하는 것을 막는다. 최소제곱 정렬과 비교. 등속·저가속 구간에서는 `ba` 랜덤워크를 조이거나 갱신을 동결하는 변형도 함께(로봇청소기 주행의 대부분이 이 구간)
- [x] 다중 프레임 초기화 (`init.multi`, M2 시험 후 M7 VI 재판정 완료, `reports/M7.md` 8.5절): 자체 Lambda Twist P3P + `init.multi_parallax` 구현 및 재판정(`run_seq_g68`). M7 VI에서 M2의 MH 회귀는 해소되어 `m7_im3_time`(`init.multi=3, keep=0`)이 EuRoC 5개 리셋 `8→4`·quick fail `4→1`·`ate6 −8.5%`·FA 0 달성(opt-in 옵션 유지). `init.multi_parallax=1`은 `MH_05` 정지 시작 약한 초기화가 퇴화 `vi_init`(`cond=107`)로 살아남고 `keep=0`에서 루프 FA 27건 발생 → **기각(기본 `0` 유지)**
  - 기대 효과: 3뷰 이상 관측점으로 초기 지도가 두꺼워진다(quick fail 69건이 얇은 지도에서 다음 KF 재검색 실패). 다중 뷰 재투영 inlier 비율이 점 수보다 나은 초기화 품질 지표가 된다(틀린 E·블러 쌍 거부). 시작부터 KF가 4~7개라 `n_keyframes() <= 5` 즉시 리셋 구간도 짧아진다
  - 주의: 기선이 짧은 중간 KF에서 이후 새 점 삼각측량이 나빠질 수 있다(culling 대상 표시 또는 BA 전용). 비용은 1회성 BA라 작다
  - 실패해도 버리지 않고 누적 재시도: 후보 프레임 창(예: 최근 2~3 s, 트랙 2D 위치 + 선택 프레임의 특징만 보관, 수십 KB)을 유지하고 새 프레임이 들어올 때마다 다시 푼다
    - 시차 부족(퇴화)으로 실패하면 프레임을 더 모은다. 다중 뷰 불일치(블러·틀린 E)로 실패하면 잔차가 큰 프레임·트랙을 빼고 다시 푼다
    - 기준 프레임까지 이어진 트랙이 문턱 아래로 줄면 창의 앞쪽을 버리고 기준을 앞으로 민다
    - 리셋 직후에도 창을 비우지 않고 이미 모인 프레임으로 바로 다시 시도한다(리셋 후 공백 = coverage 손실 감소)
    - 주의: 반복 시도가 RANSAC 우연으로 약한 해를 수락하지 않게, 수락 기준은 다중 뷰 일관성 + 초기화 검증 구간으로 둔다
  - 구현 주의(2026-12-08 확인): 지금 `init.multi`는 중간 프레임을 시간상 등간격으로 고른다(계획은 시차 증분). 정지로 시작하는 시퀀스는 기준 프레임이 첫 프레임에 머물러(V1_01 5.35 s 스팬) 중간 프레임 대부분이 정지 구간에 떨어진다. 다시 꺼낼 때는 시차 증분 또는 움직임 시작 이후로 고른다
  - **M2에서 시험 (2026-12-08, 보고서 6.4, 기본 꺼짐):** `init.multi`, `init.multi_keep`, `init.reuse_s` 구현. 구간 quick fail 81 → 26(`klt.gain` 켬), 섭동 붕괴 0(`multi_keep=0`). 그러나 MH 계열 ATE가 약 2배(깨끗한 MH_01 0.019 → 0.147)라 보류
    - [ ] MH_01 정확도 손실 원인 찾기. 2026-12-08 확인한 것:
      - 10 s 창 스케일(GT/추정)은 40 s 뒤 양쪽 모두 일정하다(0.81 대 4.85). 계속 커지는 드리프트가 아니다
      - sim3 오차는 50~110 s 구간에서만 커진다(0.24~0.33 m, 기준은 0.04 m 이하)
      - 지도 단위가 6배 다르다(1 단위 = 0.81 m 대 4.85 m). 하지만 최종 지도에서 k0가 기준인 점의 깊이는 미터로 p50 4.3 대 4.6 m로 같다(`diag.points`, `t_dkg`, `t_dmi`). "첫 지도가 먼 점 위주"라는 가설은 지지되지 않는다
      - GT는 1403636580.84에 시작해 초기화 구간(579.8~580.0)에는 GT가 없다. 다음은 50~110 s 구간의 KF·점 수, 리셋 직전과 같은 약한 추적 이벤트를 두 실행에서 비교한다
    - `init.reuse_s`(리셋 직후 KF 프레임 재사용)는 quick fail 26 → 23으로 효과가 작다
  - 구현 메모(considerations `dd66c53` 2.2-1과 일치): 창 안에서는 KLT 트랙만으로 SfM + BA를 끝내고, 성공 시점에 선택 KF에만 BRIEF를 부여해 `MapPoint`로 승격한다. M3에서는 이 포즈에 선형 중력·스케일 정렬을 바로 잇는다
  - 판정: 구간 테스트(`config/seg_init.txt`) → 깨끗한 11개 + 섭동 세트, `c_mm11`/`p_mm` 대비 붕괴 0 유지
- [ ] 지연 스케일 재정밀화 (considerations 2.2-2, ORB-SLAM3식): 관성 초기화 후 5 s·15 s에 inertial-only BA를 1~2회 더 돌려 여기 부족으로 남은 스케일·bias 오차를 줄인다. 시각 초기 구간 거리 비율 0.95~1.05 감시와 함께 판정
- [ ] 초기화 검증 구간 (considerations 1-3, `vio_test` E3: 감지된 실패 23건 중 19건이 초기화 후 8 s 안): 초기화 뒤 일정 시간 속도·위치 도약과 정렬 잔차를 검사하고, 30 s 안 반복 실패를 표시한다
  - M2 결론(`reports/M2.md` 6.2)과 연결: 리셋 수보다 살아남은 약한 초기화가 해롭다. 점 수 문턱은 품질 지표로 부족했으므로, 이 구간의 검사가 초기화 품질 판정을 맡는다
- [ ] 중력 정렬 BRIEF 패치 (considerations 2.1-3): 중력을 영상에 투영한 각으로 패치를 돌린다. 지금의 upright BRIEF와 재방문 재현율(M2 점검 4번)로 비교. 로봇청소기는 roll이 거의 없어 이득이 EuRoC보다 작을 수 있다
- [ ] 섭동 세트 리셋 검사 (E8 기준 2/110 이하)
- [ ] 확인: 고정 KF가 없는 관성 Local BA에서 KF 간 IMU 사전적분 보관 비용 (E8 "다음 후보 (1)")
- [x] 진입 시 OpenLORIS 카메라-IMU 시간 오프셋(`td`)과 GT 지연을 IMU 로더·사전적분 연결과 함께 확인 (M0 잔여 항목; M5에서 알고리즘 오차와 동기 오차가 섞이지 않게) → `results/M3/td_check.md` (2026-12-08)
  - t265 영상 시각이 IMU보다 7.1 ms 이르다(상관 0.83 이상 10개 시퀀스 중앙값, 범위 6.3~7.9). EuRoC는 ±3 ms(분해능) 안에서 0
  - 로더 `imu.td`(기본 `auto`: OpenLORIS 0.0071, EuRoC 0), IMU 시각을 −td만큼 옮긴다. EuRoC 출력은 바이트 단위로 같다. `tests/test_m0`에 확인 추가
  - OpenLORIS GT 자세는 각속도 수준 회전 검증에 못 쓴다(상관 0.23~0.61, 오프셋 −50~+32 ms로 흩어짐). GT 위치 지연은 M5에서 위치 궤적으로 따로 본다
  - M2 구성 OpenLORIS 첫 결과(`ol_m2`, `ol_td`): office 7개 ATE 3~57 mm. home1-4는 sdrift90 48%(td 적용 후 15%, 1회 실행), cafe1-2는 32%로 붕괴 기준을 넘는다. M3 판정 세트에 OpenLORIS 14개를 넣는다
- [x] Local BA 점 표현 `1/d`(자유 KF host) vs XYZ 재판정 — M7-2에서 완료 (`reports/M7.md` 3.1절: `invdepth` outlier 2.5×·KF +35%·연산 +23%로 기각, `xyz` 주력 채택)

## M4. MIH 루프 클로저 & 4-DoF Pose Graph ✅ 완료 (`reports/M4.md`, 2026-12-11)

- *(2026-12-10 계획 수정: M3 완료 조건 대기 없이 조기 착수. 재방문 드리프트 보정 및 리셋 시 MIH 재위치로 `quick_fail` 연쇄 차단)*
- [x] **시작 게이트:** 재방문 매칭 재현율을 실제 지도로 확인 (2026-12-10, `reports/M4.md` 2절, **통과**): `diag.map_dump`, `tools/revisit_recall.py`. 0–60° 시도의 2 s 창 성공률 이전 지도 EuRoC 86%, 로봇 79%, 같은 지도 91%, 74%. 60° 이상은 ≈0. EPnP 거울 해 발견(깊이 부호 검사 필수), 근접 오차(0.3~1 m) 다수는 지도 국소 오차
- [x] 리셋 시 직전 지도로 재위치 (`reports/M4.md` 3절, **채택 → `config/m4_*.cfg`**, 2026-12-10): `slam/mih.{h,cpp}`(16-bit × 16조각, 다중 descriptor, stop-bucket, 깊이 부호 검사 PnP) + `reloc.prev=1` + `KeyFrame::imu_break`/`vi_check_after_t_`. 섭동 100 붕괴 0, 리셋 189 → 149(−21%, V2_03 121 → 81), 로봇 16 리셋 44 → 41 / ATE 0.144 → 0.142 m(`cid_apartment1_3` 0.299 → 0.266 m). `reloc.prev=2`·`reloc.lost=1`(4-DoF PG 전)은 기각
- [ ] (후속/백로그) 재방문 약한 곳 원인: V1_03(흐림) 같은 지도 2 s 창 74%, home1-1 38%, home1-4 59% (`results/M4/csv/rv_*_pairs.csv`)
- [x] MIH 통합 (16-bit × 16조각, stop-bucket), 다중 descriptor 색인 (`slam/mih.{h,cpp}`, `tests/test_m4.cpp`; 직전 지도 재위치 + 현재 지도 연령 게이트 증분 색인·하드웨어 `popcnt`·대표 descriptor 1개 색인 + 다중 descriptor 이웃 매칭 완료, 2026-12-11)
- [x] 2차 검증: 2-point 4-DoF PnP + 2회 연속 일치 + yaw 일관성 게이트 2° (`slam/pnp4dof.{h,cpp}`, `reports/M4.md` 4~5절, 2026-12-11)
  - [x] 경쟁 가설 검사 (`vio_test` E7, considerations 1-2): 최적 모델의 외곽점에서 2등 모델을 따로 찾아 지지 수 × 2 ≤ 최적 지지 수일 때만 수락(`m4l3` 27개 시퀀스 gross 오수락 0/458, 섭동 100회 0/2,755)
- [x] 루프 접합부 MapPoint fuse A/B 판정 (`reports/M4.md` 5.3절, 2026-12-11): `loop.fuse=1`은 `map→odom` 분리를 깨뜨려 `cid_apartment1_3` 리셋 36→40, odom RPE +27~82%, `V2_03` `kf_traj` ATE +21% 악화 → **기각(기본 off 유지)**
- [x] 4-DoF Pose Graph (yaw σ 3°, 순차 yaw σ 0.1°/m, Huber 3σ), `map → odom` 분리 출력 (`slam/pose_graph.{h,cpp}`, `loop.enable=1` 채택 → `config/m4_*.cfg`, `reports/M4.md` 4~5절, 2026-12-11): EuRoC 11 `kf_traj` ATE6 gmean 0.0817→0.0753 m (−7.8%), `rev_t90` 평균 0.114→0.095 m (gmean 0.0731 m), `odom` RPE 악화 0% (26/27 바이트 동일), 섭동 100회 붕괴 0 / 리셋 149→147
- [x] GT 오수락 검사 (`tools/loop_check.py`, 위치 `> 0.3 m` 또는 yaw `> 5°`, 2026-12-11): EuRoC 잔여 국소 yaw 오수락 6건의 원인이 body `+x` 수직 상방(pitch −80°~−86°)에서의 ZYX Euler 짐벌락임을 규명해 world-+z twist yaw(`atan2(R10−R01, R00+R11)`) + 지오데식 `yaw_mo`로 수정(`reports/M4.md` 5.1·5.4절). `m4l3` EuRoC 깨끗한 11 **0/261 (0.00%)**, 섭동 100 **0/2,755 (0.00%)**, 로봇(스케일 0.488인 `cid_office_3` 제외) **0/62 (0.00%)**, 전체 gross·회전 오수락 **0%** 달성
- [x] 비용 (`reports/M4.md` 5.1·5.2·5.4절, 2026-12-11): 하드웨어 `popcnt` + 스크래치 버퍼 + 연령 게이트 색인 + `loop.mih_rep_desc=1`, `vote_ham=40`, `query_kps=350`, `stop=32`로 단독 idle `loop_ms` p50 `46.2–51.0 ms` → **`1.66–6.72 ms`** (병렬 `-j 4` EuRoC **6.49 ms** / 로봇 **6.71 ms** / 섭동 100 **7.58 ms**, 목표 `< 10 ms` 달성)

## M5. 장기 주행 & 다중 세션 ✅ 완료 (`reports/M5.md`, 2026-12-11)

- [x] 이어 붙인 시퀀스 실행기 (`2026-12-11`, `reports/M5.md` 3.1절): `Sequence::open_concat()` + `System::track()` 세션 간격(`> 10 s`) 즉시 리셋 + `tools/eval.py` `CONCAT_SEQS`. `MH_01→05`(ATE6 0.146 m, cov 0.98), `V1_01→03`(ATE6 0.067 m, cov 0.95, 1,280 KF / 127 루프), `V2_01→03`(ATE6 0.101 m, cov 0.96, 112 루프) 모두 붕괴 0
- [x] 지도 직렬화 (pose, multi-desc MapPoint, 공시 링크; 이미지 제외) 및 재세션 재위치 (`2026-12-11`, `reports/M5.md` 3.2절): `Map::save`/`load` (`LSMAP001`), `map.save`/`map.load`, `tests/test_m5.cpp` (`ctest` 5/5). `MH_01→02`(17 MB, 첫 프레임 재위치, ATE6 0.124→0.052 m −58%), `V1_01→02`(16 MB, 첫 프레임 재위치, ATE6 0.062→0.052 m, 교차 루프 GT 오수락 0/41), `office1-1→1-2`(4.4 MB, 미겹침 시 안전 폴백, 오수락 0)
- [x] OpenLORIS + CID 로봇 16개 평가 (`2026-12-11`, `reports/M5.md` 3.4절): `results/M5/robot_z_metric.csv`, `robot_z_sim3.csv`
- [x] ZUPT 재설계 (`2026-12-11`, `reports/M5.md` 3.4절, **채택 → `config/m5_robot.cfg`**): 시각 흐름 + `vi.zupt_acc_std=0.05` + `vi.zupt_gyr_max=0.03` + `vi.zupt_sigma=0.1` + `vi.zupt_huber=3.0`. `cid_office_3` 오판 리셋 3→0회(ATE6 0.237→0.213 m, `rev_t90` 0.714→0.197 m), 로봇 16개 기하평균 `ate4` −2.6%(`office1-7` 0.065→0.024 m), `rpe1_t50` −6.2%, 리셋 41→41
- [x] 플랫폼별 설정 분리 (2026-12-09, results/M3/imu_k.md 5절): `config/m3_robot.cfg`(제품 기본, 정지 시작 on, ZUPT off)와 `config/m3_euroc.cfg`(회귀·안정성 확인). 플랫폼 키: ZUPT 문턱(드론 정지 흐름 p90 0.06~0.18 px, 로봇 0.05~0.07 px), 정지 시작 초기화. `vi.ba_acc_k`는 실측상 플랫폼 차이가 없어 공통(results/M3/imu_k.md), 제품 IMU로 `tools/imu_noise_k.py` 재측정
- [x] CID-SIMS `office_3` 고정 KF 스케일 구속 검증 (`2026-12-11`, `reports/M5.md` 3.3절): `vi.ba_fixed_max=1`로 고정 KF를 1개(게이지 앵커)로 줄이면 `cid_office_3` `kf_traj` ATE6 1.106→0.329 m(−70%), 루프 오수락 8→0으로 해소되나, 저가속 평면 주행(`office1-*`/`home1-*`)에서 스케일 구속이 사라져 로봇 16개 전체 `ate6` +80.6% 악화 → **기본 off 유지**, 휠 오도메트리 약결합에서 해결. (`vi.init_ba_prior`도 옵션으로 추가). `apartment1_3` 제자리 회전 구간은 후속 유지
  - [x] 어안(KB4) KLT 초기 흐름 예측 → 기본 off 옵션 유지 (2026-12-10, `reports/M3.md` 16.2절): `PinholeCamera::project_distorted()`, `klt.pred_distort`(기본 0), `tests/test_m0.cpp`. OpenLORIS 14 + CID 2 A/B(`kd0_ol` 대 `kd1_ol`)에서 KLT inlier p50 ±1~4, KF 비율 같음(중립), ATE4 0.177 → 0.201 m, 리셋 44 → 44
- [x] MapPoint Aging (`cull.max_miss`) 및 O(1) 상한(`ba.max_pts`) 검증 (`2026-12-11`, `reports/M5.md` 3.5절): `MH_01_05`는 자연 O(1)(12.60→11.74 ms). 좁은 방 반복(`V2_01_03` 1,000+ KF)에서 `ba.max_pts=400`은 `ba_p50` 112→102 ms O(1)을 달성했으나 리셋이 5→13(`cull.max_miss=30` 병행 시 5→12)으로 늘어 **기본 off 유지**, M7 커널 치환에서 비용 해소
- [x] 휠 오도메트리 약결합 (옵션, Huber 게이트, `2026-12-11`, `reports/M5.md` 3.6절, **채택 → `config/m5_robot_wheel.cfg`**):
  - 지상 로봇 전용 옵션으로 분리(EuRoC 코어 바이트 동일, `wheel.enable=0` 기본):
  - [x] 휠 스케일 즉시 초기화(`wheel.init=1`, `vi_init_align` `scale_known`): `cid_office_3` `vi_init` 조건수 69.3→6.19
  - [x] 비홀로노믹 소프트 제약 `v_y ≈ 0`, `v_z ≈ 0` + 전진 속도(`WheelVelCost`, Huber `wheel.huber=2.0`, `tests/test_m5.cpp` 수치 미분 `4.40e-09` 검증)
  - [x] 휠 슬립·들림 감지(`wheel.slip_w=0.3`, `wheel.slip_v=0.5`): `cid_apartment1_3` 25건·`cid_office_3` 3건 슬립 차단
  - [x] 바퀴 반경 저빈도 온라인 보정(`wheel.calib_scale=1`): `m5_w_soft`(`config/m5_robot_wheel.cfg`, 로봇 16개 전체)에서 `0.90–1.01` 자동 수렴, **루프 오수락 0/275 (0.0%)**, `sim3 ate6` −6.0%, `rpe1_t50` −2.1%, `cid_office_3` ATE6 `0.237→0.163 m`(−31%) / `sdrift90` `9.1→4.5%` / `rev_t90` `0.714→0.187 m`, `cid_apartment1_3` `kf_ate6` `0.688→0.308 m`
  - [ ] (조건부) 평면 주행 중력 soft prior: roll/pitch 드리프트나 `ba_z`–중력 공선성이 확인될 때만
- [x] 바닥 높이 반사점 필터 (`tri.floor_z`, 기본 `0`, `reports/M7.md` 8절): `cid_office_3` `sdrift90 18.4→8.3%` 개선이나 루프 오수락 4건(`0.47–0.82 m`) 및 `office1-4` 소폭 악화로 광택/유리 바닥 전용 opt-in 옵션 유지
- [ ] 경량 동적 물체 마스킹 (considerations 2.1-11): IMU 예측 대비 재투영 잔차가 군집으로 튀는 격자 셀을 일시 제외. OpenLORIS 사람·문 구간에서 필요할 때만
- [ ] KB4 왜곡 LUT (considerations 2.1-13): 반복 unproject 비용이 프로파일에 보일 때
- [x] 메모리·KF당 시간 O(1) 확인 (`reports/M7.md` 7.3절 M7-11): 무손실 Streaming Schur + 하삼각 팩킹 `S`로 DMA 작업셋 피크 `202.3 KB (< 256 KB IDM)`, `ba.max_pts_grid=600 + ba.max_free=12`로 전체 Arena 피크 `205.4 KB (< 256 KB)` 및 `V1_03` 리셋 0 확인

## M6. 추적 실패 복구 ✅ 완료 (`reports/M6.md`, 2026-12-12)

- *(2026-12-10: `State::Lost` 0.5 s IMU 투영 복구 `track.vi_coast_s`는 M3 5d로 앞당겨 착수. 2026-12-12: 나머지 항목 구현·검증 완료 → `config/m6_euroc.cfg`, `config/m6_robot.cfg`, `config/m6_robot_wheel.cfg`)*
- [x] Health Gate (BA 연속 거부 `health.max_ba_reject`, 속도 `health.max_vel`, 위치 점프 `health.max_dp`, bias 상한 `health.max_ba`/`max_bg`, 누적·무중력 스케일 드리프트 `health.scale_hard`) — `m6_bo05/cid_office_3` 침묵 붕괴(`sdrift90 52.0% → 27.2%`) 해소, 클린 27개 오탐 검사 후 `health.max_ba=10.0` 확정 (`reports/M6.md` 3~4절)
- [x] IMU-only coast-through 0.5 s 상한(`track.vi_coast_s=0.6`, 20 Hz 1프레임 양자화 포함) + 출력 상태 플래그·6-DoF 포즈 공분산 (`out.state=1` → `state.csv`, `track.coast_output=1`, `compute_pose_cov()` + `ImuPreint::cov` 전파, `tests/test_m6.cpp`)
- [ ] (조건부, 생략) BA·지도와 격리된 단기 KLT 브리지 (considerations `55a37c5` 2.2): 0.5 s 암전에서 coast-through만으로 리셋 0 및 연속 포즈 출력이 달성되어 불필요
- [x] 재위치 우선 복구 (MIH + 2-point 4-DoF PnP + 경쟁 가설, `reloc.pnp4=1`; `up_c`는 최근 0.15 s 원시 IMU 가속도에서 추정, `bo30` 5/5 100% 복구)
- [x] 게이트된 안전 재초기화 (재위치 미일치 시 새 서브맵으로 안전 재초기화 후 `vi_init` 정렬)
- [x] 서브맵 분할·병합 (Atlas식, `submap.max_count=4`, `submap.max_kfs=400`, `submap.merge=1`, `Map::transform`/`Map::merge_from`, `PoseGraph::add_node` `seq_break` + 병합 루프 엣지): `kid08`/`kid15` 병합 3건, 실주행 `cid_apartment1_3` 동결 14회 · 상한 퇴출 5회 · 재위치 4회 · 병합 4회 검증
- [x] 시나리오: kidnapped(`--gap 30,8`, `--gap 30,15`), 암전 0.5 s / 3.0 s (`--blackout 30,0.5`, `--blackout 30,3.0`, `scripts/run_m6_scenarios.sh`, `tools/m6_summary.py`): M6 24회 침묵 붕괴 **0**, 클린 27개 루프 GT 오수락 **0/473 (0.0%)**

## M7. 자체 커널 치환 & DSP 프로파일링 ✅ 완료 (`reports/M7.md`, 2026-12-12, 1차 BA/Pose-only + 2차 OpenCV 프론트엔드 치환 완료)

### M7 1차: Ceres → `float32` / Arena BA & Pose-Only ✅ (`reports/M7.md`, 2026-12-12)

1. **M7-1. 핵심 커널 기반 마무리 및 단위 테스트·바이트 동일성 검증** ✅ (2026-12-12, `297c222`, `run_seq_g58`)
   - [x] `slam/kernel/` (`arena.h`, `real.h`, `opcount.h`, `small.h`, `ba_kernel.{h,cpp}`) + `optimizer.{h,cpp}` (`ba.kernel`, `track.pose_kernel`: `ceres|f64|f32|f32c`) 정리 및 `test_m7` 포함 `ctest` 7/7 통과
   - [x] `ba_kernel.cpp` 셋업 경로 소규모 `std::vector`도 Arena로 이전해 hot path 동적 할당 0 달성
   - [x] 기본값(`ceres`)에서 `m6_clean` 기준선(`V1_01_easy`) 대비 바이트 동일성 확인 및 스냅샷(`run_seq_g58`) 고정
2. **M7-2. `1/d` (1×1 Schur) 재판정 및 `f64`/`f32` 커널 정확도·안정성 대조** ✅ (2026-12-12, `reports/M7.md` 3.1절)
   - [x] 대표 시퀀스 A/B(EuRoC 4 + 로봇 2): `invdepth` (1×1 Schur)는 GFTT 새 검출 노이즈가 host 광선에 고정되어 BA outlier 2.5×·KF +35%·전체 연산 +23% 악화 → **`ba.point=xyz` (3×3 Schur) 주력 채택**, `invdepth`는 참고 옵션 유지
   - [x] `f64`/`f32` (`xyz`) 커널이 Ceres 대비 동등 이상 정확도·0 리셋 증가 및 2~3× 속도 향상 확인
3. **M7-3. DSP 프로파일링 (연산 수 · Arena 피크 · 단독 idle 비용)** ✅ (2026-12-12, `reports/M7.md` 3.2절)
   - [x] `tools/m7_profile.py` 작성 및 `f32c` phase별 연산 수·Arena 피크·단독 idle 대조 완료 (`results/M7/profile_idle.md`, `profile_clean27.md`)
   - [x] 최종 `m7_idle_f32`: 단독 `ba_ms` p50/p90 `155.5/195.6 → 52.7/62.9 ms` (**3.0–3.1×**), `ops_ba` `83.6/104.8 Mops`, 1 GOPS DSP p90 점유율 **55.4% (여유율 44.6%, PASS)**, 병목 1순위 `PH_BA_SCHUR` (72.3%), Arena 피크 `1.60–1.71 MB`
4. **M7-4. BA 커널 최적화 및 활성 서브맵 상한 튜닝 (기본 off 옵션 A/B)** ✅ (2026-12-12, `run_seq_g59`, `reports/M7.md` 3.2절)
   - [x] 무손실 커널 최적화 채택: `[vb, poses]` 변수 순서 + `ldlt_factor_env`/`ldlt_solve_env` (`solve` 25.4%→7.9% 4.2× 감축, `ba_vi` `f32` 정밀도 300× 향상), `xyz` 미사용 버퍼 생략, `Wt` 자유 KF 관측 전용 할당(Arena 2,360→1,680 KB), Schur 대각 상삼각, 점 불확실도 `sigma` 출력
   - [x] `ba.model_stop=2e-4` 채택 (`ba_iters` 10.0→6.9, `ops_ba` −45% vs `g58`), `ba.max_ops` 추가. `ba.max_free=10 + ba.max_pts=500~600`은 `V1_03` 리셋 +1로 기본 기각(저메모리 파레토 옵션 `656 KB` / `22.4%` DSP로 문서화)
5. **M7-5. 최종 회귀 검증 · 설정 반영 · 보고서(`reports/M7.md`)** ✅ (2026-12-12, `reports/M7.md` 3.3~3.4절)
   - [x] `config/m7_euroc.cfg`, `config/m7_robot.cfg`, `config/m7_robot_wheel.cfg` 최종 판정: 클린 EuRoC 11(붕괴 0, 리셋 9→7, `ate6 +1.4%`, `sim3 ate6 −10.5%`, 루프 오수락 0/261), 로봇 16(리셋 44→36, cov +1.4%, `sim3 ate6 −6.6%`, 루프 오수락 0/332), 섭동 100회(리셋 153 / 70실행, 루프 오수락 1/3,313, 실제 SLAM 붕괴 0)
   - [x] `reports/M7.md`, `results/M7/`, `docs/handoff.md`, `docs/TODO.md` 갱신 및 커밋·푸시

### M7 2차: OpenCV 프론트엔드 자체 커널 치환 & 마무리 ✅ (`reports/M7.md` 7절, 2026-12-12)

6. **M7-6. 자체 KLT + 광도 보정 커널 (`cv::calcOpticalFlowPyrLK` / `buildOpticalFlowPyramid` 치환)** ✅ (2026-12-12, `31a11ec`, `run_seq_g61`)
   - [x] `slam/kernel/klt_kernel.{h,cpp}` (`float32` + Arena, 2×2 box 피라미드 + IC-LK + 사전계산 이중선형 가중치 + FB 체크 + 광도 보정 `klt.photo = none | mean_norm | affine`, `opcount` `PH_KLT_PYR`/`PH_KLT_TRACK`)
   - [x] `klt.kernel = opencv | own` (기본 `opencv`, `KLT_BYTE_IDENTICAL` 통과), `ctest` 7/7 통과(`test_m7` 서브픽셀 `0.05–0.06 px`, 1.7× 노출 점프 `mean_norm 0.022 px` / `affine 0.034 px`, FB 차단). A/B 판정: **`klt.photo=mean_norm`, `klt.own_win=15` 채택** — OpenCV 대비 `pyr_ms` **8× 단축**(`0.574→0.073 ms`), `lk_ms` **13–23% 단축**(`V1_01` `12.88→9.87 ms`, `V1_03` `7.81→6.17 ms`), EuRoC 4개 `ate6` `0.137→0.136 m` / `sim3 ate6` `0.086→0.075 m (−13%)`
7. **M7-7. 자체 GFTT + upright BRIEF 커널 (`cv::goodFeaturesToTrack`, `cv::ORB::compute` 치환)** ✅ (2026-12-12, `fbcd91c`, `run_seq_g62`)
   - [x] `slam/kernel/feat_kernel.{h,cpp}` (활성 옥타브 `{0,2,4}` 이중선형 리사이즈 + 분리형 Shi-Tomasi $\lambda_{\min}$ + 격자 NMS + 분리형 5×5 가우시안 + 클린룸 upright 256-bit BRIEF-G II, `opcount` `PH_FEAT_DETECT`/`PH_FEAT_DESC`)
   - [x] `front.feat_kernel = opencv | own` (기본 `opencv`, `FEAT_BYTE_IDENTICAL` 통과), `ctest` 7/7(`8 feat_kernel`: `mono_ham_med=1`, `rand_ham_avg=128.3`). A/B 결과: `orb_ms` **3.0–4.9× 단축**(`V1_01` `36.9→11.6 ms`, `office1-4` `105.3→21.3 ms`, `cid_office_3` `30.7→8.9 ms`), 붕괴 0, 루프 GT 오수락 **0 / 248 (0.0%)**, `V1_01` `sim3 ate6` `0.019→0.014 m` / `V2_03` cov `0.84→0.89`
8. **M7-8. 자체 카메라 왜곡 보정 · P3P 기하 커널 (`cv::undistortPoints`, `cv::fisheye`, `cv::solvePnPRansac` 치환)** ✅ (2026-12-12, `run_seq_g65`)
   - [x] `slam/camera.{h,cpp}` (`cam.kernel=opencv|own`: RADTAN 2×2 Newton `rt 1.21e-4 px`, KB4 1D Newton `vs_cv 4.99e-4 px` / `rt 1.27e-13 px`, `t<=1.569` 클램핑) 및 `slam/kernel/pnp_kernel.{h,cpp}` (`reloc.pnp_kernel=opencv|own`: Lambda Twist P3P `1.71e-15 rad` + 결정적 MSAC RANSAC `50/50`)
   - [x] hot path Ceres·OpenCV 호출 **0** 달성, `test_m7` 10/10 · `ctest` 7/7 · `M789_BYTE_IDENTICAL` 통과
9. **M7-9. Schur 점 불확실도 `σ` culling 연결 & M6 `coast_output` 속도 가드 수정** ✅ (2026-12-12, `run_seq_g64`)
   - [x] `ba.cull_sigma` (`0` 기본): `0.5 m` 시험 시 `V1_01` cov `0.96→0.90`, `V1_03` 리셋 `0→1` → **기본 off 유지(기각)**
   - [x] `slam/system.cpp:1095` `coast_output` 속도(`fr_v_ <= health.max_vel`)·변위(`<= health.max_dp`) 가드 추가 → `MH_05` 섭동 2건 `o0_s1` `102.0%→27.0%`, `o3_s4` `346.8%→4.1%` (**붕괴 0/100**)
10. **M7-10. 전체 자체 커널 통합 판정 & `reports/M7.md` 최종 갱신** ✅ (2026-12-12, `run_seq_g65`, `reports/M7.md` 7.2절)
    - [x] `config/m7_{euroc,robot,robot_wheel}.cfg` 100% 자체 커널 풀스택 27개 회귀 검증 완료: EuRoC 11(붕괴 0, `sim3 ate6 −12.0%`, `pyr 8.0×`, `orb 1.8×`, `ba 2.2×`), 로봇 16(`office1-3`까지 16/16 완주, `sim3 ate6 −16.6%`, `pyr 7.9×`, `orb 1.9×`, `ba 2.6×`), 전체 파이프라인 연산 수 **`1,319 MOPS` (1.32 GOPS)** 확정
11. **M7-11. 256 KB IDM 타깃 DSP 최적화 (Streaming Schur + Packed `S` + 격자 균형 점 상한)** ✅ (2026-12-13, `run_seq_g66`, `reports/M7.md` 7.3절)
    - [x] M7-11a 무손실 Streaming Schur + 하삼각 팩킹 `S` (`ldlt_factor_env_packed`): 전체 Arena 피크 `1,870 → 388.5 KB` (**4.8×↓**), DMA 작업셋 피크 **`202.3 KB` (< 256 KB IDM, 점 상한 0)**, `ba_ms` p50/p90 **−26%/−35%** 추가 단축, 붕괴 0 / 리셋 동일
    - [x] M7-11b 공간 균형 8×6 격자 점 상한 `ba.max_pts_grid` (기본 `0` = 꺼짐): `grid=800` 작업셋 피크 `152.1 KB` · `ba_ms` −44/−49% · `V1_03` 리셋 0, `grid=600 + free=12` 전체 Arena 피크 **`205.4 KB` (< 256 KB 완전 상주)** · `V1_03` 리셋 0

### M7 후속 / 선택 확장 백로그

- [ ] BA 추가 후보 (`vio_test` E2/E3/E6, considerations 2.3-4): Powell dogleg, warm start, 후반 redescending polish·MAD 적응 Huber, phase 간 arena 시분할
- [x] 광도 보정 KLT 커널 — M7-6에서 구현·판정 완료 (`klt.photo=mean_norm|affine`, `mean_norm` 채택, `reports/M7.md` 7.1절)
- [ ] 착탈식 Sparse Stereo 옵션 검증
- [ ] 추적·매핑 경로 분리 (considerations `55a37c5` 2.1): KLT + IMU pose-only 매 프레임 8~10 ms 고정, KF 백엔드 비동기 처리(평가용 동기·결정적 모드 유지)

## ablation 백로그 (마일스톤 밖)

- [x] MIH 조각 비트 수 12 / 14 / 16 (`loop.mih_bits`, `reports/M7.md` 8절): `16-bit` (`8.0 MB`, 기본) 최속(`7.23 ms`), `14-bit` (`2.25 MB`, 3.56×↓) 정확도 동등(`ate6 0.118 m`, 리셋 4, FA 0, 저메모리 파레토), `12-bit` (`672 KB`)는 로봇 비트 동일이나 EuRoC `V2_03` 리셋 +1
- [x] descriptor 수 `K` = 1 / 2 / 4 (`map.max_desc`, `reports/M7.md` 8절): EuRoC는 `K=1/2`에서 루프 절반(`197→110`)·리셋 +1로 기본 `4` 유지. 평면 로봇은 `K=1`에서 루프 유지 + `loop_ms −28%`
- [x] 고정 고리 크기 (`ba.max_fixed` 8 / 15 / 20, `reports/M7.md` 8절): `15`/`8`은 `ba_ms` 4–10% 절감에 비해 `sim3 ate6` 악화·리셋 +1·루프 감소 → 기본 `20` 유지
- [ ] 영상 밝기 전처리 → M2 점검 6번으로 옮김
- [ ] 불확실도 기반 탐색 반경 (considerations 2.1-5): M3 이후 점 깊이·포즈 공분산이 생기면 `search_local` 고정 반경과 비교
- [ ] 원거리 저시차 점 bearing-only 처리 (considerations 2.2-6)
- [ ] 회전 보상 시차 기반 KF 판단 (considerations 2.1-6, VINS-Mono식): 지금 KF는 트랙 감소(`klt.kf_ratio`, `klt.min`)로 생긴다. 제자리 회전에서는 점이 시야를 벗어나 재검출 KF가 필요하므로 그대로 대체할 수는 없다. 대신 회전 보상 시차가 작은 KF는 새 점 삼각측량을 건너뛰거나 culling 우선 대상으로 두는 변형을 M3에서 본다(로봇청소기 제자리 회전 구간, OpenLORIS)
- [ ] 2계층 점 승격 (considerations 2.1-8): 트랙 길이·시차·재투영 조건을 만족한 점만 영구 `MapPoint`로. 지금도 새 점 culling(found ratio, 2 KF 뒤 관측 수)이 비슷한 역할을 하고, 삼각측량 스케일 일관성 검사(거리 비 vs 옥타브 비)는 이미 있다(`reports/M2.md` 7절). 메모리 압박이 확인되면 검토

## considerations 보류·기각 (`dd66c53` 번호 기준, 판단 근거)

- 보류(M7 이후, 자체 커널 필요 → dev_plan 1.1 M0~M5 원칙과 충돌):
  - SVO식 sparse image alignment(2.1-1), host-KF 패치 정합(2.1-2), ZNCC KLT(2.1-4), 확률적 depth filter(2.1-9, BA prior로는 쓰지 않음), edgelet(2.1-10)
  - host-KF 정합의 "KLT 연쇄 드리프트"는 지금 구조가 KF마다 새로 검출하므로 영향이 작다
- 보류(하드웨어 확정 후): 롤링 셔터·`td` 온라인 추정(2.2-4, EuRoC는 글로벌 셔터라 검증 불가. OpenLORIS `td` 오프라인 확인은 M3 항목), `R_CI` 온라인 보정(2.2-5), AE/게인 메타데이터 밝기 보정(2.1-4)
- 기각: MSCKF식 비키프레임 갱신(2.1-12). 현재 pose-only + KF BA 구조와 맞지 않고 이득 근거가 없다

## 정리/결정 대기

- [ ] `vio_test` 미해결 항목 중 이식 시 재확인할 것: core `ba_marginalize` `vision_pivot` 기본값(M7에서 marginalization을 쓰지 않으면 해당 없음), BA 후 `R` 정규직교성 누적

## 마지막에 해볼 만한 일

- [ ] 면적 기준 KF 예산: 같은 구간 반복 주행에서 KF 수가 시간이 아니라 면적에 비례하도록 한다(재방문 인식 + 중복 culling + 바닥 격자 × 방향 셀당 KF 상한). 필요하면 지울 KF를 마지널라이제이션 + 그래프 희소화로 요약(비선형 팩터 복구 NFR, considerations 2.3-3)
