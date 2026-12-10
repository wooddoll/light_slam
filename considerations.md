# 개발 고려사항 (`considerations.md`)

초기화 및 갱신: 2026-12-10 (기준 커밋: `b50610b` + 로컬 실험 브랜치 작업)

> 기존 `09d6d53` 항목(5a `track.vi_bg`, 5b `m5f` 채택 후보, MH_02 재정렬 종결, `m3_euroc.cfg` 종합표 등)은 `b50610b`까지 `TODO.md`·`reports/M3.md`에 반영되었으므로 초기화하고, 2026-12-10 리셋 원인 분해·격차 분석·계획 수정 사항을 정리한다. 개발/구현 측에서는 읽기 전용으로 참조한다(`dev_plan.md` 4절).

---

## 1. M3 현황 평가 및 리셋 원인 분해 (`b50610b`)

- **성과:** 침묵 붕괴 **0회** 유지, 5b 재설계(`m5f`: `track.vi_prior_weak=50` + `track.vi_pred=2`)로 섭동 리셋 263 → 242, 로봇 ATE 0.169 → 0.149 m 달성.
- **리셋 원인 분해 (`diag_m3e`, `diag_m3r`, `diag_m3e.p`, `diag_m5f.p`):**
  - 깨끗한 EuRoC 11 (`diag_m3e`, 12회): `quick_fail_pre_vi` 연쇄 7회(58.3%), `post_vi:klt_fail` 5회(41.7%, V2_03 10 Hz 프레임 드롭 구간 3회).
  - CID `apartment1_3` (`diag_m3r`, 37회): `quick_fail_pre_vi` 연쇄 21회(56.8%), `post_vi:klt_fail` 11회(29.7%), `kf_reacq_fail` 2회, `vi_gate` 1회, `pre_vi` 2회.
  - V1_03 + V2_03 섭동 ×20 (`diag_m3e.p` 110회 → `diag_m5f.p` 90회): `quick_fail_pre_vi` 연쇄 ~48%, `post_vi:klt_fail`(+drop) ~48%, `vi_gate` 0회.
- **핵심 진단:**
  1. 전체 리셋의 약 절반은 **1차 추적 실패 → 즉시 리셋 → 얇은 초기 지도(`n_kf <= 5`)에서 재실패하는 `quick_fail` 연쇄**다.
  2. 나머지 절반은 **KLT 실패 / 프레임 드롭 / 급회전으로 `State::Lost`에 진입한 뒤, IMU 예측을 전혀 쓰지 않고 순수 시각 `track_reference()`만 20프레임 반복하다 리셋**되는 구조 때문이다.
  3. E8 VIO / ORB-SLAM3 / VINS 대비 격차의 주요 원인은 (1) `State::Lost` IMU 복구 부재, (2) MIH 루프 클로저·재위치 부재(재방문/장기 드리프트 및 리셋 시 지도 폐기), (3) `quick_fail` 연쇄, (4) 관성 정렬·BA의 bias MAP 및 고정 KF 스케일 구속 문제다.

---

## 2. 계획 수정 (마일스톤 경계 조정, 2026-12-10)

`dev_plan.md` 전체를 다시 쓰지 않고 **M3 / M4 / M6 경계만 현실화**한다.

1. **0.5 s IMU coast-through를 M6 → M3로 앞당김:**
   - 기존 M3 완료 조건("섭동 리셋 E8 VIO 이하")의 핵심 수단인 0.5 s IMU coast-through가 M6로 밀려 있어, M3 단독으로 리셋 목표를 달성할 수 없는 구조였다.
   - `track.vi_coast_s`(lost 상태 IMU 투영 복구)와 `track.vi_motion_map`(KLT 실패 시 IMU 예측 포즈 폴백)을 M3에서 바로 구현·평가한다.
2. **M4(MIH 루프 클로저 + 4-DoF Pose Graph + 재위치) 조기 착수:**
   - M3 리셋이 E8 수준으로 내려올 때까지 기다리지 않고, M4를 우선/병행 착수한다.
   - MIH 재위치가 들어와야 리셋 시 지도 폐기와 `quick_fail` 연쇄를 구조적으로 끊고, 재방문·장기 ATE를 ORB-SLAM3/VINS 수준으로 끌어올릴 수 있다.
3. **M3 완료 조건 조정:**
   - M3는 "침묵 붕괴 0 + 메트릭 스케일/국소 RPE 안정화 + IMU prior/coast-through 적용으로 리셋 유의미 절감"으로 정리하고, E8 VIO 수준 리셋(2/110) 및 재방문·장기 ATE 달성은 M4(MIH 재위치·루프 클로저) + M6(서브맵 유지·병합) 결합 단계에서 최종 판정한다.

---

## 3. 우선순위 실행 항목 (2026-12-10)

1. **[완료 · 기본 off 유지] 어안(KB4) KLT 초기 흐름 재왜곡 (`klt.pred_distort`):**
   - `PinholeCamera::project_distorted()` 추가(`slam/camera.{h,cpp}`), `klt_track()` 재왜곡 옵션(`slam/system.{h,cpp}`), 단위 테스트(`tests/test_m0.cpp`, `ctest` 3/3 통과).
   - OpenLORIS 14 + CID 2 A/B (`kd0_ol` vs `kd1_ol`): KLT `klt_inl` p50 ±1~4, `kf%` 동일(중립), ATE4 0.177 → 0.201, 리셋 44 → 44. 기본값 `0` 옵션으로 유지.
2. **[완료 · 유망, 기본 off 유지] `State::Lost` 0.5 s IMU coast-through + `track_motion_map` IMU 포즈 폴백 (`track.vi_coast_s`, `track.vi_motion_map`):**
   - `slam/system.{h,cpp}` 구현, `ctest` 3/3 통과, 기본값 `0` V1_01 바이트 동일성 확인.
   - A/B 결과(`coast_m3e`, `coast_m3e.p`, `coast_rob`): 침묵 붕괴 **0**, EuRoC clean 11 리셋 12 → **9 (−25%)**, V1_03+V2_03 섭동 ×20 리셋 110 → **88 (−20%, V2_03 100→79)**, 로봇 16 리셋 44 → 44(중립).
   - 후속: `m5f`(`track.vi_prior_weak=50`) + `track.vi_coast_s=0.5` 결합 시드 1~4 섭동 100회 판정 후 설정 반영 결정.
3. **[다음 최우선] M4 MIH 루프 클로저 · 4-DoF Pose Graph · 재위치 착수:**
   - 시작 게이트(재방문 매칭 재현율) 확인 후 `vio_test` MIH + 2-point 4-DoF PnP + 경쟁 가설 검사 + 4-DoF Pose Graph 순으로 통합.
4. **[후속] 관성 정렬 bias MAP + CID `office_3` 고정 KF 스케일 구속 점검:**
   - 저가속 평면 주행의 `b_a`–중력 공선성 완화와 고정 KF 고리의 이전 스케일 고착 해소(`TODO.md` M3·M5).





