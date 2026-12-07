# 개발 고려사항 (`considerations.md`)

작성: 2026-12-07 (기준 커밋: `7359e64`)

> 이 문서는 설계 판단·리뷰·우선순위 가이드를 정리한다. 개발/구현 측에서는 읽기 전용으로 참조한다(`dev_plan.md` 4절).

---

## 1. 구현 원칙: OpenCV / Ceres 유지 (M0~M5)

- **검증된 오픈소스(OpenCV, Ceres, Eigen)로 처리할 수 있는 연산 커널은 당분간 자체 재작성하지 않는다.**
  - 예: GFTT/ORB 검출기, upright BRIEF 계산, LK 광류, Local BA / Pose-only 솔버 등.
- **근거:** 초기 단계에서 커널을 직접 작성하면 실행 시간 이점을 빨리 볼 수는 있으나, 정확도 저하나 리셋·붕괴가 발생했을 때 **알고리즘 구조의 문제인지 자체 커널의 결함·미세 차이인지 구분하기 어려워진다.**
- **비용 관리 방향 (M0~M5):**
  - 커널 내부 최적화가 아니라 **호출 횟수와 문제 크기(그래프/이웃 상한, 활성 서브맵 크기 등)** 차원에서만 제어한다.
  - 자체 커널 치환(`float32`, arena allocator, `1×1` Schur, 경량 특징점/디스크립터 커널 등)은 알고리즘 구조와 정확도가 충분히 검증된 **M7**에서 기준선(OpenCV/Ceres)과 대조하며 진행한다.

---

## 2. M2 현황 평가 및 마무리 기준 (M3 전환 판단)

### 현재 성과
- `config/m2_gftt.cfg` (GFTT 3레벨 + upright BRIEF + 비키프레임 KLT + `tri.starve_points=0` + `klt.motion_map=1`)로 **섭동 50회(5개 시퀀스 × 10) 붕괴 0회**, 깨끗한 EuRoC 11개 기준 M1 대비 **ATE −51%, RPE 1 m −44%**를 달성했다(`reports/M2.md`).
- 포인터 키 `std::map` 순회로 인한 비결정성 결함을 해결해 실험 비교의 신뢰 기반을 확보했다(`f7e77b6`).

### M2에서 과투자하지 않을 것
- **GFTT CPU 비용 최적화:** 전 화소 고유값(`cornerMinEigenVal`)을 대체하는 커스텀 검출기나 자체 BRIEF 작성으로 프론트엔드 시간을 줄이려는 시도는 중단한다(1절 원칙).
- **순수 단안에서의 V1_03/V2_03 리셋·KF 비율(34%) 완전 해소:** 빠른 회전·프레임 드롭 구간에서의 리셋과 높은 KF 비율은 순수 단안의 구조적 한계가 크며, M3(IMU 통합)에서 KF 빈도와 추적 안정성 양상이 크게 달라진다. 순수 시각만으로 과도하게 튜닝하지 않는다.

### M2 마무리 전 필수 점검 항목 (구조·로직 문제만 정리)
1. **초기화 직후 재검출률 급락(16/93) 및 초기 리셋 원인 규명**
   - 깨끗한 실행 리셋(20회)과 V2_03 섭동 리셋의 절반이 초기화 직후에서 발생한다. 이후 구간(~75%)과 대조적이므로 구조적 버그 가능성이 높다. 우선 확인 대상:
     - `Matcher::search_local` (`slam/matcher.cpp`): 후보 옥타브 범위가 `[max(0, lvl - 1), lvl]`로 고정되어 있다. `gftt.level_step = 2`(검출 옥타브 `0, 2, 4`)에서는 `predict_level`이 `1` 또는 `3`을 반환할 때 인접 유효 옥타브(`2`, `4`) 점이 배제된다.
     - `System::track_seeded` (`slam/system.cpp`): `search_local(cur_, seeds, 1.0)`이 `gftt.radius = 2`를 반영하지 않고 반경 `1.0`을 사용한다. 여기에 `map_.n_keyframes() <= 5` 구간 즉시 리셋 조건이 겹쳐 초기 1프레임 실패가 곧바로 리셋으로 이어진다.
     - 초기화 직후(`octave == 0` 위주) 첫 KF에서의 재검출 분포·순위 변화 확인.
2. **후보 설정 정합성 정리**
   - `reports/M2.md` 3·6절에서 기각 판정한 `track.gyro_pred`가 `config/m2_gftt.cfg`에는 `1`로 남아 있다. 실험 근거와 설정 파일을 일치시키고, detector별 기본값(`tri.starve_points` 등) 반영 여부를 확정한다.
3. **실제 지도 기준 재방문 매칭 재현율 확인 (M4 전제)**
   - 오프라인 `tools/desc_match.py`는 시야각 25° 이내 쌍만 확인했다. 실제 구축된 지도에서 **시야각 변화가 큰 재방문 쌍**(로봇청소기의 반대 방향 주행 포함)에 대해 GFTT 3레벨 + 점당 다중 descriptor(`K ≤ 4`)의 매칭 재현율이 충분한지 확인한다.
4. **국소 매핑 그래프 상한 점검 (선택, 오픈소스 유지 범위)**
   - `System::fuse_neighbors` (`slam/system.cpp`)에서 1차 이웃(20) + 각 2차 이웃(5)으로 대상 KF가 최대 ~120개까지 커진다(MH_03에서 `fuse`만 프레임당 40 ms). 대상 KF 총 상한(예: 20~30개)을 두는 것은 구조적 크기 제한에 해당하므로 정확도 손실 없이 비용을 줄이는지 간단히 확인해 볼 수 있다.

위 항목 정리 후 **M2를 종료하고 M3(IMU 통합 & 2단계 초기화)로 전환**한다.

---

## 3. M3 진입 및 이후 선제 점검 포인트

1. **OpenLORIS 시간 동기 선확인 (`TODO.md` M0 잔여):**
   - M3에서 IMU 로더·사전적분을 연결할 때 OpenLORIS 카메라–IMU 시간 오프셋(`td`)과 GT 지연을 함께 확인해 둔다. M5(실내 휠 로봇 평가)에서 알고리즘 오차와 동기 오차가 섞이는 것을 막기 위함이다.
2. **`1/d` (자유 KF host) vs XYZ 조기 재판정:**
   - M1에서는 V1 섭동 붕괴 때문에 `1/d` 채택이 보류됐으나, M2에서 V1 붕괴가 0이 되었다. `1/d`는 M7(DSP `1×1` 스칼라 Schur)의 핵심 전제이므로 M7까지 미루지 말고 M2 마무리 또는 M3 안정화 직후에 재판정한다.

---

## 4. 코드 리뷰에서 확인된 잠재적 버그 (수정 권고)

### 우선순위 높음
1. **`local_mapping(kf)` 이후 `cur_.mps` 미동기화 (`slam/system.cpp`)**
   - `create_keyframe()` 이후 `local_mapping(kf)`가 `kf->mps`를 갱신한다(신규 삼각측량 점 추가, `fuse`에 의한 점 추가·`replace`, `local_ba`의 outlier 제거).
   - 그러나 `local_mapping(kf)` 종료 후 `kf->mps`를 `cur_.mps`로 반영하지 않고 바로 `last_ = cur_` 및 `klt_seed(true)`를 호출한다.
   - 그 결과: (a) 방금 KF에서 새로 생성한 `MapPoint`가 다음 프레임 KLT 시드에 전혀 들어가지 않고, (b) `fuse`로 교체(`bad=true`)된 옛 포인터는 시드에서 탈락하며, (c) BA가 제거한 outlier 관측은 시드에 그대로 남는다. M2의 높은 KF 비율(34%)과 빠른 트랙 감소의 직접 원인일 가능성이 크다.
2. **`Matcher::fuse`의 `single_level` 누락 및 옥타브 필터 불일치 (`slam/matcher.cpp`)**
   - `o < lvl - 1 || o > lvl` 검사에 `kf->f->single_level` 예외가 없어, 단일 레벨 모드에서는 `predict_level`이 중간 옥타브(3~5)를 반환할 때 `octave == 0` 키포인트가 `fuse`에서 대부분 탈락한다.
   - `gftt.level_step = 2`(검출 옥타브 `0, 2, 4`)에서도 `search_local`과 동일하게 `lvl = 1, 3`일 때 인접 유효 옥타브(`2, 4`) 점이 배제된다.

### 우선순위 중간
3. **`Matcher::search_local`의 `Xc.z() <= 0` 체크 누락 (`slam/matcher.cpp`)**
   - `search_local_points()`는 호출 전 `Xc.z() <= 0`을 거르지만, `track_seeded()`와 `track_motion_map()`은 사전 검사 없이 `search_local()`을 호출한다. 모션 모델 예측이 어긋나 카메라 뒤로 간 점이 있으면 `cam_.project(Xc)`에서 0 나눗셈(`NaN/Inf`)이나 반대편 오매칭이 발생할 수 있다.
4. **`pyr_` 레벨 수와 `gftt` 최대 옥타브 미연동 (`slam/system.cpp`)**
   - `pyr_.init(p.orb.scale, p.orb.levels)`만 호출하므로 `(gftt.levels - 1) * gftt.level_step >= orb.levels` 조합에서 `pyr_.s[oct]` 배열 범위 초과(OOB)가 발생한다.

### 향후 주의 (낮음)
5. **어안(KB4) 렌즈에서의 KLT 초기 흐름 예측 (`slam/system.cpp` `klt_track`):** 비왜곡 픽셀 변위를 왜곡 영상 좌표 `p1[i]`에 그대로 더한다. M5 OpenLORIS(KB4 어안) 영상 가장자리에서는 왜곡 차가 커지므로 재왜곡 투영 또는 보정이 필요하다.
6. **`Map::replace`의 descriptor/법선 미정리 (`slam/map.cpp`):** 교체 시 `p->descs`를 다양성 검사 없이 `max_desc`까지 단순 `push_back`하며 `normal`/`min_dist`/`max_dist`를 재계산하지 않는다.
7. **`RotHist::add` 각도 범위 방어 부재 (`slam/matcher.cpp`):** `angle`이 `[0, 360)` 밖의 값(예: `-1`)이면 `bins[b]` 인덱스 OOB 위험이 있다.

