# 개발 계획: `light_slam` — 경량 하이브리드 Visual-Inertial SLAM

작성: 2026-12-05

---

## 0. 배경 및 목표

- **목표 제품·환경:** 로봇청소기 등 **제한된 실내 영역을 장시간 반복 주행**하는 모바일 로봇용 경량 Visual-Inertial SLAM. 추후 on-chip SRAM이 작은(수백 KB) 임베디드 벡터 DSP 이식을 전제로 설계한다.
- **아키텍처 전환 배경 (`vio_test` E8 교훈):**
  - KLT 기반 Sliding Window VIO는 국소 정확도(RPE)와 안정성은 우수하지만, marginalization prior와 외부 지도 제약이 구조적으로 충돌하고, KLT 추적점과 ORB 지도점이 이원화되어 재방문 일관성(ATE/revisit)을 끌어올리는 데 한계가 있었다.
  - 반복 방문이 주된 실내 환경에서는 **ORB-SLAM식 공시 그래프(covisibility graph) + 전역 랜드마크 재사용**을 주축으로 두고, **비키프레임 추적만 KLT로 경량화**하는 하이브리드 구조가 연산량·국소 RPE·전역 ATE 균형에서 가장 유리하다.
- **핵심 설계 4대 축:**
  1. **비키프레임 (20~30 Hz):** `last-KF` ↔ 새 KF 간 포즈 브리지 전용 단기 KLT + IMU pose-only → **매 프레임 저비용 + 높은 국소 RPE**.
  2. **키프레임 (2~5 Hz):** ORB 추출·매칭(`SearchLocalPoints` + 공시 삼각측량) + **MapPoint / KF Culling** → **일관된 전역 지도 구축**.
  3. **3종 특징점 분리 + 통합 공시 Local BA (`1/d` 자유 KF host):** 특징점을 **KLT 전용 / ORB 전용 / 공용**으로 분리하되, **하나의 통합 공시 Local BA(IMU 포함, marginalization prior 없음, 2-pass outlier drop)**에서 동시 최적화.
  4. **점당 다중 Descriptor + 다중 색인 해싱(MIH) 루프 클로저:** MapPoint당 시점별 다중 descriptor(최대 3~4개) + 학습/BoW 불필요한 **다중 색인 해싱(16-bit × 16조각)** 후보 검색 + 중력 정렬 2-point PnP + 4-DoF Pose Graph.

- **대원칙 (우선순위 순, 2026-12-06):**
  1. **실패하지 않는다.** 약간의 지연이나 정확도 손실은 감수하지만, BA 발산이나 추적 붕괴처럼 SLAM으로서 가치가 사라지는 상황은 절대 피한다. 모든 설계·채택 판단에서 정확도 개선보다 실패 방지를 먼저 본다. 발산 징후는 감지해서 안전한 쪽으로 물러나야 하며(이전 해 유지, 갱신 거부, 게이트된 재초기화), 침묵 실패는 허용하지 않는다.
  2. **결과가 비슷하면 비용 효율이 좋은 쪽을 택한다.** ablation 판정에서 정확도 차이가 노이즈 범위 안이면 연산량·메모리가 적은 구성을 채택한다.
  3. **필요 메모리를 작게 유지한다.** DSP에서는 내부 데이터 메모리(IDM, on-chip SRAM)를 최대한 활용하는 편이 단순 연산 속도보다 전체 효율에 유리한 경우가 많다. 그래서 작업 집합(활성 서브맵, BA 문제, 점·descriptor 저장)의 크기 상한을 설계 단계에서 정하고, 같은 정확도라면 메모리가 작은 표현과 구조를 고른다.
- **멀티센서 아키텍처 진화 전략 (2026-12-31, 상세 §2.15):** 현행 1단계(M0~M7 및 잔여 기능 완성)는 `IMU + Mono [+ Wheel]` VIO 파이프라인을 중심으로 각 센서·커널 구성요소를 개별 완성·검증한다. 구성요소가 모두 갖춰진 2단계에서는 기존 모듈을 재사용해 **ESKF 척추(출력 주기 분리) + HW/동역학별 Primary 백본 선택 + 공통 4-DoF 백엔드** 구조로 재조립한다.

---

## 1. 공통 규칙

### 1.1 라이선스 및 구현 전략 (빠른 검증 → 단계적 자체 커널화)
- **클린룸 원칙:** GPL 코드(ORB-SLAM3, VINS-Fusion, OpenVINS, DBoW2 어휘 파일 등)를 복사·번역하지 않는다. GPL 프로젝트는 블랙박스 기준선 비교 용도로만 사용한다.
- **2단계 구현 전략 (Baseline-First):**
  - **1단계 (알고리즘 검증, M0~M5):** 이 저장소는 추후 DSP 이식 전 **알고리즘 구조 자체의 타당성을 빠르게 검증하는 베이스라인**이다. OpenCV, Eigen, **Ceres Solver**(Local BA / Pose Graph / Pose-only) 등 허용적 라이선스(BSD/Apache/MIT) 라이브러리를 적극 사용해 구현 속도와 디버깅 편의성을 최우선으로 둔다.
  - **2단계 (DSP 커널 치환, M7):** 알고리즘 구조와 정확도가 검증된 뒤, Ceres/Eigen 기반 hot path를 `float32` + arena allocator 기반 자체 커널(`1×1` Schur, `vio_test` core 자산 재사용)로 순차 치환하고 정밀도·연산량·메모리를 검증한다.
- **연산 커널은 M0~M5 동안 자체 작성하지 않는다 (2026-12-07):** OpenCV·Ceres·Eigen으로 처리되는 커널(GFTT/ORB 검출, upright BRIEF, LK 광류, Local BA / pose-only 솔버 등)은 그대로 쓴다.
  - **근거:** 자체 커널은 실행 시간 이점을 빨리 주지만, 정확도 저하·리셋·붕괴가 생겼을 때 알고리즘 구조 문제인지 커널 결함·미세 차이인지 구분하기 어렵게 만든다.
  - **비용 관리:** M0~M5에서는 커널 내부가 아니라 **호출 횟수와 문제 크기**(그래프·이웃 상한, 활성 서브맵 크기 등)로만 줄인다.
  - 자체 커널 치환(`float32`, arena allocator, `1×1` Schur, 경량 특징점·descriptor 커널 등)은 M7에서 기준선(OpenCV/Ceres)과 대조하며 한다.
- 기존에 직접 작성한 모듈(`vio_test`의 IMU preintegration, 중력 정렬 2-point PnP, MIH 루프 검색, 4-DoF Pose Graph 등)은 **필요할 때 소스를 복사**해 재사용·개선한다(복사 시 출처 파일과 `vio_test` 커밋 hash를 기록).
- `vio_test`의 문서(`considerations.md` 포함)와 실험 결과는 **참고 자료**다. 이 문서의 수치·판단은 출발점으로 쓰되, light_slam에서 근거가 생기면 다르게 판단해도 된다.

### 1.2 DSP 이식 대비 설계 규약 (M0~M5는 구조 호환 유지, M7에서 커널 치환)
| 항목 | 1단계 (M0~M5, 검증) | 2단계 (M7, DSP 이식 대비) |
|---|---|---|
| 언어 / 의존성 | C++17, **OpenCV / Eigen / Ceres** 자유 사용 | core hot path에서 외부 라이브러리 제거 (예외/RTTI 비활성) |
| 수치 정밀도 | `double` (Ceres 기준 해) | `float32` 치환 후 Ceres `double` 해와 정밀도 대조 |
| 점 표현 | 지도 저장 XYZ, Local BA는 **자유 KF host `1/d`(역깊이)** (초기 검증 시 XYZ 대조 가능) | `1×1` 스칼라 Schur 커널 (`vio_test` 노하우 재사용) |
| 메모리 / 상한 | 활성 서브맵 크기 상한 유지 (`MAX_LOCAL_KF`, `MAX_FIXED_KF`, `MAX_ACTIVE_PTS`) | hot path 동적 할당 배제 (arena allocator + SoA 레이아웃) |
| 회전 정규화 | BA 갱신 시 회전 행렬 `R` 정규직교화(Gram-Schmidt / SO(3) manifold) | 동일 |
| 계측 | phase별 시간 및 문제 크기 기록 | phase별 연산 수 및 arena 피크 계측 |

### 1.3 평가 공통 원칙
- **데이터셋:**
  - **EuRoC MAV 11개** (`MH_01~05`, `V1_01~03`, `V2_01~03`): OpenVINS 재추정 GT(`gt_openvins.csv`) 사용.
  - **이어 붙인 장기 시퀀스:** `MH_01→05`, `V1_01→03`, `V2_01→03` (동일 공간 다중 주행 및 저장 지도 재위치 검증).
  - **OpenLORIS-Scene:** 실내 휠 로봇 데이터(평면 주행, 저가속, 정지, 제자리 회전, 다중 세션 재방문 — 로봇청소기 실타깃 검증).
- **비교 기준선:** `vio_test` E8 (VIO 단독 및 VIO + 4-DoF Pose Graph), ORB-SLAM3 (최종 궤적 및 인과적 출력).
- **채택 기준 (0절 대원칙 1~3을 따른다):**
  - **안정성 우선:** 섭동 반복 세트(시작 오프셋 + 5% 프레임 드롭)에서 리셋 수가 기준선 이하일 것.
  - **국소·전역 균형:** 국소 RPE(1/5/10 m, 이동·회전)를 훼손하지 않으면서 ATE와 재방문 오차(p50/p90)를 유의미하게 개선할 것.
  - **동일 바이너리 대조:** 모든 ablation은 옵션 플래그만 달리한 동일 바이너리로 비교하고 commit hash와 설정을 원시 CSV/리포트에 기록한다.

---

## 2. 핵심 아키텍처 설계

### 2.1 3종 특징점 분리 (KLT 전용 / ORB 전용 / 공용)
ORB 코너를 장기 KLT로 억지 추적하거나, KLT 코너로 재방문 매칭을 시도하는 이원화 충돌을 피하기 위해 특징점을 3종류로 명확히 분리한다.

| 구분 | 추출 시점 | 역할 | 3D화 및 수명 |
|---|---|---|---|
| **KLT 전용점** (GFTT 등) | 매 KF(빈 셀 보충) / 점 수 부족 시 | 비키프레임 추적, 저텍스처(흰 벽·복도) 방어, 서브픽셀 국소 RPE 유지 | 생존 KF 포즈로 삼각측량. 트랙 종료 시 **즉시 폐기** (전역 지도에 미저장) |
| **ORB 전용점** | KF에서만 (8-octave 피라미드) | 공시 그래프 연결, 재방문 매칭, 루프 클로저, 전역 ATE 유지 | 전역 `MapPoint`로 저장·정제. Culling 대상 |
| **공용점** (KLT + ORB) | KF ORB 중 KLT 트랙과 인접 매칭 | 단기 추적과 전역 지도를 직접 연결 | 전역 `MapPoint`. 해당 KF 관측은 **KF 영상에서 새로 검출한 특징점 좌표 1개**를 등록한다(이중 관측 방지). KLT 위치는 비키프레임 포즈 추정과 KF에서의 재검색 탐색 중심으로만 쓴다(KLT 좌표를 관측으로 쓰면 드리프트가 누적됨, `reports/M2.md` 5.3절) |

- **가중치 차등:** BA에서 KLT 관측은 서브픽셀 분산($\sigma_{\text{klt}} \approx 0.5\text{ px}$), ORB 관측은 옥타브 스케일 분산($\sigma_{\text{orb}} \approx 1.0 \cdot s^{\text{octave}}$)을 적용해 KLT의 국소 정밀도가 ORB 양자화 노이즈에 묻히지 않게 한다.

### 2.2 점당 다중 Descriptor `MapPoint`
실내 반복 방문 시 반대 방향·다른 거리·조명 변화(낮/밤)로 외형이 다봉(multimodal) 분포를 이루므로, 대표 descriptor 1개 대신 **점당 소수($K \le 3\text{–}4$)의 다중 descriptor**를 보관한다.
- **다양성 추가 규칙:** 새 KF 관측이 기존 저장 descriptor들과 **관측 각도 차이 $> 25\text{–}30^\circ$** 또는 **해밍 거리 $> 35$**일 때만 추가(최대 $K=4$, 128 B/점).
- **관측 방향 저장:** 각 descriptor에 저장 시점의 단위 관측 방향 벡터 $\vec{n}_k$와 유효 거리 범위 $(d_{\min}, d_{\max})$를 함께 보관한다. 매칭 시 현재 카메라 시선과 가장 가까운 1~2개 descriptor만 비교해 오매칭과 연산량을 동시에 억제한다.
- **Ratio test 규칙:** 같은 `MapPoint` 내 여러 descriptor 간 최솟값 1개를 그 점의 거리로 대표시킨 뒤, **서로 다른 `MapPoint` 사이에서** Lowe ratio(`b1 < r * b2`)를 적용한다.

### 2.3 매 프레임 경로 (20~30 Hz, 비키프레임)
1. **자이로 예측 + 단기 KLT(FB 0.5 px):** `last-KF`에서 이어온 KLT 전용점(+ 공용점)만 추적한다. ORB 추출·매칭 비용은 **0**이다.
2. **IMU + Visual Pose-Only GN:** 3D 좌표가 확정된 KLT 점(및 공용점) + 직전 프레임/KF로부터의 IMU preintegration prior로 현재 프레임 포즈를 추정한다(Huber + 2-pass outlier 제거).
3. **KF 생성 판정:**
   - **정지 구간(ZUPT):** IMU 분산·광류가 정지 임계값 이하이면 KF 생성을 차단해 공시 그래프 비대화를 막는다.
   - **트리거 조건:** KLT 유효 3D 점 수 하한 도달(예: `< 50~60`), 시차 임계값 초과, 또는 시간 간격 초과 시 새 KF 생성.

### 2.4 키프레임 경로 (2~5 Hz)
1. **ORB 추출:** 새 KF에서 1회 ORB 피라미드 검출·디스크립터 계산(예: 500~800점).
2. **국소 지도 추적 (`SearchLocalPoints`):**
   - KLT + IMU pose-only가 넘겨준 고정밀 초기 자세를 기준으로 공시 KF(1차·2차 이웃)의 `MapPoint`를 투영해 좁은 반경 내 ORB 매칭(시야각·거리 필터 + 점당 다중 descriptor 매칭).
   - 필요 시 중력 정렬 2-point PnP 게이트로 오매칭 차단.
3. **신규 `MapPoint` 생성:** 공시 KF들과 에피폴라·시차·재투영 검사를 통과한 매칭으로 삼각측량(근거리 오매칭 $Z_{\text{est}} < Z_{\text{true}}$ 방어를 위해 최소 깊이·시차 하한 및 다중 뷰 일관성 적용; 잔여 검출점 억지 장거리 매칭 금지).
4. **통합 공시 Local BA (1회 통합 최적화 + 내부 2-pass outlier drop):**
   - **초기 구현:** Ceres Solver(SO(3)/SE(3) manifold + HuberLoss)로 빠르게 구성해 알고리즘 자체의 정합성과 정확도를 검증한다.
   - **변수:** 현재 KF + 공시 상위 $N_{\text{local}}$(예: 10~15개) 자유 KF (6-DoF 포즈 + IMU 속도/공유 bias) + 활성 3D 점(KLT 전용점 + ORB 전역점 + 공용점 모두 포함).
   - **점 파라미터화 (`1/d` 역깊이 + 자유 KF host):**
     - 지도에는 `MapPoint`를 XYZ로 보관해 Keyframe Culling 시 host 의존성을 없애고, Local BA를 조립할 때 **각 점을 관측하는 자유 KF 중 하나를 임시 host로 잡아 `1/d`(1 DoF 스칼라)**로 푼다.
     - 고정 KF(`kf_fixed`)에 host를 두면 그 관측만 무한 가중치 광선 제약이 되는 문제(E8 M6 교훈)를 피하고, 모든 고정 관측이 동등한 잔차로 들어가도록 한다. 추후 DSP 이식 시 `1×1` 스칼라 Schur로 연산·메모리를 크게 절감할 수 있다.
   - **고정 고리 (`kf_fixed`):** 활성 전역점을 관측하는 과거 공시 KF(최대 15~20개)의 **모든 관측을 포함**해 3D 점을 다중 뷰로 단단히 구속한다.
   - **No Marginalization Prior:** sliding window marginalization prior를 두지 않아 고정 지도와의 충돌을 원천 차단한다.
   - **2-pass:** 1차 수렴 → 재투영 `> 3 px` 관측 제거 → 2차 polish → 회전 행렬 `R` 정규직교화.
5. **지도 위생 관리 (Culling & Aging):**
   - **MapPoint Culling:** 생성 후 다음 3개 KF 내 관측 수 `< 3` 또는 `found / visible < 0.25`인 부실 점 삭제.
   - **MapPoint Aging (실내 가구 이동 대응):** 장기 주행 중 시야에 반복 투영됐으나 연속 매칭 실패하는 점은 동적 물체/이동 가구로 간주해 자동 삭제.
   - **Keyframe Culling:** 관측 `MapPoint`의 90% 이상이 다른 3개 이상 KF(동일 이하 옥타브)에 중복되는 잉여 KF 삭제.

### 2.5 초기화 및 로봇청소기 특화 스케일 안정화
- **2단계 초기화:** 단안 IMU 동시 초기화의 불안정성(특히 평면·저가속 주행)을 피하기 위해:
  1. 시각(또는 휠 스케일) 기반으로 초기 10~15 KF 지도를 안정적으로 구축.
  2. 충분한 회전·가속이 누적되면 중력 방향, 초기 스케일, 자이로/가속도 바이어스를 정렬해 관성 Local BA로 전환.
- **시각 초기 구간 스케일 감시 (E8 시각 전용 지도 스케일 표류 교훈):** 시각 전용 구간은 짧게 유지하고, 오프라인 평가에서 GT Sim3 정렬 기준 **인접 KF 간 거리 비율 0.95~1.05**를 벗어나면 초기화 품질 실패로 기록한다(E8 `0.67×` 수축 재발 감지용).
- **관성 전환 조건 (초기값, M3에서 튜닝):** 다음을 모두 만족할 때 전환하고, 하나라도 미달이면 시각 구간을 연장한다(최대 KF 수 초과 시 게이트된 재초기화).
  - 초기 지도 KF 수 `≥ 10`, 3뷰 이상 관측된 성숙 `MapPoint` `≥ 25`(`vio_test` `vi_init`의 `min_points`, `min_obs` 기준 재사용).
  - window 회전 보상 시차 중앙값 `≥ 20 px`(`vio_test` `min_parallax_px`).
  - 가속도 여기: 중력 제거 가속도 노름의 표준편차 `≥ 0.25 m/s²`(평면·저가속 로봇청소기에서 미달 시 휠 스케일 사용).
  - 정렬 후 잔차 검사: 중력 크기 오차 `< 2%`, 스케일 추정의 반복 간 변화 `< 2%`.
- **초기화 검증 구간:** 초기화(시각·관성 모두) 뒤 일정 시간(`vio_test` E3 기준 8 s)은 속도·위치 도약과 정렬 잔차를 검사하는 검증 구간으로 두고, 30 s 안 반복 실패를 표시한다. M2에서 초기화 점 수 문턱을 올리면 리셋은 줄지만 약한 초기화가 살아남아 붕괴했다(`reports/M2.md` 6.2). 따라서 초기화 품질은 문턱이 아니라 이 구간의 검사로 판정한다.

### 2.6 착탈식 다중 색인 해싱(MIH) 루프 클로저 & 전역 일관성 (`odom` vs `map`)
- **1차 후보 검색 — 다중 색인 해싱(MIH, `vio_test` 재사용):**
  - GPL 어휘 파일과 사전 학습이 필요한 BoW 대신, 256-bit ORB descriptor를 **16-bit 조각 16개**로 나눠 각 테이블에 색인하고 조각이 하나라도 일치하는 지도점만 꺼내 해밍 거리를 계산한다.
  - 단일 쌍(해밍 $\le 40$) recall ~72%지만 KF당 수백 개 점 투표에서는 손실이 거의 없으며, 점당 다중 descriptor(3~4개)도 그대로 색인에 추가할 수 있다.
  - 흔한 패턴 버킷에 점이 몰리는 최악 지연을 막기 위해 **버킷당 최대 조회 수 상한(stop-bucket)**을 두고, 추후 DSP 메모리 제약에 따라 조각 비트 수(예: 12~14 bit)를 조절할 수 있게 설계한다.
- **2차 기하 검증:** 투표 상위 후보 KF 이웃의 `MapPoint`와 다중 descriptor 매칭 → **중력 정렬 2-point 4-DoF PnP** + **2회 연속 일치 게이트** + **yaw 일관성 게이트**(측정 상대 yaw와 현재 pose graph 추정의 차이 `> 2°`이면 기각; `vio_test` E8에서 오수락 3.0% → 1.2%, 지표 손실 노이즈 수준).
  - 남은 오수락(E8 1.2%, host KF 지지점 2~4개인 경우 포함)을 0으로 내리기 위해 **최소 지지 inlier 수 하한**과 지지점의 공간 분산 검사를 추가 후보로 둔다(M4에서 GT 검사로 판정).
- **4-DoF Pose Graph:** VIO/Local BA의 인접 KF 상대 운동 엣지 + PnP 루프 엣지(yaw $\sigma = 3^\circ$, 순차 yaw $\sigma = 0.1^\circ/\text{m}$, Huber $3\sigma$)로 전역 정합(초기 버전은 Ceres 또는 기존 `vio_test` PCG 솔버 사용).
- **좌표계 분리:** 실시간 제어용 연속 궤적(`odom`)은 점프 없이 유지하고, 루프/재위치 보정량은 `map → odom` 4-DoF 변환으로 분리 출력한다.
- **비활성 KF 압축:** 활성 서브맵 밖의 과거 KF는 원본 이미지를 즉시 폐기하고 `(pose, multi-desc MapPoint, 공시 링크)`만 보관한다.

### 2.7 착탈식 이종 센서 결합: 30 Hz 카메라 + 10 Hz 2D LiDAR 동작 설계
단안 VIO 파이프라인의 80% 이상을 유지하면서 이종 주기 센서(예: 카메라 30 Hz, IMU 200 Hz, 2D LiDAR 10 Hz)를 착탈식으로 결합한다. **30 Hz VIO가 고주파 연속 포즈(`odom`)와 스캔 보정을 맡고, 10 Hz 2D LiDAR가 절대 미터 스케일과 평면 기하 앵커를 맡는 비동기 역할 분담**을 원칙으로 한다. *(2026-12-31 참고: 본 절은 고성능 고정밀 모드 `vio_lidar_tight`에 해당하며, 1-core DSP 저연산 UGV용 `lidar2d_primary` 재조립 계획은 §2.15를 참조한다.)*

- **전처리 (동기화 및 스캔 왜곡 보정, Deskewing):**
  - 10 Hz 2D LiDAR는 1회전에 100 ms(카메라 3프레임)가 걸려 이동·제자리 회전 중 모션 왜곡이 발생한다.
  - 200 Hz IMU(자이로)와 30 Hz VIO 포즈를 보간해 각 빔 시각 $t_i$의 자세로 점군을 스캔 기준 시각 $t_L$(스캔 끝 또는 최근접 카메라 프레임 시각, 비동기 시 시간차 $\le 16.7\text{ ms}$)으로 보정한다.
- **매 프레임 경로 (30 Hz, Non-blocking):**
  - 전경 KLT + IMU pose-only는 LiDAR를 기다리지 않고 매 프레임 30 Hz로 연속 `odom`을 출력한다.
  - 10 Hz LiDAR 도착 시(3프레임마다 1회) VIO 예측 포즈를 초기값으로 경량 **2D Scan-to-LocalMap ICP (point-to-line)**를 수행한다. 어두운 곳·블러·저텍스처 등으로 KLT inlier가 급감하는 약한 프레임에서만 ICP 결과 $(\Delta T, \Lambda)$를 `optimize_pose()`의 `PosePrior`로 주입해 추적 손실과 리셋을 억제한다.
- **키프레임 경로 (2~5 Hz, Local BA):**
  - 10 Hz LiDAR가 들어와도 KF 생성 빈도는 기존 2~5 Hz를 유지해 BA 비용을 억제한다.
  - KF 생성 시 인접 KF 간 누적 2D ICP 상대포즈와 **ICP Hessian 정보행렬 $\Lambda_{3\times 3}$ (`x, y, yaw`)**를 `(kf_i, kf_j, ΔT, Λ)` 형태로 `ba_kernel`의 `RelPoseCost`에 주입한다(1단계 Factor 결합). 긴 복도 등 LiDAR 퇴화 방향은 $\Lambda$의 고유값이 자동으로 0에 가까워지므로 VIO/휠이 진행 방향을 보완하고 LiDAR가 벽 수직 방향·yaw를 구속한다.
  - 필요 시 2D 스캔에서 대표 에지/라인 대응점 100~150개를 추출해 `point-to-line` 잔차를 `ba_kernel`에 직접 통합하는 Tightly-Coupled 확장도 256 KB IDM 범위 내에서 가능하다.
- **초기화 및 4-DoF Pose Graph:**
  - 2D LiDAR ICP가 1~2 스캔(0.1~0.2 s) 만에 평면 미터 이동량을 제공하므로 `vi_init`에서 스케일을 고정($s = 1$)하거나 강하게 구속해 저가속 평면 주행 초기화를 단순화한다.
  - 기존 4-DoF Pose Graph `(x, y, z, yaw)`와 직접 결합해, 시각 MIH 루프의 2차 기하 검증 또는 야간/조명 급변 시 2D 서브맵 매칭 기반 루프 엣지 보강으로 상호 보완한다.
- **지연(Latency) 및 실무 안전장치:**
  - 스캔 수집·전송·ICP로 인해 LiDAR 결과가 최신 카메라 프레임보다 1~3프레임 늦게 도착해도 전경은 블로킹하지 않는다. 늦게 도착한 팩터는 과거 시각 $t_L$의 KF/포즈 버퍼에 연결하고 보정분은 다음 Local BA 또는 `map → odom`으로 반영해 `odom` 연속성을 유지한다.
  - `T_base_lidar`(특히 roll/pitch)와 타임스탬프 오프셋 `td_lidar` 보정이 필수이며, 문턱·카펫 통과 등 일시적 차체 기울기(IMU pitch/roll 급변)로 바닥을 찍는 스캔은 Huber/게이트로 자동 감쇠·기각한다.

### 2.8 FreeRTOS 저우선순위 비동기 Full Global BA 전략
DSP 위 FreeRTOS 환경에서 전경(High, 30 Hz, IDM)과 Local BA/Pose Graph(Mid, 2~5 Hz, IDM)를 방해하지 않으면서, 루프 클로저 후 **Low-priority 백그라운드 태스크로 Full Global BA(GBA)**를 장기 실행하고 무점프로 반영하는 설계다.

- **태스크 계층 및 메모리 격리 (DDR 작업, IDM 보호):**
  - **High (30 Hz, IDM):** KLT + IMU pose-only (`odom` 연속 출력).
  - **Mid (2~5 Hz, IDM):** Local BA + MIH 루프 검출 + 4-DoF Pose Graph.
  - **Low (비동기 수 초, DDR):** GBA 태스크는 IDM 선점 충돌을 피하기 위해 외부 DDR 버퍼에서 독립 실행한다.
  - **Lock-free 스냅샷:** GBA 시작 시 KF 경계에서 최소 데이터(`kf_id`, `T_cw`, `mp_id`, `X`, 관측 `(kf_id, mp_id, uv, sigma)`)만 ID 기반 flat array로 값 복사한다. `Map` 포인터를 직접 참조하지 않으므로 실행 중 culling·삭제와 무관하게 안전하며 mutex 경합이 없다.
- **DSP용 솔버 경량화:**
  - **4-DoF Pose Graph 선행:** 루프 직후 4-DoF Pose Graph로 전역 초기값을 먼저 정렬한 뒤 GBA를 시작해 3~5 iteration 내 수렴을 유도한다.
  - **문제 크기 축소:** 면적 기준 KF 예산(`kfcull.cell_m`)으로 KF 수를 수백 개 이하로 유지하고, 2-view 단기 점은 제외한 성숙한 `MapPoint`(3~4뷰 이상 관측)만 포함한다. roll/pitch를 고정(또는 강한 중력 prior)하는 4-DoF + 3D 점 정식화를 쓰면 카메라 변수가 KF당 $6 \to 4$로 줄어 Schur 행렬 크기가 약 44%로 축소된다.
  - **Sparse PCG:** Streaming Schur로 3D 점을 소거하며 희소 블록 행렬(Block CSR)을 조립하고 **Block-Jacobi PCG**로 풀어 메모리·연산을 $O(N \cdot \text{평균 이웃 수})$로 억제한다.
  - **선점 친화적 중단:** 매 iteration마다 `map_epoch`(리셋·서브맵 전환) 또는 새 루프 발생 여부를 확인해 무효화 시 즉시 중단한다.
- **무점프 적용(Commit) 절차 — `last-kf` 기준 4-DoF 정렬 + `map → odom` 보정:**
  1. GBA 완료 시 `gba_ready` 플래그만 설정하고, 다음 **KF 경계(Local BA 직전)**에서 짧게(< 수 ms) 반영한다.
  2. `map_epoch` 불일치(도중 리셋) 시 폐기하고, 재투영 오차 악화나 비정상 포즈/스케일 급변 시 발산 가드(대원칙 1)로 commit을 거부한다.
  3. **기준 KF 4-DoF 정렬:** 스냅샷에 포함된 마지막 살아있는 KF $k_0$의 현재 `odom` 포즈 $T_{k_0}^{\text{cur}}$에 GBA 결과 $T_{k_0}^{\text{gba}}$를 맞추는 **4-DoF `(x, y, z, yaw)` 변환 $\Delta T$**를 계산한다(6-DoF가 아닌 4-DoF로 제한해 중력 roll/pitch 일관성 보존).
  4. 스냅샷 내 살아있는 KF 포즈와 `MapPoint` 좌표에 $\Delta T$를 적용해 `Map`을 갱신한다. 스냅샷 이후 새로 생성된 KF($k_0+1 \dots k_1$)와 현재 KLT 추적 프레임은 이미 $T_{k_0}^{\text{cur}}$ 기준으로 이어져 있으므로 포즈 점프 없이 그대로 유지되며, 경계 미세 오차는 다음 Local BA가 자연스럽게 흡수한다.
  5. **외부 `map → odom` 동시 갱신:** 내부 지도를 $k_0$에 맞추면서 원점(`KF 0`, 도킹 스테이션)이 `odom` 안에서 이동한 분량만큼 `map → odom`을 $\Delta T^{-1}$로 갱신해 출력함으로써, 제어용 `odom` 무점프와 청소 지도(`map`) 원점 고정을 동시에 만족한다.
- **구현 현황 (2026-12-17, `fb2e63c`):** `slam/kernel/gba_kernel.{h,cpp}`(자체 `float32` Matrix-Free Streaming Schur + 6×6 Schur-Jacobi PCG, 외부 라이브러리 0) 및 `loop.gba`/`loop.gba_sim_ms`/`gba_epoch_`로 구현·검증 완료(`V1_01`/`V1_02`/`V2_01` Ceres 대비 4.1–6.2× 고속, `kfcull.cell_m=0.5` 조합 시 0.4–1.1 s).

### 2.9 하드웨어 구성 기반 선언적 옵션 관리 (`hw.*` · `Config::validate()`)
단안/스테레오·IMU·휠·ToF·LiDAR 등 HW 조합과 280여 개 옵션 간 의존성·충돌을 중앙에서 검증한다(`8753d55`).
- **HW 구성 키 (`hw.*`):** `hw.camera`(`auto|mono|stereo`), `hw.imu`(`auto|0|1`), `hw.wheel`(`auto|0|1`), `hw.depth`(`none|tof|rgbd`), `hw.lidar`(`none|2d|3d`). 기본값 `auto`/`none`으로 기존 프리셋 하위 호환 유지.
- **선언적 규칙 (`slam/config.{h,cpp}`):** `requires(key, dep, cond)`로 HW/상위 기능 미충족 시 실행 시작 직후 에러 중단, `ignored_when(key, cond_key, cond_val, reason)`로 커널·모드 선택에 의해 무시되는 그림자 옵션을 경고 출력.

### 2.10 거리 대역별 점 관리 · 경량 바닥 필터 · 휠 슬립 동적 가중치 (2026-12-20)
플랫폼 공통(MAV + 지상 로봇)으로 적용 가능한 거리 대역별 점 관리와, 휠을 항상 포함하는 지상주행로봇 특화 확장을 구분해 정리한 SLAM 코어 설계 확장안이다.

- **거리 대역별(Far / Middle / Close) 점 역할 분리 (공통: MAV + 로봇):**
  - **Far(원거리):** 깊이 불확실성은 크지만 카메라 병진 시 위치·외형 변화가 거의 없어 회전 앵커·장기 생존·Kidnap/루프에 유리하다. 단, `tri.bearing_only=1`처럼 Far 점을 방위각 전용으로 고정하는 방식은 평면 로봇 전용(opt-in)으로 두고, 6-DoF 이동으로 시차가 빠르게 확보되는 MAV에서는 기하 모델을 바꾸지 않고 예산 배분·MIH 관리 수준에서만 활용한다.
  - **Middle(중거리):** 깊이 정밀도와 피라미드 스케일 내 외형 안정성의 균형이 좋아 Local BA·병진·전역 지도·MIH의 주력으로 삼는다.
  - **Close(근거리):** 깊이는 정밀하나 피라미드 스케일(`gftt.levels=3`, 약 `2.07×`)을 쉽게 벗어나고 재방문 시점 변화에 취약하다. 탐색 반경·옥타브 확대(`match.level_win`, `track.cov_radius`)는 오매칭·붕괴로 기각된 전례가 있으므로, Close 점은 **단기 KLT/pose-only 추적 전용으로 격리**하고 **MIH 루프 색인·다중 descriptor 저장에서 제외**한다(MAV의 이착륙·게이트/벽 근접 구간에도 동일 적용).
  - 거리 경계는 중앙 깊이 대비 상대 깊이(`d / d_med`, 휠 탑재 시 미터 스케일 병행)로 정의한다. `ba.max_pts_grid`/KLT 예산 배분 시 **Far–Middle 비율을 균형 보호**해, MAV 좁은 고속 구간(`V1`/`V2`·`UZH`)에서는 Far 생존으로 리셋을 막고 넓은 홀(`MH`)에서는 Middle 보호로 병진·스케일 제약을 유지한다. `klt.revive` 시에도 Far·Middle 점을 우선 부활시킨다.
- **점당 다중 Descriptor의 각도 + 거리 다양성 및 `LOST` 쿼리 피라미드 확대 (공통: MAV + 로봇):**
  - `map.max_desc=4` 상한은 유지한다(상한을 늘리면 MIH `stop_bucket=128` 포화로 `loop_ms`·메모리가 늘고 오히려 재현율이 떨어질 수 있음).
  - Close/바닥점을 MIH에서 비워 확보한 버킷·메모리 여유를 Middle~Far 점에 배분하고, `Map::add_descriptor()`의 교체 규칙과 `MapPoint::distance()`의 1~2개 선택 기준에 기존 각도 차이뿐 아니라 **로그 거리 비(`|log(d_i / d_j)|`)**를 함께 반영한다(`K ≤ 4`이므로 검색 비용 증가 없음; 3D 접근 거리 변화가 큰 MAV에서도 유효).
  - 사전 구축 지도에서의 **Kidnap Recovery(`LOST` 상태)**는 Local BA가 돌지 않으므로, **쿼리 프레임에서만 피라미드를 6~8레벨(`~3.6×` 스케일 커버)로 넓혀** 추출해 MIH + 원시 IMU 2-pt 4-DoF PnP(`reloc.pnp4=1`)에 질의함으로써 지도 비대화 없이 큰 거리 차이를 흡수한다.
- **경량 기하 바닥 필터 (지상 로봇 전용, 휠 기본 탑재 전제):**
  - 지상 로봇은 휠이 이미 저비용으로 절대 스케일을 안정적으로 제공하므로(슬립 빈도 `< 2%`), 광택 반사·저텍스처·경사로·요철 리스크가 큰 온라인 바닥 평면 RANSAC 스케일 추정은 채택하지 않는다.
  - 대신 IMU 중력 방향 $\mathbf{g}$와 캘리브레이션된 카메라 장착 높이 $h_c$만으로 점당 내적 기반 경량 필터를 적용한다:
    1. **반사·오추적 차단:** 바닥 아래(`z < -h_c - margin`)로 삼각측량된 물리적 불가점은 광택 반사 또는 오매칭이므로 BA·지도 진입 전 즉시 폐기한다(기존 `tri.floor_z` 일반화).
    2. **바닥점 장기 지도 격리:** 바닥 근처(`|z + h_c| < tol`) 점은 단기 자세 추정에만 쓰고 장기 지도·MIH 색인에서 제외해 반복 패턴(타일·장판) 오매칭과 메모리를 줄인다.
- **휠 슬립 구간 자동 감지 및 동적 가중치 (지상 로봇 전용):**
  - 러그·문턱·전선·욕실 타일 등 국소 휠 슬립 구간을 `|gyro_dyaw - wheel_dyaw|` 및 시각 단기 변위 대 휠 변위 불일치로 매 KF 감지한다.
  - 슬립 의심 구간에서만 휠 제약 공분산을 동적으로 완화(또는 게이트)하고, 슬립이 없는 평탄·저텍스처 복도에서는 휠 가중치를 강하게 유지해 `wheel.rel` 결합 강도 튜닝의 트레이드오프를 해소한다.

### 2.11 비동기 실시간화 · 추가 최적화 · CID-SIMS 안정성 확장 아이디어 (2026-12-29)
`sys.async` 핸드오버·적응형 지연(`0a9d99c`), `tri_ms` `32×32` 에피폴라 격자 가속, `ba_kernel` L1d `6×6` 블록 Schur 누적기(`b306466`) 검증 및 CID-SIMS 잔여 `tracking lost` 원인 계측(`1ae421e`) 이후 도출한 후속 설계 고려사항과 아이디어다.

- **비동기(`sys.async`) · IDM 운용 시 고려사항:**
  - **적응형 지연 `dt` 게이트 일반화:** 현재 `sys.async_defer_adapt`의 프레임 드롭 판정(`dt < 0.08 s`)은 30 Hz OpenLORIS(`0.033 s`)에서는 잘 동작했으나, 20 Hz EuRoC(`0.05 s`)에서는 1프레임 드롭(`0.10 s`)마다 지연을 해제해 `waits`가 64%까지 증가했다. 고정 상수 대신 추정 프레임 주기(`median_dt × 1.5`) 기준으로 일반화하고, `sys.async_defer_ratio`/`dps`를 UAV·UGV 프리셋별로 분리해 기본화 여부를 재판정한다.
  - **256 KB IDM 및 `n_pf` 상한 감시:** `Bblk`(19.6 KB) 추가로 `ba_idm_kb` max가 `151.4 → 173.3 KB`가 됐다(여유 ~83 KB). 추후 `ba.max_free` 확대나 ToF/LiDAR 인자·`backsub` 캐시 추가 시 256 KB 초과 여부를 함께 감시한다. 또한 `Bblk`는 `n_pf ≤ 32`에서만 활성되므로 창 크기 확대 시 기존 packed 경로 폴백을 인지한다.
  - **`Map` 무잠금 구조 제약:** `Map`이 mutex 없이 백엔드에서 직접 수정(`add_obs`/`set_bad`/`update_covis`)되므로 단순 2-slot KF 큐는 데이터 레이스를 유발한다. 동시성 확대가 필요할 때는 락 대신 **불변 스냅샷 / 이중 버퍼**로 접근한다.
  - **실스레드 비결정성 평가:** `office1-4` `pace30_d5a65`의 `scale 0.898` vs `sync 0.951` 차이는 `vi init`이 아니라 **`vi realign` 발동 타이밍** 차이에서 비롯됐다. 실스레드 검증은 단일 실행 대신 **N회 반복 분산 + Loop FA**로 판정한다.
- **실시간 · 연산량 추가 최적화 (`lm_ms` `80~94 ms` p50 이후 잔여 병목):**
  - **`backsub_apply()` 재선형화 제거 (`ops_ba_backsub` 12.5% + `lin` 중복):** Pass 1에서 계산한 `Hpp_p⁻¹`, `gp_p` 등을 캐시해 관측당 `vis()` 이중 호출을 제거한다(800점 기준 `Hpp_inv` ~19 KB + `gp` ~9 KB, IDM ~201 KB로 256 KB 내). 바이트 동일성 대조 후 `ba_ms` ~15~25% 추가 단축 목표.
  - **`vi_ms` / `loop_ms` 유휴 양보(Yielding):** `vi_step()`(70~140 ms/5 s)과 `loop_step()`(11~23 ms, 스파이크 214 ms)이 tail latency를 키우므로, `sys.async=1`에서 직전 프레임 대기 발생 또는 `n_inliers / klt_seed_n_` 저하 시에만 `loop_step`과 비필수 `vi_check`를 1 KF 미뤄 `p99` 지연을 억제한다.
  - **`KeyFrame` 단위 `free2` 에피폴라 격자 캐시:** `Matcher::search_triangulation`의 `32×32` 격자를 매 호출마다 재구성하지 않고 `KeyFrame`에 1회 캐시(관측 추가 시 `k2.mps[j]`만 스킵)해 20~30개 이웃 매칭 시 격자 빌드 오버헤드를 제거한다.
  - **`b306466` 기준 `pace20`/`pace30` 재측정:** `ba_kernel` 1.5~2.1× 가속(`home1-3` `lm_ms 141 → 94 ms`) 이후 실스레드 페이싱 재측정으로 `waits` 및 `p90` 실시간 마진을 재확인한다.
- **정확도 · 안정성 추가 아이디어 (CID-SIMS 잔여 `tracking lost` 32건 · `vi realign` 타깃):**
  - 진단 결과 병목은 예측 포즈가 아니라 **블러·지속 회전 구간의 점진적 트랙 붕괴(`n_klt 129→21`, 약 12프레임)와 이후 디스크립터 매칭 실패**다.
  - **선제 키프레임 · 재시드:** 단순 `klt.kf_ratio=0.9`는 평상시 KF만 늘리므로, **최근 2~3프레임 `n_klt` 감소율(기울기) + `flow_p90` 동시 급증 시에만 선제 재시드**해 붕괴 초입을 차단한다.
  - **Sharp-Anchor Multi-frame KLT:** 블러 프레임 간 직접법(`svo_align`) 정합은 드리프트가 크므로, `lapVar` 급락 직전 마지막 선명 프레임을 앵커로 두고 휠+자이로 예측으로 블러 구간(10~15프레임) KLT 초기값을 잡아주는 방식을 검토한다.
  - **조건부 코스트 / 재로컬 복구 게이트:** 블러 코스트 구간에서 `min_inliers=30` 문턱에 1~5개 모자라 실패하는 경우가 다수 확인됐다. 전역 하향(`20`)은 오수락을 늘리므로, **휠/자이로 상대포즈 일관성 게이트를 통과한 경우에만** `min_inliers`를 `20~24`로 조건부 완화한다.
  - **저여기 `local BA` 스케일 수축 억제:** `cid_office_3` 등 `ba_scale > 1.0`(~75%) 반복 상향 `vi realign`을 줄이기 위해 저여기(`acc_std` 작음) 구간에서만 `wheel.rel` 가중치 또는 고정-자유 경계 앵커를 강화한다.
- **구현 현황 (2026-12-29~30, `4ea3700`, 상세 [`docs/DONE.md`](DONE.md)):**
  - *완료·채택:* 적응형 지연 `dt_k=1.8`·`flow_px=-1` 일반화 및 UGV(`defer=5`)/UAV(`defer=3`) 프리셋별 공식 채택, `ba_kernel` Pass-2 분해 `(Jt, Jp)` 캐시(`ba_idm_kb max 219.3 KB`), `bg_handover` `cur_.mps`/`seeds` `Map::replace` 수정 및 `extract_gftt()` 비동기 오버랩, UGV 30 Hz(`p90 ≤ 32.1 ms`)·UAV 20 Hz(`p90 25.6~42.5 ms ≤ 50 ms`) 실스레드 페이싱 재측정 통과.
  - *검증 후 기각/opt-in:* CID-SIMS 4종 아이디어(선제 재시드·Sharp-Anchor·조건부 코스트·저여기 `wheel.rel_span_m`)는 전부 검증 후 opt-in/기각 아카이브 완료.
  - *잔여 (`TODO.md` §2.2로 이관):* `vi_ms`/`loop_ms` 유휴 양보(Yielding), `KeyFrame` 단위 `free2` 에피폴라 격자 캐시.

### 2.12 1-core DSP KF 절감 전략: 지연 판정 · 재시드 분리 · 최소 간격 (2026-12-29)
1-core DSP에서 T1(Frontend)·T2(Local BA)·T3(Global BA/Loop)를 함께 운용할 때, KF 생성 빈도가 전체 연산량을 좌우한다. `async_b_sync` 기준 실측에서 **`gap ≤ 3`프레임(0.1 s 이내 연발 KF) 비중이 `office1-4` 0% / `cafe1-2` 4.7% / `home1-1` 11.4% / `home1-3` 55.5% / `cid_office_3` 70.3% / `cid_apartment1_3` 75.5%**에 달했고, `cid` 트리거의 **40~44%**는 직전 1프레임에서 `n_klt_inl`이 `>8%` 급락해 발동했다(`gap ≥ 20` 비율은 1~18%).

- **단순 1프레임 지연의 한계:** 단발 글리치·노출 튐에는 유리하나, 실제 리셋 직전 패턴(`cid_apartment1_3`: 약 12프레임간 `n_klt 129→21`, `flow_med 10.8→18 px` 단조 감소)에서는 무조건 1프레임 늦출 경우 더 흐릿하고 인라이어가 적은 프레임을 KF로 선택하게 된다.
- **권장 3가지 설계 (우선순위 순):**
  1. **[완료 2026-12-31] T1 재시드와 T2 KF 승격 분리 (`kf.decouple` + `kf.dc_min_covis=15`):** UAV `uav_imu_mono.cfg`(`stereo`/`tof` 상속) 공식 채택(UAV Mono KF −17.8%·`lm` −22.0%, Stereo KF −22.9%·`lm` −28.4%, Perturb 50 `rst 34→33`, 누적 FA `0/2,744`).
  2. **[완료 2026-12-31] 선명도 기반 블러 유예/선제 승격 (`kf.dc_blur_ratio`, `kf.dc_blur_max`, `kf.dc_sharp_pre`):** 타임스탬프 역전 없는 온라인 선명도 선택(`fast_lap_var < 0.05 ms`) + 기하·공시 창 조합(`geo_c15_sh`)으로 오라클 하한선(`3.7–4.7 KF/s`)에 근접. OpenLORIS 14 `s0`(`rst 0, rpe1 −4.3%, ate6 −7.6%, kf −29%, lm −33%`)·`a150`(`rst 0, kf −37%, lm −44%, waits −35%`), CID 7 `s0`(`rst 26→26, FA −33%, kf −38%, lm −46%`), UAV Mono `s0`(`rst 4→4, rpe1 −5.3%, kf −38%, lm −35%`) 확인 → 1-core DSP opt-in 수록(`docs/DONE.md` 참조).
  3. **T2 최소 간격(Cooldown) + 급락 예외:** T2 직후 `N`프레임(예: 3~4프레임 ≈ 0.1 s, 10 Hz 상한) 동안은 `n_inliers < klt.min` 등 위기 조건이 아닐 때 KF 생성을 억제해 T1/T2/T3의 1-core CPU 타임슬라이스를 예측 가능하게 유지한다.

### 2.13 GBA·LBA 협조 스케줄링 및 연속 루프 Coalescing (2026-12-29)
1-core DSP에서 T2(Local BA)와 T3(Global BA) 경합 및 연속 루프 발생 시 중복 GBA 비용(`0.4~1.1 s/회`)을 줄이기 위한 설계 원칙이다(`slam/system_loop.cpp`, `slam/kernel/gba_kernel.h`).

- **GBA 발동 시 LBA 완전 생략 지양 → "GBA 실행 중 LBA 슬림화":**
  - 현재 `GbaSnapshot`은 순수 시각 잔차 전용(IMU·휠·ZUPT 인자 없음, 성숙 점 `obs ≥ loop_gba_min_obs`만 포함)이며, LBA 이전에는 루프/GBA 필요 여부를 알 수 없다. 또한 GBA가 `rejected`/`epoch` 불일치로 폐기될 수 있어 LBA 생략 시 최신 KF 상태(`v`, `ba`, `bg`)와 2-view 신규 점 보정이 비게 된다.
  - 대신 **`gba_running_` 동안만**: ① `ba.max_free`(`15 → 5~8`)·`ba.max_pts_grid`(`800 → 400`)로 일시 축소해 T3에 CPU 양보, ② 비필수 `vi_check`·신규 루프 탐색 일시 중지(현재 `loop_launch_gba()`도 실행 중 중복 발동을 무시), ③ `loop_try_commit_gba()` 반영 직후 정상 창 LBA 1회 실행으로 경계 오차를 흡수한다.
- **실행 중 스냅샷 수정 지양 → "연속 루프 Coalescing + `gba_dirty_` 누적":**
  - `gba_kernel`은 불변 `KGbaProblem`과 `pt` 정렬 flat `obs`를 가정하므로 LM 반복 중간에 새 KF/관측을 끼워 넣으면 `cost`/trust region/`D_schur` 전처리기가 깨지고 동기화 비용이 커진다.
  - 대신: ① 루프 수락 시 **`pg_.add_loop_edge()` + `pg_.optimize()` + `map → odom`은 즉시 실행**해 실시간 일관성 지연 `0` 유지, ② GBA 발동만 짧은 대기 창(`debounce_s` `1~2 s`, 무한 연기 방지 상한 `max_wait_s` `3 s` 또는 루프 수 상한)만큼 지연하며 연속 루프의 `(kf, inliers)`를 `pending_gba_loops_`에 누적 후 **1회 GBA에 전량 투입**(현재 코드가 마지막 KF 1개 `inliers`만 넣는 한계도 동시 해소), ③ `gba_running_` 중 도착한 루프도 버리지 않고 `pending_gba_loops_`에 모아 `gba_dirty_ = true`로 세워 둔 뒤 Commit 직후 1회 추가 실행한다.

### 2.14 후속 확장 과제: 2D LiDAR 저속 게이트 · ToF/RGB-D 깊이 주입 · `kf.decouple` 근본 수정 (2026-12-30)
`TODO.md` 잔여 항목 중 시스템 확장·성능 도약에 해당하는 3개 과제의 설계 방향을 고정한다.

- **[완료 2026-12-31] 2D LiDAR `lidar2d.ba` 저속 구간 다중 홉 스팬 (`lidar2d.ba_span_m=0.15`, `lidar2d.ba_span_max_rot=0.52`, `ugv_wheel_imu_lidar.cfg` 채택):**
  - OpenLORIS 저속 구간(`office1-*` KF 스텝 64–100% `< 0.15 m`)의 5 cm 복셀 양자화 노이즈 누적을 해소하기 위해 `imu->chain`을 최대 `2.5 s`·회전 `≤ 0.52 rad(≈30°)` 내에서 역추적해 평면 변위 `≥ 0.15 m`인 최근접 LiDAR KF 쌍에 인자를 주입(`0` 기본 시 바이트 동일). OpenLORIS 14종 `sys.async=0` (`rst 0, FA 0/18, rpe1 6.93→6.66%, ate6 0.0480→0.0453 m, sd90 5.88→3.99%`) 및 `sys.async=1(sim_ms=150)` (`rst 0, FA 0/32, rpe5 3.93→3.40%, ate6 0.0456→0.0417 m, se3 0.0759→0.0682 m`) 전 지표 개선 확인(`docs/DONE.md` 참조).
- **ToF / RGB-D 능동 깊이 주입 (`hw.depth=tof|rgbd`):**
  - `Features::depth` 공통 인터페이스를 Sparse Stereo와 그대로 공유한다. `T_cam_tof` 기반 근거리(`0.3~3.5 m`) 깊이 투영으로 **1-KF 미터 초기화(`initialize_stereo` 경로 재사용), 즉시 3D 점 생성, BA 깊이/가상시차 잔차**를 연결하며, 원거리·유리 반사·무효 깊이 픽셀은 기존 단안 삼각측량으로 자동 폴백한다. 구현 후 `uav_imu_mono_tof.cfg` · `ugv_wheel_imu_tof.cfg` 실측/모의 검증을 수행한다.
- **[완료 2026-12-31] `kf.decouple` 근본 수정 (`kf.dc_min_covis=15`, `uav_imu_mono.cfg` 채택 — `stereo`/`tof` 상속, UGV는 `0` 유지):**
  - 기존 `kf.decouple=1`은 `ref_kf_->n_tracked(3)` 하향 래칫과 공시성 미검증으로 `UZH forward_7` 등에서 `ba_free` 축소·정확도 붕괴를 유발했다. `need_keyframe_dc()`에 현재 프레임과 ≥15개 추적 점을 공유하는 활성 KF 수 하한 `kf.dc_min_covis` 및 기하/복구 가드(`kf.dc_max_base`, `kf.dc_max_rot`, `kf.dc_last_ratio`, `kf.dc_no_gap_rec`, 기본 `0`)를 추가해 검증했다.
  - `kf.dc_min_covis=15` 적용 시 UAV 16 Mono(s0: `rst 4→4, rpe1 −2.3%, ate6 −8.3%, kf −17.8%, lm_ms −22.0%`), UAV 16 Stereo(s0: `rst 1→1`, EuRoC 11/11 무리셋, `ate6 −1.0%, sd90_max 3.3→2.6%, kf −22.9%, lm_ms −28.4%`), UAV 16 Mono Async(a150: `rst 6→5`, UZH 5/5 무리셋, `ate6 −9.7%, waits −8.8%`), UAV 섭동 50(`rst 34→33, 5/5 rpe1 win, ate6 −8.1%, kf −16.9%`, 98회 누적 Loop FA `0/2,744`) 전면 개선으로 UAV 프리셋 채택; UGV는 OpenLORIS 14에서 `home1-3` 리셋 `0→1`로 기본 `0` 유지(`docs/DONE.md` 참조).

### 2.15 차세대 멀티센서 아키텍처 재편 계획: ESKF 척추 + 모드별 Primary Backbone (2026-12-31)
현행 `light_slam`은 단안 VIO(`IMU + Mono [+ Wheel]`)를 상시 주축으로 두고 2D LiDAR·ToF·ESKF를 보조로 얹는 **Mono-centric 구조**로 발전해 왔다. 그러나 1-core 800 MHz / 256 KB IDM DSP에서 2D LiDAR나 HW Depth 등 더 가볍고 직접적인 메트릭 센서가 장착된 구성까지 30 Hz KLT + Visual Local BA를 상시 구동하는 것은 대원칙 2(비용 효율)와 대원칙 3(작은 메모리)에 어긋난다. 이미 구현된 구성요소 대부분을 그대로 재사용할 수 있으므로, **현행 파이프라인에서 잔여 기능(ToF/RGB-D 깊이 주입, 1-core DSP 스케줄링 등)을 먼저 완성한 뒤(Phase 1), 아래 3계층 구조로 재조립(Phase 2)**한다.

#### 2.15.1 핵심 설계 전환 2축
1. **출력 주기 분리 (ESKF Proprioceptive Spine):**
   - 결과 위치 토픽(`odom`) 발행 주기(10 / 30 / 100 / 200 Hz)를 무거운 외수용 센서(카메라·LiDAR) 처리 주기와 분리(Decouple)한다.
   - 15-state ESKF(`slam/eskf.{h,cpp}`, IMU 전파 + Wheel/NHC + ZUPT, 프레임당 `~0.02 ms`)를 현행 코스트 보조(`track.eskf=3`)에서 **메인 상태 추정기 겸 출력 척추(L0)**로 승격한다.
   - 휠+IMU UGV에서는 10 Hz LiDAR 업데이트 사이 100 ms 구간을 ESKF 전파로 수 mm 수준 드리프트 내 보간할 수 있으므로, **10 Hz LiDAR 메인으로도 10 Hz뿐 아니라 30~200 Hz 부드러운 `odom` 발행이 가능**하다.
   - 반대로 30 Hz 고주파 VO가 필수인 조건은 단순 발행 주기가 아니라, **① 휠 없는 고속 기동(UAV)에서 100 ms IMU 적분 오차·지연이 허용치를 초과할 때**, **② 외수용 센서가 카메라뿐이라 KLT 광류 추적이 작은 프레임 간 픽셀 변위를 요구할 때**로 명확히 한정한다.
2. **하드웨어·동역학·예산 기반 Primary Exteroceptive Backbone 선택:**
   - 모든 센서 구성을 단안 VIO에 종속시키지 않고, 장착 센서 중 **가장 비용 효율적이고 관측성이 높은 주 외수용 센서**를 Primary Frontend(L1)로 선택하며, 나머지 센서는 고유 약점(Kidnap, 기하 퇴화, 저텍스처) 보완 역할에 집중시킨다.

#### 2.15.2 3계층 목표 아키텍처 (L0 / L1 / L2)
- **L0. ESKF Spine (상시, 100~200 Hz):**
  - IMU 적분 + Wheel/NHC 속도 갱신 + ZUPT 갱신.
  - 외부 제어기용 연속 `odom` 토픽을 요구 주기로 독립 발행.
  - L1 프론트엔드에 스캔 deskewing 보간 포즈, KLT/ICP 초기 예측 자세, Mahalanobis 게이팅용 공분산 $P$를 일원화해 제공.
- **L1. Primary Exteroceptive Frontend (HW·모드별 택1):**
  - **`lidar2d_primary` (`IMU + Wheel + 2D LiDAR [+ Mono]` — DSP 저연산 UGV 주력):**
    - *메인:* 10 Hz 2D Scan-to-LocalMap(Point-to-Line ICP 또는 §5.4 2D 정수 TSDF 직접 정합) 결과를 이방성 정보행렬 $\Lambda_{3\times 3}$(`x, y, yaw`)과 함께 ESKF에 측정 갱신.
    - *Mono 카메라 경량화(1~2 Hz 또는 이벤트 구동):* 30 Hz KLT와 Visual Local BA를 비활성화하고, **Kidnap Recovery(MIH + 2-pt 4-DoF PnP)**, **루프 교차검증**, 그리고 LiDAR `min_eig_xy` 급락(긴 복도·유리벽) 시 **선택적 퇴화 보조**만 수행 → 현행 `ugv_wheel_imu_lidar.cfg` 대비 연산량 5~10× 절감 목표.
  - **`rgbd_primary` (`IMU + HW Depth(ToF/Active Stereo) + Mono/IR [+ Wheel]`):**
    - *순수 Depth ICP 메인을 채택하지 않는 근거:* 소비자/로봇청소기용 ToF·Active Stereo는 짧은 유효 사거리(`0.3~3.5 m`), 좁은 FoV, 재질 결측(유리·검은 가구·직사광선) 때문에 실내에서 바닥 1면 + 평면 벽 1면만 보이는 **기하 퇴화**가 상시 발생하며, 256 KB IDM에서 Dense 3D ICP는 Sparse RGB-D 대비 연산 효율도 떨어진다.
    - *메인:* **Sparse RGB-D VO**(시각 특징점 + 근거리 `Features::depth` 즉시 미터화, 원거리/결측은 단안 회전 앵커 폴백) + 흰 벽 코너·저텍스처 구간 보완용 **경량 Depth Point-to-Plane / 로컬 TSDF 보조 잔차**.
    - *단안 파이프라인 경량화:* 단안 전용 스케일 초기화(`vi_init` 스케일 추정)·`vi_realign`·`Sim3` 서브맵 병합을 비활성화하고, 휠+ESKF 결합 시 시각 처리 주기도 요구 지연·속도에 맞춰 **10~30 Hz 가변 운용**. *(예외: RGB/IR 영상 없는 완전 암실·순수 Depth 전용 구성에서만 Depth ICP 메인 허용.)*
  - **`vio_primary` (`IMU + Mono / Stereo [+ Wheel]` — UAV 및 카메라 전용 UGV 주력):**
    - 현행 `light_slam` 파이프라인(`20~30 Hz KLT + 2~5 Hz Covisibility Local BA`). 외수용 센서가 카메라뿐이거나 휠 없는 고속 기동(UAV)에 사용.
  - **`vio_lidar_tight` (멀티코어 고정밀 선택 모드):**
    - 현행 §2.7 / `ugv_wheel_imu_lidar.cfg` 구성(30 Hz VIO + 10 Hz LiDAR 동시 결합). 연산 여유가 충분하고 고속·경사·극심한 슬립·유리 혼재 환경에서 최고 정밀도가 필요할 때 사용.
- **L2. 공통 4-DoF Backend (전 모드 재사용):**
  - 4-DoF Pose Graph(`slam/pose_graph`) + `map → odom` 좌표계 분리, `MIH` + `pnp4dof` 시각 Kidnap/루프, `Lidar2D` 2D 서브맵 루프, 면적 상한 KF 예산(`kfcull.cell_m`), 지도 직렬화(`LSMAP001`), 서브맵 관리.
  - `ba_kernel`(Local BA) / `gba_kernel`(Full GBA)는 모드별 선택 결합(`vio_primary` 필수, `rgbd_primary` 경량/선택, `lidar2d_primary` 비활성 또는 2D PG 대체).

#### 2.15.3 센서 · 출력 주기 · 동역학별 모드 선택 매트릭스
| 플랫폼 / 센서 구성 | 권장 모드 (`sys.mode`) | L0 출력 주기 (`odom`) | L1 메인 갱신 | 보조 센서 역할 | Visual LBA / GBA |
|---|---|---|---|---|---|
| **UGV:** IMU + Wheel + 2D LiDAR (+ Mono), DSP 제약 | `lidar2d_primary` | 10~200 Hz (ESKF) | 2D LiDAR 10 Hz ICP/TSDF | Mono 1~2 Hz MIH Kidnap · 퇴화 시 보조 | OFF (4-DoF PG) |
| **UGV:** IMU + Wheel + 2D LiDAR + Mono, 멀티코어 고정밀 | `vio_lidar_tight` | 30~200 Hz (ESKF/VIO) | VIO 30 Hz + LiDAR 10 Hz | 상호 보완(현행 §2.7) | ON |
| **UGV / UAV:** IMU + HW Depth(ToF/Active Stereo) + Mono/IR (+ Wheel) | `rgbd_primary` | 10~200 Hz (ESKF) | Sparse RGB-D 10~30 Hz | 경량 Depth 평면/TSDF (저텍스처 보완), 단안 스케일 로직 OFF | 경량 / 선택 |
| **UGV:** IMU + Wheel + Mono / Stereo | `vio_primary` | 20~200 Hz (ESKF/VIO) | KLT 20~30 Hz + KF 2~5 Hz | Wheel/ZUPT, Sparse Stereo 깊이 | ON |
| **UAV:** IMU + Mono / Stereo | `vio_primary` | 20~200 Hz (ESKF/VIO) | KLT 20~30 Hz + KF 2~5 Hz | Sparse Stereo 깊이 | ON |

#### 2.15.4 기존 구현 모듈 재사용 매핑
| 기존 모듈 (`slam/`) | 현행 역할 (Phase 1) | 재조립 후 역할 (Phase 2) |
|---|---|---|
| `eskf.{h,cpp}` | `State::Lost` 코스트 보조 (`track.eskf=3`) | **L0 메인 상태 추정기 & `odom` 발행 척추** (+ LiDAR/RGB-D 측정 갱신 추가) |
| `lidar2d.{h,cpp}` | VIO 약한 프레임 Prior + BA 상대포즈 인자 + 보조 루프 | **`lidar2d_primary` L1 메인 프론트엔드** + L2 2D 서브맵 루프 (공용) |
| `mih.{h,cpp}`, `pnp4dof.{h,cpp}` | VIO 루프 검출 & `LOST` 재위치 | **전 모드 공용 L2 Kidnap Recovery & 시각 루프 엔진** |
| `pose_graph.{h,cpp}` | 4-DoF 전역 정합 & `map → odom` 분리 | **전 모드 공용 L2 전역 백엔드** |
| `feat_kernel`, `klt_kernel`, `svo_align` | 30 Hz VIO 프론트엔드 | `vio_primary`/`rgbd_primary` 프론트엔드, `lidar2d_primary`에서는 1~2 Hz 키프레임/퇴화 시만 선택 호출 |
| `ba_kernel`, `gba_kernel` | 상시 Local BA / 비동기 Full GBA | `vio_primary` 필수, `rgbd_primary` 경량 옵션, `lidar2d_primary` 비활성 |
| `Features::depth` / `map.{h,cpp}` (`LSMAP001`) | Stereo/ToF 깊이 공유 & 지도 저장 | 전 모드 공용 지도·직렬화 인터페이스 유지 |

#### 2.15.5 2단계 이행 로드맵 (현행 완성 → 재조립)
- **Phase 1 (현행 파이프라인 완성, 우선 수행):**
  - 현행 `System` 구조에서 미구현 핵심 구성요소(`TODO.md` §2.1 ToF/RGB-D `Features::depth` 주입, §2.2 1-core DSP 스케줄링 최적화)를 완성·검증한다.
  - 이 과정에서 모든 하위 커널·센서 인터페이스의 정확도와 바이트 동일성 기준선을 고정한다.
- **Phase 2 (ESKF 척추 중심 재조립 및 정량 대조):**
  1. `eskf`에 이방성 2D 포즈 갱신(`update_pose_2d(x, y, yaw, Lambda)`)과 비동기 지연 측정 처리(롤링 상태 버퍼)를 추가해 L0 척추를 확립한다.
  2. `System`을 `sys.mode = vio_primary | lidar2d_primary | rgbd_primary | vio_lidar_tight` 진입점으로 분리하고, `vio_primary` / `vio_lidar_tight`는 Phase 1 기준선과 **바이트 동일**을 보장한다.
  3. OpenLORIS 14종(+ Kidnap 시나리오)에서 `lidar2d_primary` vs 현행 `ugv_wheel_imu_lidar.cfg`, ToF/RGB-D 데이터셋에서 `rgbd_primary` vs 현행 `ugv_wheel_imu_tof.cfg`를 정확도(RPE/ATE)·리셋·Kidnap 복구율·연산량(CPU/IDM)으로 정량 판정한다.

---

## 3. 단계별 개발 마일스톤 (M0 ~ M7)

각 마일스톤 산출물: 코드, 재현 스크립트, `reports/M<n>.md`, 원시 결과 CSV.

### M0. 프로젝트 골격 · 기준선 · 평가 하네스
- **작업:** CMake 구성(OpenCV, Eigen, Ceres 연동), 결정적 오프라인 실행기, EuRoC(OpenVINS GT) / OpenLORIS 로더, `evo` 기반 ATE/RPE/재방문 자동 평가 스크립트, `vio_test` E8 및 ORB-SLAM3 기준선 표 고정.
- **완료 조건:** 단일 스크립트로 EuRoC 11개 평가표와 리셋·시간 요약 생성.

### M1. 순수 시각 ORB-SLAM MVP (IMU 없음, Ceres 기반)
- **작업:** `Map` / `Keyframe` / `MapPoint`(점당 다중 descriptor $K \le 4$ + 관측 방향), 공시 그래프, `SearchLocalPoints`, 공시 삼각측량, MapPoint/KF Culling, **Ceres 6-DoF 공시 Local BA**(`1/d` 자유 KF host vs XYZ 대조, 고정 고리 전체 관측 포함, 2-pass 3 px outlier drop).
- **완료 조건:** EuRoC 11개에서 IMU 없이도 스케일 수축·발산 없이 동작하고, `1/d`(자유 KF host)가 XYZ와 동등한 정확도·재방문 일관성을 보임을 확인.
  - **`1/d` vs XYZ 동등성 판정 (초기값):** 같은 바이너리·섭동 반복 세트 기준으로 국소 RPE 1 / 5 / 10 m(이동·회전) 차이 **`±3%` 이내**, ATE·재방문 p50/p90 **악화 없음**(`+3%` 이내). E8에서 재host가 ATE −15% 대신 RPE +4~6%로 기각된 전례가 있으므로, ATE 개선만으로 RPE 악화를 상쇄하지 않는다.
  - **(2026-12-06 완화, reports/M1.md 1절):** BA 발산 0 + MH 섭동 붕괴 0 + `1/d` vs XYZ 판정으로 M1을 종료한다. 순수 단안·루프 없음에서 V1 시퀀스 섭동 붕괴(V1_02 5/10)는 약한 추적의 포즈 점프에서 시작하는 알려진 한계로 두고, M2(자이로 예측)·M3(IMU)에서 재검증한다.

### M2. 비키프레임 KLT 브리지 & 3종 특징점 통합
- **작업:** KLT 전용점(GFTT) + ORB 전용점 + 공용점 분리, 비키프레임 단기 KLT(FB 0.5 px) + Ceres pose-only, 통합 공시 Local BA(종류·옥타브 가중치 차등), 선택적 `octave 0` 서브픽셀 보정 ablation.
- **특징점 설계 ablation (2026-12-06 추가):** 같은 바이너리 옵션으로 두 설계를 비교한다.
  - **(a) 원안:** KF에서 FAST-ORB(피라미드) 추출 + KLT(GFTT) 별도 + 반경 매칭으로 공용점 연결(2.1절).
  - **(b) 통합 검출기:** GFTT 하나로 검출하고, KF에서 그 점에 upright BRIEF 256-bit를 계산한다. 2~3단 스케일 descriptor는 점당 다중 descriptor 슬롯($K \le 4$, 2.2절)에 넣는다. 모든 KLT 트랙이 공용점 후보가 되어 반경 연결이 필요 없다. 보조 규칙은 두 가지다. (i) 격자 셀 안에서 λmin이 비슷하면 intensity centroid 크기 |C|가 큰 점을 고른다(방향 안정성, 구별력). (ii) 재투영 매칭 때 포즈로 예측한 스케일(깊이 비)로 레벨을 고르거나 KF 패치를 affine 워프한다.
  - **근거:** 로봇청소기는 roll이 거의 0이라 회전 불변이 필요 없고, 재방문 거리 변화도 작다. 지켜야 할 것은 256-bit descriptor의 구별력과 재인식 능력이다(MIH, 2.6절). FAST·방향 계산·8단 피라미드를 빼면 대원칙 2·3에 유리하다.
  - **지표:** KF 매칭 inlier, 재방문 쌍 매칭 재현율(EuRoC MH·V 시퀀스 내 재방문), 국소 RPE 1 m, 전역 ATE, 프레임당·KF당 비용, 점당 메모리. 첫 단계로 (a)에서 ORB 점과 KLT 점의 위치 중복률을 측정한다. 비슷하면 대원칙 2에 따라 (b)를 택한다.
  - **위험:** 큰 스케일·시점 변화에서 재인식률 저하, GFTT 점이 고텍스처 영역에 몰림.
- **완료 조건:** M1(매 프레임 ORB) 대비 프레임당 프론트엔드 연산 대폭 절감 + 국소 RPE 1 m 개선 + 전역 ATE 유지.
- **종료 판단 (2026-12-07):** `TODO.md` M2의 "종료 전 점검"(구조·로직 문제)을 정리하면 M3로 넘어간다. GFTT 추출 비용을 자체 검출기·BRIEF로 줄이는 일(1.1절)과, 순수 단안에서 V1_03/V2_03 리셋·높은 KF 비율을 완전히 없애는 일은 M2 목표에서 뺀다. 빠른 회전·프레임 드롭 구간은 순수 단안의 구조적 한계가 크고, IMU가 들어오면(M3) KF 빈도와 추적 양상이 크게 달라지므로 순수 시각으로 과도하게 튜닝하지 않는다.

### M3. 관성(IMU) 통합 & 2단계 초기화
- **작업:** IMU preintegration(`vio_test` core 재사용), Ceres 공시 Local BA에 IMU 잔차·속도·공유 bias 통합, 2단계 초기화(시각 초기 지도 → 중력/스케일/바이어스 정렬), 정지 ZUPT KF 차단, BA 후 `R` 정규직교화, **(2026-12-10 M6에서 앞당김) 단기 추적 손실 0.5 s IMU coast-through 및 KLT 실패 시 IMU 투영 폴백**.
- **완료 조건:** EuRoC 11개 + 섭동 반복 세트에서 리셋 0(또는 E8 VIO 이하), **E8 VIO 대비 ATE/재방문 개선 + 국소 RPE 동등**, 시각 초기 구간 KF 간 거리 비율 0.95~1.05 유지(2.5절 전환 조건 기준).
- **경계 조정 (2026-12-10):** 리셋 원인 분해 결과 전체 리셋의 ~50%가 `quick_fail_pre_vi` 연쇄, ~45%가 `State::Lost` IMU 미복구에서 발생한다. 0.5 s IMU coast-through를 M6에서 M3로 앞당겨 추적 복구를 먼저 적용하되, E8 VIO 수준의 섭동 리셋(2/110)과 재방문·장기 ATE 달성은 MIH 재위치·루프 클로저(M4) 및 서브맵 유지·병합(M6) 없이는 구조적으로 불가하므로, **M3는 침묵 붕괴 0 + 메트릭 스케일/국소 RPE 안정화 + coast/prior 적용으로 마무리하고 M4를 조기 착수**한다.

### M4. 다중 색인 해싱(MIH) 루프 클로저 & 4-DoF Pose Graph
- **작업:** `vio_test`의 MIH(16-bit × 16조각, stop-bucket 적용) 루프 후보 검색 통합 + 점당 다중 descriptor 색인 연동, 2-point PnP + 2회 연속 일치 + yaw 일관성 게이트(2°) + 4-DoF Pose Graph 통합, **GT 상대 자세 기반 오수락률 검사**(`vio_test` `tools/loop_check.py` 기준: 위치 오차 `> 0.3 m` 또는 yaw 오차 `> 5°`를 오수락으로 집계).
- **완료 조건:** 루프 검색 실시간 비용 확보, GT 오수락 0%, 최종 궤적 재방문 오차 ORB-SLAM3 stereo 최종 궤적과 동등 수준, 국소 RPE 악화 없음.
- **진행 방침 (2026-12-10):** M3 잔여 최적화(bias MAP 등) 완료를 기다리지 않고 조기 착수해 재방문 드리프트 보정과 리셋 시 MIH 재위치 기반을 먼저 확보한다.

### M5. 실내 로봇 장기 주행 & 다중 세션 (OpenLORIS · 이어 붙인 시퀀스)
- **작업:** `MH_01→05` / `V1_01→03` / `V2_01→03` 이어 붙인 시퀀스 평가, 경량 지도 직렬화 및 재세션 재위치, OpenLORIS(평면 주행·정지·제자리 회전·다중 세션) 평가, MapPoint Aging/Pruning(가구 이동 대응), 휠 오도메트리 약결합(Huber 게이트, 옵션).
- **완료 조건:** 장기 반복 주행에서 메모리·KF당 시간 $O(1)$ 유지, 저장 지도 재위치 성공 및 오수락 0.

### M6. 추적 실패 복구 (Defense-in-Depth)
- **작업:** Health Gate(BA cost·속도/위치 점프·bias 상한), 일시 가림 시 0.5 s IMU-only coast-through(**2026-12-10 M3로 앞당겨 착수**), 실패 시 MIH + 2-point PnP 기반 재위치 우선 복구(pose-anchored), 불가 시 게이트된 안전 재초기화. 재초기화는 기존 지도를 버리지 않고 새 서브맵으로 시작해, MIH 재인식 시 병합한다(비활성 서브맵 메모리 상한 포함).
- **완료 조건:** EuRoC kidnapped / 인위적 암전(0.5 s / 3 s) 시나리오에서 침묵 실패(silent failure) 0, 복구 성공률 검증.

### M7. 자체 커널 치환 (Ceres → `float32` / Arena) & DSP 프로파일링
- **작업:** 검증 완료된 Ceres Local BA / pose-only를 `float32` + arena allocator 기반 자체 커널(`1/d` 스칼라 `1×1` Schur, `vio_test` core 자산 활용)로 치환하고 Ceres `double` 해와 정밀도 대조. phase별 연산 수·arena 메모리 피크 리포트, 활성 서브맵 상한 튜닝, 착탈식 Sparse Stereo 옵션 검증.
- **완료 조건:** Ceres 기준선 대비 정확도 동등성 확인, 목표 DSP SRAM/사이클 예산 대비 여유율 및 병목 커널 목록 확정.

---

## 4. 리포트 및 실험 기록 규약

- 각 마일스톤 결과는 `reports/M<n>.md`에 **목표 · 변경 내용 · 커밋/설정 · 정량 표(기준선 대비) · 실패 사례 및 원인 · 채택/기각 판정** 순으로 기록한다.
- **문서만으로 인수인계가 가능해야 한다 (2026-12-09).** 결과·보고 문서마다 동기·가설, 바뀐 코드 위치와 옵션 이름·기본값, 실행 이름·바이너리·설정·재현 명령, 비교 기준과 지표 정의·단위, 결론과 근거(채택/보류), 남은 일(TODO 연결), 실패·버그와 수정을 적는다. 전체 안내는 `docs/handoff.md`, 마일스톤별 실행 목록은 각 보고서의 재현 절(M3는 부록 A)이다. 문서에 쓰인 분석 스크립트는 `tools/`에 커밋한다(임시 스크립트로 낸 수치를 남기지 않는다).
- 마일스톤 진행 중 파생된 작업과 ablation 백로그는 `TODO.md`에서 관리한다.
- **`considerations.md` (읽기 전용 참조):** 핵심 설계 판단, 리뷰 의견, 실패 원인 분석은 별도 관리 주체가 이 저장소의 `considerations.md`에 작성·갱신한다. 이 문서는 갱신 때마다 초기화될 수 있으므로, 반영할 판단·할 일은 개발 측이 `dev_plan.md`·`TODO.md`·`reports/`로 옮겨 둔다. **개발/구현 측에서는 `considerations.md`를 생성·수정하지 말고 읽기 전용으로만 참조한다.**
  - `vio_test/considerations.md`(E8 M6 스케일 수축·교체 구조 기각 원인 분석)는 참고만 하며 구속력은 없다.

---

## 5. 시스템 레벨 · DSP 실기 구현 · HW 확정 후 확장 (SLAM 코어 범위 밖, 2026-12-20)

로봇청소기 제품 통합(모션 제어 · 상태 머신 · 충전 도크 운용) 계층, DSP 실기 이식·저수준 구현, 및 제품 하드웨어 확정 후 수행할 캘리브레이션·튜닝 항목을 기록한다.

### 5.1 제품 시스템 연동 (로봇청소기)
1. **Kidnap 전용 제자리 회전 다중 프레임 누적 재위치 (360° 가상 파노라마):**
   - 벽·가구 바로 앞에 내려놓여 단일 프레임 시야(FoV)만으로는 복구가 불가할 때, 로봇이 `LOST` 상태에서 1~3초 제자리 회전하며 IMU 자이로(+휠)로 프레임 간 상대 회전을 정밀하게 이어 붙여 여러 방향의 MIH 매칭을 하나의 광각(360°) 문제로 누적해 4-DoF 2-pt PnP(`reloc.pnp4`)를 1회 푼다. 방향별 소수 inlier를 합쳐 재위치 성공률을 크게 높이고 오수락을 줄인다.
2. **IMU + 휠 불일치 기반 즉시 Kidnap / 들림 감지:**
   - 사람이 로봇을 들어 옮길 때 `|acc|` 이상치, 롤/피치 급변(`> 10°`), 휠 속도 대 자이로·광류 불일치가 감지되면 시각 추적이 붕괴하기 전에 즉시 지도 갱신과 Local BA를 동결한다. 바닥 재착지 후 정지(`ZUPT`)가 확인되는 순간 곧바로 Kidnap Recovery 모드로 진입해 들림 중 지도 오염을 원천 차단한다.
3. **충전 도크 유휴 시간 활용 다중 세션 지도 컴팩션:**
   - 청소 완료 후 충전 도크 유휴 시간에 저장 지도(`LSMAP001`)를 오프라인 정제한다. 여러 세션에 걸쳐 반복 관측된 영구 구조물(Middle~Far 점)을 우선 유지하고 1회성·반정적 물체(의자·빨래 등)·Close/바닥점을 정리한 뒤, `kfcull.cell_m` + `loop.gba=1` 전역 정합을 1회 수행해 장기 Kidnap Recovery 신뢰도와 `O(Area)` 메모리 효율을 높인다.

### 5.2 DSP 실기 이식 · 저수준 구현 최적화 (2026-12-26, `TODO.md`에서 이관)
알고리즘 검증 단계가 아닌 실제 DSP 이식·구현 시점에 수행할 항목이다.

- **`stereo.method=epi` DSP 커널 가속:** `5×5` 고정 언롤, SIMD/NEON 벡터화.
- **`ba_kernel` (`ba_ms`) SIMD 가속:** `solve_streaming()` 등 핫루프 벡터화 (`sub6x6_full`/`diag` `float` 8-lane 패딩 및 `SIMD/NEON`/DSP VPU 인트린식 확장으로 40 ms → 15~25 ms대 목표).
- **`feat_kernel` (`feat_det`) DSP SIMD 가속:** 특징점 검출기 핫루프 벡터화.
- **Full Global BA (`gba_kernel`) FreeRTOS 실기 연동 (2.8절 참조):** 실기 DDR Low-priority 태스크 배치 및 선점/스냅샷 연동.

### 5.3 제품 하드웨어 확정 후 보정 · 튜닝 (2026-12-30, `TODO.md`에서 이관)
양산·프로토타입 실기 센서/보드 확정 이후에 수행할 캘리브레이션·온라인 보정·실기 튜닝 항목이다.

- **IMU / 비동기 실기 튜닝:** `track.vi_prior_r`/`p` 튜닝(`tools/imu_noise_k.py`), 실기 20 Hz 페이싱 `sys.async` 재튜닝.
- **카메라·IMU 온라인 보정 (`considerations` `dd66c53` 보류 항목):** 롤링 셔터·`td` 온라인 추정, `R_CI` 온라인 보정, AE/게인 메타데이터 밝기 보정.
- **2D LiDAR 실기 외참·시간 동기 보정 (2.7절 참조):** 실기 `T_base_lidar`(특히 roll/pitch) 및 타임스탬프 오프셋 `td_lidar` 캘리브레이션.

### 5.4 SLAM 코어 분리형 로컬 매핑: 정수(고정소수점) TSDF / ESDF 모듈 (2026-12-31)
제품화 제안 시 장애물 회피·로컬 경로 계획에 필요한 거리장(ESDF) 및 표면/점유 지도(TSDF)는 **SLAM 코어 외부의 독립 모듈**로 분리 설계한다.

- **대상 센서 범위:** UAV는 IMU + 카메라(단안/스테레오) 구성을 기본으로 하고, 지상주행 로봇(UGV)도 고가 3D LiDAR는 범위에서 제외하며 **2D LiDAR 및 HW Depth(ToF, Active Illumination Stereo 등)**까지만 지원한다.
- **단방향 소비자(Consumer) 분리 원칙 (코어 무영향):**
  - 데이터 흐름을 `SLAM 코어 → (연속 T_wb 포즈, KF 포즈, 루프/GBA 보정 델타) → 로컬 TSDF/ESDF 모듈`의 단방향으로 고정한다. 역방향 피드백을 두지 않아 검증된 SLAM 코어의 추적·BA·루프 정확도와 안정성에 **영향 0(100% 바이트 동일)**을 보장하며, 독립 착탈이 가능하다.
  - 로컬 회피용 TSDF/ESDF는 로봇 중심 연속 `odom` 좌표계 롤링 링버퍼로 유지해 루프/GBA 전역 포즈 점프의 영향을 원천 차단한다(전역 2D 점유지도가 필요할 때만 서브맵 단위 합성).
  - HW Depth(ToF / Active Illumination Stereo) 탑재 시 **2-트랙 분리:** SLAM 코어는 추출된 키포인트 위치의 희소 깊이(`Features::depth`, 2.14절)만 소비하고, 매핑 모듈은 동일 깊이 프레임 전체를 정수 TSDF/ESDF로 독립 누적한다.
- **DSP(256 KB IDM) 정수·고정소수점 고속화 설계 예산:**
  - **UGV 2D 정수 TSDF + ESDF (2D LiDAR / 2D 투영 Depth):** 로컬 롤링 창 $10\text{ m}\times 10\text{ m}$ @ $5\text{ cm}$ ($200\times 200$, `int16` TSDF + `uint8/uint16` 가중치 = 4 B/셀 → **160 KB**, IDM 상주 가능). 표면 truncation band($\pm 3$셀)만 정수 브레젠험 + 시프트 EMA 갱신(`~0.1~0.2 ms`)하고, 정수 제곱거리 2-pass 1D EDT 또는 변경 셀 증분 전파로 2D ESDF 생성(`~0.5~1.5 ms`, 5~10 Hz). *(선택적 2단계: 2D Point-to-TSDF 정수 쌍선형 보간 정합으로 기존 2D ICP의 `5 cm` 양자화 계단 노이즈와 최근접점 탐색 제거 검토 가능.)*
  - **로컬 3D 정수 TSDF + ESDF (ToF / Active Illumination Stereo):** 로컬 회피용 링버퍼 $6\times 6\times 3\text{ m}$ @ $10\text{ cm}$ ($60\times 60\times 30 = 108\text{k}$ 복셀, `int8` TSDF + `uint8` 가중치 = 2 B/복셀 → **216 KB**). 다운샘플 정수 투영 + 증분 정수 제곱거리 버킷 큐 ESDF로 **5~10 Hz 기준 ~2~5 ms** 목표.
- **FreeRTOS 태스크 우선순위:** `SLAM 프론트엔드 (30 Hz) > SLAM 백엔드 (LBA/VI) > 로컬 정수 TSDF/ESDF (5~10 Hz 유휴 실행)`으로 분리해 포어그라운드 실시간성 간섭을 차단한다.

### 5.5 2D LiDAR 실기 고도화 잔여 항목 (2026-12-31, `TODO.md`에서 이관)
2D LiDAR 핵심 결합(10 Hz ICP · 약한 프레임 Prior · `init_scale` · 이방성 Hessian Local BA + 저속 다중 홉 스팬 `ba_span_m=0.15` · 보조 2D 루프 · ZUPT/기울기 게이트)은 완료됐으며, 실기 적용·제품 고도화 단계에서 추가할 항목을 보관한다. *(고가 3D LiDAR `hw.lidar=3d`는 제품 대상에서 제외.)*

- **Full SE(2) 스캔 왜곡 보정 (Deskewing 고도화):**
  - 현재 `Lidar2DIcp::scan_to_body()`는 스캔 끝 시점 단일 스칼라 자이로(`wz`)에 의한 **회전 왜곡 1차 보정만** 수행하며, 병진 속도(`v_b * dt`) 보정은 미포함이다.
  - OpenLORIS 원본(40 Hz, 스윕 25 ms)에서는 병진 왜곡이 `~1 cm` 수준이지만, 양산 10 Hz 회전 LiDAR(스윕 **100 ms**)에서는 `0.5~1.0 m/s` 주행 시 **`5~10 cm` 늘어짐(이중벽/형상 찌그러짐)**이 발생하므로, 실기 적용 시 **200 Hz IMU 구간 적분 + 휠/VIO 속도 `v_b` 보간**으로 각 빔 $t_i$를 스캔 기준 시각으로 완전 보정한다.
- **지연 도착 스캔(1~3프레임)의 과거 KF/포즈 버퍼 연결 (2.7절 참조):** 실기 통신/수집 지연(30~100 ms) 시 과거 포즈 링버퍼에서 `T_wb(t_L)`을 조회해 비동기 ICP 후 보정분을 반영(전경 30 Hz 무블로킹).
- **시각 MIH 루프 후보의 2D LiDAR 2차 기하 검증 결합 (2.7절 참조):** 현재는 시각 루프 실패 시 보조(`!vis_loop_accepted`)로만 동작; 유사 복도·반복 텍스처 환경의 시각 FA 원천 차단을 위해 시각 루프 수락 전 2D LiDAR 교차 검증 게이트 추가.
- *(선택)* **대표 에지 100~150점 `point-to-line` 잔차의 `ba_kernel.cpp` 직접 통합:** 현행 Factor 결합(`RelPoseCost`)만으로 목표 정확도가 충족되지 않을 때 256 KB IDM 범위 내에서 검토.
