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
단안 VIO 파이프라인의 80% 이상을 유지하면서 이종 주기 센서(예: 카메라 30 Hz, IMU 200 Hz, 2D LiDAR 10 Hz)를 착탈식으로 결합한다. **30 Hz VIO가 고주파 연속 포즈(`odom`)와 스캔 보정을 맡고, 10 Hz 2D LiDAR가 절대 미터 스케일과 평면 기하 앵커를 맡는 비동기 역할 분담**을 원칙으로 한다.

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
