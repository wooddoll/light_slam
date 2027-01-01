# KB4 어안 카메라 파이프라인 (구면 패치·원시 타원 탐색·구면 잔차·외곽 가중치)

시간순 보고서([M7 §8.30–8.31](../reports/M7.md#831-kb4-투영-검색과-동일-보간-비교))와 옵션 표([options.md](options.md))에 흩어져 있던 **KB4 어안 카메라 관련 기하, 구현, 감사 결과, 실험 수치, 채택 판정**을 기능별로 모은 문서다.

- 대상 코드: [camera.h](../slam/camera.h), [camera.cpp](../slam/camera.cpp), [feat_kernel.cpp](../slam/kernel/feat_kernel.cpp), [orb_features.cpp](../slam/orb_features.cpp), [matcher.cpp](../slam/matcher.cpp), [ba_costs.h](../slam/ba_costs.h), [ba_kernel.cpp](../slam/kernel/ba_kernel.cpp), [optimizer.cpp](../slam/optimizer.cpp)
- 연관 문서: [kf_decouple.md](kf_decouple.md) (UZH-FPV KF 절반 감소 분석 및 그리드 밀도 KF 정책)

---

## 1. 어안 기하와 핀홀 가정의 한계

KB4(Kannala–Brandt 4) 등거리 어안 모델은 입사각 $\theta$를 왜곡 반경 $\theta_d(\theta) = \theta(1 + d_0\theta^2 + d_1\theta^4 + d_2\theta^6 + d_3\theta^8)$로 매핑한다. 단위구 접평면에서 원본 어안 이미지로 가는 국소 야코비안의 두 주축 스케일은 다음과 같다:

- **반경 밀도**: $r = d\theta_d / d\theta$ (강한 어안 외곽에서는 $< 1$, 반경 방향으로 압축)
- **접선 스케일**: $t = \theta_d / \sin\theta$ (외곽에서는 $> 1$, 접선 방향으로 확대)

핀홀 왜곡 보정 평면(`kpu = f · tan(θ)`)에 그대로 투영하면 외곽에서 다음 두 가지가 동시에 무너진다:

1. **잔차/공분산 폭증**: 핀홀 픽셀 오차는 구면 각오차 대비 반경 `sec²θ / r`, 접선 `secθ / t`배로 부푼다(70° ≈ 70×, 80° ≈ 1000×). 외곽점의 `χ²`가 비정상적으로 커져 정상 추적점이 조기 탈락한다.
2. **패치 왜곡 붕괴**:
   - **원본 직사각 패치**: 반경 압축·접선 확대로 중심(0°)과 외곽(75–85°)이 서로 다른 물리 위치를 비교하게 되어 BRIEF 매칭이 깨진다.
   - **핀홀 접평면 워프(`gftt.kb4_patch=1`, 기각)**: 평면 투영 때문에 외곽에서 패치 전체가 극단적으로 쪼그라든다(T265 75–85°: 반경 `1.49→0.12 px`, 접선 `10.24→3.64 px`).

| 데이터셋 | 카메라 | 어안 강도 | T265 대비 차이 |
|---|---|---|---|
| OpenLORIS (T265) | KB4 `848×800`, `f≈285` | **심한 어안** (75–85°: `r≈0.74→0.54`, `t≈1.32→1.39`) | 외곽 압축·왜곡 극심, `168°` 마스크가 유효 영역 절단 |
| UZH-FPV | KB4 `640×480`, `f≈279` | **약한 어안** (`r≈1.0`, `t≈1.0–1.4`, 코너 FoV `166°`) | `168°` 마스크는 `0 px` 영향; 구면 잔차의 주 효과는 핀홀 `tan(θ)` 폭증 제거 |
| EuRoC / CID-SIMS | Radtan | 해당 없음 | KB4 분기 미진입 (CID-SIMS UGV 바이트 동일 확인) |

---

## 2. 외곽 시야 마스크 (`cam.kb4_max_fov_deg`)

- **설정**: `cam.kb4_max_fov_deg = 168` (반각 `≥ 84°` 영역을 특징점 검출/검색에서 제외).
- **채택 이력**: 2026-12-23 단독 시험은 기각됐으나, 2027-01-01 구면 패치·구면 잔차와 결합해 `config/ugv_wheel_imu_mono.cfg` 기본 채택.
- UZH-FPV는 코너 FoV가 `166°`라 `168°` 마스크가 아무 픽셀도 자르지 않는다.

---

## 3. 구면 접평면 BRIEF 패치 & 원시 타원 탐색 (`gftt.kb4_spherical_patch`, `gftt.kb4_match`)

### 3.1 동작 원리 (1패스 아핀 워프, KLT는 미수정)
[compute_brief_spherical](../slam/kernel/feat_kernel.cpp#L254-L345)는 "키웠다 펴고 줄이는" 다단계 리샘플링이 아니라, **원본 피라미드에서 타원형 영역을 단 1회 12비트 고정소수점 이중선형 보간으로 직접 샘플링**한다.

- **야코비안**: $J = \text{diag}(f_x, f_y)\,[tI + (r - t)\,a a^T]\,\text{diag}(1/f_x, 1/f_y)$ ($a$: 방사 단위벡터).
- T265 75–85°에서 30 px 구면 정원 패치의 실제 원본 풋프린트:
  - 반경 방향: **~22.2 → 16.2 raw px** (짧고 촘촘함)
  - 접선 방향: **~39.6 → 41.7 raw px** (넓음)
- **원시 타원 검색(`cam_.raw_search`)**: `gftt.kb4_spherical_patch=1`은 `gftt.kb4_match=1`을 자동 활성화한다([system.cpp](../slam/system.cpp#L49), [camera.cpp](../slam/camera.cpp#L203-L230)). 특징점 격자에는 원시 좌표를 넣고, 3D 투영 검색 시 $J$의 행 노름으로 검색 사각형을 잡은 뒤 $\|J^{-1}\Delta p\|^2 \le r^2$ 타원 내 후보를 남긴다.
- **KLT 자체는 수정하지 않음**: 기존 원시 IC-LK 그대로이며, 구면 워프는 BRIEF 디스크립터 생성부에만 적용된다.

### 3.2 피라미드 레벨(`sample_level`) 선택 규칙과 한계
[feat_kernel.cpp](../slam/kernel/feat_kernel.cpp#L294-L302):
```cpp
int sample_level = level;
if (level > 0 && log_step > 0.0f) {
    const float offset = std::clamp(-std::log(radial) / log_step, 0.0f, (float)level);
    sample_level -= (int)std::lround(offset);
}
```
- **별도의 밀도별 리사이즈 피라미드를 만들지 않는다.** 기존 GFTT 3레벨 블러 피라미드(`brief_pyr[0..L-1]`, `1.2² = 1.44×` 간격)만 재사용한다(추가 리사이즈 비용 `0`).
- **`level > 0`(`oct = 2, 4`) + `radial < 1`일 때만** 더 고해상도 레벨로 내려가 반경 축의 이중 블러를 피한다.
- **`level == 0`(`oct = 0`, 과반수 키포인트 + KLT 유지 트랙 전원)**은 더 고해상도가 없어 `pyr[0]` 고정이다(반경은 서브픽셀 보간, 접선은 `1.32–1.39 px` 간격).
- **접선 확대(`tangent > 1`)는 `sample_level`에 미반영**된다(`offset ≥ 0` 클램프). 예를 들어 `l=1, 80°`에서 `sample_level=0`으로 내리면 반경 스텝은 `0.94 px`로 맞지만 접선 스텝은 `1.96 px`로 ~2배 언더샘플링된다.
- **기타 물리 한계**: `oct=0` 극외곽(`r ≈ 0.56–0.64`)은 센서 나이퀴스트 이하의 서브픽셀 보간이므로 1–2 px 초고주파 디테일은 복원되지 않는다. 큰 평면 회전(roll / 구면 평행이동 holonomy)은 기존 `front.grav_brief` 등에 의존한다.

### 3.3 구현 감사에서 잡아낸 버그 2건 (2027-01-01 수정)
1. **`match_levels` 오프셋 모순 제거**: 최초 구현은 매칭 레벨을 `oct + offset`으로 올렸으나, `compute_brief_spherical`은 샘플링 레벨만 바꿀 뿐 **기술자 각크기는 검출 옥타브 `oct` 기준**이다. 그 결과 `Rim(80°, oct=0) → Center(0°, oct=0)`가 검색창 밖으로 누락됐다. `kb4_matching.h`와 `match_levels`/`search_level` 배선을 모두 제거하고 양방향 회귀 테스트를 [test_m7.cpp](../tests/test_m7.cpp)에 추가했다.
2. **`fuse`/`promote_candidates` chi2 게이트 정합**: `raw_search=1`일 때 `cam.kb4_spherical_residual=0`(핀홀 잔차)에서도 접평면 오차 `search_error2`로 게이트를 걸어 `local_ba` 아웃라이어가 2–6.5× 폭증(`office1-3: 18.6→120.0`)했다. `cam_.spherical_residual()`일 때만 `search_error2`를 쓰고, 핀홀 모드에서는 `(kpu - cam_.project(Xc))²`를 쓰도록 [matcher.cpp](../slam/matcher.cpp#L390-L393)·[system_mapping.cpp](../slam/system_mapping.cpp#L436-L439)를 정합했다.

### 3.4 3단계 BRIEF 매칭 검증
1. **합성(T265 0° ↔ 75–85° 고주파, `test_m7`)**: Hamming ≤ 50 성공 **원본 `0/12`, 핀홀 `0/12` → 구면 `12/12`** (중앙값 Hamming `85.5 / 121 → 12`).
2. **실측 KLT 대응쌍(동일 보간 대조군 vs 구면)**:
   - OpenLORIS 회전 구간 중심(`≤40°`) ↔ 외곽(`75–85°`): **`6.32% (67/1,060) → 10.19% (108/1,060)`** (+61% 상대 개선).
   - 재방문 20쌍 전체: `88.10% → 88.48%` (열화 없음).
3. **실제 SLAM 루프 클로저(순수 BRIEF MIH + PnP, Loop FA 전원 `0.0%`)**:
   - OpenLORIS: Mono `13→28`, LiDAR `19→37`, Stereo `31→46`.
   - UZH-FPV(`sph_patch=1` 단독): `indoor_forward_5` `16→256`, `indoor_forward_7` `30→35` (`ATE6 SE3 0.135→0.067 m`).

---

## 4. 구면 시각 잔차 & 외곽 분산/가중치 (`cam.kb4_spherical_residual`, `ba.kb4_radial_weight`)

### 4.1 구면 시각 잔차 (`cam.kb4_spherical_residual=1`)
[ba_costs.h](../slam/ba_costs.h#L62-L98), [ba_kernel.cpp](../slam/kernel/ba_kernel.cpp#L123-L160)는 관측 광선 `obs`의 직교 접평면 기저 `(e1, e2)`에 투영한 단위구 잔차에 $\sqrt{f_x f_y}\cdot\text{inv\_s}$를 곱한다.
- 2027-01-01 감사에서 스테레오 우측 BA 아웃라이어 판정도 핀홀 `right_err2` 대신 `visual_chi2` 기반 `right_chi2`로 정합했다([optimizer.cpp](../slam/optimizer.cpp#L930-L941)).
- **UZH-FPV 주의점**: `sph_res=1`만 켜고 `sph_patch=0`이면 `raw_grid=false`가 남아 `opt_pose` 분자는 커지는데 `Matcher::fuse` 분모(`ref_n`)는 굶어 KF가 절반(`923→448`)으로 줄고 `ba reject` 리셋 위험이 커진다(상세: [kf_decouple.md §2](kf_decouple.md)).

### 4.2 분산 증가 vs 아웃라이어 게이트의 부호 관계
측정 분산 σ²를 키우면(`inv_s`를 줄이면) 두 곳에서 반대 효과가 난다:
- **BA 최적화**: 가중치 `1/σ²` 감소 → 노이즈 큰 외곽점이 포즈를 덜 끌어당김 (정확도에 유리).
- **Outlier 게이트**: `χ² = r²/σ²` 감소 → 게이트가 더 느슨해짐 (오매칭 차단에 불리).

또한 현재 균일 구면 잔차(`inv_s = 1 / s[oct]`)는 원본(raw) 1 px 등방 노이즈 대비 비등방 오차가 남아 있다:
- **반경 축**: 실제 std = `1/r` (T265 80°: `r≈0.65` → std `≈1.54 px`, 분산 **2.4배** → 과신)
- **접선 축**: 실제 std = `1/t` (T265 80°: `t≈1.35` → std `≈0.74 px`, 분산 **0.55배** → 완화)

### 4.3 `ba.kb4_radial_weight` A/B 실험 결과 및 한계 (기본 `0` 유지)
[optimizer.cpp](../slam/optimizer.cpp#L93-L109)에 **아웃라이어 게이트는 건드리지 않고** BA(`mode=1`) 또는 BA+pose(`mode=2`)의 `inv_s`에만 양자화 방사 밀도 `r = clamp(dθ_d/dθ, 0.3, 1.0)`(`0.1` 단위)를 곱하는 opt-in 옵션을 추가해 OpenLORIS Mono `s0` 14종(`sys.async=0`, Loop FA 전원 `0.0%`)으로 검증했다.

| 조건 | rst | Loop(FA) | cov% | ATE6_s3 | ATE6_SE3 | RPE1% | RPE5% | `\|ln s\|` | weak | `ba_out` | ms50 | 13종* ATE_SE3 / RPE5 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `old` (`fov168, raw`) | 1 | 11(0) | 85.72 | 6.56c | 11.50c | 8.69 | 4.35 | 0.0351 | 47 | 21.5 | 6.72 | 10.04c / 4.08% |
| `new` (`sph, rwt=0`) | **0** | 25(0) | 85.94 | **6.77c** | **10.69c** | **8.25** | 4.91 | 0.0339 | 14 | 33.7 | 10.39 | 10.34c / 4.96% |
| `rwt=1` (BA만) | **0** | **30(0)** | 85.71 | 7.05c | 11.81c | 8.45 | 5.02 | 0.0401 | 14 | 33.1 | 11.56 | 9.52c / 4.12% |
| `rwt=2` (BA+pose) | 1 (`home1-3`) | 23(0) | 85.95 | 7.25c | 11.13c | 8.38 | 4.97 | 0.0360 | 14 | 33.2 | 11.04 | 10.46c / 4.74% |
| `out22` (`rwt=0`) | **0** | 24(0) | **86.72** | 6.90c | 13.29c | 8.85 | 4.25 | **0.0295** | 14 | 61.3 | 11.05 | 9.96c / 4.11% |
| `rwt=1 + out22` | 1 (`home1-3`) | 26(0) | 85.96 | 6.88c | 11.27c | **7.94** | **3.86** | 0.0307 | 14 | 68.6 | 12.51 | **8.77c / 3.74%** |

*\* `home1-3` 제외 13개 시퀀스 평균.*

**기본 `0` 유지 이유 (알려진 문제점 4가지):**
1. **스칼라 `r` 근사 한계**: 방사·접선 두 축에 동일한 `r`을 곱해 접선 축(실제 std `1/t < 1`)까지 과소 가중한다. 정석은 방사/접선 기저 `(e_r, e_t)`에 `(r, t)`를 각각 곱하는 비등방 마할라노비스 잔차다.
2. **양자화 제약**: `ba_kernel`의 `os_lut[64]` 한도를 넘지 않기 위해 `0.1` 단위로 양자화했다.
3. **`home1-3` 민감도**: `rwt=1`에서 `home1-3` `ATE6_SE3 15.2→41.6 cm`(`scale 1.204`), `out22`는 `56.6 cm`, `rwt=2`와 `rwt=1+out22`는 리셋 `0→1`이 발생했다.
4. **연산 오버헤드**: `ms50`가 `10.39→11.56 ms`로 소폭 증가했다.

---

## 5. 프리셋 채택 현황

- **UGV KB4 ([ugv_wheel_imu_mono.cfg](../config/ugv_wheel_imu_mono.cfg), 하위 `lidar`/`stereo`/`tof` 상속)**: `cam.kb4_max_fov_deg=168`, `cam.kb4_spherical_residual=1`, `gftt.kb4_spherical_patch=1` **기본 채택** (강건성 우선 원칙; OpenLORIS `s0` 3종 `rst 0`, FA `0%`, 루프 `+48~+115%`, weak pose `−82~−96%`, 인라이어 `+22~+24%`; CID-SIMS Radtan 바이트 동일).
  - 단, OpenLORIS Mono `a150`에서 `home1-3` 리셋 `0→1` (`vi scale jump 0.944→1.386`: `old`도 동시각 스케일 튐이 있었으나 `vi.gate_wheel_agree=0.20`로 우회).
- **UAV ([uav_imu_mono.cfg](../config/uav_imu_mono.cfg))**: **OFF 유지** (`sph_res=1 + sph_patch=1` 시험 시 UZH-FPV `if5`/`if7` `ba reject streak 3`으로 리셋 `0→2`). 단, `sph_patch=1` 단독은 `if5` 루프 `16→256`, `if7` ATE6 SE3 `0.135→0.067 m`로 유망하므로 전체 UAV 검증 후보.
