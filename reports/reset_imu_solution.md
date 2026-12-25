# reset_imu.md 문제 해결 방안

> [!NOTE]
> **검증 결과 (2026-12-25, `bed1fde` → [`docs/reset_imu.md` §18](../docs/reset_imu.md)):**
> - **채택 (`config/uav_imu_mono.cfg`):** **P2.1** `bg`-only soft prior 이월(`vi.reset_carry=1`, `vi.reset_carry_bg_sigma=0.005`) + `vi.realign_lineage=1` (15초 타이머 유지). **P5** 트리거 태그(`gap`, `post_gap`, `reloc_lost`, `reloc_prev`) 및 `strict+scale K=3` 반영 완료.
> - **기각:** **P1** (단항 `KBiasPrior` / 이항 `KBiasRW`), **P2.2** (`bg+ba+중력`·3 s 이전 KF·`reset_carry_rec=1`), **P4** (`kfcull.local_keep_dt=1.0`). 실험 플래그는 코드에서 제거됨.
> - **보류:** **P3** (`Σ_ba` 경계 가중치 — `axis ≤2σ` 34.1% 과신, `notimer` `indoor_forward_6` 악화, `k=12 cap15`는 P2.1 단독 대비 열세). `LS_BA_IMU_SHADOW`의 `Σ_ba` 덤프만 유지.
> - **미검증:** UAV 섭동 seed 3·4(추가 50회), UGV 프리셋, `stereo`/`mono_tof` 상속 프리셋.

대상: [reset_imu.md](file:///home/wooddoll/Workspace/light_slam/docs/reset_imu.md) §9.4, §11의 미해결 항목
- 15초 타이머는 수렴 판정이 아니다.
- reset 후 `vi_init`가 +15 s 시점에도 수렴하지 않았다(`V2_03`, `dba_eff` 0.751).
- culling gap의 근본 원인이 남아 있다.
- GT 없는 환경에서 쓸 수렴 proxy가 없다.

## 1. 코드에서 확인한 구조적 원인

문서의 실험들은 모두 **"언제 완화를 끝낼지"** 를 다뤘다. 그런데 코드를 보면 더 앞단에서 bias 정보를 버리고 있다.

| # | 위치 | 현상 | 결과 |
|---|---|---|---|
| D1 | [optimizer.cpp L123-147](file:///home/wooddoll/Workspace/light_slam/slam/optimizer.cpp#L123-L147), [L613-618](file:///home/wooddoll/Workspace/light_slam/slam/optimizer.cpp#L613-L618) | `dt > vi.ba_max_dt` 링크와 `imu_break`(Lost 재위치) KF는 IMU 인자를 **통째로** 버린다. 이때 bias random-walk 연결(`ba_j − ba_i`)까지 함께 사라진다. | gap 뒤 KF의 `ba`는 값만 복사되고 제약이 없다. 다음 단거리 인자만 남아 `ba`–중력–속도가 분리되지 않으므로 수렴이 느리다. |
| D1' | [system_mapping.cpp L700](file:///home/wooddoll/Workspace/light_slam/slam/system_mapping.cpp#L700) | 중복도 culling으로 생긴 gap은 개수만 세고 타이머를 켜지 않는다(트리거는 `vi_propagate`·reloc뿐이다). | 가장 흔한 단절(UAV 660회)이 복구 게이트 밖에 있다. |
| D2 | [optimizer.cpp L652-653](file:///home/wooddoll/Workspace/light_slam/slam/optimizer.cpp#L652-L653) | 창 밖 선행 KF의 vb는 **고정**된다. 즉 그 `ba`를 오차 없는 참값으로 본다. | `ba_bnd_wa_k=20` + 15 s는 이 과신을 시간으로 보정하는 이진(on/off) 근사다. |
| D3 | [system_vi.cpp L129-130](file:///home/wooddoll/Workspace/light_slam/slam/system_vi.cpp#L129-L130), [L583](file:///home/wooddoll/Workspace/light_slam/slam/system_vi.cpp#L583), [vi_init.cpp L122](file:///home/wooddoll/Workspace/light_slam/slam/vi_init.cpp#L122) | reset 후 `vi_init`는 `ba=0`(`estimate_ba`는 check에서만 켜짐), `bg`·중력을 처음부터 재추정한다. `ba` prior도 0 중심이다. | 이전 generation의 `ba/bg`가 [system.cpp L1104-1112](file:///home/wooddoll/Workspace/light_slam/slam/system.cpp#L1104-L1112)에 저장돼 있지만 재위치에만 쓰이고 새 지도 초기화에는 쓰이지 않는다. |

> [!IMPORTANT]
> 핵심 관찰: **bias(`ba`, `bg`)와 body 좌표계의 중력 방향(roll/pitch)은 시각 지도·스케일과 무관한 body-frame 물리량**이다. 카메라 gap, culling, 재위치, reset이 있어도 IMU는 계속 동작하므로 이 값들은 연속이다.
> §16/§17에서 기각된 bridge는 *pose·velocity* 제약까지 현재 지도에 강제한 방식이었다. 아래 제안은 지도와 무관한 bias·자세만 잇는다는 점에서 그것과 다르다.

## 2. 제안 (우선순위순)

### P1. 끊긴 링크마다 bias-only random-walk 인자 추가 — D1, D1'

IMU 인자를 버리는 모든 경우(long link, cull gap, `imu_break`)에 다음 인자를 대신 추가한다.

$$
r = \begin{bmatrix} (b_{a,j}-b_{a,i})/\sigma_a \\ (b_{g,j}-b_{g,i})/\sigma_g \end{bmatrix},\quad
\sigma_a^2 = \sigma_{a,\text{floor}}^2 + \text{acc\_w}^2\,\Delta t,\quad
\sigma_g^2 = \sigma_{g,\text{floor}}^2 + \text{gyr\_w}^2\,\Delta t
$$

- 구현 비용이 작다. 6차원 잔차이고 `KZupt`처럼 vb 블록끼리만 연결한다(`ba_kernel.h`에 `KBiasRW {vi, vj, wa, wg}`를 추가하고 Ceres 경로에도 같은 cost를 넣는다). 선행 KF가 창 밖이면 기존 `vb_of(ki, fixed)`를 그대로 써서 prior처럼 동작시킨다.
- `imu_break`는 `Δt`를 마지막 유효 bias KF까지의 시간으로 잡는다.
- `σ_floor`는 "직전 추정이 틀렸을 가능성"을 나타내며, b20 완화가 효과를 본 이유도 여기에 있다. `vi.ba_bias_link_floor_a ∈ {0.02, 0.05, 0.1} m/s²`를 sweep한다.
- 신규 옵션: `vi.ba_bias_link=1`(기본 0). 운영 프리셋은 판정 후에만 바꾼다.

**기대 효과:** gap 직후에도 `ba`가 이전 추정 근방에 머문다. 저여기 구간(§8.1 MH_03 이륙)에서 `ba`가 중력·속도 오차를 흡수하는 경로가 막혀 b20의 필요성 자체가 줄어든다. culling gap도 함께 처리된다.

### P2. reset 후 IMU 상태 이월 (reset carry-over) — D3, §9.4 `V2_03`

새 지도 `vi_init`에 이전 generation의 body-frame 상태를 넘긴다. **기존 static-start 경로(`g_known`, `bg_known`, [system_vi.cpp L131-146](file:///home/wooddoll/Workspace/light_slam/slam/system_vi.cpp#L131-L146))를 재사용**하면 된다.

| 상태 | 이월 방법 | 근거 |
|---|---|---|
| `bg` | `bg_known=true`, `bg0 = prev_bg` (또는 약한 prior) | body-frame이고 random walk가 작다 |
| 중력 방향 | reset 직전 KF 자세에서 reset 구간 gyro를 적분해 `g_b(t0)`를 구하고, `G_known = R_wb,vis(t0) · g_b(t0)`로 넣는다 | coast가 이미 IMU 자세 전파를 하므로 수 초 적분이면 roll/pitch 오차는 ~0.1°다. 원시 가속도 평균(§5)보다 운동 가속에 강하다 |
| `ba` | `estimate_ba=true`, prior 중심을 `prev_ba`로 옮기고(현재는 0) `σ² = σ_floor² + acc_w²·Δt_reset` | `dba_eff` 0.751 m/s²는 약 4.4°의 기울기 오차에 해당한다. `ba`와 중력이 함께 틀어진 상태다 |

- 미지수가 scale·속도로 줄어 초기화가 빨라지고 안정된다.
- 적용 조건: 이전 generation이 VI 정렬 완료(`vi_done`) 상태였고, 이월 시간이 `vi.reset_carry_max_s` 이하(예: 10 s)일 때. 조건을 벗어나면 기존 경로를 쓴다.
- 대조 실험으로 `vi_init` 시점에 타이머를 다시 시작하는 분기(`vi.ba_gap_rec_init=1`)도 함께 돌린다. §1에서 확인한 대로 현재는 reset 후 타이머가 켜지지 않는다.

### P3. 타이머를 정보량 기반 경계 가중치로 대체 — D2, §11.4

`ba_std`/`dba3`는 *안정성*을 재는 값이라 실패했다(§9.3). 대신 BA가 이미 풀고 있는 정규방정식에서 **`ba`의 marginal 공분산(정보량)** 을 꺼낸다.

1. 각 Local BA 뒤, 이미 분해한 reduced system의 Cholesky로 각 free KF의 3×3 `Σ_ba`를 구한다(RHS 3개 solve).
2. 이 값을 KF에 저장했다가, 그 KF가 고정 경계가 되면 `wa_eff = 1/√(acc_w²·dt + σ_ba²)`를 쓴다. 이진 b20 대신 연속적으로 완화하는 것이다.
3. 저여기 구간에서는 정보가 적어 σ가 크게 남고 완화가 자연히 길어진다. 고여기 구간에서는 빨리 정상 가중치로 돌아간다. MH_03 조기 종료(§8)와 MH_05 timer25 과적합을 같은 원리로 설명할 수 있다.
4. 15 s 타이머는 상한(cap)으로만 남긴다.

> [!WARNING]
> 고정 경계 KF 때문에 Local BA 공분산은 과신 경향이 있다. 런타임에 넣기 전에 기존 GT telemetry(`results/runs/gap_gt_telemetry_20261224`)로 `|dba_eff| ≤ 2σ` coverage를 먼저 calibration해야 한다. P3는 P1·P2 판정 뒤에 진행한다.

### P4. culling 근본 원인 — §11.1 (P1 이후 재측정)

`kfcull.cell_keep_dt`의 전면 보호는 이미 기각됐다. P1을 적용하면 cull gap의 비용 자체가 크게 줄어들 것으로 예상한다. 그래도 문제가 남으면, 보호 범위를 **local BA 창 안의 최근 KF 근처 gap**으로만 좁히는 안을 검토한다. 오래된 KF 사이의 gap은 Local BA에 영향이 작다.

### P5. 에피소드 계측 분리 — §11.5

트리거 이벤트에 `gap / post_gap / cull_gap / reloc / reloc_prev / reset_init / cold_init` 태그를 붙여 `events.log`에 남긴다. 그러면 `gap_gt_check.py`가 유형별로 집계할 수 있다. P1~P3의 효과를 유형별로 판정하려면 이 계측이 먼저 있어야 한다.

## 3. 검증 계획 (기존 도구 재사용)

```mermaid
flowchart LR
    A["P5 계측"] --> B["P1 bias link<br/>floor sweep"]
    A --> C["P2 reset carry"]
    B --> D["UAV 섭동 100 + 클린 16"]
    C --> D
    D --> E["GT shadow<br/>gap_gt_check.py"]
    E --> F{"b20 제거 가능?"}
    F --> G["P3 정보량 경계"]
```

| 단계 | 시나리오 | 채택 기준 |
|---|---|---|
| 1 | 5개 문제 시드 GT shadow(§9 동일) | gap 뒤 +5/+10/+15 s에서 strict GT K=3 통과 수가 timer15(3/9)보다 많을 것. `V2_03` reset `vi_init` 뒤 `dba_eff < 0.1` |
| 2 | UAV 섭동 100(§7.2 동일 seed) | 붕괴 0 유지, reset ≤ 72, `rpe1` p90 ≤ 7.71%, 루프 오수락 비율 유지 |
| 3 | UAV 클린 16 | P1은 clean에서도 cull gap에 반응하므로 바이트 동일은 기대하지 않는다. RPE/ATE/reset에서 회귀가 없어야 한다. P2는 clean reset이 거의 없으므로 동일에 가까워야 한다 |
| 4 | 분기 비교 | `GP3+b20+15s` / `+P1` / `+P1, b20 off` / `+P2` / `+P1+P2` |
| 5 | UGV·stereo 상속 프리셋 | 별도 판정. 기존 결론대로 UAV 판정을 UGV에 일반화하지 않는다 |

## 4. 위험 요소

- **reset 직전 bias가 이미 틀린 경우**(열화 구간에서 추정된 값): `σ_floor`로 완화하고, 이월 조건에 직전 VI health/gate 통과 여부를 추가한다.
- **IMU 샘플 자체가 끊긴 경우**(UZH 동시 gap): bias random walk 자체는 물리적으로 유효하다. 다만 P2의 gyro 자세 적분은 쓸 수 없으므로 이 경우 중력 이월을 끄고 `bg`·`ba`만 넘긴다.
- **P1이 b20이 풀어 준 제약을 다시 조이는 경우**: floor sweep과 "b20 off" 분기로 직접 확인한다.
- **연산 비용**: P1은 무시할 수준이다. P3는 BA마다 3-RHS back-substitution이 추가되므로 DSP 예산을 확인해야 한다.
