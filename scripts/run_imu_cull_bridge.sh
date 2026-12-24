#!/usr/bin/env bash
# Run inside docker/run.sh. Bridge candidates differ from control only in Local BA.
set -euo pipefail
source "$(dirname "$0")/lib.sh"

root="${1:?usage: run_imu_cull_bridge.sh NEW_OUT_DIR [rotation]}"
suite="${2:-full}"
[[ "$suite" == full || "$suite" == rotation ]] || { printf 'unknown suite: %s\n' "$suite" >&2; exit 1; }
bin="${LS_RUN_SEQ:-$LS_ROOT/build/apps/run_seq}"
[[ -x "$bin" ]] || { printf 'run_seq is not executable: %s\n' "$bin" >&2; exit 1; }
mkdir "$root"

run() {
    local name="$1" seq="$2" max_sample_dt="$3" mode out snapshot
    shift 3
    local cmd=("$bin" --seq "$(seq_dir "$seq")" --config "$LS_ROOT/config/uav_imu_mono.cfg"
               --set sys.async=0 --commit "$(git_commit)" "$@")
    local modes=(control bridge)
    if [[ "$suite" == rotation ]]; then modes+=(rotation); fi
    for mode in "${modes[@]}"; do
        out="$root/$name/$mode/$seq"
        mkdir -p "$out"
        local flags=()
        if [[ "$mode" != control ]]; then
            flags=(--set vi.ba_cull_bridge_s=2 --set "vi.ba_cull_bridge_imu_dt=$max_sample_dt")
        fi
        if [[ "$mode" == rotation ]]; then flags+=(--set vi.ba_cull_bridge_rot_only=1); fi
        snapshot=
        if [[ "$suite" == rotation && "$mode" == bridge ]]; then snapshot="$out/first_bridge.csv"; fi
        LS_RECOVERY_REPLAY= LS_BA_RECOVERY_SHADOW= LS_BA_CULL_BRIDGE_SNAPSHOT="$snapshot" \
            "${cmd[@]}" "${flags[@]}" --out "$out" >"$out/stdout.txt" 2>&1 ||
            { tail -30 "$out/stdout.txt" >&2; return 1; }
        if [[ -n "$snapshot" && ! -s "$snapshot" ]]; then
            printf 'no first-bridge snapshot: %s\n' "$out" >&2
            return 1
        fi
    done
}

pids=()
run V203_drop V2_03_difficult 0.0075 --drop-prob 0.05 --drop-seed 1 & pids+=("$!")
run forward_9_gap indoor_forward_9 0.003 --gap 30,1.2 & pids+=("$!")
run forward_9_clean indoor_forward_9 0.003 & pids+=("$!")
if [[ "$suite" == full ]]; then
    run MH03_drop MH_03_medium 0.0075 --drop-prob 0.05 --drop-seed 3 & pids+=("$!")
    run MH05_drop MH_05_difficult 0.0075 --drop-prob 0.05 --drop-seed 1 & pids+=("$!")
    run V102_drop V1_02_medium 0.0075 --start-offset 2 --drop-prob 0.05 --drop-seed 3 & pids+=("$!")
    run forward_6_gap indoor_forward_6 0.003 --gap 24,1.2 & pids+=("$!")
    run MH05_clean MH_05_difficult 0.0075 & pids+=("$!")
fi

status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
