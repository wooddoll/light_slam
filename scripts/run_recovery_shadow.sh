#!/usr/bin/env bash
# Run inside docker/run.sh. Set LS_REC_BASELINE to 1 to verify shadow-on/off trajectories.
set -euo pipefail
source "$(dirname "$0")/lib.sh"

root="${1:?usage: run_recovery_shadow.sh NEW_OUT_DIR}"
bin="${LS_RUN_SEQ:-$LS_ROOT/build/apps/run_seq}"
[[ -x "$bin" ]] || { printf 'run_seq is not executable: %s\n' "$bin" >&2; exit 1; }
mkdir "$root"

run() {
    local split="$1" name="$2" seq="$3" out
    shift 3
    out="$root/$split/$name"
    mkdir -p "$out"
    local cmd=("$bin" --seq "$(seq_dir "$seq")" --config "$LS_ROOT/config/uav_imu_mono.cfg"
               --set sys.async=0 --commit "$(git_commit)" "$@")
    LS_BA_RECOVERY_SHADOW="$out/recovery_visual.csv" "${cmd[@]}" --out "$out" >"$out/stdout.txt" 2>&1
    if [[ "${LS_REC_BASELINE:-0}" == 1 ]]; then
        mkdir -p "$root/baseline/$name"
        LS_BA_RECOVERY_SHADOW= "${cmd[@]}" --out "$root/baseline/$name" >"$root/baseline/$name/stdout.txt" 2>&1
        cmp "$root/baseline/$name/traj.txt" "$out/traj.txt"
        cmp "$root/baseline/$name/kf_traj.txt" "$out/kf_traj.txt"
    fi
}

pids=()
run development MH03_o0_s3 MH_03_medium --drop-prob 0.05 --drop-seed 3 & pids+=("$!")
run development MH05_o0_s1 MH_05_difficult --drop-prob 0.05 --drop-seed 1 & pids+=("$!")
run holdout_euroc V102_o2_s3 V1_02_medium --start-offset 2 --drop-prob 0.05 --drop-seed 3 & pids+=("$!")
run holdout_euroc V203_o0_s1 V2_03_difficult --drop-prob 0.05 --drop-seed 1 & pids+=("$!")

status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
(( status == 0 )) || exit "$status"

pids=()
run holdout_uzh forward_6_gap indoor_forward_6 --gap 24,1.2 & pids+=("$!")
run holdout_uzh forward_9_gap indoor_forward_9 --gap 30,1.2 & pids+=("$!")
run holdout_uzh forward_6_blackout indoor_forward_6 --blackout 24,1.2 & pids+=("$!")
run holdout_uzh forward_9_blackout indoor_forward_9 --blackout 30,1.2 & pids+=("$!")
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
