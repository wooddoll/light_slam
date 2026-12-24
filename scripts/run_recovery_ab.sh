#!/usr/bin/env bash
# Run inside docker/run.sh. Each case replays independently from the start.
set -euo pipefail
source "$(dirname "$0")/lib.sh"

root="${1:?usage: run_recovery_ab.sh NEW_OUT_DIR}"
bin="${LS_RUN_SEQ:-$LS_ROOT/build/apps/run_seq}"
[[ -x "$bin" ]] || { printf 'run_seq is not executable: %s\n' "$bin" >&2; exit 1; }
mkdir "$root"

run() {
    local name="$1" seq="$2" trigger="$3" at="$4" mode out
    shift 4
    printf '%s\n' "$seq" > "$root/$name/sequence.txt"
    local cmd=("$bin" --seq "$(seq_dir "$seq")" --config "$LS_ROOT/config/uav_imu_mono.cfg"
               --set sys.async=0 --commit "$(git_commit)" "$@")
    for mode in keep normal; do
        out="$root/$name/$mode"
        mkdir "$out"
        LS_BA_RECOVERY_SHADOW= LS_RECOVERY_REPLAY="$trigger,$at,$mode" \
            "${cmd[@]}" --out "$out" >"$out/stdout.txt" 2>&1 || { tail -30 "$out/stdout.txt" >&2; return 1; }
    done
}

pids=()
for c in MH03_o0_s3 MH05_o0_s1 V102_o2_s3 V203_o0_s1 forward_6_gap forward_9_gap; do
    mkdir "$root/$c"
    case "$c" in
        MH03*) run "$c" MH_03_medium 1403637149.938319 1403637153.388319 --drop-prob 0.05 --drop-seed 3 & ;;
        MH05*) run "$c" MH_05_difficult 1403638537.077829 1403638541.327830 --drop-prob 0.05 --drop-seed 1 & ;;
        V102*) run "$c" V1_02_medium 1403715546.612143 1403715547.812143 --start-offset 2 --drop-prob 0.05 --drop-seed 3 & ;;
        V203*) run "$c" V2_03_difficult 1413394947.455760 1413394948.555760 --drop-prob 0.05 --drop-seed 1 & ;;
        forward_6*) run "$c" indoor_forward_6 1540821384.099404 1540821390.369023 --gap 24,1.2 & ;;
        forward_9*) run "$c" indoor_forward_9 1540822847.567844 1540822848.928171 --gap 30,1.2 & ;;
    esac
    pids+=("$!")
done

status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1; done
exit "$status"
