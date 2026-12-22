#!/usr/bin/env bash
# Short-term A/B batch sweep (2026-12-22):
#   - KLT + BRIEF observation fusion (klt.obs_prefer=2, 4)
#   - update_local_map() local KF hard cap (track.local_kf_cap=30, 50, 80) + fuse.second_nbrs=2
#   - UGV 16-seq re-validation after 2026-12-22 fixes (floor.filter + kfcull.cell_protect, wheel.rel_span=2)
#
# Usage (detached run from repo root):
#   setsid nohup docker/run.sh "scripts/sweep_20261222_ab.sh --name sweep_20261222_ab --target both -j 4" \
#       > sweep_20261222_ab.out 2>&1 < /dev/null &
set -euo pipefail
source "$(dirname "$0")/lib.sh"

NAME="sweep_20261222_ab"
TARGET="both"
JOBS=4
TIMEOUT_S=900
FORCE_SYNC=1
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --name) shift; NAME=$1 ;;
        --target) shift; TARGET=$1 ;;
        -j) shift; JOBS=$1 ;;
        --timeout) shift; TIMEOUT_S=$1 ;;
        --keep-async) FORCE_SYNC=0 ;;
        --dry-run) DRY_RUN=1 ;;
        -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
        *) echo "Unknown arg: $1" >&2; exit 2 ;;
    esac
    shift
done

BIN="${LS_BIN:-$LS_ROOT/build/apps/run_seq}"
COMMIT=$(git_commit)
OUT_ROOT="$LS_ROOT/results/runs/$NAME"
MANIFEST="$OUT_ROOT/manifest.tsv"
LOG="$OUT_ROOT/sweep.log"

mkdir -p "$OUT_ROOT"

# Format: "variant_id|group|extra_args"
# UAV: 8 variants x 16 seqs (EuRoC 11 + UZH-FPV 5) = 128 runs
UAV_VARIANTS=(
    "base|baseline|"
    "klt_obs2|klt_obs|--set klt.obs_prefer=2"
    "klt_obs4|klt_obs|--set klt.obs_prefer=4"
    "lkf30|local_kf|--set track.local_kf_cap=30"
    "lkf50|local_kf|--set track.local_kf_cap=50"
    "lkf80|local_kf|--set track.local_kf_cap=80"
    "fuse2|fuse|--set fuse.second_nbrs=2"
    "lkf50_f2|combo|--set track.local_kf_cap=50 --set fuse.second_nbrs=2"
)

# UGV: 7 variants x 16 seqs (OpenLORIS 14 + CID-SIMS 2) = 112 runs
UGV_VARIANTS=(
    "base|baseline|"
    "klt_obs2|klt_obs|--set klt.obs_prefer=2"
    "klt_obs4|klt_obs|--set klt.obs_prefer=4"
    "lkf30|local_kf|--set track.local_kf_cap=30"
    "floor_fix|floor_reval|--set floor.filter=1 --set kfcull.cell_protect=1"
    "wrel_sp2|wheel_reval|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2"
    "floor_wsp2|combo|--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2"
)

if [ "$DRY_RUN" -eq 1 ]; then
    echo "=== DRY RUN: $NAME (target=$TARGET, jobs=$JOBS, force_sync=$FORCE_SYNC) ==="
    if [ "$TARGET" = "uav" ] || [ "$TARGET" = "both" ]; then
        echo "UAV (${#UAV_VARIANTS[@]} variants x ${#UAV_SEQS[@]} seqs = $(( ${#UAV_VARIANTS[@]} * ${#UAV_SEQS[@]} )) runs):"
        printf '  %s\n' "${UAV_VARIANTS[@]}"
    fi
    if [ "$TARGET" = "ugv" ] || [ "$TARGET" = "both" ]; then
        echo "UGV (${#UGV_VARIANTS[@]} variants x ${#UGV_SEQS[@]} seqs = $(( ${#UGV_VARIANTS[@]} * ${#UGV_SEQS[@]} )) runs):"
        printf '  %s\n' "${UGV_VARIANTS[@]}"
    fi
    exit 0
fi

if [ ! -f "$MANIFEST" ]; then
    printf "platform\tvariant\tgroup\tconfig\toverrides\n" > "$MANIFEST"
fi

log() {
    printf "[%s] %s\n" "$(date '+%Y-%m-%d %H:%M:%S')" "$*" | tee -a "$LOG"
}

run_one_seq() {
    local out=$1 seq=$2 cfg=$3; shift 3
    if [ -s "$out/traj.txt" ] && [ -s "$out/run.txt" ]; then
        return 0  # already done (resume)
    fi
    while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
    mkdir -p "$out"
    (
        local sync_args=()
        if [ "$FORCE_SYNC" -eq 1 ]; then sync_args=(--set sys.async=0); fi
        if ! timeout "${TIMEOUT_S}s" "$BIN" --seq "$(seq_dir "$seq")" --out "$out" --commit "$COMMIT" \
             --config "$cfg" "${sync_args[@]}" "$@" > "$out/stdout.txt" 2>&1; then
            echo "FAILED/TIMEOUT: $out (see stdout.txt)" >> "$LOG"
        fi
    ) &
}

run_platform() {
    local plat=$1 cfg=$2; shift 2
    local -n seqs_ref=$1; shift
    local -n vars_ref=$1; shift
    local total=${#vars_ref[@]}
    local idx=0
    for spec in "${vars_ref[@]}"; do
        idx=$((idx + 1))
        IFS='|' read -r vid grp extra <<< "$spec"
        if ! grep -q "^${plat}	${vid}	" "$MANIFEST" 2>/dev/null; then
            printf "%s\t%s\t%s\t%s\t%s\n" "$plat" "$vid" "$grp" "$(basename "$cfg")" "$extra" >> "$MANIFEST"
        fi
        log "[$plat $idx/$total] $vid ($grp): ${extra:-<baseline>}"
        local extra_arr=()
        if [ -n "$extra" ]; then read -ra extra_arr <<< "$extra"; fi
        for seq in "${seqs_ref[@]}"; do
            local out="$OUT_ROOT/${plat}_${vid}/${seq}"
            run_one_seq "$out" "$seq" "$cfg" "${extra_arr[@]}"
        done
        wait
    done
}

log "=== START SWEEP: $NAME (target=$TARGET, jobs=$JOBS, force_sync=$FORCE_SYNC, commit=$COMMIT) ==="

if [ "$TARGET" = "uav" ] || [ "$TARGET" = "both" ]; then
    run_platform "uav" "$LS_ROOT/config/uav_imu_mono.cfg" UAV_SEQS UAV_VARIANTS
fi

if [ "$TARGET" = "ugv" ] || [ "$TARGET" = "both" ]; then
    run_platform "ugv" "$LS_ROOT/config/ugv_wheel_imu_mono.cfg" UGV_SEQS UGV_VARIANTS
fi

log "=== ALL RUNS FINISHED. Generating report... ==="
if python3 "$LS_ROOT/tools/sweep_report.py" "$OUT_ROOT" >> "$LOG" 2>&1; then
    log "=== REPORT READY: $OUT_ROOT/report.md ==="
else
    log "=== WARNING: report generation failed (run manually: python3 tools/sweep_report.py $OUT_ROOT) ==="
fi
