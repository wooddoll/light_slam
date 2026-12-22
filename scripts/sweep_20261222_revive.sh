#!/usr/bin/env bash
# UGV 16-seq A/B batch sweep for klt.revive=1 + close-band exclusion (2026-12-22)
# Baseline: current ugv_wheel_imu_mono.cfg (vi.ba_acc_k=3, reloc.lost=2, submap.merge_sim3=1)
#
# Usage:
#   docker/run.sh "LS_BIN=/light_slam/build_snap/run_seq_ab22 scripts/sweep_20261222_revive.sh -j 4"
set -euo pipefail
source "$(dirname "$0")/lib.sh"

NAME="sweep_20261222_revive"
JOBS=4
TIMEOUT_S=900
FORCE_SYNC=1

while [ $# -gt 0 ]; do
    case "$1" in
        --name) shift; NAME=$1 ;;
        -j) shift; JOBS=$1 ;;
        --timeout) shift; TIMEOUT_S=$1 ;;
        --keep-async) FORCE_SYNC=0 ;;
        *) echo "Unknown arg: $1" >&2; exit 2 ;;
    esac
    shift
done

BIN="${LS_BIN:-$LS_ROOT/build_snap/run_seq_ab22}"
COMMIT=$(git_commit)
OUT_ROOT="$LS_ROOT/results/runs/$NAME"
MANIFEST="$OUT_ROOT/manifest.tsv"
LOG="$OUT_ROOT/sweep.log"

mkdir -p "$OUT_ROOT"

# Format: "variant_id|group|extra_args"
UGV_VARIANTS=(
    "base|baseline|"
    "rev1|klt_revive|--set klt.revive=1"
    "rev1_r03|klt_revive|--set klt.revive=1 --set map.close_ratio=0.3"
    "rev1_r04|klt_revive|--set klt.revive=1 --set map.close_ratio=0.4"
    "rev1_r05|klt_revive|--set klt.revive=1 --set map.close_ratio=0.5"
    "rev1_r04_m06|klt_revive|--set klt.revive=1 --set map.close_ratio=0.4 --set map.close_m=0.6"
)

if [ ! -f "$MANIFEST" ]; then
    printf "platform\tvariant\tgroup\tconfig\toverrides\n" > "$MANIFEST"
fi

log() {
    printf "[%s] %s\n" "$(date '+%Y-%m-%d %H:%M:%S')" "$*" | tee -a "$LOG"
}

run_one_seq() {
    local out=$1 seq=$2 cfg=$3; shift 3
    if [ -s "$out/traj.txt" ] && [ -s "$out/run.txt" ]; then
        return 0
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

log "=== START SWEEP: $NAME (ugv 6 variants x 16 seqs, jobs=$JOBS, force_sync=$FORCE_SYNC, bin=$(basename "$BIN"), commit=$COMMIT) ==="

CFG="$LS_ROOT/config/ugv_wheel_imu_mono.cfg"
total=${#UGV_VARIANTS[@]}
idx=0
for spec in "${UGV_VARIANTS[@]}"; do
    idx=$((idx + 1))
    IFS='|' read -r vid grp extra <<< "$spec"
    if ! grep -q "^ugv	${vid}	" "$MANIFEST" 2>/dev/null; then
        printf "ugv\t%s\t%s\t%s\t%s\n" "$vid" "$grp" "$(basename "$CFG")" "$extra" >> "$MANIFEST"
    fi
    log "[ugv $idx/$total] $vid ($grp): ${extra:-<baseline>}"
    extra_arr=()
    if [ -n "$extra" ]; then read -ra extra_arr <<< "$extra"; fi
    for seq in "${UGV_SEQS[@]}"; do
        out="$OUT_ROOT/ugv_${vid}/${seq}"
        run_one_seq "$out" "$seq" "$CFG" "${extra_arr[@]}"
    done
    wait
done

log "=== ALL RUNS FINISHED. Generating report... ==="
if python3 "$LS_ROOT/tools/sweep_report.py" "$OUT_ROOT" >> "$LOG" 2>&1; then
    log "=== REPORT READY: $OUT_ROOT/report.md ==="
else
    log "=== WARNING: report generation failed (run manually: python3 tools/sweep_report.py $OUT_ROOT) ==="
fi
