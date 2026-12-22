#!/usr/bin/env bash
# Overnight OpenLORIS 14-seq re-evaluation batch with KB4 circular lens mask (2026-12-23)
# Motivation: T265 (848x800, fx~285) has a high-contrast circular lens barrel rim at r~385 px
#             (td = r/f ~ 1.35, 40 px inside horizontal edges). Re-evaluate all options that
#             previously degraded on OpenLORIS after masking out the lens rim/exterior.
#
# Usage (detached overnight run):
#   docker/run.sh "LS_BIN=/light_slam/build_snap/run_seq_kb4mask scripts/sweep_20261223_openloris_mask.sh -j 4"
set -euo pipefail
source "$(dirname "$0")/lib.sh"

NAME="sweep_20261223_openloris_mask"
JOBS=4
TIMEOUT_S=900
FORCE_SYNC=1
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --name) shift; NAME=$1 ;;
        -j) shift; JOBS=$1 ;;
        --timeout) shift; TIMEOUT_S=$1 ;;
        --keep-async) FORCE_SYNC=0 ;;
        --dry-run) DRY_RUN=1 ;;
        *) echo "Unknown arg: $1" >&2; exit 2 ;;
    esac
    shift
done

BIN="${LS_BIN:-$LS_ROOT/build_snap/run_seq_kb4mask}"
COMMIT=$(git_commit)
OUT_ROOT="$LS_ROOT/results/runs/$NAME"
MANIFEST="$OUT_ROOT/manifest.tsv"
LOG="$OUT_ROOT/sweep.log"

mkdir -p "$OUT_ROOT"

# Format: "variant_id|group|extra_args"
# OpenLORIS 14 seqs x 20 variants = 280 runs (~2.5-3h on 4 cores)
OL_VARIANTS=(
    # 1) Unmasked baseline & KB4 circular mask radius sweep (T265 rim ~1.35 -> 1.28=365px, 1.22=348px, 1.15=328px)
    "base|baseline|"
    "m128|kb4_mask|--set cam.kb4_max_r=1.28"
    "m122|kb4_mask|--set cam.kb4_max_r=1.22"
    "m115|kb4_mask|--set cam.kb4_max_r=1.15"
    # 2) Re-evaluate options that previously degraded on OpenLORIS (with cam.kb4_max_r=1.22)
    "m122_rev1|klt_revive|--set cam.kb4_max_r=1.22 --set klt.revive=1"
    "m122_rev1_r04|klt_revive|--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4"
    "m122_rev1_r05|klt_revive|--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.5"
    "m122_floor|floor|--set cam.kb4_max_r=1.22 --set floor.filter=1 --set kfcull.cell_protect=1"
    "m122_wsp2|wheel_rel|--set cam.kb4_max_r=1.22 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2"
    "m122_wsp3|wheel_rel|--set cam.kb4_max_r=1.22 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=3"
    "m122_bo|bearing_only|--set cam.kb4_max_r=1.22 --set tri.bearing_only=1"
    "m122_dd18_rq8|desc_reloc|--set cam.kb4_max_r=1.22 --set map.desc_dist_ratio=1.8 --set reloc.query_levels=8"
    "m122_svo|svo_align|--set cam.kb4_max_r=1.22 --set track.svo_align=2"
    "m122_pred_dist|klt_pred|--set cam.kb4_max_r=1.22 --set klt.pred_distort=1"
    "m122_kfdc|kf_decouple|--set cam.kb4_max_r=1.22 --set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20"
    "m122_cprot|cell_protect|--set cam.kb4_max_r=1.22 --set kfcull.cell_protect=1"
    "m122_tier|two_tier|--set cam.kb4_max_r=1.22 --set map.two_tier=1"
    "m122_kobs2|klt_obs|--set cam.kb4_max_r=1.22 --set klt.obs_prefer=2"
    # 3) Promising combinations under KB4 mask
    "m122_combo_a|combo|--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4 --set floor.filter=1 --set kfcull.cell_protect=1"
    "m122_combo_b|combo|--set cam.kb4_max_r=1.22 --set klt.revive=1 --set map.close_ratio=0.4 --set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1"
)

if [ "$DRY_RUN" -eq 1 ]; then
    echo "=== DRY RUN: $NAME (OpenLORIS ${#OPENLORIS_SEQS[@]} seqs x ${#OL_VARIANTS[@]} variants = $(( ${#OPENLORIS_SEQS[@]} * ${#OL_VARIANTS[@]} )) runs) ==="
    printf '  %s\n' "${OL_VARIANTS[@]}"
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

log "=== START SWEEP: $NAME (openloris ${#OL_VARIANTS[@]} variants x ${#OPENLORIS_SEQS[@]} seqs, jobs=$JOBS, force_sync=$FORCE_SYNC, bin=$(basename "$BIN"), commit=$COMMIT) ==="

CFG="$LS_ROOT/config/ugv_wheel_imu_mono.cfg"
total=${#OL_VARIANTS[@]}
idx=0
for spec in "${OL_VARIANTS[@]}"; do
    idx=$((idx + 1))
    IFS='|' read -r vid grp extra <<< "$spec"
    if ! grep -q "^ugv	${vid}	" "$MANIFEST" 2>/dev/null; then
        printf "ugv\t%s\t%s\t%s\t%s\n" "$vid" "$grp" "$(basename "$CFG")" "$extra" >> "$MANIFEST"
    fi
    log "[ol $idx/$total] $vid ($grp): ${extra:-<baseline>}"
    extra_arr=()
    if [ -n "$extra" ]; then read -ra extra_arr <<< "$extra"; fi
    for seq in "${OPENLORIS_SEQS[@]}"; do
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
