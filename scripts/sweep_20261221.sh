#!/usr/bin/env bash
# Overnight parameter sweep for 2026-12-21 new features & re-validated UZH-FPV dataset:
#   - map.desc_dist_ratio, reloc.query_levels (34e1e3b)
#   - floor.filter, kfcull.cell_protect (d8f89db)
#   - wheel.rel_adapt, wheel.rel_span (dec2828)
#   - submap.merge_sim3 (7c9623c)
#   - UAV re-validation on refitted/re-converted UZH-FPV (camera clock + cam1 yaw refit)
#
# Usage (detached overnight run from repo root):
#   setsid nohup docker/run.sh "scripts/sweep_20261221.sh --name sweep_20261221 --target both -j 4" \
#       > sweep_20261221.out 2>&1 < /dev/null &
#
# Options:
#   --name NAME       Output folder under results/runs/NAME (default: sweep_20261221)
#   --target MODE     uav | ugv | both (default: both)
#   -j N              Parallel run_seq jobs (default: 4)
#   --timeout SEC     Per-sequence timeout in seconds (default: 900)
#   --keep-async      Keep sys.async=1 from config (default: force sys.async=0 for deterministic A/B)
#   --dry-run         Print planned variants and exit without running
#
# Resumable: any sequence with non-empty traj.txt and run.txt is automatically skipped.
# Report (auto-generated at end, or run manually on host):
#   python3 tools/sweep_report.py results/runs/sweep_20261221
set -euo pipefail
source "$(dirname "$0")/lib.sh"

NAME="sweep_20261221"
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
        -h|--help) sed -n '2,23p' "$0"; exit 0 ;;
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
# UAV: 12 variants x 16 seqs (EuRoC 11 + refitted UZH-FPV 5) = 192 runs
UAV_VARIANTS=(
    "base|baseline|"
    # Multi-descriptor log-distance diversity
    "dd15|desc_dist|--set map.desc_dist_ratio=1.5"
    "dd18|desc_dist|--set map.desc_dist_ratio=1.8"
    "dd22|desc_dist|--set map.desc_dist_ratio=2.2"
    # LOST / Kidnap query-only wide pyramid
    "rq6|reloc_query|--set reloc.query_levels=6"
    "rq8|reloc_query|--set reloc.query_levels=8"
    # Cell-cull anchor protection & 5-DoF Sim3 submap merge
    "cprot|cell_protect|--set kfcull.cell_protect=1"
    "sim3m|merge_sim3|--set submap.merge_sim3=1"
    # Re-check kf.decouple on properly time-aligned UZH-FPV
    "kfdc1|kf_decouple|--set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20"
    # Combinations
    "combo_a|combo|--set map.desc_dist_ratio=1.5 --set reloc.query_levels=8"
    "combo_b|combo|--set map.desc_dist_ratio=1.8 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1"
    "combo_c|combo|--set map.desc_dist_ratio=1.5 --set reloc.query_levels=8 --set kfcull.cell_protect=1 --set submap.merge_sim3=1 --set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20"
)

# UGV: 18 variants x 16 seqs (OpenLORIS 14 + CID-SIMS 2) = 288 runs
UGV_VARIANTS=(
    "base|baseline|"
    # P1.2: Lightweight geometric floor filter & cell-cull anchor protection
    "floor|floor_filter|--set floor.filter=1"
    "floor_m10_t08|floor_filter|--set floor.filter=1 --set floor.margin=0.10 --set floor.tol=0.08"
    "cprot|cell_protect|--set kfcull.cell_protect=1"
    "floor_cprot|floor_cprot|--set floor.filter=1 --set kfcull.cell_protect=1"
    # P1.4: Slip-gated rotation-adaptive & multi-hop wheel.rel
    "wrel_ad|wheel_rel|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02"
    "wrel_sp2|wheel_rel|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2"
    "wrel_sp3|wheel_rel|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=3"
    "wrel_sp4_s20|wheel_rel|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.02 --set wheel.rel_sigma_k=0.025 --set wheel.rel_span=4"
    "wrel_sp4_s15|wheel_rel|--set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=4"
    # 5-DoF Sim3-gravity submap merge & reloc.lost=2
    "sim3m|merge_sim3|--set submap.merge_sim3=1"
    "rl2|reloc_lost|--set reloc.lost=2"
    "rl2_sim3m|merge_sim3|--set reloc.lost=2 --set submap.merge_sim3=1"
    # Multi-descriptor distance diversity & LOST query pyramid
    "dd18|desc_dist|--set map.desc_dist_ratio=1.8"
    "rq8|reloc_query|--set reloc.query_levels=8"
    # Combinations
    "combo_1|combo|--set floor.filter=1 --set kfcull.cell_protect=1 --set reloc.query_levels=8 --set submap.merge_sim3=1"
    "combo_2|combo|--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.015 --set wheel.rel_sigma_k=0.02 --set wheel.rel_span=2 --set reloc.query_levels=8 --set submap.merge_sim3=1"
    "combo_3|combo|--set floor.filter=1 --set kfcull.cell_protect=1 --set wheel.rel=1 --set wheel.rel_adapt=1 --set wheel.rel_sigma0=0.02 --set wheel.rel_sigma_k=0.025 --set wheel.rel_span=4 --set reloc.lost=2 --set reloc.query_levels=8 --set submap.merge_sim3=1"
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
