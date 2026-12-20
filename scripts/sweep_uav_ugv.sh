#!/usr/bin/env bash
# Overnight parameter sweep for UAV (uav_imu_mono.cfg, 16 seqs) and UGV (ugv_wheel_imu_mono.cfg, 16 seqs).
#
# Usage (run inside container via docker/run.sh, or detached with setsid nohup):
#   docker/run.sh "scripts/sweep_uav_ugv.sh --name sweep_20261220 --target both -j 4"
#
# Options:
#   --name NAME       Output folder under results/runs/NAME (default: sweep_YYYYMMDD)
#   --target MODE     uav | ugv | both (default: both)
#   -j N              Parallel run_seq jobs (default: 4)
#   --timeout SEC     Per-sequence timeout in seconds (default: 900)
#   --keep-async      Keep sys.async=1 from config (default: force sys.async=0 for deterministic A/B)
#   --dry-run         Print planned variants and exit without running
#
# Resumable: any sequence with non-empty traj.txt and run.txt is automatically skipped.
# After completion, run on host (or container):
#   python3 tools/sweep_report.py results/runs/NAME
set -euo pipefail
source "$(dirname "$0")/lib.sh"

NAME="sweep_$(date +%Y%m%d)"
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
        -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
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
UAV_VARIANTS=(
    "base|baseline|"
    # Keyframe & Decouple
    "kf_dc_off|kf_decouple|--set kf.decouple=0"
    "kf_dc_max02|kf_decouple|--set kf.dc_max_s=0.2"
    "kf_dc_max05|kf_decouple|--set kf.dc_max_s=0.5"
    "kf_dc_cells12|kf_decouple|--set kf.dc_min_cells=12"
    "kf_dc_cells28|kf_decouple|--set kf.dc_min_cells=28"
    "klt_kfr070|klt_kf_ratio|--set klt.kf_ratio=0.7"
    "klt_kfr085|klt_kf_ratio|--set klt.kf_ratio=0.85"
    # Frontend / KLT / SVO
    "gftt_600|frontend|--set gftt.n=600"
    "gftt_1000|frontend|--set gftt.n=1000"
    "klt_win11|klt_win|--set klt.own_win=11"
    "klt_win19|klt_win|--set klt.own_win=19"
    "klt_rev0|klt_revive|--set klt.revive=0"
    "svo_0|svo_align|--set track.svo_align=0"
    "svo_1|svo_align|--set track.svo_align=1"
    # BA & Depth Balance
    "ba_grid0|ba_grid|--set ba.max_pts_grid=0"
    "ba_grid600|ba_grid|--set ba.max_pts_grid=600"
    "ba_grid1000|ba_grid|--set ba.max_pts_grid=1000"
    "ba_bal0|ba_depth_bal|--set ba.grid_depth_bal=0"
    "ba_stop1e4|ba_stop|--set ba.model_stop=1e-4"
    "ba_stop5e4|ba_stop|--set ba.model_stop=5e-4"
    # VI / IMU
    "vi_acck3|vi_acc_k|--set vi.ba_acc_k=3"
    "vi_acck8|vi_acc_k|--set vi.ba_acc_k=8"
    "vi_acck12|vi_acc_k|--set vi.ba_acc_k=12"
    "vi_gp3|vi_gap|--set vi.gap_propagate=3"
    "vi_pw30|vi_prior_weak|--set track.vi_prior_weak=30"
    "vi_pw80|vi_prior_weak|--set track.vi_prior_weak=80"
    # Culling / Loop / Distance
    "cell_0|kfcull_cell|--set kfcull.cell_m=0"
    "cell_03|kfcull_cell|--set kfcull.cell_m=0.3"
    "cell_08|kfcull_cell|--set kfcull.cell_m=0.8"
    "mih_ham35|loop_mih|--set loop.mih_vote_ham=35"
    "mih_ham45|loop_mih|--set loop.mih_vote_ham=45"
    "close_r03|close_band|--set map.close_ratio=0.3"
)

UGV_VARIANTS=(
    "base|baseline|"
    # Distance band / Close / Floor
    "close_r03|close_band|--set map.close_ratio=0.3"
    "close_r04|close_band|--set map.close_ratio=0.4"
    "close_r05|close_band|--set map.close_ratio=0.5"
    "close_m06|close_band|--set map.close_m=0.6"
    "close_m08|close_band|--set map.close_m=0.8"
    "close_r04_m06|close_band|--set map.close_ratio=0.4 --set map.close_m=0.6"
    "floor_z03|floor_filter|--set tri.floor_z=0.3"
    "floor_z04|floor_filter|--set tri.floor_z=0.4"
    "bearing_on|bearing_only|--set tri.bearing_only=1"
    # Wheel odometry
    "whl_sv008|wheel_sigma|--set wheel.sigma_v=0.08"
    "whl_sv025|wheel_sigma|--set wheel.sigma_v=0.25"
    "whl_snh008|wheel_sigma|--set wheel.sigma_nh=0.08"
    "whl_snh025|wheel_sigma|--set wheel.sigma_nh=0.25"
    "whl_hub15|wheel_huber|--set wheel.huber=1.5"
    "whl_hub30|wheel_huber|--set wheel.huber=3.0"
    "whl_rel|wheel_rel|--set wheel.rel=1"
    "whl_rel_pred|wheel_rel|--set wheel.rel=1 --set track.wheel_pred=1"
    # ZUPT & Dynamic mask
    "zupt_px02|zupt|--set vi.zupt_px=0.2"
    "zupt_px05|zupt|--set vi.zupt_px=0.5"
    "zupt_sig005|zupt|--set vi.zupt_sigma=0.05"
    "zupt_sig020|zupt|--set vi.zupt_sigma=0.2"
    "dyn_off|dyn_mask|--set track.dyn_mask=0"
    # KF / Frontend / KLT
    "kf_dc_on|kf_decouple|--set kf.decouple=1 --set kf.dc_max_s=0.3 --set kf.dc_min_cells=20"
    "klt_rev1|klt_revive|--set klt.revive=1"
    "klt_rev1_cl04|klt_revive|--set klt.revive=1 --set map.close_ratio=0.4"
    "klt_kfr070|klt_kf_ratio|--set klt.kf_ratio=0.7"
    "klt_kfr085|klt_kf_ratio|--set klt.kf_ratio=0.85"
    # BA / Map / Culling
    "ba_grid0|ba_grid|--set ba.max_pts_grid=0"
    "ba_grid600|ba_grid|--set ba.max_pts_grid=600"
    "ba_bal0|ba_depth_bal|--set ba.grid_depth_bal=0"
    "two_tier|map_tier|--set map.two_tier=1"
    "max_desc1|map_desc|--set map.max_desc=1"
    "cell_0|kfcull_cell|--set kfcull.cell_m=0"
    "cell_03|kfcull_cell|--set kfcull.cell_m=0.3"
    "cell_08|kfcull_cell|--set kfcull.cell_m=0.8"
    # VI / IMU
    "vi_acck3|vi_acc_k|--set vi.ba_acc_k=3"
    "vi_acck10|vi_acc_k|--set vi.ba_acc_k=10"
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

# Write manifest header if new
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
        # Record in manifest if not already present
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
