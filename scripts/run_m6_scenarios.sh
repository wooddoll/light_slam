#!/usr/bin/env bash
# M6 tracking failure recovery scenario suite (blackout 0.5s / 3.0s, kidnapped 8s / 15s).
# Compares M4/M5 baseline vs M6 recovery flags on representative EuRoC + Robot sequences.
#
# Usage (inside Docker):
#   LS_BIN=/light_slam/build_snap/run_seq_g56 scripts/run_m6_scenarios.sh [ROOT_DIR] [JOBS]
set -euo pipefail

ROOT="${1:-/light_slam/results/runs/m6_scen}"
JOBS="${2:-4}"
BIN="${LS_BIN:-/light_slam/build/apps/run_seq}"
DATA="${LS_DATA:-/data}"
COMMIT="$(git -C /light_slam rev-parse --short HEAD 2>/dev/null || echo unknown)"

mkdir -p "$ROOT"

EUROC_SEQS=(V1_01_easy V1_02_medium V2_01_easy MH_01_easy)
ROBOT_SEQS=(office1-4 cid_office_3)

seq_dir() {
    local s="$1"
    if [[ -d "$DATA/euroc/$s" ]]; then echo "$DATA/euroc/$s"
    elif [[ -d "$DATA/openloris/t265/$s" ]]; then echo "$DATA/openloris/t265/$s"
    elif [[ -d "$DATA/cid_sims/$s" ]]; then echo "$DATA/cid_sims/$s"
    else echo "MISSING:$s" >&2; return 1; fi
}

M6_COMMON=(
    --set out.state=1
    --set track.coast_output=1
    --set track.vi_coast_s=0.6
    --set reloc.pnp4=1
    --set submap.max_count=4
    --set submap.max_kfs=400
    --set submap.merge=1
    --set health.max_ba=6.0
    --set health.max_bg=0.5
    --set health.max_dp=1.5
    --set health.scale_hard=0.45
    --set health.max_ba_reject=3
)

CMDS=()
add_case() {
    local run_name="$1" seq="$2" cfg="$3" perturb_flag="$4" perturb_val="$5" mode="$6" is_robot="$7"
    local sdir outdir
    sdir="$(seq_dir "$seq")"
    outdir="$ROOT/$run_name/$seq"
    local cmd=("$BIN" --seq "$sdir" --out "$outdir" --config "$cfg" --commit "$COMMIT" "$perturb_flag" "$perturb_val")
    if [[ "$mode" == "m6" ]]; then
        cmd+=("${M6_COMMON[@]}")
        if [[ "$is_robot" == "1" ]]; then
            cmd+=(--set health.max_vel=3.0)
        else
            cmd+=(--set health.max_vel=10.0)
        fi
    fi
    # Serialize as a single shell-escaped line
    local line=""
    for a in "${cmd[@]}"; do line+="$(printf '%q ' "$a")"; done
    CMDS+=("mkdir -p $(printf '%q' "$outdir") && $line >$(printf '%q' "$outdir/stdout.txt") 2>&1")
}

for s in "${EUROC_SEQS[@]}"; do
    for mode in base m6; do
        add_case "${mode}_bo05"  "$s" "/light_slam/config/m4_euroc.cfg" --blackout "30,0.5" "$mode" 0
        add_case "${mode}_bo30"  "$s" "/light_slam/config/m4_euroc.cfg" --blackout "30,3.0" "$mode" 0
        add_case "${mode}_kid08" "$s" "/light_slam/config/m4_euroc.cfg" --gap      "30,8"   "$mode" 0
        add_case "${mode}_kid15" "$s" "/light_slam/config/m4_euroc.cfg" --gap      "30,15"  "$mode" 0
    done
done

for s in "${ROBOT_SEQS[@]}"; do
    for mode in base m6; do
        add_case "${mode}_bo05"  "$s" "/light_slam/config/m5_robot_wheel.cfg" --blackout "30,0.5" "$mode" 1
        add_case "${mode}_bo30"  "$s" "/light_slam/config/m5_robot_wheel.cfg" --blackout "30,3.0" "$mode" 1
        add_case "${mode}_kid08" "$s" "/light_slam/config/m5_robot_wheel.cfg" --gap      "30,8"   "$mode" 1
        add_case "${mode}_kid15" "$s" "/light_slam/config/m5_robot_wheel.cfg" --gap      "30,15"  "$mode" 1
    done
done

echo "Running ${#CMDS[@]} M6 scenario runs with -j $JOBS (bin=$BIN, root=$ROOT)..."
printf '%s\n' "${CMDS[@]}" | xargs -P "$JOBS" -I {} bash -c '{}'
echo "Done: ${#CMDS[@]} runs in $ROOT"
