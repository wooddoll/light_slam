#!/usr/bin/env bash
# ORB-SLAM3 pure monocular baseline (no IMU) for M1 — GPL, run as a black box from the vio_ws
# tree outside this repo (vio_test docker image and runner, mode "monovis" added 2026-12-06).
# Real-time paced: run it on an otherwise idle machine.
#
#   scripts/run_orbslam3_mono.sh [NAME_SUFFIX] [SEQ ...]
#
# Outputs (results/baselines/, not committed):
#   orb_monovis<suffix>/<seq>/   causal output (traj.txt, events.log cut at map changes / loss)
#   orbF_monovis<suffix>/<seq>/  final trajectory (all maps), cut at the causal output's map changes
set -euo pipefail
source "$(dirname "$0")/lib.sh"
SUF=${1:-}; shift || true
SEQS=("$@"); [ ${#SEQS[@]} -eq 0 ] && SEQS=("${EUROC_SEQS[@]}")
VIO_TEST="${VIO_TEST:-$HOME/Workspace/vio_test}"
VIO_WS="${VIO_WS:-$HOME/Workspace/vio_ws}"
for seq in "${SEQS[@]}"; do
    echo "[orb monovis$SUF] $seq"
    w=/ws/results_light_slam/orb_monovis$SUF/$seq
    "$VIO_TEST/docker/ros2/run.sh" "mkdir -p $w && cd /ws/third_party/orb_runner && ./orb_runner monovis \
        /ws/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt mono.yaml /data/euroc/$seq $w > $w/orb_stdout.txt 2>&1" || echo "FAILED $seq" >&2
    src="$VIO_WS/results_light_slam/orb_monovis$SUF/$seq"
    d="$LS_ROOT/results/baselines/orb_monovis$SUF/$seq"; dF="$LS_ROOT/results/baselines/orbF_monovis$SUF/$seq"
    mkdir -p "$d" "$dF"
    cp "$src/traj.txt" "$d/" 2>/dev/null || : > "$d/traj.txt"
    grep -E "failure detected at|resets" "$src/vins.log" > "$d/events.log" 2>/dev/null || : > "$d/events.log"
    if [ -s "$src/final_traj_euroc.txt" ]; then
        python3 "$LS_ROOT/tools/orb_final_to_tum.py" "$src/final_traj_euroc.txt" "$dF/traj.txt" \
            --cam-to-body "$LS_DATA/euroc/$seq/mav0/cam0/sensor.yaml"
    else
        : > "$dF/traj.txt"
    fi
    # the final trajectory holds every map (own frame and scale each): cut it where the causal
    # output changed map or lost track
    cp "$d/events.log" "$dF/events.log"
done
