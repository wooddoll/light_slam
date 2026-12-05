#!/usr/bin/env bash
# Copy the fixed baseline trajectories from vio_test into results/baselines/ (not committed;
# the evaluated tables are, in results/M0/). Source: vio_test results/E8/runs at commit 7c6288e.
#
#   e8_vio        vio_test E8 VIO, causal output, map off (m6e_f15off; E8_status "ours")
#   e8_pg         E8 VIO + map + 4-DoF pose graph + loop recall, causal output (m9_xlm, no yaw gate)
#   e8_pg_final   the same run, final pose-graph keyframe trajectory (m9_xlm_pgkf)
#   e8_rawkf      the same run, map keyframes at raw VIO poses (m9_xlm_rawkf)
#   orb_st        ORB-SLAM3 stereo-inertial, causal output, cut at frame changes (GPL, run in vio_ws)
#   orbF_st       ORB-SLAM3 stereo-inertial, final trajectory
#   orbF_st_nolc  the same, loop closing off
#
#   VIO_TEST=/path/to/vio_test scripts/import_baselines.sh
set -euo pipefail
source "$(dirname "$0")/lib.sh"
SRC="${VIO_TEST:-$HOME/Workspace/vio_test}/results/E8/runs"
[ -d "$SRC" ] || { echo "no $SRC" >&2; exit 1; }
declare -A MAP=([e8_vio]=m6e_f15off [e8_pg]=m9_xlm [e8_pg_final]=m9_xlm_pgkf [e8_rawkf]=m9_xlm_rawkf
                [orb_st]=orb_stereo [orbF_st]=orbF_stereo [orbF_st_nolc]=orbF_stereo_nolc)
for name in "${!MAP[@]}"; do
    for seq in "${EUROC_SEQS[@]}"; do
        s="$SRC/${MAP[$name]}/$seq"; d="$LS_ROOT/results/baselines/$name/$seq"
        [ -f "$s/traj.txt" ] || { echo "missing $s/traj.txt" >&2; continue; }
        mkdir -p "$d"
        cp "$s/traj.txt" "$d/"
        [ -f "$s/vins.log" ] && grep -E "failure detected at|resets" "$s/vins.log" > "$d/events.log" || : > "$d/events.log"
    done
done
echo "imported into results/baselines/: ${!MAP[*]}"
