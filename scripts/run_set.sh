#!/usr/bin/env bash
# Run one configuration over a sequence set (inside the container: docker/run.sh scripts/run_set.sh ...).
#
#   scripts/run_set.sh NAME [--seqs uav|ugv|euroc|openloris|cid|uzh|"SEQ ..."] [--perturb] [-j N] [-- run_seq args...]
#
# Clean runs go to results/runs/NAME/<seq>/, the stability set (--perturb) to
# results/runs/NAME.p/o<offset>_s<seed>/<seq>/. Every run is single-threaded and deterministic;
# -j N runs N of them at once (default 1; timing columns are then less clean).
set -euo pipefail
source "$(dirname "$0")/lib.sh"
NAME=$1; shift
SEQS=("${EUROC_SEQS[@]}"); PERTURB=0; EXTRA=(); JOBS=1
while [ $# -gt 0 ]; do
    case "$1" in
        --seqs) shift
                case "$1" in uav) SEQS=("${UAV_SEQS[@]}") ;; ugv) SEQS=("${UGV_SEQS[@]}") ;; euroc) SEQS=("${EUROC_SEQS[@]}") ;; openloris) SEQS=("${OPENLORIS_SEQS[@]}") ;; cid) SEQS=("${CID_SEQS[@]}") ;; uzh) SEQS=("${UZH_SEQS[@]}") ;; *) read -ra SEQS <<< "$1" ;; esac ;;
        --perturb) PERTURB=1 ;;
        -j) shift; JOBS=$1 ;;
        --) shift; EXTRA=("$@"); break ;;
        *) echo "unknown argument $1" >&2; exit 2 ;;
    esac
    shift
done
BIN="${LS_BIN:-$LS_ROOT/build/apps/run_seq}"
COMMIT=$(git_commit)
run_one() {  # out_dir seq [perturb args]
    local out=$1 seq=$2; shift 2
    while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
    mkdir -p "$out"
    (
        if ! "$BIN" --seq "$(seq_dir "$seq")" --out "$out" --commit "$COMMIT" "$@" "${EXTRA[@]}" > "$out/stdout.txt" 2>&1; then
            echo "FAILED: $out (see stdout.txt)" >&2
        fi
    ) &
}
for seq in "${SEQS[@]}"; do
    if [ $PERTURB -eq 0 ]; then
        echo "[$NAME] $seq"
        run_one "$LS_ROOT/results/runs/$NAME/$seq" "$seq"
    else
        for o in "${PERTURB_OFFSETS[@]}"; do for s in "${PERTURB_SEEDS[@]}"; do
            echo "[$NAME.p] $seq o$o s$s"
            run_one "$LS_ROOT/results/runs/$NAME.p/o${o}_s${s}/$seq" "$seq" --start-offset "$o" --drop-seed "$s" --drop-prob "$PERTURB_DROP"
        done; done
    fi
done
wait
