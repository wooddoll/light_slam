#!/usr/bin/env bash
# Short-segment unit test (inside the container: docker/run.sh scripts/run_seg.sh ...).
#
#   scripts/run_seg.sh NAME [--segs FILE] [-j N] [-- run_seq args...]
#
# Each segment line "seq start_s dur_s" is run at start offsets start+0..4 s x drop
# seeds 1,2 (5 % drop), like the stability set but cut to dur_s. Output:
# results/runs/NAME.s/<seq>@<start>/o<offset>_s<seed>/. Summarise with tools/seg_summary.py.
set -euo pipefail
source "$(dirname "$0")/lib.sh"
NAME=$1; shift
SEGS="$LS_ROOT/config/seg_init.txt"; EXTRA=(); JOBS=1
while [ $# -gt 0 ]; do
    case "$1" in
        --segs) shift; SEGS=$1 ;;
        -j) shift; JOBS=$1 ;;
        --) shift; EXTRA=("$@"); break ;;
        *) echo "unknown argument $1" >&2; exit 2 ;;
    esac
    shift
done
BIN="${LS_BIN:-$LS_ROOT/build/apps/run_seq}"
COMMIT=$(git_commit)
while read -r seq start dur; do
    [[ -z "$seq" || "$seq" == \#* ]] && continue
    for d in "${PERTURB_OFFSETS[@]}"; do for s in "${PERTURB_SEEDS[@]}"; do
        o=$((start + d))
        out="$LS_ROOT/results/runs/$NAME.s/${seq}@${start}/o${o}_s${s}"
        while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do wait -n || true; done
        mkdir -p "$out"
        (
            "$BIN" --seq "$(seq_dir "$seq")" --out "$out" --commit "$COMMIT" --start-offset "$o" \
                --drop-seed "$s" --drop-prob "$PERTURB_DROP" --set run.max_frames=$((dur * 20)) \
                "${EXTRA[@]}" > "$out/stdout.txt" 2>&1 || echo "FAILED: $out" >&2
        ) &
    done; done
done < "$SEGS"
wait
