# Sourced by scripts/*.sh. Host paths; inside the container (docker/run.sh) LS_DATA=/data.
LS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LS_DATA="${LS_DATA:-$HOME/Workspace/vio_data}"
EUROC_SEQS=(MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult
            V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult)
OPENLORIS_SEQS=(office1-1 office1-2 office1-3 office1-4 office1-5 office1-6 office1-7
                home1-1 home1-2 home1-3 home1-4 home1-5 cafe1-1 cafe1-2)
CID_SEQS=(cid_apartment1_1 cid_apartment1_2 cid_apartment1_3 cid_apartment2_1 cid_apartment3_1 cid_floor13_1 cid_office_1 cid_office_2 cid_office_3)  # CID-SIMS (tools/cidsims_to_asl.py), docs/datasets.md
UZH_SEQS=(indoor_forward_5 indoor_forward_6 indoor_forward_7 indoor_forward_9 indoor_forward_10)  # UZH-FPV (tools/uzhfpv_to_asl.py)
UAV_SEQS=("${EUROC_SEQS[@]}" "${UZH_SEQS[@]}")       # Official UAV test set (16 seqs: EuRoC 11 + UZH-FPV 5)
UGV_SEQS=("${OPENLORIS_SEQS[@]}" "${CID_SEQS[@]}")   # Official UGV test set (23 seqs: OpenLORIS 14 + CID-SIMS 9)
# stability set (dev_plan 1.3): start offset 0..4 s x drop seed 1,2 at 5 % frame drop
PERTURB_OFFSETS=(0 1 2 3 4)
PERTURB_SEEDS=(${LS_PERTURB_SEEDS:-1 2})  # override: LS_PERTURB_SEEDS="3 4"
PERTURB_DROP=0.05

seq_dir() {
    case "$1" in
        MH_*|V1_*|V2_*) echo "$LS_DATA/euroc/$1" ;;
        cid_*) echo "$LS_DATA/cid_sims/$1" ;;
        indoor_forward_*|uzh_*)  # converted folders are uzh_<name> on some hosts, <name> on others
            local b=${1#uzh_}
            if [ -d "$LS_DATA/uzhfpv/uzh_$b" ]; then echo "$LS_DATA/uzhfpv/uzh_$b"; else echo "$LS_DATA/uzhfpv/$b"; fi ;;
        office*|home*|cafe*|market*|corridor*) echo "$LS_DATA/openloris/t265/$1" ;;
        *) echo "unknown sequence $1" >&2; return 1 ;;
    esac
}

git_commit() {
    local h
    h=$(git -C "$LS_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)
    git -C "$LS_ROOT" diff --quiet HEAD -- . ':!results' ':!reports' 2>/dev/null || h="$h-dirty"
    echo "$h"
}
