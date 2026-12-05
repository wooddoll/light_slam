#!/usr/bin/env bash
# M0 harness, end to end (run on the host; work happens in the container):
#   build + unit tests, baseline import, GT self-check runs (EuRoC 11, stability set, OpenLORIS),
#   evaluation, the summary tables in results/M0/ and the pass/fail checks (tools/check_m0.py).
#
#   scripts/m0.sh
set -euo pipefail
cd "$(dirname "$0")/.."
docker/run.sh '
set -euo pipefail
source scripts/lib.sh
cmake -S . -B build -G Ninja -DCMAKE_CXX_COMPILER_LAUNCHER=ccache > /dev/null
cmake --build build
./build/tests/test_m0
VIO_TEST=/vio_test scripts/import_baselines.sh
rm -rf results/runs/m0_gt results/runs/m0_gt_s101 results/runs/m0_gt.p results/runs/m0_gt_lo
scripts/run_set.sh m0_gt
scripts/run_set.sh m0_gt_s101 -- --set gt.scale=1.01 --set run.load_images=0
scripts/run_set.sh m0_gt --perturb -- --set run.load_images=0
scripts/run_set.sh m0_gt_lo --seqs openloris
mkdir -p results/M0
python3 tools/eval.py --root results/baselines --csv results/M0/baselines.csv > /dev/null
python3 tools/eval.py --root results/runs --names "m0_.*" --csv results/M0/gt_check.csv > /dev/null
python3 tools/eval.py --root results/runs --names "m0_gt" --traj kf_traj.txt --csv results/M0/gt_check_kf.csv > /dev/null
python3 tools/summarize.py --csv results/M0/baselines.csv --ref e8_vio \
    --cmp e8_pg,orb_st,e8_rawkf,e8_pg_final,orbF_st,orbF_st_nolc \
    --title "M0 baselines (EuRoC 11, vio_test E8 / ORB-SLAM3 stereo-inertial)" --out results/M0/baseline_table.md > /dev/null
python3 tools/summarize.py --csv results/M0/gt_check.csv --ref m0_gt --cmp m0_gt_s101 \
    --metrics ate6,rpe1_t50,rpe5_t50,rpe10_t50,rpe5_r50,rev_t50 \
    --title "M0 harness self-check (GT passthrough)" --out results/M0/gt_check.md > /dev/null
python3 tools/check_m0.py results/M0/gt_check.csv results/M0/gt_check_kf.csv
echo M0 done
'
