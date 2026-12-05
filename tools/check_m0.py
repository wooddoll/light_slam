#!/usr/bin/env python3
"""Pass/fail checks of the M0 harness on the GT passthrough runs (tools/eval.py CSVs).

  m0_gt        every error ~0, coverage ~1, no reset (EuRoC 11)
  m0_gt_s101   positions scaled by 1.01: translation RPE = 1 % x chord / GT path length, so it
               must lie in (0, 1 %], close to 1 % over 1 m; rotation RPE stays 0
  m0_gt.p      stability set (110 runs): no reset, coverage >= 0.9 (5 % frame drop, 0-4 s offset)
  m0_gt_lo     OpenLORIS 14: errors ~0, coverage >= 0.95
  kf           m0_gt keyframe trajectory (kf_traj.txt) errors ~0
"""
import csv
import sys


def load(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def main(gt_csv, kf_csv):
    rows, kf = load(gt_csv), load(kf_csv)
    fails = []

    def check(cond, msg):
        if not cond:
            fails.append(msg)

    groups = {}
    for r in rows:
        groups.setdefault(r["name"].split("/")[0], []).append(r)
    expect = {"m0_gt": 11, "m0_gt_s101": 11, "m0_gt.p": 110, "m0_gt_lo": 14}
    for g, n in expect.items():
        check(len(groups.get(g, [])) == n, f"{g}: {len(groups.get(g, []))} runs, expected {n}")
    for r in rows:
        tag = f"{r['name']}/{r['sequence']}"
        g = r["name"].split("/")[0]
        check(int(r["n_reset"]) == 0, f"{tag}: reset")
        cov = float(r["coverage"])
        check(cov >= (0.9 if g == "m0_gt.p" else 0.95), f"{tag}: coverage {cov:.3f}")
        if g == "m0_gt_s101":
            for d in ("1", "5", "10"):
                v = float(r[f"rpe{d}_t50"])
                check(0.0 < v <= 1.0 + 1e-6, f"{tag}: rpe{d}_t50 {v:.4f} not in (0, 1]")
            check(float(r["rpe1_t50"]) > 0.8, f"{tag}: rpe1_t50 {float(r['rpe1_t50']):.4f} <= 0.8")
            check(float(r["rpe5_r50"]) < 1e-3, f"{tag}: rotation error with a pure scale change")
        else:
            for k in ("ate6", "ate4", "rpe1_t50", "rpe5_t50", "rpe5_r50", "rev_t50"):
                v = float(r[k]) if r[k] not in ("", "nan") else 0.0
                check(abs(v) < 1e-3, f"{tag}: {k} = {v}")
    check(len(kf) == 11, f"kf: {len(kf)} runs")
    for r in kf:
        check(float(r["ate6"]) < 1e-3 and float(r["rpe5_t50"]) < 1e-3, f"kf {r['sequence']}: nonzero error")
    for m in fails:
        print("FAIL", m)
    print(f"check_m0: {len(rows) + len(kf)} runs, {len(fails)} failures")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:3]))
