#!/usr/bin/env python3
"""Wheel-gyro vs BA vs GT keyframe-pair displacement (LS_WHEEL_DEBUG "wdbg" lines, M7 8.16 follow-up).

Each wdbg line (slam/system.cpp, after local BA): t_i t_j wheel_path |dp_wheel| |dp_ba| |dp_ba - dp_wheel|
max_dw mean_dw wheel_scale rejected. GT displacement |p_j - p_i| from gt_imu.csv (eval.py read_gt).

  wheel_check.py RUN_DIR [RUN_DIR ...] [--min_d 0.05] [--series]

Per run: pairs, median / p10 / p90 of wheel/GT and BA/GT distance ratios, share of pairs with
|wheel/GT - 1| > 10 %, the same split by max_dw / mean_dw, and the wheel_scale range.
--series: BA/GT and wheel/GT over time (10 bins) to separate drift (slow) from slip (spikes).
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402


def gt_at(gt, t):
    P, _, ok = ev.associate(np.array(t), gt)
    return P, ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--min_d", type=float, default=0.05)
    ap.add_argument("--series", action="store_true")
    a = ap.parse_args()
    for run in a.runs:
        seq = os.path.basename(os.path.normpath(run))
        gt = ev.read_gt(seq)
        rows = []
        for line in open(os.path.join(run, "stdout.txt"), errors="replace"):
            if line.startswith("wdbg "):
                v = line.split()[1:]
                rows.append([float(x) for x in v])
        if not rows or gt is None:
            print(f"{run}: no data")
            continue
        R = np.array(rows)
        Pi, oki = gt_at(gt, R[:, 0])
        Pj, okj = gt_at(gt, R[:, 1])
        g = np.linalg.norm(Pj - Pi, axis=1)
        m = oki & okj & (g > a.min_d)
        R, g = R[m], g[m]
        if len(R) == 0:
            print(f"{run}: no GT pairs")
            continue
        w, b = R[:, 3] / g, R[:, 4] / g
        mdw, sdw = R[:, 6], R[:, 7]
        bad = np.abs(w - 1) > 0.10
        q = lambda x: f"{np.median(x):.3f} [{np.percentile(x, 10):.3f}, {np.percentile(x, 90):.3f}]"
        print(f"{run}: n {len(R)}  wheel/GT {q(w)}  BA/GT {q(b)}  wheel bad>10% {bad.mean() * 100:.1f}%  "
              f"wscale {R[:, 8].min():.3f}..{R[:, 8].max():.3f}")
        for name, x, ths in (("max_dw", mdw, (0.1, 0.2, 0.3, 0.5)), ("mean_dw", sdw, (0.02, 0.05, 0.1, 0.2))):
            parts = []
            for th in ths:
                s = x > th
                parts.append(f">{th}: {s.mean() * 100:.0f}% (bad {bad[s].mean() * 100 if s.any() else 0:.0f}% vs {bad[~s].mean() * 100 if (~s).any() else 0:.0f}%)")
            print(f"    {name}: " + "  ".join(parts))
        if a.series:
            for k in np.array_split(np.arange(len(R)), 10):
                if len(k):
                    print(f"    t {R[k[0], 1] - R[0, 0]:7.1f}s  BA/GT {np.median(b[k]):.3f}  wheel/GT {np.median(w[k]):.3f}  wscale {R[k[-1], 8]:.3f}")


if __name__ == "__main__":
    main()
