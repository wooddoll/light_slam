#!/usr/bin/env python3
"""Local scale along a run (monocular diagnosis): est / GT path length over sliding windows.

  scale_track.py RUN_DIR [--win 2.0] [--step 1.0] [--traj traj.txt]
Prints t (s from start), local scale (est path / GT path over win seconds), GT speed, and the
timing.csv keyframe / BA columns around it.
"""
import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import eval as ev  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--win", type=float, default=2.0)
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--traj", default="traj.txt")
    a = ap.parse_args()
    seq = os.path.basename(os.path.normpath(a.run))
    gt = ev.read_gt(seq)
    t, P, Q = ev.read_tum(os.path.join(a.run, a.traj))
    Pg, Rg, ok = ev.associate(t, gt)
    t, P, Pg = t[ok], P[ok], Pg[ok]
    tm = {}
    tp = os.path.join(a.run, "timing.csv")
    if os.path.exists(tp):
        for r in csv.DictReader(open(tp)):
            tm[round(float(r["t"]), 3)] = r
    s0 = None
    print("t_s | local_scale | rel_to_first | gt_speed m/s | n_inliers | kf in window | ba_outliers")
    for x in np.arange(t[0], t[-1] - a.win, a.step):
        m = (t >= x) & (t < x + a.win)
        if m.sum() < 5:
            continue
        de = np.linalg.norm(np.diff(P[m], axis=0), axis=1).sum()
        dg = np.linalg.norm(np.diff(Pg[m], axis=0), axis=1).sum()
        if dg < 0.05:
            continue
        sc = de / dg
        s0 = s0 or sc
        rows = [tm.get(round(v, 3)) for v in t[m]]
        rows = [r for r in rows if r]
        inl = np.median([float(r["n_inliers"]) for r in rows]) if rows else float("nan")
        nkf = sum(float(r["lm_ms"]) > 0 for r in rows)
        bo = sum(float(r["ba_outliers"]) for r in rows)
        print(f"{x - t[0]:6.1f} | {sc:7.3f} | {sc / s0:6.3f} | {dg / a.win:5.2f} | {inl:5.0f} | {nkf:3d} | {bo:5.0f}")


if __name__ == "__main__":
    main()
