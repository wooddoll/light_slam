#!/usr/bin/env python3
"""In-system visual-inertial alignment (vi.init, M3 step 3b) per run directory.

For every "frame change at <t>" in events.log (one per map that aligned):
  t_map     seconds from the map start (first pose after the previous cut) to the alignment
  scale0    metric scale error right after the alignment: est / GT path length over the
            next --win s (1 = metric), and the same over the window ending --late s later
  grav      angle between the estimated and GT body "up" (R_wb^T z) at the first aligned pose, deg
Diagnostic checks ("vi check at", vi.check_s) only report the IMU scale of the recent keyframes
in the aligned world (1 = consistent): median / extremes.

  vi_summary.py --root results/runs/<name> [--win 3] [--late 20]
"""
import argparse
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402

FC = re.compile(r"frame change at ([0-9.]+): vi init, scale ([0-9.]+)")
CK = re.compile(r"vi check at ([0-9.]+): status (-?\d+), \d+ keyframes over [0-9.]+ s, scale ([0-9.]+)")
CUT = re.compile(r"reset at ([0-9.]+)")


def path_ratio(t, P, Pg, ok, t0, t1):
    m = (t >= t0) & (t <= t1) & ok
    if m.sum() < 10:
        return math.nan
    i = np.flatnonzero(m)
    le = np.linalg.norm(np.diff(P[i], axis=0), axis=1).sum()
    lg = np.linalg.norm(np.diff(Pg[i], axis=0), axis=1).sum()
    return le / lg if lg > 0.2 else math.nan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--win", type=float, default=3.0)
    ap.add_argument("--late", type=float, default=20.0)
    a = ap.parse_args()
    print(f"| seq | aligned maps / resets | t_map s | scale ratio +{a.win:g} s | at +{a.late:g} s | gravity deg | checks scale p50 [min, max] |")
    print("|---|---|---|---|---|---|---|")
    for seq in sorted(os.listdir(a.root)):
        d = os.path.join(a.root, seq)
        if not os.path.exists(os.path.join(d, "traj.txt")):
            continue
        gt = ev.read_gt(seq)
        txt = open(os.path.join(d, "events.log")).read()
        t, P, Q = ev.read_tum(os.path.join(d, "traj.txt"))
        Pg, Rg, ok = ev.associate(t, gt)
        resets = [float(x) for x in CUT.findall(txt)]
        fcs = [(float(x), float(s)) for x, s in FC.findall(txt)]
        cks = [float(s) for x, st, s in CK.findall(txt) if st == "0"]
        tm, s0, s1, gr = [], [], [], []
        for tf, _ in fcs:
            prev = max([r for r in resets if r < tf], default=-1)
            first = t[t > prev][0]
            tm.append(tf - first)
            s0.append(path_ratio(t, P, Pg, ok, tf, tf + a.win))
            s1.append(path_ratio(t, P, Pg, ok, tf + a.late - a.win, tf + a.late))
            i = np.flatnonzero((t >= tf) & ok)
            if len(i):
                j = i[0]
                Re = Q[j]
                ue, ug = Re.T @ np.array([0, 0, 1.0]), Rg[j].T @ np.array([0, 0, 1.0])
                gr.append(math.degrees(math.acos(max(-1.0, min(1.0, ue @ ug)))))
        f = lambda v: " ".join("—" if math.isnan(x) else f"{x:.3f}" for x in v) or "—"
        fd = lambda v: " ".join(f"{x:.1f}" for x in v) or "—"
        ck = f"{np.median(cks):.3f} [{min(cks):.3f}, {max(cks):.3f}] n={len(cks)}" if cks else "—"
        print(f"| {seq} | {len(fcs)} / {len(resets)} | {fd(tm)} | {f(s0)} | {f(s1)} | {f(gr)} | {ck} |")


if __name__ == "__main__":
    main()
