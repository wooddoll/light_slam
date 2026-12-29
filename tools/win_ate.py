#!/usr/bin/env python3
"""Window-normalised ATE.

ate6 of tools/eval.py aligns every reset-free segment as a whole, so a run with fewer resets
(longer segments) carries more drift into the same number by construction. Here every segment is
cut into fixed windows (--win seconds) that are aligned one by one (SE3 + scale_tol, as eval.py
ate6) and pooled, so runs with different reset counts are comparable. Windows shorter than half
--win (segment tails) are dropped, segments shorter than 5 s as in eval.py.

  win_ate.py --root results/runs --names 'REGEX' [--win 20] [--seqs cid_]
"""
import argparse
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402


def windows(run_dir, seq, win, scale_tol):
    gt = ev.read_gt(seq)
    tp = os.path.join(run_dir, "traj.txt")
    if gt is None or not os.path.exists(tp):
        return None
    t, P, _ = ev.read_tum(tp)
    cuts, frames = ev.read_cuts(run_dir)
    if len(t) < 10:
        return 0.0, 0, 0.0
    Pg, _, ok = ev.associate(t, gt)
    edges = [-math.inf] + sorted(cuts + [f - 1e-6 for f in frames]) + [math.inf]
    sq, n, span = 0.0, 0, 0.0
    for a, b in zip(edges[:-1], edges[1:]):
        idx = np.where((t > a) & (t <= b) & ok)[0]
        if len(idx) < 10 or t[idx[-1]] - t[idx[0]] < 5.0:
            continue
        seg_len = t[idx[-1]] - t[idx[0]]
        start = t[idx[0]]
        while start < t[idx[-1]]:
            m = idx[(t[idx] >= start) & (t[idx] < start + win)]
            start += win
            if len(m) < 10:
                continue
            if t[m[-1]] - t[m[0]] < 0.5 * win and seg_len >= win:
                continue
            Rm, s, tm, _ = ev.align(P[m], Pg[m], False, scale_tol)
            sq += float(np.sum((s * P[m] @ Rm.T + tm - Pg[m]) ** 2))
            n += len(m)
            span += t[m[-1]] - t[m[0]]
    return sq, n, span


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results/runs")
    ap.add_argument("--names", default=".*")
    ap.add_argument("--win", type=float, default=20.0)
    ap.add_argument("--seqs", default="")
    ap.add_argument("--scale-tol", type=float, default=0.03)
    a = ap.parse_args()
    for name in sorted(os.listdir(a.root)):
        if not re.fullmatch(a.names, name):
            continue
        tot_sq = tot_n = tot_span = 0.0
        per = []
        for seq in sorted(os.listdir(os.path.join(a.root, name))):
            if a.seqs and not seq.startswith(a.seqs):
                continue
            d = os.path.join(a.root, name, seq)
            if not os.path.exists(os.path.join(d, "traj.txt")):
                continue
            r = windows(d, seq, a.win, a.scale_tol)
            if not r:
                continue
            sq, n, span = r
            tot_sq += sq
            tot_n += n
            tot_span += span
            per.append("%s %.3f/%.0fs" % (seq.replace("cid_", ""), math.sqrt(sq / n) if n else float("nan"), span))
        print("%s win%g ate6w %.4f covered %.0fs | %s" % (name, a.win, math.sqrt(tot_sq / tot_n) if tot_n else float("nan"), tot_span, "  ".join(per)))


if __name__ == "__main__":
    main()
