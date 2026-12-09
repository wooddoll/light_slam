#!/usr/bin/env python3
"""Perturbation-set summary (stability judgment, dev_plan 1.3, docs/handoff.md 6).

Input: tools/eval.py CSVs of one or more perturbation sets (results/runs/NAME.p/o<o>_s<s>/<seq>):
    eval.py --root results/runs/NAME.p --sim3 --csv NAME.p.csv      # scale-free: collapse (sdrift90)
    eval.py --root results/runs/NAME.p --csv NAME.p.m.csv           # metric (with IMU: ATE in metres)
    perturb_summary.py --label NAME NAME.p.csv [--metric NAME.p.m.csv] [--label B B.p.csv --metric B.p.m.csv ...]

Per sequence and in total:
  runs              number of run directories
  resets (runs)     sum of resets, and how many runs had at least one reset
  collapse          runs with sdrift90 > 30 % (silent scale divergence; the "never fail" criterion)
  sdrift90 p50/max  scale drift p90 over 10 m GT windows, % (from the --sim3 CSV)
  ATE p50/max       ate6 (m) from the metric CSV when given, else from the --sim3 CSV
  RPE1 p50          rpe1_t50 (%) from the same CSV as ATE
"""
import argparse
import csv
import math
import statistics as st
from collections import defaultdict


def num(r, k):
    try:
        v = float(r[k])
        return v if math.isfinite(v) else None
    except (KeyError, ValueError):
        return None


def load(path):
    g = defaultdict(dict)  # seq -> run -> row
    for r in csv.DictReader(open(path)):
        g[r["sequence"]][r["name"]] = r
    return g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("items", nargs="+", help="sim3 CSV per set, each preceded by --label")
    ap.add_argument("--label", action="append", default=[])
    ap.add_argument("--metric", action="append", default=[])
    ap.add_argument("--collapse", type=float, default=30.0)
    a = ap.parse_intermixed_args()
    labels = a.label or [p.rsplit("/", 1)[-1].replace(".csv", "") for p in a.items]
    metrics = a.metric + [None] * (len(a.items) - len(a.metric))
    print("| set | seq | runs | resets (runs) | collapse | sdrift90 p50 / max | ATE p50 / max m | RPE1 p50 % |")
    print("|---|---|---|---|---|---|---|---|")
    for lab, sp, mp in zip(labels, a.items, metrics):
        s, m = load(sp), load(mp) if mp else None
        tot = [0, 0, 0, 0]
        for seq in sorted(s):
            runs = s[seq]
            acc = m[seq] if m else runs
            sd = [x for x in (num(r, "sdrift90") for r in runs.values()) if x is not None]
            ate = [x for x in (num(r, "ate6") for r in acc.values()) if x is not None]
            rpe = [x for x in (num(r, "rpe1_t50") for r in acc.values()) if x is not None]
            nres = sum(int(r["n_reset"]) for r in runs.values())
            nrun = sum(int(r["n_reset"]) > 0 for r in runs.values())
            ncol = sum(x > a.collapse for x in sd)
            tot = [tot[0] + len(runs), tot[1] + nres, tot[2] + nrun, tot[3] + ncol]
            f = lambda v, d: f"{v:.{d}f}"
            print(f"| `{lab}` | {seq} | {len(runs)} | {nres} ({nrun}) | {ncol} | "
                  f"{f(st.median(sd), 1) if sd else '-'} / {f(max(sd), 1) if sd else '-'} | "
                  f"{f(st.median(ate), 3) if ate else '-'} / {f(max(ate), 3) if ate else '-'} | "
                  f"{f(st.median(rpe), 2) if rpe else '-'} |")
        print(f"| `{lab}` | **total** | {tot[0]} | {tot[1]} ({tot[2]}) | {tot[3]} | | | |")


if __name__ == "__main__":
    main()
