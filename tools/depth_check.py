#!/usr/bin/env python3
"""Depth of new map points against ground truth (M1 scale-collapse diagnosis).

  depth_check.py RUN_DIR [RUN_DIR ...] [--bin 2.0] [--detail]

Needs a run made with `--set diag.points=1` (points.csv) and a GT trajectory (EuRoC). For every
new point, its depth in the creating keyframe at creation time (z_est) is compared with GT in
the local scale of the keyframe pair (s = est baseline / GT baseline):

  r_pair = z_est / (s * z_pair)  z_pair: the same two observations triangulated with GT poses.
                                 r_pair != 1 means the estimated relative pose was wrong.
  r_true = z_est / (s * z_true)  z_true: all final observations of the point triangulated with
                                 GT poses (>= 3 keyframes, GT reprojection < 2 px). Total bias.
  r_traj = z_est / (s_traj * z_true)  s_traj: est / GT displacement over +-1 s of the trajectory.

r < 1: the point was placed nearer than the poses imply, which shrinks the scale of the next
tracked poses. Prints per-run summaries by pair baseline bucket and, with --detail, per time bin.
"""
import argparse
import bisect
import os
import re
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import eval as ev  # noqa: E402

FX = 458.0  # EuRoC cam0 focal length, only for the px threshold


def read_T_bc(seq):
    p = os.path.join(ev.DATA, "euroc", seq, "mav0", "cam0", "sensor.yaml")
    txt = open(p).read()
    m = re.search(r"T_BS:.*?data:\s*\[([^\]]*)\]", txt, re.S)
    return np.array([float(v) for v in m.group(1).split(",")]).reshape(4, 4)


class GtCam:
    """GT camera poses (world <- camera) at arbitrary times"""

    def __init__(self, seq):
        self.gt = ev.read_gt(seq)
        self.T_bc = read_T_bc(seq)
        self.cache = {}

    def T_wc(self, t):
        if t in self.cache:
            return self.cache[t]
        P, R, ok = ev.associate(np.array([t]), self.gt)
        T = None
        if ok[0]:
            Twb = np.eye(4)
            Twb[:3, :3], Twb[:3, 3] = R[0], P[0]
            T = Twb @ self.T_bc
        self.cache[t] = T
        return T


def tri_pair(T1, x1, T2, x2):
    """depth along camera-1 z of the two-ray least-squares point (None if behind)"""
    d1 = T1[:3, :3] @ np.array([x1[0], x1[1], 1.0])
    d2 = T2[:3, :3] @ np.array([x2[0], x2[1], 1.0])
    A = np.stack([d1, -d2], 1)
    lam, *_ = np.linalg.lstsq(A, T2[:3, 3] - T1[:3, 3], rcond=None)
    if lam[0] <= 0 or lam[1] <= 0:
        return None
    return lam[0]


def tri_multi(Ts, xs):
    """DLT point in world from normalized observations; returns X and max reprojection (norm.)"""
    rows = []
    Ps = []
    for T, x in zip(Ts, xs):
        Tcw = np.linalg.inv(T)
        P = Tcw[:3, :]
        Ps.append(P)
        rows.append(x[0] * P[2] - P[0])
        rows.append(x[1] * P[2] - P[1])
    _, _, Vt = np.linalg.svd(np.array(rows))
    Xh = Vt[-1]
    if abs(Xh[3]) < 1e-12:
        return None, np.inf
    X = Xh[:3] / Xh[3]
    err = 0.0
    for P, x in zip(Ps, xs):
        c = P @ np.append(X, 1.0)
        if c[2] <= 0:
            return None, np.inf
        err = max(err, np.hypot(c[0] / c[2] - x[0], c[1] / c[2] - x[1]))
    return X, err


def read_points(run):
    new, obs = {}, defaultdict(list)
    for line in open(os.path.join(run, "points.csv")):
        v = line.rstrip().split(",")
        key = (int(v[1]), int(v[2]))
        if v[0] == "n":
            new[key] = dict(t1=float(v[3]), t2=float(v[4]), x1=(float(v[5]), float(v[6])),
                            x2=(float(v[7]), float(v[8])), z=float(v[9]), B=float(v[10]),
                            med=float(v[11]), starved=int(v[12]))
        elif v[0] == "o":
            obs[key].append((float(v[3]), (float(v[4]), float(v[5]))))
    return new, obs


def traj_scale(run, gt):
    """s_traj(t): est / GT displacement over +-1 s, not across resets"""
    t, P, _ = ev.read_tum(os.path.join(run, "traj.txt"))
    Pg, _, ok = ev.associate(t, gt)
    resets, frames = ev.read_cuts(run)
    cuts = sorted(resets + [f - 1e-6 for f in frames])
    seg = np.array([bisect.bisect_right(cuts, x) for x in t])

    def s_at(x):
        i = bisect.bisect_left(t, x)
        if i >= len(t):
            return None
        m = (t >= x - 1.0) & (t <= x + 1.0) & ok & (seg == seg[min(i, len(t) - 1)])
        if m.sum() < 10:
            return None
        idx = np.flatnonzero(m)
        de = np.linalg.norm(P[idx[-1]] - P[idx[0]])  # chord, not path length (jitter inflates it)
        dg = np.linalg.norm(Pg[idx[-1]] - Pg[idx[0]])
        return de / dg if dg > 0.2 else None
    return s_at


def med(v):
    return float(np.median(v)) if len(v) else float("nan")


def analyse(run, bin_s, detail, a_px):
    seq = os.path.basename(os.path.normpath(run))
    cam = GtCam(seq)
    s_at = traj_scale(run, cam.gt)
    new, obs = read_points(run)
    t0 = ev.image_span(seq)[0]
    rows = []
    for key, n in new.items():
        T1, T2 = cam.T_wc(n["t1"]), cam.T_wc(n["t2"])
        if T1 is None or T2 is None:
            continue
        Bg = np.linalg.norm(T1[:3, 3] - T2[:3, 3])
        if Bg < 1e-3:
            continue
        s = n["B"] / Bg
        zp = tri_pair(T1, n["x1"], T2, n["x2"])
        r = dict(t=n["t1"] - t0, b=n["B"] / n["med"], r_pair=np.nan, r_true=np.nan, r_traj=np.nan,
                 wrong=0, have_true=0)
        if zp is None:
            r["wrong"] = 1
        else:
            r["r_pair"] = n["z"] / (s * zp)
        o = obs.get(key, [])
        if len(o) >= 3:
            Ts, xs = [], []
            for tt, x in o:
                T = cam.T_wc(tt)
                if T is not None:
                    Ts.append(T)
                    xs.append(x)
            if len(Ts) >= 3:
                X, err = tri_multi(Ts, xs)
                r["have_true"] = 1
                r["err"] = err * FX
                if X is None or err * FX > a_px:
                    r["wrong"] = 1
                else:
                    zt = (np.linalg.inv(T1) @ np.append(X, 1.0))[2]
                    if zt > 0:
                        r["r_true"] = n["z"] / (s * zt)
                        st = s_at(n["t1"])
                        if st:
                            r["r_traj"] = n["z"] / (st * zt)
        rows.append(r)
    errs = [r["err"] for r in rows if "err" in r and np.isfinite(r["err"])]
    print(f"\n## {run}  ({len(rows)} new points; GT reprojection px p50/p75/p90 "
          f"{' / '.join(f'{v:.1f}' for v in np.percentile(errs, [50, 75, 90]))})")
    print("| pair baseline / depth | points | GT-checked | wrong (GT) | r_pair p50 | r_true p25 / p50 / p75 | r_traj p50 |")
    print("|---|---|---|---|---|---|---|")
    edges = [0, 0.03, 0.06, 0.1, 0.2, 1e9]
    for lo, hi in list(zip(edges[:-1], edges[1:])) + [(0, 1e9)]:
        g = [r for r in rows if lo <= r["b"] < hi]
        if not g:
            continue
        rt = [r["r_true"] for r in g if np.isfinite(r["r_true"])]
        ck = sum(r["have_true"] for r in g)
        q = np.percentile(rt, [25, 50, 75]) if rt else [np.nan] * 3
        lab = "all" if (lo, hi) == (0, 1e9) else f"{lo:.2f}-{hi:.2f}" if hi < 1e8 else f">{lo:.2f}"
        print(f"| {lab} | {len(g)} | {ck} | {sum(r['wrong'] for r in g)} | "
              f"{med([r['r_pair'] for r in g if np.isfinite(r['r_pair'])]):.3f} | "
              f"{q[0]:.3f} / {q[1]:.3f} / {q[2]:.3f} | {med([r['r_traj'] for r in g if np.isfinite(r['r_traj'])]):.3f} |")
    if detail:
        print("\n| t s | new | b p50 | r_pair p50 | r_true p50 | r_traj p50 | wrong % |")
        print("|---|---|---|---|---|---|---|")
        bins = defaultdict(list)
        for r in rows:
            bins[int(r["t"] // bin_s)].append(r)
        for k in sorted(bins):
            g = bins[k]
            f = lambda key: med([r[key] for r in g if np.isfinite(r[key])])  # noqa: E731
            print(f"| {k * bin_s:5.0f} | {len(g)} | {med([r['b'] for r in g]):.3f} | {f('r_pair'):.3f} | "
                  f"{f('r_true'):.3f} | {f('r_traj'):.3f} | {100 * sum(r['wrong'] for r in g) / len(g):.0f} |")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--bin", type=float, default=2.0)
    ap.add_argument("--detail", action="store_true")
    ap.add_argument("--px", type=float, default=2.0, help="GT reprojection limit for z_true")
    a = ap.parse_args()
    for run in a.runs:
        analyse(run, a.bin, a.detail, a.px)


if __name__ == "__main__":
    main()
