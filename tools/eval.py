#!/usr/bin/env python3
"""Accuracy, stability and cost of recorded runs (dev_plan M0, 1.3).

Adapted from vio_test tools/eval_rpe.py (commit 3b15642, own code): run discovery by directory
walk, OpenLORIS GT, reset cuts from light_slam events.log, coverage and timing columns added, GT
attitude slerp-interpolated (was nearest sample: wrong by up to half a GT period at 9-27 Hz GT).

A run directory is any directory holding the trajectory file (default traj.txt); its parent
path relative to --root is the run name, its basename the sequence:
    <root>/<name...>/<sequence>/traj.txt

Metrics (all per run directory):
  n_reset    resets ("reset at <t>" in events.log, or "failure detected at <t>" in a vio_test
             vins.log); the trajectory is cut there, pairs never cross a cut and every segment
             is aligned on its own. Segments shorter than 5 s are skipped. A world frame change
             ("frame change at <t>", vi.init) also cuts, without counting as a reset
  coverage   share of the GT time span (over the delivered images) covered by evaluated segments
  Priority: RPE (local accuracy) first, ATE second.
  ate6/ate4  ATE RMSE (m) after SE3 / 4-DoF (yaw + translation) alignment per segment, pooled; a
             small global scale error is forgiven: each alignment also takes a scale clamped to
             [1 - scale_tol, 1 + scale_tol] (--scale_tol, default 0.03; 0 = plain SE3 / 4-DoF)
  ate6_se3   ATE RMSE (m) after plain SE3 alignment (no scale), as before --scale_tol
  scale      (without --sim3) unclamped Sim3 scale (estimate -> GT) of the longest segment
  rpe<D>_t   translation error of the relative pose over D m of GT path, % of D (p50, p90)
  rpe<D>_r   rotation error of that relative pose, deg (p50, p90)
  rev_t/r    revisit error: pose j and an earlier pose i of the same segment at the same place
             (GT within 1 m, optical axes within 30 deg, >= 10 s and >= 5 m of GT path apart), one j
             per second; error of their relative pose vs GT, m / deg (p50, p90)
  --sim3     (monocular without IMU, M1) every segment is first scaled by its Sim3 (Umeyama)
             scale, so all metrics are scale-free; extra columns:
  scale      Sim3 scale of the (longest) segment, estimate -> GT
  sdrift     scale drift: est / GT path length over 10 m GT windows (step 1 m) after the segment
             scale, |ratio - 1| in % (p50, p90); 0 for a scale-consistent trajectory
  frame_ms   timing.csv total_ms (algorithm, image I/O excluded) per frame (p50, p90, max), kf_ms on keyframes (p50, p90), n_kf

GT: EuRoC gt_openvins.csv (never the original state_groundtruth_estimate0), OpenLORIS and CID-SIMS gt_imu.csv.
EuRoC MH attitude GT is not measured (Leica position only): rotation errors there carry GT error.

  eval.py --root results/runs [--names REGEX] [--traj traj.txt] [--dist 1,5,10] --csv out.csv
"""
import argparse
import bisect
import csv
import math
import os
import re

import numpy as np

DATA = os.environ.get("LS_DATA", os.path.expanduser("~/Workspace/vio_data"))
CUT = re.compile(r"(?:reset|failure detected) at ([0-9.]+)")
FRAME = re.compile(r"frame change at ([0-9.]+)")  # world frame change (vi.init alignment): a cut, not a reset


def quat_to_R(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


GT_CACHE = {}

CONCAT_SEQS = {
    "MH_01_05": ["MH_01_easy", "MH_02_easy", "MH_03_medium", "MH_04_difficult", "MH_05_difficult"],
    "V1_01_03": ["V1_01_easy", "V1_02_medium", "V1_03_difficult"],
    "V2_01_03": ["V2_01_easy", "V2_02_medium", "V2_03_difficult"],
}


def gt_path(seq):
    for p, gap in ((os.path.join(DATA, "euroc", seq, "gt_openvins.csv"), 0.06),
                   (os.path.join(DATA, "openloris", "t265", seq, "gt_imu.csv"), 0.3),
                   (os.path.join(DATA, "cid_sims", seq, "gt_imu.csv"), 0.1),
                   (os.path.join(DATA, "uzhfpv", seq, "gt_imu.csv"), 0.06),
                   (os.path.join(DATA, "uzhfpv", seq, "gt.txt"), 0.06),
                   (os.path.join(DATA, "uzhfpv", "uzh_" + seq, "gt_imu.csv"), 0.06)):
        if os.path.exists(p):
            return p, gap
    return None, None


def read_gt(seq):
    if seq in GT_CACHE:
        return GT_CACHE[seq]
    if seq in CONCAT_SEQS:
        parts = [read_gt(s) for s in CONCAT_SEQS[seq]]
        if any(p is None for p in parts):
            GT_CACHE[seq] = None
            return None
        t = np.concatenate([p[0] for p in parts])
        P = np.concatenate([p[1] for p in parts])
        Q = np.concatenate([p[2] for p in parts])
        GT_CACHE[seq] = (t, P, Q, parts[0][3])
        return GT_CACHE[seq]
    p, gap = gt_path(seq)
    if p is None:
        GT_CACHE[seq] = None
        return None
    t, P, Q = [], [], []
    is_tum = p.endswith(".txt")
    for line in open(p):
        if line.startswith("#") or not line.strip():
            continue
        if is_tum:
            v = line.split()
            t.append(float(v[0]))
            P.append([float(x) for x in v[1:4]])
            q = np.array([float(v[7]), float(v[4]), float(v[5]), float(v[6])])  # TUM qx qy qz qw -> w x y z
        else:
            v = line.split(",")
            t.append(float(v[0]) * 1e-9)
            P.append([float(x) for x in v[1:4]])
            q = np.array([float(x) for x in v[4:8]])  # w x y z
        Q.append(q / np.linalg.norm(q))
    GT_CACHE[seq] = (np.array(t), np.array(P), np.array(Q), gap)
    return GT_CACHE[seq]


def image_span(seq):
    for p in (os.path.join(DATA, "euroc", seq, "mav0", "cam0", "data.csv"),
              os.path.join(DATA, "openloris", "t265", seq, "mav0", "cam0", "data.csv"),
              os.path.join(DATA, "cid_sims", seq, "mav0", "cam0", "data.csv"),
              os.path.join(DATA, "uzhfpv", seq, "mav0", "cam0", "data.csv"),
              os.path.join(DATA, "uzhfpv", "uzh_" + seq, "mav0", "cam0", "data.csv")):
        if os.path.exists(p):
            ts = [float(l.split(",")[0]) * 1e-9 for l in open(p) if l.strip() and not l.startswith("#")]
            return ts[0], ts[-1]
    return None


def read_tum(p):
    t, P, Q = [], [], []
    for line in open(p):
        v = line.split()
        if len(v) != 8 or line.startswith("#"):
            continue
        t.append(float(v[0]))
        P.append([float(x) for x in v[1:4]])
        Q.append(quat_to_R(float(v[7]), float(v[4]), float(v[5]), float(v[6])))
    return np.array(t), np.array(P), np.array(Q)


def slerp(a, b, s):
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        q = (1 - s) * a + s * b
    else:
        th = math.acos(d)
        q = (math.sin((1 - s) * th) * a + math.sin(s * th) * b) / math.sin(th)
    return q / np.linalg.norm(q)


def associate(t, gt):
    """GT pose (position linear, attitude slerp) at each t; mask of valid ones"""
    tg, Pg, Qg, gap = gt
    P = np.full((len(t), 3), np.nan)
    R = np.zeros((len(t), 3, 3))
    ok = np.zeros(len(t), bool)
    for i, x in enumerate(t):
        j = bisect.bisect_left(tg, x)
        if j <= 0 or j >= len(tg) or tg[j] - tg[j - 1] > gap:
            continue
        s = (x - tg[j - 1]) / (tg[j] - tg[j - 1])
        P[i] = Pg[j - 1] + s * (Pg[j] - Pg[j - 1])
        R[i] = quat_to_R(*slerp(Qg[j - 1], Qg[j], s))
        ok[i] = True
    return P, R, ok


def sim3_scale(src, dst):
    """Umeyama scale of src -> dst (rotation free)"""
    A, B = src - src.mean(0), dst - dst.mean(0)
    U, S, Vt = np.linalg.svd(A.T @ B)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    va = np.sum(A ** 2) / len(A)
    return float(np.trace(np.diag(S) @ D) / len(A) / va) if va > 0 else 1.0


def align(src, dst, yaw_only, scale_tol=0.0):
    """(R, s, t, unclamped s): dst ~ s R src + t, s clamped to [1 - scale_tol, 1 + scale_tol].
    The best R does not depend on s > 0 and the error is quadratic in s, so the clamp is exact."""
    ms, md = src.mean(0), dst.mean(0)
    A, B = src - ms, dst - md
    if yaw_only:
        num = np.sum(A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0])
        den = np.sum(A[:, 0] * B[:, 0] + A[:, 1] * B[:, 1])
        th = math.atan2(num, den)
        c, s = math.cos(th), math.sin(th)
        Rm = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    else:
        U, _, Vt = np.linalg.svd(A.T @ B)
        D = np.eye(3)
        D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
        Rm = Vt.T @ D @ U.T
    va = np.sum(A ** 2)
    s_raw = float(np.sum(B * (A @ Rm.T)) / va) if va > 0 else 1.0
    s = min(max(s_raw, 1.0 - scale_tol), 1.0 + scale_tol)
    return Rm, s, md - s * Rm @ ms, s_raw


def pct(v, p):
    return float(np.percentile(v, p)) if len(v) else math.nan


def read_cuts(run_dir):
    """(resets, frame changes)"""
    for name in ("events.log", "vins.log"):
        p = os.path.join(run_dir, name)
        if os.path.exists(p):
            txt = open(p, errors="replace").read()
            return sorted(float(m.group(1)) for m in CUT.finditer(txt)), sorted(float(m.group(1)) for m in FRAME.finditer(txt))
    return [], []


def timing(run_dir):
    """total_ms per frame (and io_ms p50) from timing.csv"""
    p = os.path.join(run_dir, "timing.csv")
    out = dict(frame_ms50=math.nan, frame_ms90=math.nan, frame_msmax=math.nan, kf_ms50=math.nan, kf_ms90=math.nan, n_kf=-1)
    if not os.path.exists(p):
        return out
    tot, kf = [], []
    with open(p) as f:
        for r in csv.DictReader(f):
            if "total_ms" not in r:
                return out
            if not r["total_ms"]:
                continue  # unfinished last row of a run still in progress
            x = float(r["total_ms"])
            tot.append(x)
            # slam runs: a keyframe is a frame that ran local mapping; gt runs: the is_kf marker
            if ("lm_ms" in r and r["lm_ms"] and float(r["lm_ms"]) > 0) or ("lm_ms" not in r and r.get("is_kf") == "1"):
                kf.append(x)
    if tot:
        out.update(frame_ms50=pct(tot, 50), frame_ms90=pct(tot, 90), frame_msmax=max(tot), kf_ms50=pct(kf, 50), kf_ms90=pct(kf, 90), n_kf=len(kf))
    return out


def evaluate(run_dir, seq, dists, traj_name, sim3=False, scale_tol=0.03):
    gt = read_gt(seq)
    tp = os.path.join(run_dir, traj_name)
    if gt is None or not os.path.exists(tp):
        return None
    t, P, Q = read_tum(tp)
    cuts, frames = read_cuts(run_dir)
    out = {"n_reset": len(cuts), "span_s": 0.0, "coverage": 0.0, "ate4": math.nan, "ate6": math.nan, "ate6_se3": math.nan, "scale": math.nan}
    sdr = []
    best_len = 0.0
    out.update(timing(run_dir))
    rpe = {d: ([], []) for d in dists}
    rev = ([], [])
    if len(t) >= 10:
        Pg, Rg, ok = associate(t, gt)
        # a pose stamped at a frame change is already in the new frame: (a, b] would put it in the old segment
        edges = [-math.inf] + sorted(cuts + [f - 1e-6 for f in frames]) + [math.inf]
        sq4 = sq6 = sq6r = 0.0
        n_al = 0
        span = 0.0
        for a, b in zip(edges[:-1], edges[1:]):
            idx = np.where((t > a) & (t <= b) & ok)[0]
            if len(idx) < 10 or t[idx[-1]] - t[idx[0]] < 5.0:
                continue
            span += t[idx[-1]] - t[idx[0]]
            if sim3:
                sc = sim3_scale(P[idx], Pg[idx])
                if t[idx[-1]] - t[idx[0]] > best_len:
                    best_len, out["scale"] = t[idx[-1]] - t[idx[0]], sc
                c = P[idx].mean(0)
                P[idx] = c + sc * (P[idx] - c)
            for yaw_only in (True, False):
                Rm, s, tm, s_raw = align(P[idx], Pg[idx], yaw_only, scale_tol)
                e2 = np.sum((s * P[idx] @ Rm.T + tm - Pg[idx]) ** 2, 1).sum()
                if yaw_only:
                    sq4 += e2
                else:
                    sq6 += e2
                    Rm, _, tm, _ = align(P[idx], Pg[idx], False)
                    sq6r += np.sum((P[idx] @ Rm.T + tm - Pg[idx]) ** 2, 1).sum()
                    if not sim3 and t[idx[-1]] - t[idx[0]] > best_len:
                        best_len, out["scale"] = t[idx[-1]] - t[idx[0]], s_raw
            n_al += len(idx)
            seg = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(Pg[idx], axis=0), axis=1))])
            if sim3:  # scale drift over 10 m GT windows
                est = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P[idx], axis=0), axis=1))])
                k0 = 0
                for x0 in np.arange(0.0, seg[-1] - 10.0, 1.0):
                    while seg[k0] < x0:
                        k0 += 1
                    k1 = int(np.searchsorted(seg, x0 + 10.0))
                    if k1 >= len(seg):
                        break
                    sdr.append(100.0 * abs((est[k1] - est[k0]) / (seg[k1] - seg[k0]) - 1.0))
            # revisit pairs
            last = -1e9
            for jj in range(len(idx)):
                j = idx[jj]
                if t[j] - last < 1.0:
                    continue
                em = (t[idx[:jj]] < t[j] - 10.0) & (seg[:jj] < seg[jj] - 5.0)
                early = idx[:jj][em]
                if len(early) == 0:
                    continue
                d = np.linalg.norm(Pg[early] - Pg[j], axis=1)
                fwd = np.einsum("nij,i->nj", Rg[early], Rg[j][:, 2])[:, 2]
                cand = np.where((d < 1.0) & (fwd > math.cos(math.radians(30))))[0]
                if len(cand) == 0:
                    continue
                i = early[cand[np.argmin(d[cand])]]
                last = t[j]
                Rgr = Rg[i].T @ Rg[j]
                pgr = Rg[i].T @ (Pg[j] - Pg[i])
                pe = Q[i].T @ (P[j] - P[i])
                rev[0].append(float(np.linalg.norm(pe - pgr)))
                rev[1].append(rot_deg(Rgr.T @ (Q[i].T @ Q[j])))
            # RPE over D m of GT path
            for dd in dists:
                j = 0
                for k in range(len(idx)):
                    if j <= k:
                        j = k + 1
                    while j < len(idx) and seg[j] - seg[k] < dd:
                        j += 1
                    if j >= len(idx):
                        break
                    i0, i1 = idx[k], idx[j]
                    Re = Q[i0].T @ Q[i1]
                    pe = Q[i0].T @ (P[i1] - P[i0])
                    Rgr = Rg[i0].T @ Rg[i1]
                    pgr = Rg[i0].T @ (Pg[i1] - Pg[i0])
                    pt = Rgr.T @ (pe - pgr)
                    rpe[dd][0].append(100.0 * float(np.linalg.norm(pt)) / (seg[j] - seg[k]))
                    rpe[dd][1].append(rot_deg(Rgr.T @ Re))
        if n_al:
            out.update(ate4=math.sqrt(sq4 / n_al), ate6=math.sqrt(sq6 / n_al), ate6_se3=math.sqrt(sq6r / n_al))
        out["span_s"] = span
        if seq in CONCAT_SEQS:
            tot = 0.0
            for sub in CONCAT_SEQS[seq]:
                sp_s = image_span(sub)
                gt_s = read_gt(sub)
                if sp_s and gt_s:
                    g0, g1 = max(sp_s[0], gt_s[0][0]), min(sp_s[1], gt_s[0][-1])
                    if g1 > g0:
                        tot += g1 - g0
            if tot > 0:
                out["coverage"] = span / tot
        else:
            sp = image_span(seq)
            if sp:
                g0, g1 = max(sp[0], gt[0][0]), min(sp[1], gt[0][-1])
                out["coverage"] = span / (g1 - g0) if g1 > g0 else math.nan
    out.update(sdrift50=pct(sdr, 50), sdrift90=pct(sdr, 90))
    out.update(rev_t50=pct(rev[0], 50), rev_t90=pct(rev[0], 90), rev_r50=pct(rev[1], 50), rev_r90=pct(rev[1], 90), rev_n=len(rev[0]))
    for dd in dists:
        out[f"rpe{dd:g}_t50"] = pct(rpe[dd][0], 50)
        out[f"rpe{dd:g}_t90"] = pct(rpe[dd][0], 90)
        out[f"rpe{dd:g}_r50"] = pct(rpe[dd][1], 50)
        out[f"rpe{dd:g}_r90"] = pct(rpe[dd][1], 90)
        out[f"rpe{dd:g}_n"] = len(rpe[dd][0])
    return out


def keys_for(dists):
    return (["name", "sequence", "n_reset", "coverage", "span_s"]
            + [f"rpe{d:g}_{k}" for d in dists for k in ("t50", "t90", "r50", "r90", "n")]
            + ["ate6", "ate4", "ate6_se3", "rev_t50", "rev_t90", "rev_r50", "rev_r90", "rev_n",
               "scale", "sdrift50", "sdrift90", "frame_ms50", "frame_ms90", "frame_msmax", "kf_ms50", "kf_ms90", "n_kf"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", required=True)
    ap.add_argument("--names", default=".*", help="regex on the run name")
    ap.add_argument("--traj", default="traj.txt")
    ap.add_argument("--dist", default="1,5,10")
    ap.add_argument("--csv")
    ap.add_argument("--sim3", action="store_true", help="scale-free metrics (monocular without IMU)")
    ap.add_argument("--scale_tol", type=float, default=0.03,
                    help="global scale error forgiven by ate6/ate4 (fraction; 0 = plain SE3 / 4-DoF)")
    a = ap.parse_args()
    dists = [float(x) for x in a.dist.split(",")]
    rows = []
    for dirpath, _, files in sorted(os.walk(a.root)):
        if a.traj not in files:
            continue
        rel = os.path.relpath(dirpath, a.root)
        name, seq = os.path.dirname(rel), os.path.basename(rel)
        if not name or not re.fullmatch(a.names, name):
            continue
        r = evaluate(dirpath, seq, dists, a.traj, a.sim3, a.scale_tol)
        if r:
            r.update(name=name, sequence=seq)
            rows.append(r)
    rows.sort(key=lambda r: (r["name"], r["sequence"]))
    keys = keys_for(dists)
    if a.csv:
        os.makedirs(os.path.dirname(os.path.abspath(a.csv)), exist_ok=True)
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            for r in rows:
                w.writerow({k: (round(r[k], 5) if isinstance(r[k], float) else r[k]) for k in keys})
    print("run | seq | reset | cov | " + " | ".join(f"rpe{d:g} t50 % / r50 deg" for d in dists)
          + f" | ate6 (scale ±{100 * a.scale_tol:g}%) | ate4 | ate6_se3 | scale | rev t50/t90 m | frame ms p50")
    for r in rows:
        print(f"{r['name']} | {r['sequence']} | {r['n_reset']} | {r['coverage']:.2f} | "
              + " | ".join(f"{r[f'rpe{d:g}_t50']:.2f} / {r[f'rpe{d:g}_r50']:.2f}" for d in dists)
              + f" | {r['ate6']:.3f} | {r['ate4']:.3f} | {r['ate6_se3']:.3f} | {r['scale']:.3f}"
              + f" | {r['rev_t50']:.3f}/{r['rev_t90']:.3f} n{r['rev_n']} | {r['frame_ms50']:.2f}"
              + (f" | s {r['scale']:.3f} drift {r['sdrift50']:.1f}/{r['sdrift90']:.1f}%" if a.sim3 else ""))


if __name__ == "__main__":
    main()
