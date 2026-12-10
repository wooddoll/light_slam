#!/usr/bin/env python3
"""Revisit matching recall on real maps (M4 start gate, TODO M4 / M2 check 4).

    revisit_recall.py RUN_DIR [RUN_DIR ...] [--min-inl 20] [--max-pairs 400] [--seed 1]

Needs runs made with --set diag.map_dump=1 (map_dump.csv: camera header, keyframes with T_cw,
keypoints in undistorted pixels with BRIEF descriptors and point ids, points with their K <= 4
descriptors; one block per map, written at every reset and at the end). Runs in the container
(OpenCV): docker/run.sh "python3 tools/revisit_recall.py results/runs/NAME/*"

Revisit pairs (keyframe i older, keyframe j newer):
  - GT camera centres within --dist m (default 1.0), >= 10 s apart
  - optical-axis angle bins: 0-30, 30-60, 60-90, 90-180 deg
  - "same map" (i and j in the same map: loop closure) or "other map" (i in an earlier map that
    was dropped by a reset: relocalization / submap merge)
  - only maps after their visual-inertial alignment ("frame change at" in events.log), so the
    map is metric and the PnP translation can be checked against the GT
  - every j keeps at most one i per (bin, same/other), the nearest; --max-pairs per run and bin
Matching (the matcher's rule): every keypoint of j against the points seen by keyframe i, distance
= min Hamming over the point's descriptors, accepted when <= 50 and best < 0.8 x second.
Verification: cv2.solvePnPRansac (reprojection 4 px, 200 iterations) on those matches; a pair is
recalled when the PnP has >= --min-inl inliers and its relative pose to keyframe i agrees with
the GT relative camera pose within 0.3 m and 5 deg (the M4 false-accept rule, dev_plan M4).
Printed per bin: pairs, recall %, median matches, median inliers, wrong PnP (>= min-inl inliers
but outside 0.3 m / 5 deg: a false accept candidate the M4 gates must stop).
"""
import argparse
import os
import random
import re
import sys
from collections import defaultdict

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402

BINS = [(0, 30), (30, 60), (60, 90), (90, 181)]
POP = np.array([bin(i).count("1") for i in range(256)], np.uint8)


def quat_R(x, y, z, w):
    return ev.quat_to_R(w, x, y, z)


def load_dump(path):
    cam, kfs, feats, pts = None, {}, defaultdict(list), {}
    for line in open(path):
        v = line.rstrip("\n").split(",")
        if v[0] == "C":
            f = [float(x) for x in v[1:]]
            cam = {"K": np.array([[f[0], 0, f[2]], [0, f[1], f[3]], [0, 0, 1]]),
                   "T_bc": (quat_R(*f[7:11]), np.array(f[4:7]))}
        elif v[0] == "K":
            m, k = int(v[1]), int(v[2])
            f = [float(x) for x in v[3:]]
            kfs[(m, k)] = {"t": f[0], "R": quat_R(*f[4:8]), "p": np.array(f[1:4]), "map": m}
        elif v[0] == "F":
            m, k = int(v[1]), int(v[2])
            feats[(m, k)].append((float(v[4]), float(v[5]), int(v[7]), bytes.fromhex(v[8])))
        elif v[0] == "P":
            m, pid = int(v[1]), int(v[2])
            pts[(m, pid)] = (np.array([float(x) for x in v[3:6]]), [bytes.fromhex(h) for h in v[6].split(";") if h])
    return cam, kfs, feats, pts


def vi_maps(run_dir):
    """map index -> time of its first world frame change (vi init)"""
    out, m = {}, 0
    for line in open(os.path.join(run_dir, "events.log")):
        if line.startswith("reset at"):
            m += 1
        elif line.startswith("frame change at") and m not in out:
            out[m] = float(re.match(r"frame change at ([0-9.]+)", line).group(1))
    return out


def hamming(a, b):  # a (n,32), b (m,32) uint8 -> (n,m)
    return POP[np.bitwise_xor(a[:, None, :], b[None, :, :])].sum(axis=2, dtype=np.int32)


def match(fj, i_pts):
    if not fj or not i_pts:
        return [], []
    Dj = np.frombuffer(b"".join(f[3] for f in fj), np.uint8).reshape(-1, 32)
    rows, owner = [], []
    for n, (_, descs) in enumerate(i_pts):
        for d in descs:
            rows.append(d)
            owner.append(n)
    Di = np.frombuffer(b"".join(rows), np.uint8).reshape(-1, 32)
    owner = np.array(owner)
    H = hamming(Dj, Di)
    # per point: min over its descriptors
    Hp = np.full((len(fj), len(i_pts)), 256, np.int32)
    np.minimum.at(Hp.T, owner, H.T)
    order = np.argsort(Hp, axis=1)
    best = Hp[np.arange(len(fj)), order[:, 0]]
    second = Hp[np.arange(len(fj)), order[:, 1]] if Hp.shape[1] > 1 else np.full(len(fj), 256)
    ok = (best <= 50) & (best < 0.8 * second)
    used, X, u = set(), [], []
    for a in np.flatnonzero(ok)[np.argsort(best[ok])]:
        b = order[a, 0]
        if b in used:
            continue
        used.add(b)
        X.append(i_pts[b][0])
        u.append(fj[a][:2])
    return X, u


def rel_err(Ta, Tb):  # relative pose errors (m, deg) between two 4x4
    E = np.linalg.inv(Ta) @ Tb
    return np.linalg.norm(E[:3, 3]), ev.rot_deg(E[:3, :3])


def T(R, p):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, p
    return M


def run(run_dir, a):
    seq = os.path.basename(run_dir.rstrip("/"))
    path = os.path.join(run_dir, "map_dump.csv")
    if not os.path.exists(path):
        print(f"{seq}: no map_dump.csv (run with --set diag.map_dump=1)")
        return []
    cam, kfs, feats, pts = load_dump(path)
    gt = ev.read_gt(seq)
    vi = vi_maps(run_dir)
    keys = sorted(kfs, key=lambda k: kfs[k]["t"])
    keys = [k for k in keys if k[0] in vi and kfs[k]["t"] >= vi[k[0]]]
    if gt is None or len(keys) < 2:
        return []
    t = np.array([kfs[k]["t"] for k in keys])
    Pg, Rg, ok = ev.associate(t, gt)
    Rbc, tbc = cam["T_bc"]
    Twc = [T(Rg[n], Pg[n]) @ T(Rbc, tbc) if ok[n] else None for n in range(len(keys))]
    rng = random.Random(a.seed)
    cand = defaultdict(list)  # (bin, same) -> [(j, i)]
    for j in range(len(keys)):
        if Twc[j] is None:
            continue
        best = {}
        for i in range(j):
            if Twc[i] is None or t[j] - t[i] < 10:
                continue
            d = np.linalg.norm(Twc[j][:3, 3] - Twc[i][:3, 3])
            if d > a.dist:
                continue
            ang = np.degrees(np.arccos(np.clip(Twc[j][:3, 2] @ Twc[i][:3, 2], -1, 1)))
            b = next(n for n, (lo, hi) in enumerate(BINS) if lo <= ang < hi)
            same = keys[i][0] == keys[j][0]
            if (b, same) not in best or d < best[(b, same)][0]:
                best[(b, same)] = (d, i)
        for key, (_, i) in best.items():
            cand[key].append((j, i))
    res = []
    for key, prs in cand.items():
        if len(prs) > a.max_pairs:
            prs = rng.sample(prs, a.max_pairs)
        for j, i in prs:
            ki, kj = keys[i], keys[j]
            i_pts = []
            for f in feats[ki]:
                if f[2] >= 0 and (ki[0], f[2]) in pts:
                    i_pts.append(pts[(ki[0], f[2])])
            X, u = match(feats[kj], i_pts)
            n_inl, recalled, wrong = 0, False, False
            if len(X) >= 6:
                okp, rv, tv, inl = cv2.solvePnPRansac(np.array(X, np.float64), np.array(u, np.float64), cam["K"], None,
                                                      iterationsCount=200, reprojectionError=4.0, flags=cv2.SOLVEPNP_EPNP)
                if okp and inl is not None:
                    n_inl = len(inl)
                    if n_inl >= a.min_inl:
                        Rj, _ = cv2.Rodrigues(rv)
                        Tcw_j = T(Rj, tv.ravel())
                        Tcw_i = T(kfs[ki]["R"], kfs[ki]["p"])
                        est = Tcw_i @ np.linalg.inv(Tcw_j)  # camera j in camera i
                        g = np.linalg.inv(Twc[i]) @ Twc[j]
                        et, er = rel_err(est, g)
                        recalled = et < 0.3 and er < 5.0
                        wrong = not recalled
            res.append((seq, key[0], key[1], len(X), n_inl, recalled, wrong))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--min-inl", type=int, default=20)
    ap.add_argument("--max-pairs", type=int, default=400)
    ap.add_argument("--dist", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    allr = []
    for d in a.runs:
        r = run(d, a)
        allr += r
        print(f"{os.path.basename(d.rstrip('/'))}: {len(r)} pairs", file=sys.stderr)
    print("| maps | view angle | pairs | recall % | matches p50 | PnP inliers p50 | wrong PnP |")
    print("|---|---|---|---|---|---|---|")
    for same in (True, False):
        for b, (lo, hi) in enumerate(BINS):
            rs = [x for x in allr if x[1] == b and x[2] == same]
            if not rs:
                continue
            m = np.median([x[3] for x in rs])
            inl = np.median([x[4] for x in rs])
            print(f"| {'same' if same else 'other'} | {lo}-{min(hi, 180)} | {len(rs)} | {100 * np.mean([x[5] for x in rs]):.1f} | "
                  f"{m:.0f} | {inl:.0f} | {sum(x[6] for x in rs)} |")


if __name__ == "__main__":
    main()
