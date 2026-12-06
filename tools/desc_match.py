#!/usr/bin/env python3
"""Offline matching quality of feature designs (M2 feature-design ablation, step 2).

  desc_match.py [--seqs ...] [--gaps 5 10 20 40] [--step 40] [--revisits 30]

Designs (all with 256-bit ORB/BRIEF descriptors from cv2.ORB.compute):
  orb    : slam/orb_features.cpp detector (1000 points, 8 levels), oriented descriptors (M1 as is)
  orb300 : the same detector with a 300-point budget (same count as g300)
  orb_up : orb points, angle forced to 0 (upright), shows what rotation invariance buys
  g300   : GFTT 300 (minDistance 20) + upright BRIEF at level 0 only
  g300m3 : GFTT 300 + upright BRIEF at levels 0, 1, 2 (multi-descriptor slots, distance = min over
           slot pairs), design (b) of dev_plan M2
  g600m3 : GFTT 600 (minDistance 10) + upright BRIEF at levels 0, 1, 2
  f600m3 : as g600m3, but corners are FAST candidates (threshold 10) ranked by the Shi-Tomasi score
           at the candidate only (no full-image eigenvalue image), same greedy minimum distance

Matching: brute-force Hamming, mutual nearest neighbour, distance <= 50, ratio 0.8.
Pairs:
  seq g  : image i and i+g (EuRoC cam0 20 Hz), every --step images.
  revisit: GT pairs more than 20 s apart, camera centres < 0.7 m, optical axes < 25 deg.
A match is correct when its Sampson distance to the GT epipolar geometry is < 3 px (GT time
alignment limits this, see depth_check.py); both designs are judged by the same rule.
Columns: matches per pair, correct per pair, precision. Correct per pair is the number that
matters for pose (KF matching inliers, revisit recall).
Caveat: EuRoC is a hand-held / MAV set with roll; a robot vacuum has near-zero roll, so upright
designs are at a disadvantage here, not an advantage.
"""
import argparse
import glob
import os
import re
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import depth_check as dc  # noqa: E402
import eval as ev  # noqa: E402
from feat_overlap import orb_detect  # noqa: E402

SEQS = ["MH_01_easy", "MH_03_medium", "MH_05_difficult", "V1_01_easy", "V1_02_medium", "V1_03_difficult",
        "V2_01_easy", "V2_02_medium", "V2_03_difficult"]
DESIGNS = ["orb", "orb_up", "orb300", "g300", "g300m3", "g600m3", "f600m3"]
ORB = cv2.ORB_create(1000, 1.2, 8, 19, 0, 2, cv2.ORB_HARRIS_SCORE, 31, 20)
SCALE = 1.2


def read_cam(seq):
    txt = open(os.path.join(ev.DATA, "euroc", seq, "mav0", "cam0", "sensor.yaml")).read()
    k = [float(v) for v in re.search(r"intrinsics:\s*\[([^\]]*)\]", txt).group(1).split(",")]
    d = [float(v) for v in re.search(r"distortion_coefficients:\s*\[([^\]]*)\]", txt).group(1).split(",")]
    K = np.array([[k[0], 0, k[2]], [0, k[1], k[3]], [0, 0, 1]])
    return K, np.array(d)


def compute(img, pts, octaves, angles):
    """descriptors at given level-0 points; returns (kept index, desc) since compute drops border points"""
    kps = []
    for i, (p, o, a) in enumerate(zip(pts, octaves, angles)):
        k = cv2.KeyPoint(float(p[0]), float(p[1]), 31 * SCALE ** o, float(a), 0, int(o), i)
        kps.append(k)
    kps, desc = ORB.compute(img, kps)
    if desc is None:
        return np.zeros(0, int), np.zeros((0, 32), np.uint8)
    return np.array([k.class_id for k in kps], int), desc


def features(img, design):
    """returns points (n,2) and descriptors (n, slots, 32) with a validity mask (n, slots)"""
    if design.startswith("orb"):
        P, O, A = orb_detect(img, n=300 if design == "orb300" else 1000)
        if design == "orb_up":
            A = np.zeros(len(P))
        idx, D = compute(img, P, O, A)
        return P[idx], D[:, None, :], np.ones((len(idx), 1), bool)
    n, md = (300, 20) if design.startswith("g300") else (600, 10)
    if design.startswith("f"):
        G = fast_shi_tomasi(img, n, md)
    else:
        g = cv2.goodFeaturesToTrack(img, n, 0.01, md)
        G = g.reshape(-1, 2).astype(float) if g is not None else np.zeros((0, 2))
    levels = [0] if not design.endswith("m3") else [0, 1, 2]
    D = np.zeros((len(G), len(levels), 32), np.uint8)
    M = np.zeros((len(G), len(levels)), bool)
    for j, lv in enumerate(levels):
        idx, d = compute(img, G, np.full(len(G), lv), np.zeros(len(G)))
        D[idx, j] = d
        M[idx, j] = True
    keep = M[:, 0]  # level 0 must exist
    return G[keep], D[keep], M[keep]


FAST = cv2.FastFeatureDetector_create(10, True)


def fast_shi_tomasi(img, n, md, block=3):
    """FAST candidates scored by the minimum eigenvalue of the gradient matrix over a block x block
    window at the candidate (Sobel 3x3), greedy selection with minimum distance md"""
    kp = FAST.detect(img, None)
    if not kp:
        return np.zeros((0, 2))
    P = np.array([k.pt for k in kp]).round().astype(int)
    h, w = img.shape
    r = block // 2 + 1
    P = P[(P[:, 0] >= r) & (P[:, 1] >= r) & (P[:, 0] < w - r) & (P[:, 1] < h - r)]
    f = img.astype(np.float32)
    score = np.zeros(len(P))
    for i, (x, y) in enumerate(P):  # offline prototype: per-candidate patch, as a DSP kernel would
        p = f[y - r - 1:y + r + 2, x - r - 1:x + r + 2]
        gx = cv2.Sobel(p, cv2.CV_32F, 1, 0, ksize=3)[1:-1, 1:-1]
        gy = cv2.Sobel(p, cv2.CV_32F, 0, 1, ksize=3)[1:-1, 1:-1]
        c = block // 2
        sl = slice(1 + r - 1 - c, 1 + r - 1 + c + 1)
        a, b, d = (gx[sl, sl] ** 2).sum(), (gx[sl, sl] * gy[sl, sl]).sum(), (gy[sl, sl] ** 2).sum()
        score[i] = 0.5 * (a + d) - np.sqrt(0.25 * (a - d) ** 2 + b * b)
    order = np.argsort(-score, kind="stable")
    cell = md
    grid = {}
    out = []
    for i in order:
        x, y = P[i]
        cx, cy = int(x // cell), int(y // cell)
        ok = True
        for gx_ in (cx - 1, cx, cx + 1):
            for gy_ in (cy - 1, cy, cy + 1):
                for (qx, qy) in grid.get((gx_, gy_), ()):
                    if (qx - x) ** 2 + (qy - y) ** 2 < md * md:
                        ok = False
                        break
                if not ok:
                    break
            if not ok:
                break
        if ok:
            grid.setdefault((cx, cy), []).append((x, y))
            out.append((x, y))
            if len(out) >= n:
                break
    return np.array(out, float)


POP = np.array([bin(i).count("1") for i in range(256)], np.int32)


def dist_matrix(Da, Ma, Db, Mb):
    """min Hamming distance over valid slot pairs"""
    out = np.full((len(Da), len(Db)), 999, np.int32)
    for i in range(Da.shape[1]):
        for j in range(Db.shape[1]):
            x = POP[np.bitwise_xor(Da[:, i, None, :], Db[None, :, j, :])].sum(2)
            x[~Ma[:, i], :] = 999
            x[:, ~Mb[:, j]] = 999
            out = np.minimum(out, x)
    return out


def match(fa, fb, th=50, ratio=0.8):
    if len(fa[0]) < 2 or len(fb[0]) < 2:
        return np.zeros((0, 2), int)
    d = dist_matrix(fa[1], fa[2], fb[1], fb[2])
    a2b = d.argmin(1)
    b2a = d.argmin(0)
    srt = np.sort(d, 1)
    ok = (b2a[a2b] == np.arange(len(a2b))) & (srt[:, 0] <= th) & (srt[:, 0] < ratio * srt[:, 1])
    ia = np.flatnonzero(ok)
    return np.stack([ia, a2b[ia]], 1)


def sampson_px(xa, xb, T_wa, T_wb, fx):
    """Sampson distance (pixels) of normalized point pairs under GT relative pose"""
    T = np.linalg.inv(T_wb) @ T_wa  # b <- a
    R, t = T[:3, :3], T[:3, 3]
    if np.linalg.norm(t) < 1e-3:
        return np.zeros(len(xa))  # pure rotation: epipolar check undefined, accept all
    tx = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])
    E = tx @ R
    a = np.hstack([xa, np.ones((len(xa), 1))])
    b = np.hstack([xb, np.ones((len(xb), 1))])
    Ea = a @ E.T
    Etb = b @ E
    num = np.sum(b * Ea, 1) ** 2
    den = Ea[:, 0] ** 2 + Ea[:, 1] ** 2 + Etb[:, 0] ** 2 + Etb[:, 1] ** 2
    return np.sqrt(num / np.maximum(den, 1e-18)) * fx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seqs", nargs="+", default=SEQS)
    ap.add_argument("--gaps", type=int, nargs="+", default=[5, 10, 20, 40])
    ap.add_argument("--step", type=int, default=40)
    ap.add_argument("--revisits", type=int, default=30)
    ap.add_argument("--designs", nargs="+", default=DESIGNS)
    ap.add_argument("--px", type=float, default=3.0)
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    stats = {}  # (kind, design) -> [pairs, matches, correct, points]
    for seq in a.seqs:
        K, dist = read_cam(seq)
        cam = dc.GtCam(seq)
        files = sorted(glob.glob(os.path.join(ev.DATA, "euroc", seq, "mav0", "cam0", "data", "*.png")))
        ts = [int(os.path.basename(f)[:-4]) * 1e-9 for f in files]
        cache = {}

        def feat(i, design):
            key = (i, design)
            if key not in cache:
                img = cv2.imread(files[i], cv2.IMREAD_GRAYSCALE)
                P, D, M = features(img, design)
                x = cv2.undistortPoints(P.reshape(-1, 1, 2), K, dist).reshape(-1, 2) if len(P) else P
                cache[key] = ((P, D, M), x)
            return cache[key]

        pairs = []
        for g in a.gaps:
            for i in range(0, len(files) - g, a.step):
                pairs.append((f"seq {g}", i, i + g))
        # revisit pairs from GT
        Tw = [cam.T_wc(t) for t in ts[::5]]
        cand = []
        for ii in range(len(Tw)):
            if Tw[ii] is None:
                continue
            for jj in range(ii + 1, len(Tw)):
                if Tw[jj] is None or ts[5 * jj] - ts[5 * ii] < 20:
                    continue
                if np.linalg.norm(Tw[ii][:3, 3] - Tw[jj][:3, 3]) > 0.7:
                    continue
                c = np.clip(Tw[ii][:3, 2] @ Tw[jj][:3, 2], -1, 1)
                if np.degrees(np.arccos(c)) < 25:
                    cand.append((5 * ii, 5 * jj))
        if cand:
            sel = rng.choice(len(cand), min(a.revisits, len(cand)), replace=False)
            pairs += [("revisit", *cand[k]) for k in sel]
        for kind, i, j in pairs:
            Ta, Tb = cam.T_wc(ts[i]), cam.T_wc(ts[j])
            if Ta is None or Tb is None:
                continue
            for design in a.designs:
                (fa, xa), (fb, xb) = feat(i, design), feat(j, design)
                m = match(fa, fb)
                s = stats.setdefault((kind, design), [0, 0, 0, 0])
                s[0] += 1
                s[3] += len(fa[0])
                if len(m) == 0:
                    continue
                e = sampson_px(xa[m[:, 0]], xb[m[:, 1]], Ta, Tb, K[0, 0])
                s[1] += len(m)
                s[2] += int((e < a.px).sum())
            if len(cache) > 400:
                cache.clear()
        print(f"# {seq}: {len(pairs)} pairs ({sum(p[0] == 'revisit' for p in pairs)} revisit)", file=sys.stderr)
    kinds = [f"seq {g}" for g in a.gaps] + ["revisit"]
    print("| pairs | design | n pairs | points/img | matches/pair | correct/pair | correct per 100 pts | precision |")
    print("|---|---|---|---|---|---|---|---|")
    for k in kinds:
        for d in a.designs:
            s = stats.get((k, d))
            if not s or s[0] == 0:
                continue
            print(f"| {k} | {d} | {s[0]} | {s[3] / s[0]:.0f} | {s[1] / s[0]:.1f} | {s[2] / s[0]:.1f} | "
                  f"{100 * s[2] / max(1, s[3]):.1f} | {100 * s[2] / max(1, s[1]):.0f}% |")


if __name__ == "__main__":
    main()
