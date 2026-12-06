#!/usr/bin/env python3
"""Position overlap of KF ORB keypoints and KLT (GFTT) corners (M2 feature-design ablation, step 1).

  feat_overlap.py [--seqs MH_01_easy ...] [--step 20] [--klt 150 300] [--mindist 20]

For sampled cam0 images of each EuRoC sequence it detects
  ORB : the same detector as slam/orb_features.cpp (FAST th 20 -> 7 retry, Harris score,
        8 levels x 1.2, 40 px bucketing, 1000 points); coordinates are level-0 pixels.
  GFTT: cv2.goodFeaturesToTrack(N, quality 0.01, minDistance), the planned KLT detector.
and reports, per GFTT budget N:
  hit@r     share of GFTT corners with an ORB keypoint within r px (any octave)
  oct0@r    same, counting only octave-0 ORB keypoints
  chance@r  share of uniformly random points with an ORB keypoint within r px (density control)
  orb_cov@3 share of ORB keypoints with a GFTT corner within 3 px
If hit@2-3 is high (well above chance), the two detectors pick the same image locations and a
unified detector (design b) loses little; dev_plan M2 then prefers (b) by principle 2.
"""
import argparse
import glob
import math
import os

import cv2
import numpy as np

DATA = os.environ.get("LS_DATA", os.path.expanduser("~/Workspace/vio_data"))
SEQS = ["MH_01_easy", "MH_03_medium", "MH_05_difficult", "V1_01_easy", "V1_02_medium", "V1_03_difficult",
        "V2_01_easy", "V2_02_medium", "V2_03_difficult"]
RADII = [1, 2, 3, 5]


def orb_detect(img, n=1000, scale=1.2, levels=8, fast_th=20, fast_min=7, cell=40):
    cand = []
    for th in (fast_th, fast_min):
        orb = cv2.ORB_create(2 * n, scale, levels, 19, 0, 2, cv2.ORB_HARRIS_SCORE, 31, th)
        cand = orb.detect(img, None)
        if len(cand) >= n or th == fast_min:
            break
    cand = sorted(cand, key=lambda k: -k.response)  # sorted() is stable like std::stable_sort
    cw, ch = (img.shape[1] + cell - 1) // cell, (img.shape[0] + cell - 1) // cell
    cap = max(2, math.ceil(2.0 * n / (cw * ch)))
    cnt = np.zeros(cw * ch, int)
    keep, rest = [], []
    for k in cand:
        c = min(cw - 1, int(k.pt[0] / cell)) + cw * min(ch - 1, int(k.pt[1] / cell))
        if cnt[c] < cap:
            cnt[c] += 1
            keep.append(k)
        else:
            rest.append(k)
        if len(keep) >= n:
            break
    keep += rest[:max(0, n - len(keep))]
    return (np.array([k.pt for k in keep], float), np.array([k.octave for k in keep], int),
            np.array([k.angle for k in keep], float))


def nearest(a, b):
    """distance from each row of a to its nearest row of b"""
    if len(a) == 0 or len(b) == 0:
        return np.full(len(a), np.inf)
    d = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2)
    return d.min(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seqs", nargs="+", default=SEQS)
    ap.add_argument("--step", type=int, default=20, help="use every N-th image")
    ap.add_argument("--klt", type=int, nargs="+", default=[150, 300])
    ap.add_argument("--mindist", type=float, default=20)
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    tot = {}
    hdr = ("| seq | N | images | GFTT/img | " + " | ".join(f"hit@{r}" for r in RADII) + " | oct0@2 | oct0@3 | "
           + " | ".join(f"chance@{r}" for r in (2, 3)) + " | orb_cov@3 |")
    print(hdr)
    print("|" + "---|" * (hdr.count("|") - 1))
    for seq in a.seqs:
        files = sorted(glob.glob(os.path.join(DATA, "euroc", seq, "mav0", "cam0", "data", "*.png")))[::a.step]
        acc = {n: dict(img=0, g=0, hit={r: 0 for r in RADII}, o0={2: 0, 3: 0}, ch={2: 0, 3: 0}, rnd=0,
                       oc=0, on=0) for n in a.klt}
        for f in files:
            img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            P, O, _ = orb_detect(img)
            P0 = P[O == 0]
            rnd = rng.uniform([0, 0], [img.shape[1], img.shape[0]], (500, 2))
            dr = nearest(rnd, P)
            for n in a.klt:
                g = cv2.goodFeaturesToTrack(img, n, 0.01, a.mindist)
                G = g.reshape(-1, 2).astype(float) if g is not None else np.zeros((0, 2))
                s = acc[n]
                s["img"] += 1
                s["g"] += len(G)
                d = nearest(G, P)
                d0 = nearest(G, P0)
                for r in RADII:
                    s["hit"][r] += int((d <= r).sum())
                for r in (2, 3):
                    s["o0"][r] += int((d0 <= r).sum())
                    s["ch"][r] += int((dr <= r).sum())
                s["rnd"] += len(rnd)
                s["oc"] += int((nearest(P, G) <= 3).sum())
                s["on"] += len(P)
        for n in a.klt:
            s = acc[n]
            t = tot.setdefault(n, dict(img=0, g=0, hit={r: 0 for r in RADII}, o0={2: 0, 3: 0}, ch={2: 0, 3: 0},
                                       rnd=0, oc=0, on=0))
            for k in ("img", "g", "rnd", "oc", "on"):
                t[k] += s[k]
            for k in ("hit", "o0", "ch"):
                for r in s[k]:
                    t[k][r] += s[k][r]
            print(row(seq, n, s))
    for n in a.klt:
        print(row("**all**", n, tot[n]))


def row(seq, n, s):
    g = max(1, s["g"])
    return (f"| {seq} | {n} | {s['img']} | {s['g'] / max(1, s['img']):.0f} | "
            + " | ".join(f"{100 * s['hit'][r] / g:.0f}%" for r in RADII)
            + f" | {100 * s['o0'][2] / g:.0f}% | {100 * s['o0'][3] / g:.0f}% | "
            + " | ".join(f"{100 * s['ch'][r] / max(1, s['rnd']):.0f}%" for r in (2, 3))
            + f" | {100 * s['oc'] / max(1, s['on']):.0f}% |")


if __name__ == "__main__":
    main()
