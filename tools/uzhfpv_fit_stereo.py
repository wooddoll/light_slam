#!/usr/bin/env python3
"""Refit the UZH-FPV left-right rotation (cam1 extrinsic) per sequence and write it into calib.yaml.

The Kalibr cam1 rotation shipped with UZH-FPV (OpenVINS config/uzhfpv_indoor) is off by 0.3-0.4 deg
about the camera y axis, and the needed value changes between flights: the stereo disparity is
1.4-2.1 px too large at every depth (build_base_src/uzh_depth_check.py, docs/datasets.md 4b). Every
method that reads calib.yaml gets the corrected value.

Reference 3D points: left-image corners tracked over dt (0.1 s) and triangulated with the GT motion
(Leica-based OpenVINS GT, camera clock) and T_imu_cam0. The cam1 rotation (3 DoF; baseline vector
kept from Kalibr) is fitted to the left->right LK observations of those points by robust least
squares on the cam1 reprojection error. Frames on even seconds fit, odd seconds validate.

    uzhfpv_fit_stereo.py ~/Workspace/vio_data/uzhfpv/uzh_indoor_forward_9 [--dry-run]

The first run keeps the Kalibr file as calib_kalibr.yaml; later runs always start from it.
"""
import argparse
import re
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot, Slerp


def read_T(txt, key):
    return np.array([float(x) for x in re.findall(r"[-+]?\d+\.\d+(?:[eE][-+]?\d+)?", txt[txt.index(key):])][:16]).reshape(4, 4)


def read_cam(txt, i):
    s = txt[txt.index(f"\ncam{i}:"):]
    vec = lambda k: [float(x) for x in re.search(k + r":\s*\[([^\]]*)\]", s).group(1).split(",")]
    K = vec("intrinsics")
    return dict(K=np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1.0]]), D=np.array(vec("distortion")[:4]).reshape(4, 1),
                T=read_T(s, f"T_imu_cam{i}"))


def undist(c, p):
    return cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2).astype(np.float64), c["K"], c["D"]).reshape(-1, 2)


def lk(a, b, p):
    kw = dict(winSize=(21, 21), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    q, s1, _ = cv2.calcOpticalFlowPyrLK(a, b, p, None, **kw)
    r, s2, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None, **kw)
    return q, (s1[:, 0] == 1) & (s2[:, 0] == 1) & (np.linalg.norm(r - p, axis=2)[:, 0] < 0.5)


def tri(x1, x2, T21):
    """Midpoint triangulation; returns points in frame 1 (nan if behind)."""
    R, t = T21[:3, :3], T21[:3, 3]
    out = np.full((len(x1), 3), np.nan)
    for i, (a, b) in enumerate(zip(x1, x2)):
        f1, f2 = np.r_[a, 1.0], np.r_[b, 1.0]
        s, *_ = np.linalg.lstsq(np.c_[R @ f1, -f2], -t, rcond=None)
        if s[0] > 0 and s[1] > 0:
            out[i] = s[0] * f1
    return out


def collect(seq, cams, dt, step):
    g = np.loadtxt(Path(seq, "gt_imu.csv"), delimiter=",", comments="#")
    tg = g[:, 0] * 1e-9
    sl = Slerp(tg, Rot.from_quat(np.c_[g[:, 5:8], g[:, 4]]))

    def T_w_c0(t):
        T = np.eye(4)
        T[:3, :3] = sl([t]).as_matrix()[0]
        T[:3, 3] = [np.interp(t, tg, g[:, 1 + a]) for a in range(3)]
        return T @ cams[0]["T"]

    rows = [l.split(",") for l in open(Path(seq, "mav0/cam0/data.csv")) if not l.startswith("#")]
    ts = np.array([int(r[0]) * 1e-9 for r in rows])
    names = [r[1].strip() for r in rows]
    img = lambda i, k: cv2.imread(str(Path(seq, f"mav0/cam{i}/data", names[k])), cv2.IMREAD_GRAYSCALE)
    X, xr, fold = [], [], []
    t = tg[0] + 1.0
    while t < tg[-1] - 1.0:
        k = int(np.searchsorted(ts, t))
        k2 = int(np.searchsorted(ts, ts[k] + dt))
        L, Rt, L2 = img(0, k), img(1, k), img(0, k2)
        ok = np.zeros(0, bool)
        if L is not None and Rt is not None and L2 is not None:
            p = cv2.goodFeaturesToTrack(L, 400, 0.01, 12)
            if p is not None:
                p = p.astype(np.float32)
                qr, okr = lk(L, Rt, p)
                q2, ok2 = lk(L, L2, p)
                ok = okr & ok2
        if ok.sum() >= 5:
            T20 = np.linalg.inv(T_w_c0(ts[k2])) @ T_w_c0(ts[k])
            base = np.linalg.norm(T20[:3, 3])
            P = tri(undist(cams[0], p[ok]), undist(cams[0], q2[ok]), T20)
            m = np.isfinite(P[:, 2]) & (P[:, 2] > 0.7) & (P[:, 2] < 12) & (P[:, 2] < 25 * base)
            if m.sum() >= 5:
                X.append(P[m]); xr.append(undist(cams[1], qr[ok][m])); fold += [int(t - tg[0]) % 2] * int(m.sum())
        t += step
    return np.vstack(X), np.vstack(xr), np.array(fold)


def residual(rv, R0, tvec, X, xr, f):
    Y = (Rot.from_rotvec(rv).as_matrix() @ R0 @ X.T).T + tvec
    return (f * (Y[:, :2] / Y[:, 2:3] - xr)).ravel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("seq")
    ap.add_argument("--dt", type=float, default=0.1)
    ap.add_argument("--step", type=float, default=0.5)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    seq = Path(a.seq)
    orig = seq / "calib_kalibr.yaml"
    if not orig.exists():
        orig.write_text((seq / "calib.yaml").read_text())
    txt = orig.read_text()
    cams = [read_cam(txt, 0), read_cam(txt, 1)]
    T10 = np.linalg.inv(cams[1]["T"]) @ cams[0]["T"]
    R0, tvec = T10[:3, :3], T10[:3, 3]
    f = cams[1]["K"][0, 0]
    X, xr, fold = collect(seq, cams, a.dt, a.step)
    fit, val = fold == 0, fold == 1
    sol = least_squares(residual, np.zeros(3), args=(R0, tvec, X[fit], xr[fit], f), loss="soft_l1", f_scale=1.0)
    rv = sol.x

    def stats(r, m):
        e = r.reshape(-1, 2)
        return f"dx p50 {np.median(e[m, 0]):+.2f} px, |e| p50 {np.median(np.linalg.norm(e[m], axis=1)):.2f} px"

    r_old, r_new = residual(np.zeros(3), R0, tvec, X, xr, f), residual(rv, R0, tvec, X, xr, f)
    print(f"{seq.name}: points fit {fit.sum()} / validate {val.sum()}")
    print(f"  cam1 rotation change (cam1 axes) {np.degrees(rv).round(3)} deg")
    print(f"  validate Kalibr: {stats(r_old, val)}")
    print(f"  validate refit : {stats(r_new, val)}")
    if a.dry_run:
        return
    R1n = Rot.from_rotvec(rv).as_matrix() @ R0
    T10n = np.eye(4)
    T10n[:3, :3], T10n[:3, 3] = R1n, tvec
    T1n = cams[0]["T"] @ np.linalg.inv(T10n)
    i = txt.index("T_imu_cam1: [")
    j = txt.index("]]", i) + 2
    new = "T_imu_cam1: [\n" + ",\n".join("    [" + ", ".join(f"{x:.9f}" for x in r) + "]" for r in T1n) + "]"
    note = (f"# cam1 rotation refit by tools/uzhfpv_fit_stereo.py (GT temporal triangulation): "
            f"{np.degrees(rv).round(3).tolist()} deg about cam1 x y z; Kalibr original in calib_kalibr.yaml\n")
    (seq / "calib.yaml").write_text(note + txt[:i] + new + txt[j:])
    print(f"  wrote {seq / 'calib.yaml'}")


if __name__ == "__main__":
    main()
