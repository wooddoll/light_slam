#!/usr/bin/env python3
"""Needed IMU white-noise inflation from a pose-only GT (vi.ba_acc_k / vi.ba_gyr_k per platform).

tools/imu_check.py needs the GT velocity and biases (EuRoC gt_openvins.csv). OpenLORIS and CID-SIMS
only have poses, so the same question is answered with what every set has, and EuRoC is run
through the same path for the reference:
  - GT resampled to 200 Hz; velocity = central difference of the positions over +-h (default 0.05 s)
  - gyro bias = median(gyro - GT rate); gravity 9.81 along the mean specific force in the GT world
    (a free fit cannot separate g from ba on a level robot); ba by least squares on dv/dt = R (a - ba) + g
  - GT time shift: the one in -20..20 ms (5 ms grid) with the smallest rotation error
  - windows of --dt s every --dt s: the velocity and rotation change from the IMU (biases removed)
    against the GT, per-axis rms error
  - needed k = rms / (density * sqrt(dt)), with the EuRoC datasheet densities the code multiplies
    (acc 2.0e-3, gyro 1.6968e-4): the factor vi.ba_acc_k / vi.ba_gyr_k would need for a 1-sigma
    consistent white-noise model at this dt. The bias-like error grows with dt, so compare sets at
    the same dt (keyframe spacing ~0.5 s).

GT differentiation noise also enters the velocity error: use GT with >= 80 Hz (EuRoC 200, CID-SIMS
84, OpenLORIS office 240 Hz; home/cafe 10-40 Hz are listed but not trusted).

  python3 tools/imu_noise_k.py --seqs "MH_01_easy V1_01_easy cid_office_3 office1-1" [--dt 0.5]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402

ACC_N, GYR_N = 2.0e-3, 1.6968e-4


def quat_R(q):  # w x y z, (n,4) -> (n,3,3)
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], 1)


def hat(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def expm(w):
    a = np.linalg.norm(w)
    K = hat(w / a) if a > 1e-12 else hat(w)
    return np.eye(3) + (np.sin(a) * K + (1 - np.cos(a)) * K @ K if a > 1e-12 else K)


def logm(R):
    c = np.clip(0.5 * (np.trace(R) - 1), -1, 1)
    a = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return 0.5 * v if a < 1e-9 else a / (2 * np.sin(a)) * v


def slerp_R(t, tq, Q):
    """GT rotations at t: normalized linear quaternion interpolation (dense GT)."""
    i = np.clip(np.searchsorted(tq, t) - 1, 0, len(tq) - 2)
    s = ((t - tq[i]) / (tq[i + 1] - tq[i]))[:, None]
    q0, q1 = Q[i], Q[i + 1].copy()
    q1[(q0 * q1).sum(1) < 0] *= -1
    q = (1 - s) * q0 + s * q1
    return quat_R(q / np.linalg.norm(q, axis=1, keepdims=True))


def seq_dir(seq):
    for p in (os.path.join(ev.DATA, "euroc", seq), os.path.join(ev.DATA, "openloris", "t265", seq), os.path.join(ev.DATA, "cid_sims", seq)):
        if os.path.isdir(p):
            return p
    raise SystemExit(f"no data for {seq}")


def run(seq, dt, h, td=0.0):
    tg, Pg, Qg, _ = ev.read_gt(seq)
    tg = tg + td  # GT stamp shift onto the IMU clock
    imu = np.loadtxt(os.path.join(seq_dir(seq), "mav0", "imu0", "data.csv"), delimiter=",", comments="#")
    ti, gyr, acc = imu[:, 0] * 1e-9, imu[:, 1:4], imu[:, 4:7]
    m = (ti > tg[0] + h + 0.1) & (ti < tg[-1] - h - 0.1)
    ti, gyr, acc = ti[m], gyr[m], acc[m]
    gt_hz = 1.0 / np.median(np.diff(tg))
    # GT at the IMU stamps
    P = np.stack([np.interp(ti, tg, Pg[:, k]) for k in range(3)], 1)
    R = slerp_R(ti, tg, Qg)
    Pp = np.stack([np.interp(ti + h, tg, Pg[:, k]) for k in range(3)], 1)
    Pm = np.stack([np.interp(ti - h, tg, Pg[:, k]) for k in range(3)], 1)
    V = (Pp - Pm) / (2 * h)
    dts = np.diff(ti)
    # gyro bias: mean(gyro - GT body rate)
    w_gt = np.array([logm(R[k].T @ R[k + 1]) / dts[k] for k in range(len(ti) - 1)])
    bg = np.median(gyr[:-1] - w_gt, axis=0)
    # gravity: |g| = 9.81 along the mean specific force in the GT world (a ground robot hardly tilts,
    # so a free (ba, g) fit cannot separate g from ba along the up axis); then ba by least squares:
    # (V[k+n]-V[k-n])/(2n dt) - g = R a - R ba, every 10th sample
    f_w = np.einsum("kij,kj->ki", R, acc).mean(0)
    g = -9.81 * f_w / np.linalg.norm(f_w)
    n = 10
    idx = np.arange(n, len(ti) - n, 10)
    A, b = [], []
    for k in idx:
        dv = (V[k + n] - V[k - n]) / (ti[k + n] - ti[k - n])
        A.append(-R[k])
        b.append(dv - g - R[k] @ acc[k])
    ba = np.linalg.lstsq(np.vstack(A), np.concatenate(b), rcond=None)[0]
    # windows
    ev_, er_ = [], []
    t0 = ti[0]
    while t0 + dt < ti[-1]:
        i0 = np.searchsorted(ti, t0)
        i1 = np.searchsorted(ti, t0 + dt)
        if i1 - i0 < 0.8 * dt * 200 or np.max(np.diff(ti[i0:i1 + 1])) > 0.02:
            t0 += dt
            continue
        dR, dV = np.eye(3), np.zeros(3)
        for k in range(i0, i1):
            d = ti[k + 1] - ti[k]
            dV += dR @ (acc[k] - ba) * d
            dR = dR @ expm((gyr[k] - bg) * d)
        T = ti[i1] - ti[i0]
        dV_gt = R[i0].T @ (V[i1] - V[i0] - g * T)
        ev_.append(dV - dV_gt)
        er_.append(logm(dR.T @ R[i0].T @ R[i1]))
        t0 += dt
    ev_, er_ = np.array(ev_), np.array(er_)
    rv = np.sqrt(np.mean(ev_ ** 2))  # per-axis rms
    rr = np.sqrt(np.mean(er_ ** 2))
    return dict(td=td, seq=seq, gt_hz=gt_hz, n=len(ev_), g=np.linalg.norm(g), ba=np.linalg.norm(ba), bg=np.linalg.norm(bg),
                acc_std=np.std(np.linalg.norm(acc, axis=1)), rv=rv, rr=np.degrees(rr),
                k_acc=rv / (ACC_N * np.sqrt(dt)), k_gyr=rr / (GYR_N * np.sqrt(dt)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seqs", required=True)
    ap.add_argument("--dt", type=float, default=0.5)
    ap.add_argument("--h", type=float, default=0.05, help="GT velocity central difference half-width (s)")
    a = ap.parse_args()
    print(f"dt {a.dt} s, GT velocity +-{a.h} s")
    print("| seq | GT td ms | GT Hz | windows | |g| | |ba| | |bg| rad/s | acc norm std | vel err rms m/s | rot err rms deg | needed acc k | needed gyro k |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for s in a.seqs.split():
        # GT-IMU offset: the shift with the smallest rotation error (CID-SIMS ~ -6 ms by td_check)
        r = min((run(s, a.dt, a.h, td) for td in np.arange(-0.02, 0.0201, 0.005)), key=lambda x: x["rr"])
        print(f"| {r['seq']} | {1000 * r['td']:.0f} | {r['gt_hz']:.0f} | {r['n']} | {r['g']:.3f} | {r['ba']:.3f} | {r['bg']:.4f} | {r['acc_std']:.2f} | {r['rv']:.4f} | {r['rr']:.3f} | {r['k_acc']:.1f} | {r['k_gyr']:.1f} |")


if __name__ == "__main__":
    main()
