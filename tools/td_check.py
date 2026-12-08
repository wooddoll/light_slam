#!/usr/bin/env python3
"""Time offsets against the IMU clock (TODO M3: OpenLORIS td and GT delay before the IMU is wired in).

The body angular rate from a pose sequence, w_k = log(R_k^T R_k+1) / dt, is compared with the gyro
sampled at t + s (per-axis Pearson correlation, mean over axes: insensitive to the gyro bias).
Rotation is scale-free, so a monocular visual trajectory (camera timestamps, body pose) gives the
camera-IMU offset, and the GT gives the GT-IMU offset. Convention: IMU time = source time + s,
so a positive s means the source stamps are early (add s to them).

  python3 tools/td_check.py --seq ~/Workspace/vio_data/openloris/t265/office1-1 \
      --traj results/runs/ol_m2/office1-1/traj.txt
"""
import argparse
import os

import numpy as np


def quat_to_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def log_so3(R):
    c = np.clip(0.5 * (np.trace(R) - 1), -1, 1)
    a = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if a < 1e-9:
        return 0.5 * v
    return a / (2 * np.sin(a)) * v


def thin(t, Rs, min_dt):
    """Keep poses at least min_dt apart: differentiating a high-rate GT amplifies its noise."""
    keep = [0]
    for k in range(1, len(t)):
        if t[k] - t[keep[-1]] >= min_dt:
            keep.append(k)
    return t[keep], [Rs[k] for k in keep]


def rates(t, Rs, max_dt, max_rot):
    """Mid-time body rates of consecutive poses; pairs across gaps or resets are skipped."""
    tm, w = [], []
    for k in range(len(t) - 1):
        dt = t[k + 1] - t[k]
        if dt <= 0 or dt > max_dt:
            continue
        r = log_so3(Rs[k].T @ Rs[k + 1])
        if np.linalg.norm(r) > max_rot:
            continue
        tm.append(0.5 * (t[k] + t[k + 1]))
        w.append(r / dt)
    return np.array(tm), np.array(w)


def load_imu(seq):
    a = np.loadtxt(os.path.join(seq, 'mav0/imu0/data.csv'), delimiter=',', comments='#')
    return a[:, 0] * 1e-9, a[:, 1:4]


def load_gt(seq):
    for name in ('gt_openvins.csv', 'gt_imu.csv'):  # EuRoC (OpenVINS GT), OpenLORIS (IMU pose)
        p = os.path.join(seq, name)
        if os.path.exists(p):
            g = np.loadtxt(p, delimiter=',', comments='#')
            return g[:, 0] * 1e-9, [quat_to_R(*q) for q in g[:, 4:8]]
    return None, None


def load_traj(path):
    a = np.loadtxt(path)
    t = a[:, 0] if a[0, 0] < 1e12 else a[:, 0] * 1e-9
    return t, [quat_to_R(q[3], q[0], q[1], q[2]) for q in a[:, 4:8]]  # TUM: qx qy qz qw


def best_offset(tm, w, ti, gi, span=0.05, step=0.0005):
    """s maximizing the mean per-axis correlation of w(t) and gyro(t + s); parabolic refinement."""
    ss = np.arange(-span, span + 1e-9, step)
    m = (tm > ti[0] + span) & (tm < ti[-1] - span)
    tm, w = tm[m], w[m]
    cs = []
    for s in ss:
        g = np.stack([np.interp(tm + s, ti, gi[:, j]) for j in range(3)], axis=1)
        cs.append(np.mean([np.corrcoef(g[:, j], w[:, j])[0, 1] for j in range(3)]))
    cs = np.array(cs)
    k = int(np.argmax(cs))
    s = ss[k]
    if 0 < k < len(ss) - 1:
        a, b, c = cs[k - 1], cs[k], cs[k + 1]
        den = a - 2 * b + c
        if den < 0:
            s += 0.5 * (a - c) / den * step
    return s, cs[k], len(tm)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seq', required=True)
    ap.add_argument('--traj', help='TUM body trajectory with camera timestamps (light_slam traj.txt)')
    ap.add_argument('--max-dt', type=float, default=0.12, help='skip pose pairs further apart (s)')
    ap.add_argument('--max-rot', type=float, default=0.5, help='skip pose pairs rotating more (rad): resets')
    ap.add_argument('--gt-step', type=float, default=0.04, help='thin the GT to this spacing before differentiating (s)')
    a = ap.parse_args()
    ti, gi = load_imu(a.seq)
    out = [os.path.basename(a.seq.rstrip('/'))]
    tg, Rg = load_gt(a.seq)
    if tg is not None:
        s, c, n = best_offset(*rates(*thin(tg, Rg, a.gt_step), a.max_dt, a.max_rot), ti, gi)
        out.append(f'gt {s * 1e3:+.1f} ms (corr {c:.3f}, n {n})')
    if a.traj:
        tt, Rt = load_traj(a.traj)
        s, c, n = best_offset(*rates(tt, Rt, a.max_dt, a.max_rot), ti, gi)
        out.append(f'cam {s * 1e3:+.1f} ms (corr {c:.3f}, n {n})')
    print(' | '.join(out))


if __name__ == '__main__':
    main()
