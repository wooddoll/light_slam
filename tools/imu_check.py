#!/usr/bin/env python3
"""IMU reliability against EuRoC ground truth (TODO M3, offline).

For each sequence:
  1. time offset between IMU and GT: cross-correlation of |gyro| and the GT angular-rate norm
  2. gravity in the GT frame, estimated from GT velocity and IMU specific force
  3. preintegration from the GT state (R, v, p, bias) over windows dt; errors of dR, dv, dp
     against GT, the propagated covariance (Forster et al. 2017, white noise only, discrete
     sigma = density / sqrt(dt_imu)), mean NEES (consistent: 3 per block) and the 3-sigma
     coverage. Bias variants: GT estimate, zero, sequence mean of the GT estimate.

GT is gt_openvins.csv (OpenVINS re-estimate). Its bias and velocity are estimates, and MH (Leica)
orientation is weaker than V (Vicon): read the sequence groups separately.

  python3 tools/imu_check.py --data ~/Workspace/vio_data/euroc --out results/M3/imu_check.md
"""
import argparse
import os

import numpy as np

# EuRoC ADIS16448 (open_vins/config/euroc_mav/kalibr_imu_chain.yaml)
GYR_N, ACC_N = 1.6968e-4, 2.0e-3


def hat(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def exp_so3(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3) + hat(w)
    k = w / a
    K = hat(k)
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def log_so3(R):
    c = np.clip(0.5 * (np.trace(R) - 1), -1, 1)
    a = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if a < 1e-9:
        return 0.5 * v
    return a / (2 * np.sin(a)) * v


def jr(w):
    a = np.linalg.norm(w)
    if a < 1e-9:
        return np.eye(3)
    K = hat(w)
    return np.eye(3) - (1 - np.cos(a)) / a**2 * K + (a - np.sin(a)) / a**3 * K @ K


def quat_to_R(q):  # w x y z
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def load(seq_dir):
    imu = np.loadtxt(os.path.join(seq_dir, 'mav0/imu0/data.csv'), delimiter=',', comments='#')
    # OpenVINS re-estimated GT (same columns as the ASL estimate); the original estimate is never used (reports/M0.md)
    gt = np.loadtxt(os.path.join(seq_dir, 'gt_openvins.csv'), delimiter=',', comments='#')
    t0 = imu[0, 0]
    imu[:, 0] = (imu[:, 0] - t0) * 1e-9
    gt[:, 0] = (gt[:, 0] - t0) * 1e-9
    return imu, gt


def gt_rates(gt):
    R = np.array([quat_to_R(q) for q in gt[:, 4:8]])
    t = gt[:, 0]
    w = np.zeros((len(t) - 1, 3))
    for k in range(len(t) - 1):
        w[k] = log_so3(R[k].T @ R[k + 1]) / (t[k + 1] - t[k])
    return 0.5 * (t[1:] + t[:-1]), w, R


def time_offset(imu, tg, wg):
    """Shift s (seconds) maximizing corr(|gyro|(t + s), |w_gt|(t)); IMU time = GT time + s."""
    ng = np.linalg.norm(wg, axis=1)
    ni = np.linalg.norm(imu[:, 1:4], axis=1)
    best = (-2, 0.0)
    for s in np.arange(-0.03, 0.0301, 0.0005):
        x = np.interp(tg + s, imu[:, 0], ni)
        c = np.corrcoef(x, ng)[0, 1]
        if c > best[0]:
            best = (c, s)
    return best[1], best[0]


def gravity(imu, gt, R):
    """g in the GT frame: dv/dt = R a + g (a = accelerometer minus bias)."""
    t = gt[:, 0]
    v = gt[:, 8:11]
    ba = gt[:, 14:17]
    idx = np.arange(5, len(t) - 5, 20)
    rows = []
    for k in idx:
        dt = t[k + 5] - t[k - 5]
        dv = (v[k + 5] - v[k - 5]) / dt
        a = np.array([np.interp(t[k], imu[:, 0], imu[:, j]) for j in (4, 5, 6)]) - ba[k]
        rows.append(dv - R[k] @ a)
    return np.median(np.array(rows), axis=0)


def preintegrate(imu, t0, t1, bg, ba, gyr_n, acc_n):
    """Preintegration (sample-midpoint values, Euler steps) between t0 and t1 with interpolated end samples.
    Returns dR, dv, dp and the 9x9 covariance [phi, v, p]."""
    ts = imu[:, 0]
    i0 = np.searchsorted(ts, t0)
    i1 = np.searchsorted(ts, t1)
    times = np.concatenate(([t0], ts[i0:i1], [t1]))
    samp = np.array([np.interp(times, ts, imu[:, j]) for j in range(1, 7)]).T
    dR = np.eye(3)
    dv = np.zeros(3)
    dp = np.zeros(3)
    P = np.zeros((9, 9))
    for k in range(len(times) - 1):
        dt = times[k + 1] - times[k]
        if dt <= 0:
            continue
        m = 0.5 * (samp[k] + samp[k + 1])
        w = m[0:3] - bg
        a = m[3:6] - ba
        dRk = exp_so3(w * dt)
        A = np.eye(9)
        A[0:3, 0:3] = dRk.T
        A[3:6, 0:3] = -dR @ hat(a) * dt
        A[6:9, 0:3] = -0.5 * dR @ hat(a) * dt * dt
        A[6:9, 3:6] = np.eye(3) * dt
        B = np.zeros((9, 6))
        B[0:3, 0:3] = jr(w * dt) * dt
        B[3:6, 3:6] = dR * dt
        B[6:9, 3:6] = 0.5 * dR * dt * dt
        Q = np.diag([gyr_n**2 / dt] * 3 + [acc_n**2 / dt] * 3)
        P = A @ P @ A.T + B @ Q @ B.T
        dp = dp + dv * dt + 0.5 * dR @ a * dt * dt
        dv = dv + dR @ a * dt
        dR = dR @ dRk
    return dR, dv, dp, P


def analyze(seq_dir, dts, step, variants):
    imu, gt = load(seq_dir)
    tg, wg, R = gt_rates(gt)
    s, corr = time_offset(imu, tg, wg)
    imu_s = imu.copy()
    imu_s[:, 0] -= s  # into GT time
    g = gravity(imu_s, gt, R)
    t = gt[:, 0]
    out = {'offset_ms': s * 1e3, 'corr': corr, 'g': g}
    bg_mean = gt[:, 11:14].mean(axis=0)
    ba_mean = gt[:, 14:17].mean(axis=0)
    res = {}
    for var in variants:
        for dt in dts:
            errs, nees, cov3 = [], [], []
            for ki in range(0, len(t), int(step * 200)):
                tj = t[ki] + dt
                kj = np.searchsorted(t, tj)
                if kj >= len(t) or abs(t[kj] - tj) > 0.003:
                    continue
                if var == 'gt':
                    bg, ba = gt[ki, 11:14], gt[ki, 14:17]
                elif var == 'zero':
                    bg, ba = np.zeros(3), np.zeros(3)
                else:
                    bg, ba = bg_mean, ba_mean
                if t[ki] < imu_s[0, 0] or tj > imu_s[-1, 0]:
                    continue
                dR, dv, dp, P = preintegrate(imu_s, t[ki], t[kj], bg, ba, GYR_N, ACC_N)
                T = t[kj] - t[ki]
                Ri, Rj = R[ki], R[kj]
                vi, vj = gt[ki, 8:11], gt[kj, 8:11]
                pi, pj = gt[ki, 1:4], gt[kj, 1:4]
                dR_gt = Ri.T @ Rj
                dv_gt = Ri.T @ (vj - vi - g * T)
                dp_gt = Ri.T @ (pj - pi - vi * T - 0.5 * g * T * T)
                e = np.concatenate((log_so3(dR.T @ dR_gt), dv_gt - dv, dp_gt - dp))
                errs.append(e)
                blk = []
                c3 = []
                for b in range(3):
                    Pb = P[3 * b:3 * b + 3, 3 * b:3 * b + 3]
                    eb = e[3 * b:3 * b + 3]
                    blk.append(float(eb @ np.linalg.solve(Pb, eb)))
                    c3.append(np.all(np.abs(eb) <= 3 * np.sqrt(np.diag(Pb))))
                nees.append(blk)
                cov3.append(c3)
            if not errs:
                continue
            E = np.array(errs)
            N = np.array(nees)
            res[(var, dt)] = {
                'n': len(E),
                'rot_deg': np.degrees(np.sqrt(np.mean(np.sum(E[:, 0:3]**2, axis=1)))),
                'vel': np.sqrt(np.mean(np.sum(E[:, 3:6]**2, axis=1))),
                'pos': np.sqrt(np.mean(np.sum(E[:, 6:9]**2, axis=1))),
                'pos_p90': np.percentile(np.linalg.norm(E[:, 6:9], axis=1), 90),
                'nees': np.median(N, axis=0),  # median: robust to GT glitches
                'cov3': np.mean(np.array(cov3), axis=0),
            }
    out['res'] = res
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.expanduser('~/Workspace/vio_data/euroc'))
    ap.add_argument('--seqs', default='MH_01_easy MH_03_medium MH_05_difficult V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult')
    ap.add_argument('--dts', default='0.05 0.2 0.5 1 2')
    ap.add_argument('--step', type=float, default=1.0, help='window start spacing (s)')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    dts = [float(x) for x in a.dts.split()]
    variants = ['gt', 'mean', 'zero']
    lines = ['# IMU vs GT (`tools/imu_check.py`)', '',
             f'Noise: gyro {GYR_N:.3g} rad/s/sqrt(Hz), accel {ACC_N:.3g} m/s^2/sqrt(Hz), white noise only. '
             'NEES is the per-block median (consistent: about 2.37 = median of chi2(3)); cov3 is the share of windows inside 3 sigma on every axis.', '']
    summary = []
    for seq in a.seqs.split():
        r = analyze(os.path.join(a.data, seq), dts, a.step, variants)
        lines += [f'## {seq}', '',
                  f'- IMU - GT time offset {r["offset_ms"]:+.1f} ms (corr {r["corr"]:.3f}); gravity in GT frame '
                  f'{np.array2string(r["g"], precision=3)} |g| {np.linalg.norm(r["g"]):.3f}', '',
                  '| bias | dt s | windows | rot rms deg | vel rms m/s | pos rms m | pos p90 m | NEES rot / vel / pos | needed σ scale rot / vel / pos | 3σ rot / vel / pos |',
                  '|---|---|---|---|---|---|---|---|---|---|']
        for (var, dt), x in r['res'].items():
            lines.append(f'| {var} | {dt:g} | {x["n"]} | {x["rot_deg"]:.3f} | {x["vel"]:.4f} | {x["pos"]:.4f} | {x["pos_p90"]:.4f} | '
                         + ' / '.join(f'{v:.1f}' for v in x['nees']) + ' | ' + ' / '.join(f'{np.sqrt(v / 2.366):.1f}' for v in x['nees'])
                         + ' | ' + ' / '.join(f'{v:.2f}' for v in x['cov3']) + ' |')
            summary.append((seq, var, dt, x))
        lines.append('')
        print(seq, 'done', flush=True)
    text = '\n'.join(lines) + '\n'
    if a.out:
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        open(a.out, 'w').write(text)
    print(text)


if __name__ == '__main__':
    main()
