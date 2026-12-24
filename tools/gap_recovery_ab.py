#!/usr/bin/env python3
"""Verify and score closed-loop normal-weight vs timer replay pairs."""
import argparse
import csv
import math
import re
from pathlib import Path

import numpy as np

from eval import associate, read_cuts, read_gt, read_tum, sim3_scale


START = re.compile(r"^vi recovery replay at (\S+): trigger (\S+) mode (keep|normal)$", re.M)


def window(rows, start, end):
    return [r for r in rows if start <= float(r["t"]) <= end]


def trajectory_prefix(run, start):
    with (run / "traj.txt").open() as f:
        rows = [row for row in f if float(row.split()[0]) < start]
    if not rows:
        raise ValueError(f"{run}: empty pre-switch trajectory")
    return rows


def replay_start(run, mode):
    matches = START.findall((run / "events.log").read_text())
    if len(matches) != 1 or matches[0][2] != mode:
        raise ValueError(f"{run}: expected exactly one {mode} switch marker")
    return tuple(map(float, matches[0][:2]))


def load_rows(run, name):
    with (run / name).open(newline="") as f:
        return list(csv.DictReader(f))


def verify_weights(a, b, start, case):
    if not a or not b or float(a[0]["t"]) != start or float(b[0]["t"]) != start:
        raise ValueError(f"{case}: no BA solve logged at switch")
    for keep, normal in zip(a, b):
        for field in ("t", "n", "imu_factors", "boundary_factors"):
            if keep[field] != normal[field]:
                raise ValueError(f"{case}: BA inputs differ before effective change ({field})")
        aw_a, aw_b, bk_a, bk_b = map(float, [keep["acc_w"], normal["acc_w"], keep["bnd_wa_k"], normal["bnd_wa_k"]])
        if int(keep["imu_factors"]) > 0 and bk_b == 1 and (
            aw_a > aw_b or (bk_a > bk_b and int(keep["boundary_factors"]) > 0)
        ):
            return float(keep["t"])
    raise ValueError(f"{case}: no effective restoration of IMU factor weights")


def tracking_stats(states, timing, holdout, cuts):
    samples = [r for r in holdout if not int(r["ba_rejected"])]
    n = sum(int(r["n"]) for r in samples)
    inliers = [int(r["n_inliers"]) for r in states if int(r["state"]) == 1]
    return dict(
        tracked=len(inliers),
        inliers_p50=float(np.median(inliers)) if inliers else math.nan,
        ba_solves=len(holdout),
        rejects=sum(float(r["ba_reject"]) > 0 for r in timing),
        resets=len(cuts),
        holdout_n=n,
        holdout_rmse_px=math.sqrt(sum(int(r["n"]) * float(r["rmse_px"]) ** 2 for r in samples) / n) if n else math.nan,
        holdout_3px_pct=100 * sum(int(r["within_3px"]) for r in samples) / n if n else math.nan,
    )


def trajectory_stats(t, gt, trajs):
    """Unscaled SE(3) translation RPE and metric scale on shared poses, before either branch's first cut."""
    gp, gr, valid = associate(t, gt)
    t, gp, gr = t[valid], gp[valid], gr[valid]
    length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(gp, axis=0), axis=1))]
    i = np.arange(len(t))
    j = np.searchsorted(length, length[:len(t)] + 0.5)
    keep = j < len(t)
    i, j = i[keep], j[keep]
    # Do not bridge holes in either estimate or GT.
    if len(t):
        holes = np.r_[0, np.cumsum(np.diff(t) > 0.25)]
        keep = holes[i] == holes[j]
        i, j = i[keep], j[keep]
    step = length[j] - length[i]
    gt_rel = np.einsum("nji,nj->ni", gr[i], gp[j] - gp[i])
    result = []
    for pos, rot in trajs:
        pos, rot = pos[valid], rot[valid]
        rel = np.einsum("nji,nj->ni", rot[i], pos[j] - pos[i])
        rpe = np.linalg.norm(rel - gt_rel, axis=1) / step
        scale = sim3_scale(pos, gp) if len(t) >= 10 and length[-1] >= 1 and np.linalg.norm(np.ptp(pos, axis=0)) > 1e-6 else math.nan
        result.append(dict(
            rpe_pairs=len(i),
            rpe_p50_pct=float(np.percentile(rpe, 50) * 100) if len(i) else math.nan,
            rpe_p90_pct=float(np.percentile(rpe, 90) * 100) if len(i) else math.nan,
            gt_to_est_scale=1 / scale if scale > 0 else math.nan,
        ))
    return len(t), t[-1] - t[0] if len(t) >= 2 else 0.0, result


def compare(case, horizons, reference=None):
    runs = [case / mode for mode in ("keep", "normal")]
    requested_start, trigger = replay_start(runs[0], "keep")
    if replay_start(runs[1], "normal") != (requested_start, trigger):
        raise ValueError(f"{case}: branches did not intervene at the same BA")
    seq = (case / "sequence.txt").read_text().strip()
    gt = read_gt(seq)
    if gt is None:
        raise ValueError(f"{case}: GT not found for {seq}")
    holdout = [load_rows(r, "recovery_holdout.csv") for r in runs]
    start = verify_weights(*holdout, requested_start, case)
    # The streaming trajectory/state is causal; final kf_traj.txt is revised by later BA.
    prefix = trajectory_prefix(runs[0], start)
    if prefix != trajectory_prefix(runs[1], start):
        raise ValueError(f"{case}: pre-switch trajectories differ")
    states = [load_rows(r, "state.csv") for r in runs]
    if [r for r in states[0] if float(r["t"]) < start] != [r for r in states[1] if float(r["t"]) < start]:
        raise ValueError(f"{case}: pre-switch tracking states differ")
    if [r["t"] for r in states[0]] != [r["t"] for r in states[1]]:
        raise ValueError(f"{case}: delivered frame timestamps differ")
    if reference and trajectory_prefix(reference, requested_start) != trajectory_prefix(runs[0], requested_start):
        raise ValueError(f"{case}: differs from official replay before intervention")
    timing = [load_rows(r, "timing.csv") for r in runs]
    cuts = [read_cuts(r) for r in runs]
    poses = [read_tum(r / "traj.txt") for r in runs]
    ids = [np.flatnonzero(t >= start) for t, _, _ in poses]
    common, ia, ib = np.intersect1d(poses[0][0][ids[0]], poses[1][0][ids[1]], return_indices=True)
    traj_indices = [ids[0][ia], ids[1][ib]]

    for horizon in horizons:
        end = start + horizon
        frames = [window(rows, start, end) for rows in states]
        if not frames[0]:
            raise ValueError(f"{case}: no frames after switch")
        # Count resets and tracking loss on the full horizon; cut only the pose comparison.
        pose_end = min((t for resets, changes in cuts for t in resets + changes if start <= t <= end),
                       default=math.inf)
        mask = (common <= end) & (common < pose_end)
        series = [(pos[idx[mask]], rot[idx[mask]]) for (_, pos, rot), idx in zip(poses, traj_indices)]
        n_gt, gt_span, metrics = trajectory_stats(common[mask], gt, series)
        frame_span = float(frames[0][-1]["t"]) - start
        segment = ("cut" if pose_end < math.inf else "short" if frame_span < horizon - 0.25 else "full")
        for i, mode in enumerate(("keep", "normal")):
            branch_cuts = [t for t in cuts[i][0] if start <= t <= end]
            yield dict(case=case.name, mode=mode, holdout_start=requested_start, start=start,
                       age_s=start - trigger, horizon_s=horizon,
                       segment=segment, frames=len(frames[i]), frame_span_s=frame_span, shared_gt=n_gt,
                       common_pose_span_s=gt_span,
                       **tracking_stats(frames[i], window(timing[i], start, end), window(holdout[i], start, end), branch_cuts),
                       **metrics[i])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--baseline", type=Path, help="optional official replay root with one directory per case")
    args = parser.parse_args()
    cases = sorted(p for p in args.root.iterdir() if p.is_dir())
    if not cases:
        parser.error("no replay pairs")
    rows = [r for case in cases for r in compare(case, (4, 10), args.baseline / case.name if args.baseline else None)]
    path = args.root / "summary.csv"
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(cases)} verified replay pairs: {path}")


if __name__ == "__main__":
    main()
