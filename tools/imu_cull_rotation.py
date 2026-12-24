#!/usr/bin/env python3
"""Audit first-bridge snapshots and matched replay prefixes from the rotation suite."""

import argparse
import csv
import re
from pathlib import Path

import numpy as np

from eval import associate, quat_to_R, read_cuts, read_gt, rot_deg


MODES = ("control", "rotation", "bridge")
ROT = re.compile(r"vi BA rotation cull bridge at ([\d.]+): (\d+) \((accepted|rejected)\)")


def audit(case):
    (snap,) = (case / "bridge").glob("*/first_bridge.csv")
    seq = snap.parent.name
    with snap.open() as f:
        rows = list(csv.DictReader(f))
    (first,) = {float(r["ba_t"]) for r in rows}
    for ki, kj in {(r["ki_t"], r["kj_t"]) for r in rows}:
        group = [r for r in rows if (r["ki_t"], r["kj_t"]) == (ki, kj)]
        if sorted(r["mode"] for r in group) != sorted(MODES):
            raise ValueError(f"{case}: each snapshot link needs all three branches")
        if any(len({r[k] for r in group}) != 1 for k in ("n_visual", "n_short")):
            raise ValueError(f"{case}: snapshot input factors differ")
    dirs = {m: case / m / seq for m in MODES}
    stamps = {}
    for m, d in dirs.items():
        with (d / "state.csv").open() as f:
            stamps[m] = [float(r["t"]) for r in csv.DictReader(f)]
    if any(v != stamps["control"] for v in stamps.values()):
        raise ValueError(f"{case}: replay frame inputs differ")
    (first_frame,) = {t for t in stamps["control"] if abs(t - first) <= 1e-6}
    events = (dirs["rotation"] / "events.log").read_text()
    uses = ROT.findall(events)
    if not uses or abs(float(uses[0][0]) - first) > 1e-6:
        raise ValueError(f"{case}: first rotation bridge does not match the snapshot")
    # Later BA can revise historical KF poses; compare the streaming output instead.
    prefix = {
        m: [line for line in (d / "traj.txt").read_text().splitlines() if float(line.split()[0]) < first - 1e-6]
        for m, d in dirs.items()
    }
    if not prefix["control"] or any(v != prefix["control"] for v in prefix.values()):
        raise ValueError(f"{case}: streaming poses differ before the first bridge")

    gt = read_gt(seq)
    if gt is None:
        raise ValueError(f"{case}: missing body-frame GT for {seq}")
    resets, frame_changes = read_cuts(dirs["bridge"])
    for row in rows:
        ti, tj = (float(row[k]) for k in ("ki_t", "kj_t"))
        p, R, ok = associate([ti, tj], gt)
        row["gt_pos_m"] = row["gt_rot_deg"] = ""
        if all(ok) and not any(ti < t <= tj for t in resets + frame_changes) and row["ok"] == "1":
            d = np.array([float(row[k]) for k in ("dx", "dy", "dz")])
            q = quat_to_R(*(float(row[k]) for k in ("qw", "qx", "qy", "qz")))
            row["gt_pos_m"] = float(np.linalg.norm(d - R[0].T @ (p[1] - p[0])))
            row["gt_rot_deg"] = rot_deg((R[0].T @ R[1]).T @ q)
        row["case"] = case.name
        row["t_rel_s"] = first_frame - stamps["control"][0]
        row["rotation_factors"] = sum(int(count) for _, count, _ in uses)
    return rows


def audit_shared_rpe(case, start):
    """Compare 1 m RPE at the same timestamps, never across any branch's reset."""
    from eval import read_tum

    (snap,) = (case / "bridge").glob("*/first_bridge.csv")
    seq = snap.parent.name
    dirs = {m: case / m / seq for m in MODES}
    poses, cuts = {}, []
    for mode, directory in dirs.items():
        t, p, R = read_tum(directory / "traj.txt")
        poses[mode] = dict(zip(t, zip(p, R)))
        resets, frames = read_cuts(directory)
        cuts.extend(resets + [f - 1e-6 for f in frames])
    ts = sorted(set.intersection(*(set(p) for p in poses.values())))
    ts = np.array([t for t in ts if t >= start - 1e-6])
    pg, rg, valid = associate(ts, read_gt(seq))
    edges = [-np.inf, *sorted(set(cuts)), np.inf]
    errors = {mode: ([], []) for mode in MODES}
    for a, b in zip(edges, edges[1:]):
        idx = np.flatnonzero(valid & (ts > a) & (ts <= b))
        if len(idx) < 2:
            continue
        # A long interval without jointly tracked poses is not an RPE sample.
        for segment in np.split(idx, np.flatnonzero(np.diff(ts[idx]) > 0.3) + 1):
            ds = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pg[segment], axis=0), axis=1))]
            for i, d in enumerate(ds):
                j = np.searchsorted(ds, d + 1.0)
                if j == len(ds):
                    break
                k, l = segment[i], segment[j]
                dg = rg[k].T @ (pg[l] - pg[k])
                Rg = rg[k].T @ rg[l]
                for mode in MODES:
                    pi, Ri = poses[mode][ts[k]]
                    pj, Rj = poses[mode][ts[l]]
                    te, re = errors[mode]
                    te.append(100 * np.linalg.norm(Ri.T @ (pj - pi) - dg) / (ds[j] - d))
                    re.append(rot_deg(Rg.T @ Ri.T @ Rj))
    return [
        {"case": case.name, "mode": mode, "n": len(te),
         "t50_pct": np.percentile(te, 50) if te else "", "t90_pct": np.percentile(te, 90) if te else "",
         "r50_deg": np.percentile(re, 50) if re else "", "r90_deg": np.percentile(re, 90) if re else ""}
        for mode, (te, re) in errors.items()
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    cases = sorted(p for p in args.root.iterdir() if p.is_dir())
    if not cases:
        parser.error("no rotation replay cases found")
    snapshots, shared = [], []
    for case in cases:
        rows = audit(case)
        snapshots.extend(rows)
        shared.extend(audit_shared_rpe(case, float(rows[0]["ba_t"])))
    for filename, rows in (("snapshot_metrics.csv", snapshots), ("shared_rpe.csv", shared)):
        with (args.root / filename).open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
