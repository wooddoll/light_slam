#!/usr/bin/env python3
"""GT check of pose-graph loop edges in light_slam (dev_plan 2.6, M4).

Adapted from vio_test tools/loop_check.py (commit 7c6288e): extended to walk light_slam run
directories (<root>/<run>/<seq>/events.log or explicit directories), load EuRoC/OpenLORIS/CID-SIMS
GT via $LS_DATA with linear position and slerp attitude interpolation, break down metrics by
(run, seq) and loop source (0 = proj, 1 = pose-free MIH), and optionally export per-loop CSV rows.

Each loop edge is logged in events.log as:
  pgloop <t_old> <t_new> <dp_x> <dp_y> <dp_z> <dth> <src> <inliers> <rival_inliers>
where dp is the relative position of the new body pose in the old body's yaw frame and dth is the
relative yaw (rad). A loop edge is flagged as a false accept when ||dp - dp_gt|| > --bad-m or
|wrap(dth - dth_gt)| > --bad-deg.

Note: EuRoC MH_* sequences have unmeasured attitude GT (Leica position only), so yaw errors and
yaw-triggered false accepts there carry GT attitude error.

  loop_check.py --root results/runs [--names REGEX] [--bad-m 0.3] [--bad-deg 5.0] [--csv loops.csv]
  loop_check.py results/runs/m4_run/MH_01_easy ...
"""
import argparse
import bisect
import csv
import math
import os
import re
import sys

import numpy as np

DATA = os.environ.get("LS_DATA", os.path.expanduser("~/Workspace/vio_data"))
PGLOOP_RE = re.compile(r"pgloop\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\S+)\s+(\d+)\s+(\d+)\s+(\d+)")
SRC_NAMES = {0: "proj", 1: "pose-free MIH"}
GT_CACHE = {}


def quat_to_R(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_of_R(R):
    """Singularity-free world-+z twist yaw (= 2 * atan2(q_z, q_w)), matching PoseGraph::yaw_of_R."""
    return math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1])


def slerp(a, b, s):
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        q = (1.0 - s) * a + s * b
    else:
        th = math.acos(min(1.0, max(-1.0, d)))
        q = (math.sin((1.0 - s) * th) * a + math.sin(s * th) * b) / math.sin(th)
    return q / np.linalg.norm(q)


def gt_path(seq):
    for p, gap in (
        (os.path.join(DATA, "euroc", seq, "gt_openvins.csv"), 0.06),
        (os.path.join(DATA, "openloris", "t265", seq, "gt_imu.csv"), 0.3),
        (os.path.join(DATA, "cid_sims", seq, "gt_imu.csv"), 0.1),
        (os.path.join(DATA, "uzhfpv", seq, "gt_imu.csv"), 0.06),
        (os.path.join(DATA, "uzhfpv", "uzh_" + seq, "gt_imu.csv"), 0.06),
    ):
        if os.path.exists(p):
            return p, gap
    return None, None


def read_gt(seq):
    if seq in GT_CACHE:
        return GT_CACHE[seq]
    p, gap = gt_path(seq)
    if p is None:
        GT_CACHE[seq] = None
        return None
    t, P, Q = [], [], []
    with open(p) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = line.split(",")
            t.append(float(v[0]) * 1e-9)
            P.append([float(x) for x in v[1:4]])
            q = np.array([float(x) for x in v[4:8]])  # w x y z
            Q.append(q / np.linalg.norm(q))
    GT_CACHE[seq] = (np.array(t), np.array(P), np.array(Q), gap)
    return GT_CACHE[seq]


def interp_gt(x, gt):
    """Interpolate GT pose (position linear, attitude slerp) at timestamp x, or None if outside/gap."""
    tg, Pg, Qg, gap = gt
    j = bisect.bisect_left(tg, x)
    if j <= 0 or j >= len(tg) or tg[j] - tg[j - 1] > gap:
        return None
    s = (x - tg[j - 1]) / (tg[j] - tg[j - 1])
    p = Pg[j - 1] + s * (Pg[j] - Pg[j - 1])
    R = quat_to_R(*slerp(Qg[j - 1], Qg[j], s))
    return p, R


def rel_4dof(p0, R0, p1, R1):
    th0 = yaw_of_R(R0)
    th1 = yaw_of_R(R1)
    c, s = math.cos(th0), math.sin(th0)
    d = p1 - p0
    dp = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]])
    dth = math.remainder(th1 - th0, 2.0 * math.pi)
    return dp, dth


def discover_runs(root, names_re, explicit_dirs):
    """Return sorted list of (run_name, seq_name, dir_path) containing events.log."""
    found = {}
    pat = re.compile(names_re)

    def add_dir(dirpath, run_name, seq_name):
        ap = os.path.abspath(dirpath)
        if not pat.fullmatch(run_name):
            return
        if ap not in found:
            found[ap] = (run_name, seq_name, ap)

    if root:
        root_abs = os.path.abspath(root)
        for dirpath, _, files in sorted(os.walk(root)):
            if "events.log" not in files:
                continue
            rel = os.path.relpath(dirpath, root)
            if rel == ".":
                seq = os.path.basename(root_abs)
                run_name = os.path.basename(os.path.dirname(root_abs)) or "."
            else:
                run_name, seq = os.path.dirname(rel), os.path.basename(rel)
                if not run_name:
                    run_name = os.path.basename(root_abs) or "."
            add_dir(dirpath, run_name, seq)

    for d in explicit_dirs:
        d_abs = os.path.abspath(d)
        if os.path.isfile(os.path.join(d_abs, "events.log")):
            seq = os.path.basename(d_abs)
            run_name = os.path.basename(os.path.dirname(d_abs)) or "."
            add_dir(d_abs, run_name, seq)
        elif os.path.isdir(d_abs):
            for dirpath, _, files in sorted(os.walk(d_abs)):
                if "events.log" not in files:
                    continue
                rel = os.path.relpath(dirpath, d_abs)
                run_name = os.path.dirname(rel)
                seq = os.path.basename(rel)
                if not run_name or run_name == ".":
                    run_name = os.path.basename(d_abs) or "."
                add_dir(dirpath, run_name, seq)

    return sorted(found.values(), key=lambda x: (x[0], x[1]))


def eval_run(run_name, seq_name, dirpath, bad_m, bad_deg):
    gt = read_gt(seq_name)
    if gt is None:
        return None, 0, True
    ev_path = os.path.join(dirpath, "events.log")
    txt = open(ev_path, errors="replace").read()
    rows = []
    skipped = 0
    for m in PGLOOP_RE.finditer(txt):
        t0, t1 = float(m.group(1)), float(m.group(2))
        dp = np.array([float(m.group(k)) for k in (3, 4, 5)])
        dth = float(m.group(6))
        src = int(m.group(7))
        inliers = int(m.group(8))
        rival_inliers = int(m.group(9))

        g0 = interp_gt(t0, gt)
        g1 = interp_gt(t1, gt)
        if g0 is None or g1 is None:
            skipped += 1
            continue
        dp_gt, dth_gt = rel_4dof(g0[0], g0[1], g1[0], g1[1])
        err_m = float(np.linalg.norm(dp - dp_gt))
        err_deg = abs(math.degrees(math.remainder(dth - dth_gt, 2.0 * math.pi)))
        bad = int(err_m > bad_m or err_deg > bad_deg)
        rows.append({
            "run": run_name,
            "seq": seq_name,
            "t_old": t0,
            "t_new": t1,
            "dt_s": t1 - t0,
            "src": src,
            "src_name": SRC_NAMES.get(src, str(src)),
            "inliers": inliers,
            "rival_inliers": rival_inliers,
            "dp_x": float(dp[0]),
            "dp_y": float(dp[1]),
            "dp_z": float(dp[2]),
            "dth_deg": math.degrees(math.remainder(dth, 2.0 * math.pi)),
            "dp_gt_x": float(dp_gt[0]),
            "dp_gt_y": float(dp_gt[1]),
            "dp_gt_z": float(dp_gt[2]),
            "dth_gt_deg": math.degrees(dth_gt),
            "err_m": err_m,
            "err_deg": err_deg,
            "false_accept": bad,
        })
    return rows, skipped, False


def summarize_rows(rows):
    n = len(rows)
    if n == 0:
        return 0, 0, 0.0, math.nan, math.nan, math.nan, math.nan
    em = np.array([r["err_m"] for r in rows], dtype=float)
    ed = np.array([r["err_deg"] for r in rows], dtype=float)
    bad = sum(r["false_accept"] for r in rows)
    return n, bad, 100.0 * bad / n, float(np.median(em)), float(np.max(em)), float(np.median(ed)), float(np.max(ed))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="*", help="optional run or sequence directories")
    ap.add_argument("--root", help="root directory containing <run>/<seq>/events.log")
    ap.add_argument("--names", default=".*", help="regex on the run name (default: .*)")
    ap.add_argument("--bad-m", type=float, default=0.3, help="translation false-accept threshold in m (default: 0.3)")
    ap.add_argument("--bad-deg", type=float, default=5.0, help="yaw false-accept threshold in deg (default: 5.0)")
    ap.add_argument("--csv", help="optional output CSV path for per-loop rows")
    a = ap.parse_args()

    if not a.root and not a.dirs:
        ap.error("specify --root or one or more run/sequence directories")

    runs = discover_runs(a.root, a.names, a.dirs)
    if not runs:
        print("No events.log files found.", file=sys.stderr)
        sys.exit(1)

    all_rows = []
    total_skipped = 0
    has_mh = False
    print("run | seq | loops (proj/free) | false (proj/free) | false % | err_m p50 / max | err_deg p50 / max")
    for run_name, seq_name, dirpath in runs:
        rows, skipped, no_gt = eval_run(run_name, seq_name, dirpath, a.bad_m, a.bad_deg)
        if no_gt:
            print(f"{run_name} | {seq_name} | no GT")
            continue
        total_skipped += skipped
        if seq_name.startswith("MH_"):
            has_mh = True
        seq_tag = f"{seq_name}*" if seq_name.startswith("MH_") else seq_name
        if not rows:
            print(f"{run_name} | {seq_tag} | 0 (0/0) | 0 (0/0) | 0.0% | - / - | - / -")
            continue
        all_rows.extend(rows)
        n, bad, pct_bad, m50, mmax, d50, dmax = summarize_rows(rows)
        npj = sum(1 for r in rows if r["src"] == 0)
        nfr = sum(1 for r in rows if r["src"] == 1)
        bpj = sum(1 for r in rows if r["src"] == 0 and r["false_accept"])
        bfr = sum(1 for r in rows if r["src"] == 1 and r["false_accept"])
        print(
            f"{run_name} | {seq_tag} | {n} ({npj}/{nfr}) | {bad} ({bpj}/{bfr}) | "
            f"{pct_bad:.1f}% | {m50:.3f} / {mmax:.3f} | {d50:.2f} / {dmax:.2f}"
        )

    if all_rows:
        print("\nOverall by loop source:")
        print("source | loops | false | false % | err_m p50 / max | err_deg p50 / max")
        groups = [("all", all_rows)]
        for src in sorted({r["src"] for r in all_rows}):
            label = f"{SRC_NAMES.get(src, f'src={src}')} ({src})"
            groups.append((label, [r for r in all_rows if r["src"] == src]))
        for label, sub in groups:
            n, bad, pct_bad, m50, mmax, d50, dmax = summarize_rows(sub)
            print(f"{label} | {n} | {bad} | {pct_bad:.1f}% | {m50:.3f} / {mmax:.3f} | {d50:.2f} / {dmax:.2f}")

    if total_skipped:
        print(f"\nSkipped {total_skipped} loop(s) outside GT span or across GT gaps.", file=sys.stderr)
    if has_mh:
        print("\n* EuRoC MH_* attitude GT is unmeasured (Leica position only); yaw errors there carry GT attitude error.")

    if a.csv:
        out_dir = os.path.dirname(os.path.abspath(a.csv))
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        fields = [
            "run", "seq", "t_old", "t_new", "dt_s", "src", "src_name", "inliers", "rival_inliers",
            "dp_x", "dp_y", "dp_z", "dth_deg", "dp_gt_x", "dp_gt_y", "dp_gt_z", "dth_gt_deg",
            "err_m", "err_deg", "false_accept",
        ]
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            for r in all_rows:
                w.writerow({
                    k: (round(r[k], 6) if isinstance(r[k], float) else r[k])
                    for k in fields
                })


if __name__ == "__main__":
    main()
