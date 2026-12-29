#!/usr/bin/env python3
"""Short-horizon (25 s) Rolling-Start Cold-Start Benchmark (UAV + UGV).

Runs short slices (`--start-offset S` + `--set run.max_frames=...`) across static/takeoff
(`offset=0`) and mid-trajectory rolling starts (`offset=15,30,45,60,75 s`), then evaluates
initialization success, delay, scale/gravity stabilization vs GT, and failure modes.

Usage (inside Docker with LS_DATA=/data):
  python3 tools/rolling_start_bench.py --suite both --out results/runs/rolling_base
  python3 tools/rolling_start_bench.py --suite uav --eval-only --out results/runs/rolling_base
"""
import argparse
import csv
import math
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402
import cold_start_eval as cse  # noqa: E402

DATA = os.environ.get("LS_DATA", "/data")

UAV_SEQS = [
    ("MH_01_easy", "euroc/MH_01_easy"),
    ("MH_03_medium", "euroc/MH_03_medium"),
    ("MH_05_difficult", "euroc/MH_05_difficult"),
    ("V1_02_medium", "euroc/V1_02_medium"),
    ("V1_03_difficult", "euroc/V1_03_difficult"),
    ("V2_03_difficult", "euroc/V2_03_difficult"),
    ("indoor_forward_6", "uzhfpv/indoor_forward_6"),
    ("indoor_forward_7", "uzhfpv/indoor_forward_7"),
]

UGV_SEQS = [
    ("office1-4", "openloris/t265/office1-4"),
    ("office1-7", "openloris/t265/office1-7"),
    ("home1-1", "openloris/t265/home1-1"),
    ("home1-3", "openloris/t265/home1-3"),
    ("cafe1-2", "openloris/t265/cafe1-2"),
    ("cid_apartment1_3", "cid_sims/cid_apartment1_3"),
    ("cid_office_3", "cid_sims/cid_office_3"),
    ("cid_floor13_1", "cid_sims/cid_floor13_1"),
]

RE_STATIC = re.compile(r"vi static used ([0-9.]+) s")
RE_ALIGN_INIT = re.compile(r"frame change at ([0-9.]+): vi init, scale ([0-9.eE+-]+)")
RE_REALIGN = re.compile(r"frame change at ([0-9.]+): (?:vi|wheel) realign, scale ([0-9.eE+-]+)")


def read_cam_timestamps(seq_dir):
    p = os.path.join(seq_dir, "mav0", "cam0", "data.csv")
    if not os.path.exists(p):
        return None
    ts = []
    with open(p) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            ts.append(float(line.split(",")[0]) * 1e-9)
    return np.array(ts) if len(ts) > 10 else None


def gt_motion_stats(gt, t0, t1):
    """Compute median linear speed (m/s) and p90 angular rate (deg/s) from GT over [t0, t1]."""
    tg, Pg, Qg, _ = gt
    m = (tg >= t0) & (tg <= t1)
    idx = np.flatnonzero(m)
    if len(idx) < 5:
        return math.nan, math.nan
    # Subsample to ~10 Hz (dt >= 0.08 s) to suppress high-rate GT differentiation noise
    sub = [idx[0]]
    for k in idx[1:]:
        if tg[k] - tg[sub[-1]] >= 0.08:
            sub.append(k)
    if len(sub) < 3:
        return math.nan, math.nan
    ts = tg[sub]
    Ps = Pg[sub]
    Qs = Qg[sub]
    dt = np.diff(ts)
    v = np.linalg.norm(np.diff(Ps, axis=0), axis=1) / np.maximum(dt, 1e-6)
    # Angular rate from unit quaternions (w,x,y,z)
    dots = np.abs(np.sum(Qs[:-1] * Qs[1:], axis=1))
    dots = np.clip(dots, 0.0, 1.0)
    ang_deg = np.degrees(2.0 * np.arccos(dots)) / np.maximum(dt, 1e-6)
    return float(np.median(v)), float(np.percentile(ang_deg, 90))


def se3_ate_seg(t, P, Pg, ok, t0, t1):
    """Metric SE(3) Umeyama (s=1) translation RMSE over [t0, t1]."""
    m = (t >= t0) & (t <= t1) & ok
    if m.sum() < 15:
        return math.nan
    idx = np.flatnonzero(m)
    Pe, Pt = P[idx], Pg[idx]
    me, mt = Pe.mean(axis=0), Pt.mean(axis=0)
    de, dt = Pe - me, Pt - mt
    U, _, Vt = np.linalg.svd(dt.T @ de)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1.0
    R = U @ S @ Vt
    tr = mt - R @ me
    err = np.linalg.norm((R @ Pe.T).T + tr - Pt, axis=1)
    return float(np.sqrt(np.mean(err * err)))


def rpe1_seg(t, P, Q, Pg, Rg, ok, t0, t1):
    """1 m distance RPE translation % median over [t0, t1]."""
    m = (t >= t0) & (t <= t1) & ok
    idx = np.flatnonzero(m)
    if len(idx) < 15:
        return math.nan
    Pe, Pt = P[idx], Pg[idx]
    Qe, Qt = Q[idx], Rg[idx]
    ds = np.linalg.norm(np.diff(Pt, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(ds)])
    if cum[-1] < 1.2:
        return math.nan
    errs = []
    j = 0
    for i in range(len(idx)):
        while j < len(idx) and cum[j] - cum[i] < 1.0:
            j += 1
        if j >= len(idx):
            break
        dist = cum[j] - cum[i]
        if dist > 1.5 or dist < 0.8:
            continue
        de = Qe[i].T @ (Pe[j] - Pe[i])
        dg = Qt[i].T @ (Pt[j] - Pt[i])
        errs.append(float(np.linalg.norm(de - dg)) / dist * 100.0)
    return float(np.median(errs)) if len(errs) >= 5 else math.nan


def best_scale_err_pct(t, P, Pg, ok, t0, t1):
    """Prefer Sim3 scale; fall back to path-ratio scale; return |log(s)|*100."""
    s = cse.sim3_scale_seg(t, P, Pg, ok, t0, t1)
    if not math.isfinite(s):
        s = cse.gt_scale_factor(t, P, Pg, ok, t0, t1)
    if not math.isfinite(s) or s <= 0:
        return math.nan
    return abs(math.log(s)) * 100.0


def evaluate_slice(platform, seq, offset_s, dp):
    gt = ev.read_gt(seq)
    if gt is None:
        return None
    traj_p = os.path.join(dp, "traj.txt")
    if not os.path.exists(traj_p):
        return None
    t, P, Q = ev.read_tum(traj_p)
    txt = cse.read_log(dp)
    if os.path.exists(os.path.join(dp, "stdout.txt")):
        stdout_txt = open(os.path.join(dp, "stdout.txt")).read()
    else:
        stdout_txt = ""
    full_txt = txt + "\n" + stdout_txt

    # Slice start timestamp from cam timestamps or trajectory
    t_first = float(t[0]) if len(t) > 0 else math.nan
    t_last = float(t[-1]) if len(t) > 0 else math.nan
    span_s = (t_last - t_first) if (math.isfinite(t_first) and math.isfinite(t_last)) else 0.0

    # GT motion regime in first 4 s of the slice
    v0_med, w0_p90 = (math.nan, math.nan)
    if math.isfinite(t_first):
        v0_med, w0_p90 = gt_motion_stats(gt, t_first, t_first + 4.0)

    if offset_s == 0:
        regime = "t0_ref"
    elif math.isfinite(v0_med) and v0_med < 0.05:
        regime = "roll_static"
    elif math.isfinite(v0_med) and v0_med < 0.50:
        regime = "roll_slow"
    else:
        regime = "roll_fast"
    high_rot = (math.isfinite(w0_p90) and w0_p90 >= 40.0)

    resets = sorted((float(m.group(1)), m.group(2).strip(), int(m.group(3))) for m in cse.RE_RESET.finditer(full_txt))
    inits = sorted((float(m.group(1)), float(m.group(2))) for m in RE_ALIGN_INIT.finditer(full_txt))
    realigns = sorted((float(m.group(1)), float(m.group(2))) for m in RE_REALIGN.finditer(full_txt))
    static_m = RE_STATIC.search(full_txt)
    static_s = float(static_m.group(1)) if static_m else 0.0

    # First VI init try metadata (for rot_rms / cond diagnosis)
    init_tries = list(cse.RE_INIT_TRY.finditer(full_txt))
    first_try_cond = math.nan
    first_try_rot = math.nan
    for m in init_tries:
        if int(m.group(2)) == 0:
            first_try_rot = float(m.group(10))
            first_try_cond = float(m.group(11))
            break

    n_reset = len(resets)
    qfail = sum(1 for _, _, nkf in resets if nkf <= 5)
    aligned = 1 if len(inits) > 0 else 0
    t_align = inits[0][0] if aligned else math.nan
    init_delay_s = (t_align - t_first) if (aligned and math.isfinite(t_first)) else math.nan

    # Evaluate post-init trajectory up to first reset (or end of slice)
    ls_init = math.nan
    ls_mid = math.nan
    ls_end = math.nan
    grav_init = math.nan
    grav_end = math.nan
    ate6_se3 = math.nan
    rpe1_post = math.nan
    has_att_gt = not seq.startswith("MH_")

    if len(t) >= 15 and aligned:
        Pg, Rg, ok = ev.associate(t, gt)
        # Segment of the first aligned map (stop at any reset after t_align)
        t_ep_end = t_last
        for tr, _, _ in resets:
            if tr > t_align:
                t_ep_end = tr
                break
        # Init window [t_ep_start, t_align]: use kf_traj.txt (transformed by vi_apply)
        t_ep_start = t_first
        for tr, _, _ in resets:
            if tr < t_align:
                t_ep_start = tr
        kf_p = os.path.join(dp, "kf_traj.txt")
        if os.path.exists(kf_p):
            tk, Pk, _ = ev.read_tum(kf_p)
            if len(tk) >= 5:
                Pkg, _, okk = ev.associate(tk, gt)
                ls_init = best_scale_err_pct(tk, Pk, Pkg, okk, t_ep_start, t_align + 0.5)
        if not math.isfinite(ls_init):
            ls_init = best_scale_err_pct(t, P, Pg, ok, t_align, min(t_ep_end, t_align + 5.0))
        # Mid window: +3..+10 s after init
        if t_ep_end - t_align >= 5.0:
            ls_mid = best_scale_err_pct(t, P, Pg, ok, t_align + 2.0, min(t_ep_end, t_align + 10.0))
        ate6_se3 = se3_ate_seg(t, P, Pg, ok, t_align, t_ep_end)
        rpe1_post = rpe1_seg(t, P, Q, Pg, Rg, ok, t_align, t_ep_end)

        # End stabilization window: last 10 s of aligned segment; fall back to full aligned span or init window on hover
        if t_ep_end - t_align >= 8.0:
            t_stab0 = max(t_align + 5.0, t_ep_end - 10.0)
            ls_end = best_scale_err_pct(t, P, Pg, ok, t_stab0, t_ep_end)
        if not math.isfinite(ls_end):
            ls_end = best_scale_err_pct(t, P, Pg, ok, t_align, t_ep_end)
        if not math.isfinite(ls_end) and math.isfinite(ls_init) and (not math.isfinite(ate6_se3) or ate6_se3 < 0.05):
            ls_end = ls_init

        if has_att_gt:
            grav_init = cse.gt_grav_err_deg(t, Q, Rg, ok, t_align, 0.5)
            grav_end = cse.gt_grav_err_deg(t, Q, Rg, ok, max(t_align, t_ep_end - 1.0), 0.75)

    # Stability verdict
    scale_ok_5 = (math.isfinite(ls_end) and ls_end < 5.0)
    scale_ok_3 = (math.isfinite(ls_end) and ls_end < 3.0)
    grav_ok_2 = (not has_att_gt) or (math.isfinite(grav_end) and grav_end < 2.0)
    grav_ok_15 = (not has_att_gt) or (math.isfinite(grav_end) and grav_end < 1.5)
    stable = int(aligned == 1 and n_reset == 0 and scale_ok_5 and grav_ok_2)
    strict = int(aligned == 1 and n_reset == 0 and scale_ok_3 and grav_ok_15)

    # Primary failure cause tag
    if not aligned:
        cause = "no_init"
    elif n_reset > 0:
        r0 = resets[0][1]
        cause = "reset:" + ("lost" if "lost" in r0 else "scale" if "scale" in r0 else r0[:12])
    elif not scale_ok_5:
        cause = "scale_err" if math.isfinite(ls_end) else "low_motion"
    elif not grav_ok_2:
        cause = "grav_err"
    else:
        cause = "ok"

    return dict(
        platform=platform, seq=seq, offset_s=offset_s, regime=regime, high_rot=int(high_rot),
        v0_med=v0_med, w0_p90=w0_p90, span_s=span_s, aligned=aligned, init_delay_s=init_delay_s,
        static_s=static_s, n_reset=n_reset, qfail=qfail, n_realign=len(realigns),
        cond=first_try_cond, rot_rms=first_try_rot,
        ls_init=ls_init, ls_mid=ls_mid, ls_end=ls_end,
        grav_init=grav_init, grav_end=grav_end,
        ate6_se3=ate6_se3, rpe1_post=rpe1_post,
        stable=stable, strict=strict, cause=cause,
    )


def fmt(v, f=".2f", suffix=""):
    return (format(v, f) + suffix) if math.isfinite(v) else "-"


def print_group_row(label, rows):
    n = len(rows)
    if n == 0:
        return
    al = sum(r["aligned"] for r in rows)
    rst_runs = sum(1 for r in rows if r["n_reset"] > 0)
    rst_tot = sum(r["n_reset"] for r in rows)
    qf = sum(r["qfail"] for r in rows)
    st = sum(r["stable"] for r in rows)
    sr = sum(r["strict"] for r in rows)
    d50 = cse.pct([r["init_delay_s"] for r in rows], 50)
    d90 = cse.pct([r["init_delay_s"] for r in rows], 90)
    li50 = cse.pct([r["ls_init"] for r in rows], 50)
    li90 = cse.pct([r["ls_init"] for r in rows], 90)
    le50 = cse.pct([r["ls_end"] for r in rows], 50)
    le90 = cse.pct([r["ls_end"] for r in rows], 90)
    ge50 = cse.pct([r["grav_end"] for r in rows], 50)
    ge90 = cse.pct([r["grav_end"] for r in rows], 90)
    se50 = cse.pct([r["ate6_se3"] for r in rows], 50)
    print(
        f"{label:15s} {n:3d} {al:2d}/{n:<2d} {rst_runs:2d}({rst_tot:2d}) {qf:2d} "
        f"{fmt(d50,'.1f','s'):>5s}/{fmt(d90,'.1f','s'):<5s} "
        f"{fmt(li50,'.1f','%'):>5s}/{fmt(li90,'.1f','%'):<5s} "
        f"{fmt(le50,'.1f','%'):>5s}/{fmt(le90,'.1f','%'):<5s} "
        f"{fmt(ge50,'.2f','d'):>5s}/{fmt(ge90,'.2f','d'):<5s} "
        f"{fmt(se50,'.3f'):>6s} "
        f"{st:2d}/{n:<2d}({100*st/n:4.0f}%) {sr:2d}/{n:<2d}({100*sr/n:4.0f}%)"
    )


def summarize(rows):
    hdr = (
        f"{'Group':15s} {'n':>3s} {'algn':>5s} {'rst':>6s} {'qf':>2s} "
        f"{'delay50/90':>11s} {'|ls|_i50/90':>11s} {'|ls|_e50/90':>11s} "
        f"{'g_e50/90':>11s} {'se3_50':>6s} {'STABLE(<5%,2d)':>14s} {'STRICT(<3%,1.5)':>15s}"
    )
    for plat in ("uav", "ugv"):
        prows = [r for r in rows if r["platform"] == plat]
        if not prows:
            continue
        print(f"\n==================== {plat.upper()} ROLLING-START SUMMARY (n={len(prows)}) ====================")
        print(hdr)
        print("-" * len(hdr))
        print_group_row("ALL", prows)
        print_group_row("t=0 (ref)", [r for r in prows if r["offset_s"] == 0])
        print_group_row("rolling (>0s)", [r for r in prows if r["offset_s"] > 0])
        for reg in ("roll_static", "roll_slow", "roll_fast"):
            sub = [r for r in prows if r["regime"] == reg]
            if sub:
                print_group_row("  " + reg, sub)
        hrot = [r for r in prows if r["offset_s"] > 0 and r["high_rot"] == 1]
        if hrot:
            print_group_row("  roll_hi_rot", hrot)

        # Cause breakdown on rolling starts
        r_only = [r for r in prows if r["offset_s"] > 0]
        causes = {}
        for r in r_only:
            causes[r["cause"]] = causes.get(r["cause"], 0) + 1
        print("Rolling (>0s) outcomes:", ", ".join(f"{k}={v}" for k, v in sorted(causes.items(), key=lambda x: -x[1])))

        # Show worst non-stable rolling starts
        bad = [r for r in r_only if r["stable"] == 0]
        bad.sort(key=lambda r: (
            0 if not r["aligned"] else (1 if r["n_reset"] > 0 else 2),
            -(r["ls_end"] if math.isfinite(r["ls_end"]) else 999.0),
        ))
        if bad:
            print(f"\nNon-stable {plat.upper()} rolling starts ({len(bad)}/{len(r_only)}):")
            print(f"  {'seq':18s} {'off':>4s} {'v0':>5s} {'w90':>5s} {'rst':>3s} {'del':>5s} {'stat':>4s} {'cond':>5s} {'rot':>4s} {'|ls|i->e':>13s} {'ge':>5s} {'se3':>6s} {'cause'}")
            for r in bad[:15]:
                ls_pair = f"{fmt(r['ls_init'],'.1f','%')}->{fmt(r['ls_end'],'.1f','%')}"
                print(
                    f"  {r['seq']:18s} {r['offset_s']:3.0f}s {fmt(r['v0_med'],'.2f'):>5s} {fmt(r['w0_p90'],'.0f'):>5s} "
                    f"{r['n_reset']:3d} {fmt(r['init_delay_s'],'.1f','s'):>5s} {fmt(r['static_s'],'.1f'):>4s} "
                    f"{fmt(r['cond'],'.0f'):>5s} {fmt(r['rot_rms'],'.2f'):>4s} {ls_pair:>13s} "
                    f"{fmt(r['grav_end'],'.1f','d'):>5s} {fmt(r['ate6_se3'],'.3f'):>6s} {r['cause']}"
                )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--suite", choices=["uav", "ugv", "both"], default="both")
    ap.add_argument("--out", required=True, help="Output root directory")
    ap.add_argument("--bin", default="build/apps/run_seq")
    ap.add_argument("--window-s", type=float, default=25.0, help="Slice length in seconds")
    ap.add_argument("--offsets", default="0,15,30,45,60,75", help="Comma-separated start offsets (s)")
    ap.add_argument("--extra-uav", default="", help="Extra CLI args for UAV")
    ap.add_argument("--extra-ugv", default="", help="Extra CLI args for UGV")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--eval-only", action="store_true")
    args = ap.parse_args()

    offsets = [float(x) for x in args.offsets.split(",") if x.strip()]
    plan = []
    suites = []
    if args.suite in ("uav", "both"):
        suites.append(("uav", "config/uav_imu_mono.cfg", UAV_SEQS, args.extra_uav.split()))
    if args.suite in ("ugv", "both"):
        suites.append(("ugv", "config/ugv_wheel_imu_mono.cfg", UGV_SEQS, args.extra_ugv.split()))

    for plat, cfg, seq_list, extra in suites:
        for seq, rel_path in seq_list:
            seq_dir = os.path.join(DATA, rel_path)
            ts = read_cam_timestamps(seq_dir)
            if ts is None:
                print(f"[skip] missing {seq_dir}", flush=True)
                continue
            dur = float(ts[-1] - ts[0])
            fps = len(ts) / max(dur, 1e-3)
            max_frames = max(100, int(round(fps * args.window_s)))
            for off in offsets:
                if off > 0 and dur - off < args.window_s - 3.0:
                    continue
                out_dir = os.path.join(args.out, plat, f"t{int(off):03d}", seq)
                cmd = [
                    args.bin, "--config", cfg, "--set", "sys.async=0",
                    "--set", f"run.max_frames={max_frames}",
                    "--start-offset", str(off),
                    "--seq", seq_dir, "--out", out_dir,
                    *extra,
                ]
                plan.append((plat, seq, off, out_dir, cmd))

    if not args.eval_only:
        print(f"Running {len(plan)} rolling-start slices ({args.window_s:.0f}s each) with {args.workers} workers...", flush=True)
        t0 = time.time()

        def run_one(item):
            plat, seq, off, out_dir, cmd = item
            os.makedirs(out_dir, exist_ok=True)
            with open(os.path.join(out_dir, "stdout.txt"), "w") as f:
                r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
            return f"{plat}/t{int(off):03d}/{seq}", r.returncode

        done = 0
        fails = 0
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            futs = [ex.submit(run_one, it) for it in plan]
            for f in as_completed(futs):
                label, rc = f.result()
                done += 1
                if rc != 0:
                    fails += 1
                    print(f"FAIL ({rc}): {label}", flush=True)
                elif done % 15 == 0 or done == len(plan):
                    print(f"Progress: {done}/{len(plan)} ({time.time() - t0:.1f}s)", flush=True)
        if fails:
            sys.exit(f"{fails} rolling-start runs failed!")

    print("\nEvaluating rolling-start slices vs GT...", flush=True)
    rows = []
    for plat, seq, off, out_dir, _ in plan:
        r = evaluate_slice(plat, seq, off, out_dir)
        if r is not None:
            rows.append(r)

    if not rows:
        sys.exit("No evaluated rows!")

    os.makedirs(args.out, exist_ok=True)
    csv_p = os.path.join(args.out, "summary.csv")
    with open(csv_p, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    summarize(rows)
    print(f"\nSaved CSV: {csv_p}")


if __name__ == "__main__":
    main()
