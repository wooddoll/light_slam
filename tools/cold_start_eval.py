#!/usr/bin/env python3
"""Cold-start vs post-reset episode audit, vi-check GT accuracy, and vi-realign impact.

Addresses docs/cold_start.md §13:
  1. Splits every run into ep=0 (first cold-start map) vs ep>=1 (post-reset new maps).
  2. Audits every `vi check` (scale and gravity error vs GT over the exact check window).
  3. Audits every `vi realign` (did scale & gravity error vs GT improve or worsen?).
  4. Audits post-init scale relaxation (does Local VI-BA relax initial scale error or stay locked?).

Usage:
  LS_DATA=/data python3 tools/cold_start_eval.py --root results/runs/val_uav_m3/clean_m3 [--verbose]
  LS_DATA=/data python3 tools/cold_start_eval.py --root results/runs/val_uav_m3/pert_m3 --perturb
"""
import argparse
import math
import os
import re
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402

RE_RESET = re.compile(r"reset at ([0-9.]+)\s*\(([^,]+),\s*(\d+) keyframes")
RE_INIT_TRY = re.compile(
    r"vi init try at ([0-9.]+): status (-?\d+), (\d+) keyframes over ([0-9.]+) s, "
    r"scale ([0-9.eE+-]+), g ratio ([0-9.eE+-]+), bg ([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+), "
    r"rot rms ([0-9.eE+-]+) deg, cond ([0-9.eE+-]+), scale sig ([0-9.eE+-]+)"
)
RE_FC = re.compile(r"frame change at ([0-9.]+): (.+?), scale ([0-9.eE+-]+)")
RE_CHECK = re.compile(
    r"vi check at ([0-9.]+): status (-?\d+), (\d+) keyframes over ([0-9.]+) s, "
    r"scale ([0-9.eE+-]+), gravity ([0-9.eE+-]+) deg, g ratio ([0-9.eE+-]+), "
    r"ba ([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+), scale sig ([0-9.eE+-]+)"
)


def find_runs(root):
    runs = []
    for dp, _, files in sorted(os.walk(root)):
        if "traj.txt" in files and ("events.log" in files or "stdout.txt" in files):
            seq = os.path.basename(dp)
            rel = os.path.relpath(dp, root)
            runs.append((rel, seq, dp))
    return runs


def read_log(dp):
    p = os.path.join(dp, "events.log")
    if os.path.exists(p):
        return open(p).read()
    return open(os.path.join(dp, "stdout.txt")).read()


def gt_scale_factor(t, P, Pg, ok, t0, t1):
    """True correction factor GT_path / est_path over [t0, t1] (same convention as vi check r.scale)."""
    m = (t >= t0) & (t <= t1) & ok
    if m.sum() < 10:
        return math.nan
    idx = np.flatnonzero(m)
    le = np.linalg.norm(np.diff(P[idx], axis=0), axis=1).sum()
    lg = np.linalg.norm(np.diff(Pg[idx], axis=0), axis=1).sum()
    if le < 0.15 or lg < 0.15:
        return math.nan
    return float(lg / le)


def gt_grav_err_deg(t, Q, Rg, ok, tq, half_win=0.5):
    m = (t >= tq - half_win) & (t <= tq + half_win) & ok
    if m.sum() == 0:
        return math.nan
    idx = np.flatnonzero(m)
    errs = []
    z = np.array([0.0, 0.0, 1.0])
    for j in idx:
        ue = Q[j].T @ z
        ug = Rg[j].T @ z
        errs.append(math.degrees(math.acos(max(-1.0, min(1.0, float(ue @ ug))))))
    return float(np.median(errs))


def sim3_scale_seg(t, P, Pg, ok, t0, t1):
    """Umeyama Sim3 scale (estimate -> GT, matching r.scale convention) over [t0, t1]."""
    m = (t >= t0) & (t <= t1) & ok
    if m.sum() < 15:
        return math.nan
    idx = np.flatnonzero(m)
    Pe, Pt = P[idx], Pg[idx]
    me, mt = Pe.mean(axis=0), Pt.mean(axis=0)
    de, dt = Pe - me, Pt - mt
    var_e = float((de * de).sum())
    if var_e < 1e-4:
        return math.nan
    cov = (dt.T @ de) / len(idx)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1.0
    s = float(np.trace(np.diag(D) @ S)) / (var_e / len(idx))
    return s if s > 0 else math.nan


def pct(vals, q):
    arr = [v for v in vals if math.isfinite(v)]
    return float(np.percentile(arr, q)) if arr else math.nan


def mean_fin(vals):
    arr = [v for v in vals if math.isfinite(v)]
    return float(np.mean(arr)) if arr else math.nan


def analyze_run(rel, seq, dp):
    gt = ev.read_gt(seq)
    if gt is None:
        return None
    t, P, Q = ev.read_tum(os.path.join(dp, "traj.txt"))
    if len(t) < 10:
        return None
    Pg, Rg, ok = ev.associate(t, gt)
    txt = read_log(dp)

    resets = []
    for m in RE_RESET.finditer(txt):
        resets.append((float(m.group(1)), m.group(2).strip(), int(m.group(3))))
    resets.sort()

    init_tries = []
    for m in RE_INIT_TRY.finditer(txt):
        init_tries.append(dict(
            t=float(m.group(1)), status=int(m.group(2)), n_kf=int(m.group(3)),
            span=float(m.group(4)), scale=float(m.group(5)), g_ratio=float(m.group(6)),
            rot_rms=float(m.group(10)), cond=float(m.group(11)), sig=float(m.group(12)),
        ))

    fcs = []
    for m in RE_FC.finditer(txt):
        fcs.append((float(m.group(1)), m.group(2).strip(), float(m.group(3))))
    fcs.sort()

    checks = []
    for m in RE_CHECK.finditer(txt):
        ba = np.array([float(m.group(8)), float(m.group(9)), float(m.group(10))])
        checks.append(dict(
            t=float(m.group(1)), status=int(m.group(2)), n_kf=int(m.group(3)),
            span=float(m.group(4)), scale=float(m.group(5)), dg=float(m.group(6)),
            g_ratio=float(m.group(7)), ba_norm=float(np.linalg.norm(ba)),
            sig=float(m.group(11)),
        ))

    # 1. Split episodes: ep=0 is [t[0], reset_0], ep=k is [reset_{k-1}, reset_k]
    bounds = [t[0] - 1e-6] + [r[0] for r in resets] + [t[-1] + 1e-6]
    episodes = []
    for ei in range(len(bounds) - 1):
        t0, t1 = bounds[ei], bounds[ei + 1]
        ep_fcs = [f for f in fcs if t0 < f[0] <= t1]
        vi_inits = [f for f in ep_fcs if f[1].startswith("vi init")]
        realigns = [f for f in ep_fcs if "realign" in f[1]]
        end_reset = resets[ei] if ei < len(resets) else None
        quick_fail = (end_reset is not None and end_reset[2] <= 5)

        ep_rec = dict(
            rel=rel, seq=seq, ep=ei, is_cold=(ei == 0),
            dur_s=t1 - t0, end_reason=end_reset[1] if end_reset else "eof",
            end_kfs=end_reset[2] if end_reset else -1,
            quick_fail=quick_fail, aligned=bool(vi_inits),
            init_delay_s=math.nan, cond=math.nan, rot_rms=math.nan,
            s_init_err=math.nan, s_late_err=math.nan, s_seg_err=math.nan,
            grav_init_deg=math.nan, n_realign=len(realigns),
            relaxed_delta=math.nan,
        )
        if vi_inits:
            ti = vi_inits[0][0]
            ep_t = t[(t > t0) & (t <= t1)]
            t_map0 = float(ep_t[0]) if len(ep_t) else t0
            ep_rec["init_delay_s"] = ti - t_map0
            # Match closest vi_init_try
            best_try = min(init_tries, key=lambda x: abs(x["t"] - ti), default=None)
            if best_try and abs(best_try["t"] - ti) < 0.05:
                ep_rec["cond"] = best_try["cond"]
                ep_rec["rot_rms"] = best_try["rot_rms"]
            next_fc_t = min([f[0] for f in ep_fcs if f[0] > ti + 1e-4], default=t1)
            s0 = gt_scale_factor(t, P, Pg, ok, ti, min(ti + 5.0, next_fc_t))
            s1 = gt_scale_factor(t, P, Pg, ok, ti + 15.0, min(ti + 25.0, next_fc_t))
            ss = sim3_scale_seg(t, P, Pg, ok, ti, min(t1, next_fc_t))
            if math.isfinite(s0):
                ep_rec["s_init_err"] = abs(math.log(s0))
            if math.isfinite(s1):
                ep_rec["s_late_err"] = abs(math.log(s1))
            if math.isfinite(s0) and math.isfinite(s1):
                ep_rec["relaxed_delta"] = abs(math.log(s1)) - abs(math.log(s0))
            if math.isfinite(ss):
                ep_rec["s_seg_err"] = abs(math.log(ss))
            ep_rec["grav_init_deg"] = gt_grav_err_deg(t, Q, Rg, ok, ti + 0.5, 0.5)
        episodes.append(ep_rec)

    # 2. Audit every vi check (excluding those crossing a frame change or reset)
    cut_ts = [r[0] for r in resets] + [f[0] for f in fcs]
    check_audits = []
    for ck in checks:
        if ck["status"] != 0 or ck["scale"] <= 0:
            continue
        tc = ck["t"]
        t_start = tc - ck["span"]
        if any(t_start < ct < tc - 0.05 for ct in cut_ts):
            continue
        s_gt = gt_scale_factor(t, P, Pg, ok, t_start, tc)
        g_gt = gt_grav_err_deg(t, Q, Rg, ok, tc, 1.0)
        if not math.isfinite(s_gt):
            continue
        check_audits.append(dict(
            seq=seq, t=tc, ck_scale=ck["scale"], gt_scale=s_gt,
            scale_err=abs(math.log(ck["scale"] / s_gt)),
            ck_dg=ck["dg"], gt_g=g_gt, ba_norm=ck["ba_norm"], sig=ck["sig"],
        ))

    # 3. Audit every vi realign
    realign_audits = []
    for fi, (tr, what, sc) in enumerate(fcs):
        if "realign" not in what:
            continue
        # Window before [tr - 10, tr - 0.05], window after [tr + 0.05, tr + 10] bounded by neighboring cuts
        prev_cut = max([ct for ct in cut_ts if ct < tr - 1e-4], default=t[0])
        next_cut = min([ct for ct in cut_ts if ct > tr + 1e-4], default=t[-1])
        s_pre = gt_scale_factor(t, P, Pg, ok, max(prev_cut, tr - 10.0), tr - 0.05)
        s_post = gt_scale_factor(t, P, Pg, ok, tr + 0.05, min(next_cut, tr + 10.0))
        g_pre = gt_grav_err_deg(t, Q, Rg, ok, max(prev_cut + 0.2, tr - 0.5), 0.4)
        g_post = gt_grav_err_deg(t, Q, Rg, ok, min(next_cut - 0.2, tr + 0.5), 0.4)
        if math.isfinite(s_pre) and math.isfinite(s_post):
            realign_audits.append(dict(
                seq=seq, rel=rel, t=tr, what=what, sc=sc,
                pre_err=abs(math.log(s_pre)), post_err=abs(math.log(s_post)),
                g_pre=g_pre, g_post=g_post,
            ))

    return dict(episodes=episodes, checks=check_audits, realigns=realign_audits)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, nargs="+")
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()

    all_eps, all_cks, all_ras = [], [], []
    n_runs = 0
    for r in a.root:
        for rel, seq, dp in find_runs(r):
            res = analyze_run(rel, seq, dp)
            if not res:
                continue
            n_runs += 1
            all_eps.extend(res["episodes"])
            all_cks.extend(res["checks"])
            all_ras.extend(res["realigns"])

    print(f"=== Analyzed {n_runs} runs ({len(all_eps)} episodes, {len(all_cks)} vi checks, {len(all_ras)} realigns) ===")

    # 1. Cold-start vs Post-reset summary
    print("\n--- 1. Episode Split: Cold-Start (ep=0) vs Post-Reset (ep>=1) ---")
    print(f"{'Group':<14} {'n_ep':>5} {'aligned':>7} {'qfail':>6} {'delay_p50':>9} {'|ls|_init p50/p90':>18} {'|ls|_seg p50/p90':>17} {'grav_p50/p90':>13} {'realigns':>8} {'BA_relax_p50':>13}")
    for grp, flt in [("ep=0 (cold)", lambda e: e["is_cold"]),
                     ("ep>=1 (reset)", lambda e: not e["is_cold"]),
                     ("ALL", lambda e: True)]:
        sub = [e for e in all_eps if flt(e)]
        al = [e for e in sub if e["aligned"]]
        qf = sum(1 for e in sub if e["quick_fail"])
        ra = sum(e["n_realign"] for e in sub)
        print(f"{grp:<14} {len(sub):5d} {len(al):7d} {qf:6d} {pct([e['init_delay_s'] for e in al], 50):8.2f}s "
              f"{pct([e['s_init_err'] for e in al], 50)*100:7.2f}%/{pct([e['s_init_err'] for e in al], 90)*100:6.2f}%  "
              f"{pct([e['s_seg_err'] for e in al], 50)*100:6.2f}%/{pct([e['s_seg_err'] for e in al], 90)*100:6.2f}% "
              f"{pct([e['grav_init_deg'] for e in al], 50):5.2f}/{pct([e['grav_init_deg'] for e in al], 90):5.2f}d "
              f"{ra:8d} {pct([e['relaxed_delta'] for e in al], 50)*100:+11.2f}%")

    # Breakdown by cond < 20 vs cond >= 20 for ep=0
    ep0_al = [e for e in all_eps if e["is_cold"] and e["aligned"] and math.isfinite(e["cond"])]
    if ep0_al:
        print("\n--- 1b. Cold-Start (ep=0) by linear cond (<20 vs >=20) ---")
        for lbl, fn in [("cond < 20", lambda e: e["cond"] < 20), ("cond >= 20", lambda e: e["cond"] >= 20)]:
            sub = [e for e in ep0_al if fn(e)]
            if not sub:
                continue
            print(f"  {lbl:<12} n={len(sub):3d}  |ls|_init p50={pct([e['s_init_err'] for e in sub], 50)*100:5.2f}% p90={pct([e['s_init_err'] for e in sub], 90)*100:5.2f}%  "
                  f"|ls|_seg p50={pct([e['s_seg_err'] for e in sub], 50)*100:5.2f}%  grav p50={pct([e['grav_init_deg'] for e in sub], 50):4.2f}d  realigns={sum(e['n_realign'] for e in sub)}")

    # 2. vi check GT audit
    print("\n--- 2. vi check Accuracy vs GT ---")
    if all_cks:
        se = [c["scale_err"] * 100 for c in all_cks]
        gt_ok = [c for c in all_cks if math.isfinite(c["gt_g"]) and c["gt_g"] < 2.0]
        f_g5 = sum(1 for c in gt_ok if c["ck_dg"] > 5.0)
        f_g10 = sum(1 for c in gt_ok if c["ck_dg"] > 10.0)
        hi_ba = [c for c in all_cks if c["ba_norm"] > 0.5]
        lo_ba = [c for c in all_cks if c["ba_norm"] <= 0.5]
        print(f"  n={len(all_cks)}: |log(ck/gt)| p50={pct(se, 50):.2f}%, p90={pct(se, 90):.2f}%, >8%={sum(1 for x in se if x > 8)} ({sum(1 for x in se if x > 8)/len(se)*100:.1f}%)")
        if gt_ok:
            print(f"  False gravity alarm (when GT grav < 2 deg, n={len(gt_ok)}): ck_dg > 5d = {f_g5} ({f_g5/len(gt_ok)*100:.1f}%), ck_dg > 10d = {f_g10} ({f_g10/len(gt_ok)*100:.1f}%)")
        if hi_ba:
            print(f"  When |ba| > 0.5 m/s^2 (n={len(hi_ba)}): ck_dg p50={pct([c['ck_dg'] for c in hi_ba], 50):.2f}d, |log(ck/gt)| p50={pct([c['scale_err']*100 for c in hi_ba], 50):.2f}% vs |ba|<=0.5 (n={len(lo_ba)}): dg p50={pct([c['ck_dg'] for c in lo_ba], 50):.2f}d, err p50={pct([c['scale_err']*100 for c in lo_ba], 50):.2f}%")

    # 3. vi realign impact audit
    print("\n--- 3. vi realign Impact vs GT ---")
    if all_ras:
        helped = [r for r in all_ras if r["post_err"] < r["pre_err"] - 0.005]
        hurt = [r for r in all_ras if r["post_err"] > r["pre_err"] + 0.005]
        g_helped = [r for r in all_ras if math.isfinite(r["g_pre"]) and math.isfinite(r["g_post"]) and r["g_post"] < r["g_pre"] - 0.2]
        g_hurt = [r for r in all_ras if math.isfinite(r["g_pre"]) and math.isfinite(r["g_post"]) and r["g_post"] > r["g_pre"] + 0.2]
        print(f"  n={len(all_ras)}: scale helped={len(helped)} hurt={len(hurt)} tie={len(all_ras)-len(helped)-len(hurt)} | "
              f"|ls| pre p50={pct([r['pre_err']*100 for r in all_ras], 50):.2f}% -> post p50={pct([r['post_err']*100 for r in all_ras], 50):.2f}%")
        print(f"  gravity: helped={len(g_helped)} hurt={len(g_hurt)} | pre p50={pct([r['g_pre'] for r in all_ras], 50):.2f}d -> post p50={pct([r['g_post'] for r in all_ras], 50):.2f}d (p90 {pct([r['g_pre'] for r in all_ras], 90):.2f}d -> {pct([r['g_post'] for r in all_ras], 90):.2f}d)")
        if a.verbose:
            for r in all_ras[:30]:
                tag = "HELP" if r["post_err"] < r["pre_err"] - 0.005 else ("HURT" if r["post_err"] > r["pre_err"] + 0.005 else "TIE ")
                print(f"    {tag} {r['rel']:<35} sc={r['sc']:.3f} |ls| {r['pre_err']*100:5.2f}%->{r['post_err']*100:5.2f}%  g {r['g_pre']:4.2f}->{r['g_post']:4.2f}d")

    if a.verbose:
        print("\n--- Per-sequence ep=0 (cold-start) ---")
        for e in [x for x in all_eps if x["is_cold"]]:
            print(f"  {e['rel']:<32} al={int(e['aligned'])} del={e['init_delay_s']:4.1f}s cond={e['cond']:5.1f} "
                  f"|ls|0={e['s_init_err']*100:5.2f}% seg={e['s_seg_err']*100:5.2f}% relax={e['relaxed_delta']*100:+5.2f}% "
                  f"g={e['grav_init_deg']:4.2f}d ra={e['n_realign']} end={e['end_reason']}")


if __name__ == "__main__":
    main()
