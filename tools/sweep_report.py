#!/usr/bin/env python3
"""Aggregate and rank overnight UAV/UGV parameter sweep results.

Usage:
    python3 tools/sweep_report.py results/runs/sweep_20261220 [--recompute]

Reads <sweep_dir>/manifest.tsv, runs tools/eval.py (metric + sim3 + kf_traj)
and tools/loop_check.py (cached as CSVs inside <sweep_dir>), and writes a
Markdown report with per-group rankings and recommended optimal overrides
separately for UAV and UGV.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
from collections import defaultdict


def run_cmd(cmd, cwd):
    res = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if res.returncode != 0:
        sys.stderr.write(f"Command failed: {' '.join(cmd)}\n{res.stderr}\n")
    return res.stdout


def safe_float(val, default=float("nan")):
    try:
        v = float(val)
        return v
    except Exception:
        return default


def gmean(xs):
    vals = [x for x in xs if not math.isnan(x) and x > 0]
    if not vals:
        return float("nan")
    return math.exp(sum(math.log(x) for x in vals) / len(vals))


def median(xs):
    vals = sorted(x for x in xs if not math.isnan(x))
    if not vals:
        return float("nan")
    return vals[len(vals) // 2]


def mean(xs):
    vals = [x for x in xs if not math.isnan(x)]
    if not vals:
        return float("nan")
    return sum(vals) / len(vals)


def load_csv_by_name(path):
    by_name = defaultdict(list)
    if not os.path.exists(path):
        return by_name
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            by_name[r["name"]].append(r)
    return by_name


def parse_loop_check(text):
    """Return dict[run_name] -> (total_loops, total_false)."""
    out = defaultdict(lambda: [0, 0])
    for line in text.splitlines():
        if "|" not in line or line.startswith("run ") or line.startswith("source ") or line.startswith("all "):
            continue
        parts = [p.strip() for p in line.split("|")]
        if len(parts) < 4:
            continue
        run_name = parts[0]
        try:
            loops = int(parts[2].split()[0])
            false = int(parts[3].split()[0])
            out[run_name][0] += loops
            out[run_name][1] += false
        except Exception:
            pass
    return {k: (v[0], v[1]) for k, v in out.items()}


def fmt(v, digits=3, suffix=""):
    if math.isnan(v):
        return "-"
    return f"{v:.{digits}f}{suffix}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sweep_dir", help="Path to results/runs/<sweep_name>")
    ap.add_argument("--recompute", action="store_true", help="Force re-running eval.py and loop_check.py")
    args = ap.parse_args()

    sweep_dir = os.path.abspath(args.sweep_dir)
    ls_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    manifest_path = os.path.join(sweep_dir, "manifest.tsv")
    if not os.path.exists(manifest_path):
        sys.exit(f"manifest.tsv not found in {sweep_dir}")

    variants = []
    with open(manifest_path, newline="") as f:
        for r in csv.DictReader(f, delimiter="\t"):
            variants.append(r)

    eval_m_csv = os.path.join(sweep_dir, "eval_metric.csv")
    eval_s_csv = os.path.join(sweep_dir, "eval_sim3.csv")
    eval_kf_csv = os.path.join(sweep_dir, "eval_kf.csv")
    loop_txt = os.path.join(sweep_dir, "loop_check.txt")

    if args.recompute or not os.path.exists(eval_m_csv):
        print("Running tools/eval.py (metric)...")
        run_cmd([sys.executable, "tools/eval.py", "--root", sweep_dir, "--csv", eval_m_csv], ls_root)
    if args.recompute or not os.path.exists(eval_s_csv):
        print("Running tools/eval.py (--sim3)...")
        run_cmd([sys.executable, "tools/eval.py", "--root", sweep_dir, "--sim3", "--csv", eval_s_csv], ls_root)
    if args.recompute or not os.path.exists(eval_kf_csv):
        print("Running tools/eval.py (kf_traj.txt)...")
        run_cmd([sys.executable, "tools/eval.py", "--root", sweep_dir, "--traj", "kf_traj.txt", "--csv", eval_kf_csv], ls_root)
    if args.recompute or not os.path.exists(loop_txt):
        print("Running tools/loop_check.py...")
        lout = run_cmd([sys.executable, "tools/loop_check.py", "--root", sweep_dir], ls_root)
        with open(loop_txt, "w") as f:
            f.write(lout)

    m_by = load_csv_by_name(eval_m_csv)
    s_by = load_csv_by_name(eval_s_csv)
    kf_by = load_csv_by_name(eval_kf_csv)
    loops_by = parse_loop_check(open(loop_txt).read()) if os.path.exists(loop_txt) else {}

    lines = [
        f"# Parameter Sweep Report (`{os.path.basename(sweep_dir)}`)",
        "",
        "채택 정렬 기준 (`dev_plan.md` 대원칙): **1) 붕괴(collapse) = 0** → **2) 리셋 수 최소** → **3) `ate6`·`rpe1`·`rpe5`·`frame_ms` 종합 점수**.",
        "",
    ]

    for plat in ("uav", "ugv"):
        pvars = [v for v in variants if v["platform"] == plat]
        if not pvars:
            continue

        summaries = []
        base_sum = None
        for v in pvars:
            run_key = f"{plat}_{v['variant']}"
            mrows = m_by.get(run_key, [])
            srows = s_by.get(run_key, [])
            krows = kf_by.get(run_key, [])
            if not mrows:
                continue

            s_map = {r["sequence"]: r for r in srows}
            collapses = 0
            for r in mrows:
                cov = safe_float(r.get("coverage"), 0.0)
                sr = s_map.get(r["sequence"])
                sd90 = safe_float(sr.get("sdrift90")) if sr else float("nan")
                if cov < 0.5 or (not math.isnan(sd90) and sd90 > 30.0):
                    collapses += 1

            n_seqs = len(mrows)
            resets = sum(int(r["n_reset"]) for r in mrows)
            cov_avg = mean([safe_float(r["coverage"]) for r in mrows])
            ate6_gm = gmean([safe_float(r["ate6"]) for r in mrows])
            se3_gm = gmean([safe_float(r["ate6_se3"]) for r in mrows])
            kf_ate6_gm = gmean([safe_float(r["ate6"]) for r in krows])
            rpe1_p50 = median([safe_float(r["rpe1_t50"]) for r in mrows])
            rpe5_p50 = median([safe_float(r["rpe5_t50"]) for r in mrows])
            rev90_gm = gmean([safe_float(r["rev_t90"]) for r in krows])
            fms_p50 = median([safe_float(r["frame_ms50"]) for r in mrows])
            n_loops, n_fa = loops_by.get(run_key, (0, 0))

            rec = {
                "variant": v["variant"],
                "group": v["group"],
                "overrides": v["overrides"] or "(baseline)",
                "n_seqs": n_seqs,
                "collapses": collapses,
                "resets": resets,
                "cov": cov_avg,
                "ate6": ate6_gm,
                "se3": se3_gm,
                "kf_ate6": kf_ate6_gm,
                "rpe1": rpe1_p50,
                "rpe5": rpe5_p50,
                "rev90": rev90_gm,
                "fms": fms_p50,
                "loops": n_loops,
                "fa": n_fa,
            }
            if v["variant"] == "base":
                base_sum = rec
            summaries.append(rec)

        if not summaries:
            continue

        # Compute composite relative score vs baseline (lower is better)
        b = base_sum or summaries[0]
        for rec in summaries:
            r_ate = (rec["ate6"] / b["ate6"]) if (b["ate6"] > 0 and not math.isnan(rec["ate6"])) else 1.0
            r_rpe1 = (rec["rpe1"] / b["rpe1"]) if (b["rpe1"] > 0 and not math.isnan(rec["rpe1"])) else 1.0
            r_rpe5 = (rec["rpe5"] / b["rpe5"]) if (b["rpe5"] > 0 and not math.isnan(rec["rpe5"])) else 1.0
            r_fms = (rec["fms"] / b["fms"]) if (b["fms"] > 0 and not math.isnan(rec["fms"])) else 1.0
            r_rst = (rec["resets"] - b["resets"]) * 0.05  # penalize extra resets strongly
            rec["score"] = 0.40 * r_ate + 0.25 * r_rpe1 + 0.20 * r_rpe5 + 0.15 * r_fms + r_rst

        lines.append(f"## {plat.upper()} Sweep Results ({len(summaries)} variants)")
        lines.append("")
        lines.append("| group | variant | seqs | col | rst | cov | ate6 gm | kf_ate6 | rpe1 % | rpe5 % | rev90 | FA/loop | ms p50 | score | overrides |")
        lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|")

        # Sort by collapse, then resets <= base preferred, then score
        ranked = sorted(summaries, key=lambda x: (x["collapses"] > 0, x["collapses"], x["score"]))
        for rec in ranked:
            tag = " **" if rec["variant"] == "base" else ""
            lines.append(
                f"| {rec['group']} | `{rec['variant']}` | {rec['n_seqs']} | {rec['collapses']} | {rec['resets']} | "
                f"{fmt(rec['cov'], 3)} | {fmt(rec['ate6'], 4)} | {fmt(rec['kf_ate6'], 4)} | "
                f"{fmt(rec['rpe1'], 2)} | {fmt(rec['rpe5'], 2)} | {fmt(rec['rev90'], 3)} | "
                f"{rec['fa']}/{rec['loops']} | {fmt(rec['fms'], 1)} | {fmt(rec['score'], 3)} | `{rec['overrides']}` |"
            )

        # Per-group winners (strictly better than baseline, 0 collapse, resets <= base)
        lines.append("")
        lines.append(f"### {plat.upper()} 추천 최적 파라미터 (그룹별 기준선 개선 항목)")
        lines.append("")
        by_grp = defaultdict(list)
        for rec in summaries:
            if rec["group"] != "baseline":
                by_grp[rec["group"]].append(rec)

        rec_flags = []
        for grp, items in sorted(by_grp.items()):
            valid = [x for x in items if x["collapses"] == 0 and x["resets"] <= b["resets"] and x["score"] < b["score"] - 0.01]
            if not valid:
                continue
            best = min(valid, key=lambda x: x["score"])
            rec_flags.append(best["overrides"])
            lines.append(
                f"- **{grp}** → `{best['variant']}` (`{best['overrides']}`): "
                f"rst `{b['resets']}→{best['resets']}`, ate6 `{fmt(b['ate6'],4)}→{fmt(best['ate6'],4)}`, "
                f"rpe1 `{fmt(b['rpe1'],2)}→{fmt(best['rpe1'],2)}%`, ms `{fmt(b['fms'],1)}→{fmt(best['fms'],1)}` (score {fmt(best['score'],3)})"
            )
        if not rec_flags:
            lines.append("- 기준선(`base`)을 유의미하게 상회하는(붕괴 0 · 리셋 ≤ 기준선 · score < 0.99) 단일 파라미터 없음.")
        else:
            lines.append("")
            lines.append(f"**후보 결합 테스트 명령 ({plat.upper()}):**")
            lines.append("```bash")
            cfg_name = "uav_imu_mono.cfg" if plat == "uav" else "ugv_wheel_imu_mono.cfg"
            lines.append(f"docker/run.sh \"scripts/run_set.sh {plat}_combo --seqs {plat} -j 4 -- --config /light_slam/config/{cfg_name} {' '.join(rec_flags)}\"")
            lines.append("```")
        lines.append("")

    report_path = os.path.join(sweep_dir, "report.md")
    with open(report_path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"Wrote {report_path}")
    print("\n".join(lines[:40]))


if __name__ == "__main__":
    main()
