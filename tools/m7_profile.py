#!/usr/bin/env python3
"""M7-3 DSP profiling summary from light_slam timing.csv files.

Scans <root>/<run>/<seq>/timing.csv for runs matching --names (matching eval.py),
computes per-(run, seq) and per-run aggregate timing, kernel, phase opcount, and
DSP headroom statistics, and prints/writes Markdown tables and an optional CSV.

  python3 tools/m7_profile.py --root results/runs --names REGEX [--out report.md] [--csv out.csv] [--sram-kb 256] [--dsp-gops 1.0]
"""
import argparse
import csv
import math
import os
import re
from collections import defaultdict

BA_OP_PHASES = (
    ("ops_ba_lin", "lin"),
    ("ops_ba_schur", "schur"),
    ("ops_ba_solve", "solve"),
    ("ops_ba_backsub", "backsub"),
    ("ops_ba_eval", "eval"),
    ("ops_ba_imu", "imu"),
)

CSV_FIELDS = [
    "level",
    "run",
    "seq",
    "n_frames",
    "n_ba",
    "total_ms_p50",
    "total_ms_p90",
    "track_ms_p50",
    "track_ms_p90",
    "ba_ms_p50",
    "ba_ms_p90",
    "ba_ms_max",
    "ba_iters_mean",
    "ba_iters_p90",
    "ba_dim_p50",
    "ba_dim_max",
    "ba_arena_kb_p50",
    "ba_arena_kb_p90",
    "ba_arena_kb_max",
    "pose_iters_mean",
    "pose_iters_p90",
    "ops_pose_p50",
    "ops_pose_p90",
    "ops_ba_total_p50",
    "ops_ba_total_p90",
    "ops_ba_total_max",
    "ops_ba_lin_p50",
    "ops_ba_lin_p90",
    "ops_ba_lin_pct",
    "ops_ba_schur_p50",
    "ops_ba_schur_p90",
    "ops_ba_schur_pct",
    "ops_ba_solve_p50",
    "ops_ba_solve_p90",
    "ops_ba_solve_pct",
    "ops_ba_backsub_p50",
    "ops_ba_backsub_p90",
    "ops_ba_backsub_pct",
    "ops_ba_eval_p50",
    "ops_ba_eval_p90",
    "ops_ba_eval_pct",
    "ops_ba_imu_p50",
    "ops_ba_imu_p90",
    "ops_ba_imu_pct",
    "sram_kb_budget",
    "sram_headroom_pct",
    "sram_status",
    "dsp_gops_budget",
    "est_ba_ms_p50",
    "est_ba_ms_p90",
    "est_ba_ms_max",
    "pose_mops_20hz_p50",
    "pose_mops_20hz_p90",
    "ba_mops_5hz_p50",
    "ba_mops_5hz_p90",
    "total_mops_p50",
    "total_mops_p90",
    "total_mops_mean",
    "dsp_util_p90_pct",
    "dsp_status",
]


def fnum(val):
    """Parse val as a finite float, returning None if missing or non-finite."""
    if val is None or val == "":
        return None
    try:
        v = float(val)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def fmt(val, spec):
    """Format a float with spec, or '-' if None."""
    return "-" if val is None else format(val, spec)


def fmt_pair(a, b, spec, sep=" / "):
    """Format two optional numbers, or '-' if both are None."""
    if a is None and b is None:
        return "-"
    return f"{fmt(a, spec)}{sep}{fmt(b, spec)}"


def fmt_triple(a, b, c, spec, sep=" / "):
    """Format three optional numbers, or '-' if all are None."""
    if a is None and b is None and c is None:
        return "-"
    return f"{fmt(a, spec)}{sep}{fmt(b, spec)}{sep}{fmt(c, spec)}"


def pct(vals, p):
    """Linear-interpolated percentile (matching numpy.percentile), or None if empty."""
    if not vals:
        return None
    s = sorted(vals)
    if len(s) == 1:
        return float(s[0])
    k = (len(s) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return float(s[int(k)])
    return float(s[f] * (c - k) + s[c] * (k - f))


def mean(vals):
    """Arithmetic mean, or None if empty."""
    return (sum(vals) / len(vals)) if vals else None


def discover_timings(root, names_regex):
    """Find all (run, seq, timing_csv_path) under root matching names_regex."""
    pat = re.compile(names_regex)
    root_abs = os.path.abspath(root)
    found = []
    for dirpath, _, files in os.walk(root_abs):
        if "timing.csv" not in files:
            continue
        rel = os.path.relpath(dirpath, root_abs)
        name, seq = os.path.dirname(rel), os.path.basename(rel)
        if not name or not pat.fullmatch(name):
            continue
        found.append((name, seq, os.path.join(dirpath, "timing.csv")))
    found.sort(key=lambda item: (item[0], item[1]))
    return found


def read_timing_csv(path):
    """Read frame timing rows from timing.csv, skipping incomplete trailing rows."""
    frames = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or "total_ms" not in reader.fieldnames:
            return frames
        for r in reader:
            total_ms = fnum(r.get("total_ms"))
            if total_ms is None:
                continue
            ba_ms = fnum(r.get("ba_ms"))
            ba_iters = fnum(r.get("ba_iters"))
            frame = {
                "total_ms": total_ms,
                "track_ms": fnum(r.get("track_ms")),
                "ba_ms": ba_ms,
                "ba_iters": ba_iters,
                "ba_dim": fnum(r.get("ba_dim")),
                "ba_arena_kb": fnum(r.get("ba_arena_kb")),
                "pose_iters": fnum(r.get("pose_iters")),
                "ops_pose": fnum(r.get("ops_pose")),
                "is_ba": ((ba_iters or 0.0) > 0.0) or ((ba_ms or 0.0) > 0.0),
            }
            for col, _ in BA_OP_PHASES:
                frame[col] = fnum(r.get(col))
            frames.append(frame)

    if not frames:
        return frames

    # Clear per-file unrecorded stats (e.g. Ceres / non-cfloat runs emit all zeros)
    # so pooling sequences into a per-run aggregate does not mix zeros with recorded runs.
    if not any((fr["ba_iters"] or 0.0) > 0.0 for fr in frames):
        for fr in frames:
            fr["ba_iters"] = None
            fr["ba_dim"] = None
    if not any((fr["ba_arena_kb"] or 0.0) > 0.0 for fr in frames):
        for fr in frames:
            fr["ba_arena_kb"] = None
    if not any((fr["pose_iters"] or 0.0) > 0.0 for fr in frames):
        for fr in frames:
            fr["pose_iters"] = None
    if not any((fr["ops_pose"] or 0.0) > 0.0 for fr in frames):
        for fr in frames:
            fr["ops_pose"] = None
    if not any((fr[col] or 0.0) > 0.0 for fr in frames for col, _ in BA_OP_PHASES):
        for fr in frames:
            for col, _ in BA_OP_PHASES:
                fr[col] = None
    return frames


def compute_stats(level, run, seq, frames, sram_kb, dsp_gops):
    """Compute timing, kernel, phase opcount, and DSP headroom stats for frames."""
    ba_frames = [f for f in frames if f["is_ba"]]
    total_vals = [f["total_ms"] for f in frames]
    track_vals = [f["track_ms"] for f in frames if f["track_ms"] is not None]
    ba_ms_vals = [f["ba_ms"] for f in ba_frames if f["ba_ms"] is not None]

    ba_iters_vals = [f["ba_iters"] for f in ba_frames if f["ba_iters"] is not None]
    ba_dim_vals = [f["ba_dim"] for f in ba_frames if f["ba_dim"] is not None]
    ba_arena_vals = [f["ba_arena_kb"] for f in ba_frames if f["ba_arena_kb"] is not None]
    pose_iters_vals = [f["pose_iters"] for f in frames if f["pose_iters"] is not None]

    ops_pose_vals = [f["ops_pose"] for f in frames if f["ops_pose"] is not None]

    row = {
        "level": level,
        "run": run,
        "seq": seq,
        "n_frames": len(frames),
        "n_ba": len(ba_frames),
        "total_ms_p50": pct(total_vals, 50),
        "total_ms_p90": pct(total_vals, 90),
        "track_ms_p50": pct(track_vals, 50),
        "track_ms_p90": pct(track_vals, 90),
        "ba_ms_p50": pct(ba_ms_vals, 50),
        "ba_ms_p90": pct(ba_ms_vals, 90),
        "ba_ms_max": max(ba_ms_vals) if ba_ms_vals else None,
        "ba_iters_mean": mean(ba_iters_vals),
        "ba_iters_p90": pct(ba_iters_vals, 90),
        "ba_dim_p50": pct(ba_dim_vals, 50),
        "ba_dim_max": max(ba_dim_vals) if ba_dim_vals else None,
        "ba_arena_kb_p50": pct(ba_arena_vals, 50),
        "ba_arena_kb_p90": pct(ba_arena_vals, 90),
        "ba_arena_kb_max": max(ba_arena_vals) if ba_arena_vals else None,
        "pose_iters_mean": mean(pose_iters_vals),
        "pose_iters_p90": pct(pose_iters_vals, 90),
        "ops_pose_p50": pct(ops_pose_vals, 50),
        "ops_pose_p90": pct(ops_pose_vals, 90),
        "ops_pose_mean": mean(ops_pose_vals),
        "sram_kb_budget": sram_kb,
        "dsp_gops_budget": dsp_gops,
    }

    # BA phase opcounts (over BA frames, when any BA phase opcount is non-zero)
    ba_totals = [
        sum((f[col] or 0.0) for col, _ in BA_OP_PHASES)
        for f in ba_frames
        if any(f[col] is not None for col, _ in BA_OP_PHASES)
    ]
    has_ba_ops = bool(ba_totals) and any(v > 0.0 for v in ba_totals)
    if has_ba_ops:
        sum_ba_total = sum(ba_totals)
        row["ops_ba_total_p50"] = pct(ba_totals, 50)
        row["ops_ba_total_p90"] = pct(ba_totals, 90)
        row["ops_ba_total_max"] = max(ba_totals)
        row["ops_ba_total_mean"] = mean(ba_totals)
        for col, _ in BA_OP_PHASES:
            pvals = [
                (f[col] or 0.0)
                for f in ba_frames
                if any(f[c] is not None for c, _ in BA_OP_PHASES)
            ]
            row[f"{col}_p50"] = pct(pvals, 50)
            row[f"{col}_p90"] = pct(pvals, 90)
            row[f"{col}_pct"] = (100.0 * sum(pvals) / sum_ba_total) if sum_ba_total > 0.0 else None
    else:
        row["ops_ba_total_p50"] = None
        row["ops_ba_total_p90"] = None
        row["ops_ba_total_max"] = None
        row["ops_ba_total_mean"] = None
        for col, _ in BA_OP_PHASES:
            row[f"{col}_p50"] = None
            row[f"{col}_p90"] = None
            row[f"{col}_pct"] = None

    # DSP SRAM headroom
    arena_peak = row["ba_arena_kb_max"]
    if arena_peak is not None and sram_kb > 0.0:
        row["sram_headroom_pct"] = 100.0 * (sram_kb - arena_peak) / sram_kb
        row["sram_status"] = "PASS" if arena_peak <= sram_kb else "WARN"
    else:
        row["sram_headroom_pct"] = None
        row["sram_status"] = "-"

    # DSP throughput & BA cycle time headroom (20 Hz frame rate, 5 Hz KF/BA rate)
    dsp_ops_per_ms = dsp_gops * 1e6
    dsp_mops_cap = dsp_gops * 1000.0
    if has_ba_ops and dsp_ops_per_ms > 0.0:
        row["est_ba_ms_p50"] = row["ops_ba_total_p50"] / dsp_ops_per_ms
        row["est_ba_ms_p90"] = row["ops_ba_total_p90"] / dsp_ops_per_ms
        row["est_ba_ms_max"] = row["ops_ba_total_max"] / dsp_ops_per_ms
    else:
        row["est_ba_ms_p50"] = None
        row["est_ba_ms_p90"] = None
        row["est_ba_ms_max"] = None

    has_any_ops = bool(ops_pose_vals) or has_ba_ops
    if has_any_ops and dsp_mops_cap > 0.0:
        p_p50 = row["ops_pose_p50"] or 0.0
        p_p90 = row["ops_pose_p90"] or 0.0
        p_mean = row["ops_pose_mean"] or 0.0
        b_p50 = row["ops_ba_total_p50"] or 0.0
        b_p90 = row["ops_ba_total_p90"] or 0.0
        b_mean = row["ops_ba_total_mean"] or 0.0
        row["pose_mops_20hz_p50"] = p_p50 * 20.0 / 1e6
        row["pose_mops_20hz_p90"] = p_p90 * 20.0 / 1e6
        row["ba_mops_5hz_p50"] = b_p50 * 5.0 / 1e6
        row["ba_mops_5hz_p90"] = b_p90 * 5.0 / 1e6
        row["total_mops_p50"] = (p_p50 * 20.0 + b_p50 * 5.0) / 1e6
        row["total_mops_p90"] = (p_p90 * 20.0 + b_p90 * 5.0) / 1e6
        row["total_mops_mean"] = (p_mean * 20.0 + b_mean * 5.0) / 1e6
        row["dsp_util_p90_pct"] = 100.0 * row["total_mops_p90"] / dsp_mops_cap
        row["dsp_status"] = "PASS" if row["total_mops_p90"] <= dsp_mops_cap else "WARN"
    else:
        row["pose_mops_20hz_p50"] = None
        row["pose_mops_20hz_p90"] = None
        row["ba_mops_5hz_p50"] = None
        row["ba_mops_5hz_p90"] = None
        row["total_mops_p50"] = None
        row["total_mops_p90"] = None
        row["total_mops_mean"] = None
        row["dsp_util_p90_pct"] = None
        row["dsp_status"] = "-"

    return row


def _mops(val):
    """Convert raw op count to mega-ops (Mops), preserving None."""
    return None if val is None else val / 1e6


def _render_timing_table(rows, lines):
    lines.append(
        "| run | seq | n_frames | n_ba | total p50/p90 (ms) | track p50/p90 (ms) "
        "| ba p50/p90/max (ms) | ba_iters mean/p90 | ba_dim p50/max "
        "| ba_arena p50/p90/max (KB) | pose_iters mean/p90 |"
    )
    lines.append("|---|---|---:|---:|---|---|---|---|---|---|---|")
    for r in rows:
        lines.append(
            "| "
            + " | ".join(
                [
                    f"`{r['run']}`",
                    r["seq"],
                    str(r["n_frames"]),
                    str(r["n_ba"]),
                    fmt_pair(r["total_ms_p50"], r["total_ms_p90"], ".2f"),
                    fmt_pair(r["track_ms_p50"], r["track_ms_p90"], ".2f"),
                    fmt_triple(r["ba_ms_p50"], r["ba_ms_p90"], r["ba_ms_max"], ".2f"),
                    fmt_pair(r["ba_iters_mean"], r["ba_iters_p90"], ".1f"),
                    fmt_pair(r["ba_dim_p50"], r["ba_dim_max"], ".0f"),
                    fmt_triple(r["ba_arena_kb_p50"], r["ba_arena_kb_p90"], r["ba_arena_kb_max"], ".1f"),
                    fmt_pair(r["pose_iters_mean"], r["pose_iters_p90"], ".1f"),
                ]
            )
            + " |"
        )


def _render_opcount_table(rows, lines):
    lines.append(
        "| run | seq | ops_pose p50/p90 (Mops) | ops_ba_total p50/p90/max (Mops) "
        "| lin (%) | schur (%) | solve (%) | backsub (%) | eval (%) | imu (%) |"
    )
    lines.append("|---|---|---|---|---:|---:|---:|---:|---:|---:|")
    for r in rows:
        lines.append(
            "| "
            + " | ".join(
                [
                    f"`{r['run']}`",
                    r["seq"],
                    fmt_pair(_mops(r["ops_pose_p50"]), _mops(r["ops_pose_p90"]), ".3f"),
                    fmt_triple(
                        _mops(r["ops_ba_total_p50"]),
                        _mops(r["ops_ba_total_p90"]),
                        _mops(r["ops_ba_total_max"]),
                        ".2f",
                    ),
                    fmt(r["ops_ba_lin_pct"], ".1f"),
                    fmt(r["ops_ba_schur_pct"], ".1f"),
                    fmt(r["ops_ba_solve_pct"], ".1f"),
                    fmt(r["ops_ba_backsub_pct"], ".1f"),
                    fmt(r["ops_ba_eval_pct"], ".1f"),
                    fmt(r["ops_ba_imu_pct"], ".1f"),
                ]
            )
            + " |"
        )


def _render_headroom_table(rows, lines):
    lines.append(
        "| run | seq | arena_peak (KB) | sram_headroom (%) | sram "
        "| est_ba p50/p90 (ms) | pose_20Hz p50/p90 (MOPS) | ba_5Hz p50/p90 (MOPS) "
        "| total p50/p90 (MOPS) | dsp_util p90 (%) | dsp |"
    )
    lines.append("|---|---|---:|---:|---|---|---|---|---|---:|---|")
    for r in rows:
        lines.append(
            "| "
            + " | ".join(
                [
                    f"`{r['run']}`",
                    r["seq"],
                    fmt(r["ba_arena_kb_max"], ".1f"),
                    fmt(r["sram_headroom_pct"], "+.1f"),
                    r["sram_status"],
                    fmt_pair(r["est_ba_ms_p50"], r["est_ba_ms_p90"], ".2f"),
                    fmt_pair(r["pose_mops_20hz_p50"], r["pose_mops_20hz_p90"], ".2f"),
                    fmt_pair(r["ba_mops_5hz_p50"], r["ba_mops_5hz_p90"], ".2f"),
                    fmt_pair(r["total_mops_p50"], r["total_mops_p90"], ".2f"),
                    fmt(r["dsp_util_p90_pct"], ".1f"),
                    r["dsp_status"],
                ]
            )
            + " |"
        )


def render_markdown(seq_rows, run_rows, root, names, sram_kb, dsp_gops):
    """Render Markdown profiling tables for per-(run, seq) and per-run aggregates."""
    lines = [
        "# M7-3 DSP Profiling Report",
        "",
        f"root: `{root}` | names: `{names}` | SRAM budget: `{sram_kb:g} KB` | DSP budget: `{dsp_gops:g} GOPS` (`{dsp_gops * 1000.0:g} MOPS` @ 20 Hz frame / 5 Hz KF)",
        "",
    ]
    if not seq_rows:
        lines.append("_No matching `timing.csv` files found._")
        return "\n".join(lines) + "\n"

    lines.append("## Timing & Kernel Stats (per run, seq)")
    lines.append("")
    _render_timing_table(seq_rows, lines)
    lines.append("")

    lines.append("## Timing & Kernel Aggregate (by run)")
    lines.append("")
    _render_timing_table(run_rows, lines)
    lines.append("")

    has_ops = any(
        r["ops_pose_p50"] is not None or r["ops_ba_total_p50"] is not None
        for r in seq_rows
    )
    lines.append("## Phase Opcounts")
    lines.append("")
    if has_ops:
        lines.append("### Per (run, seq)")
        lines.append("")
        _render_opcount_table(seq_rows, lines)
        lines.append("")
        lines.append("### Aggregate by run")
        lines.append("")
        _render_opcount_table(run_rows, lines)
        lines.append("")
    else:
        lines.append("_No non-zero `ops_*` columns found (enable `cfloat` / `kernel.opcount=1` to record phase opcounts)._")
        lines.append("")

    lines.append("## DSP Headroom Summary")
    lines.append("")
    lines.append("### Per (run, seq)")
    lines.append("")
    _render_headroom_table(seq_rows, lines)
    lines.append("")
    lines.append("### Aggregate by run")
    lines.append("")
    _render_headroom_table(run_rows, lines)
    lines.append("")

    return "\n".join(lines)


def write_csv(path, all_rows):
    """Write per-(run, seq) and per-run aggregate rows to CSV."""
    out_dir = os.path.dirname(os.path.abspath(path))
    os.makedirs(out_dir, exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for r in all_rows:
            out = {}
            for k in CSV_FIELDS:
                v = r.get(k)
                if v is None:
                    out[k] = ""
                elif isinstance(v, float):
                    out[k] = round(v, 5)
                else:
                    out[k] = v
            writer.writerow(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", required=True, help="Root directory containing <run>/<seq>/timing.csv")
    ap.add_argument("--names", default=".*", help="Regex on the run name (fullmatch, like eval.py)")
    ap.add_argument("--out", help="Optional Markdown output file path")
    ap.add_argument("--csv", help="Optional CSV output file path")
    ap.add_argument("--sram-kb", type=float, default=256.0, help="Target SRAM budget in KB (default: 256)")
    ap.add_argument("--dsp-gops", type=float, default=1.0, help="Target DSP throughput in GOPS = 1e9 ops/s (default: 1.0)")
    args = ap.parse_args()

    if args.sram_kb <= 0.0:
        ap.error("--sram-kb must be > 0")
    if args.dsp_gops <= 0.0:
        ap.error("--dsp-gops must be > 0")

    entries = discover_timings(args.root, args.names)
    by_run = defaultdict(list)
    seq_rows = []
    for run, seq, path in entries:
        frames = read_timing_csv(path)
        if not frames:
            continue
        seq_rows.append(compute_stats("seq", run, seq, frames, args.sram_kb, args.dsp_gops))
        by_run[run].extend(frames)

    run_rows = [
        compute_stats("run", run, "ALL", by_run[run], args.sram_kb, args.dsp_gops)
        for run in sorted(by_run)
    ]

    md = render_markdown(seq_rows, run_rows, args.root, args.names, args.sram_kb, args.dsp_gops)
    if args.out:
        out_dir = os.path.dirname(os.path.abspath(args.out))
        os.makedirs(out_dir, exist_ok=True)
        with open(args.out, "w") as f:
            f.write(md)
    if args.csv:
        write_csv(args.csv, seq_rows + run_rows)
    print(md, end="")


if __name__ == "__main__":
    main()
