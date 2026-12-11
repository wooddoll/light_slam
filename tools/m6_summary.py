#!/usr/bin/env python3
"""Summarize M6 tracking failure recovery scenario runs.

Scans <root> for any (run, seq) directory containing events.log, parses
tracking/recovery events and optional state.csv diagnostics, merges optional
eval.py metric/sim3/kf CSVs, and prints a GitHub-flavored Markdown table
with a per-run summary footer.

  m6_summary.py --root results/m6 [--metric m.csv] [--sim3 s.csv] [--kf kf.csv] [--out summary.md]
"""
import argparse
import csv
import math
import os
import re
import statistics
from collections import defaultdict

RE_RESET = re.compile(r"reset at ")
RE_HEALTH_RESET = re.compile(r"reset at .*\((?:health |vi scale )")
RE_COAST_REC = re.compile(r"vi coast recovered (\d+) lost frames")
RE_COAST_OUT = re.compile(r"coast output: (\d+) frames")
RE_SM_FREEZE = re.compile(r"submap frozen at |prev map frozen at ")
RE_SM_RELOC = re.compile(r"reloc submap at |reloc prev at ")
RE_SM_MERGE = re.compile(r"submap merge at ")
RE_RELOC_LOST = re.compile(r"reloc lost at ")

STATE_NAMES = {0: "NotInit", 1: "Ok", 2: "Coast", 3: "Reloc", 4: "Lost"}
COLLAPSE_SDRIFT90 = 30.0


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


def geom_mean(vals):
    """Return geometric mean of positive finite values, or None if empty."""
    pos = [v for v in vals if v is not None and math.isfinite(v) and v > 0.0]
    if not pos:
        return None
    return math.exp(sum(math.log(v) for v in pos) / len(pos))


def read_eval_csv(path):
    """Read an eval.py CSV into a dict keyed by (run, seq)."""
    out = {}
    if not path:
        return out
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            run = row.get("name")
            if run is None:
                run = row.get("run")
            seq = row.get("sequence")
            if seq is None:
                seq = row.get("seq")
            if run is not None and seq is not None:
                out[(run, seq)] = row
    return out


def parse_events_log(path):
    """Parse M6 recovery counters from events.log."""
    counts = {
        "resets": 0,
        "health_resets": 0,
        "coast_rec": 0,
        "coast_out": 0,
        "submap_frozen": 0,
        "submap_reloc": 0,
        "submap_merge": 0,
        "reloc_lost": 0,
    }
    with open(path) as f:
        for line in f:
            if RE_RESET.search(line):
                counts["resets"] += 1
            if RE_HEALTH_RESET.search(line):
                counts["health_resets"] += 1
            m = RE_COAST_REC.search(line)
            if m:
                counts["coast_rec"] += int(m.group(1))
            m = RE_COAST_OUT.search(line)
            if m:
                counts["coast_out"] += int(m.group(1))
            if RE_SM_FREEZE.search(line):
                counts["submap_frozen"] += 1
            if RE_SM_RELOC.search(line):
                counts["submap_reloc"] += 1
            if RE_SM_MERGE.search(line):
                counts["submap_merge"] += 1
            if RE_RELOC_LOST.search(line):
                counts["reloc_lost"] += 1
    return counts


def parse_state_csv(path):
    """Parse per-frame state.csv for state counts, coast duration, and sig_p stats."""
    state_counts = {k: 0 for k in STATE_NAMES}
    max_coast_s = None
    ok_sig_p = []
    coast_sig_p = []
    if not os.path.isfile(path):
        return {
            "state_counts": state_counts,
            "max_coast_s": None,
            "ok_sig_p": None,
            "coast_sig_p": None,
        }
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            st_f = fnum(row.get("state"))
            if st_f is None:
                continue
            st = int(st_f)
            state_counts[st] = state_counts.get(st, 0) + 1
            if st == 2:
                cs = fnum(row.get("coast_s"))
                if cs is not None and (max_coast_s is None or cs > max_coast_s):
                    max_coast_s = cs
            if st in (1, 2):
                spx = fnum(row.get("sig_px"))
                spy = fnum(row.get("sig_py"))
                spz = fnum(row.get("sig_pz"))
                if (
                    spx is not None
                    and spy is not None
                    and spz is not None
                    and spx >= 0.0
                    and spy >= 0.0
                    and spz >= 0.0
                ):
                    sp = math.sqrt(spx * spx + spy * spy + spz * spz)
                    if st == 1:
                        ok_sig_p.append(sp)
                    else:
                        coast_sig_p.append(sp)
    return {
        "state_counts": state_counts,
        "max_coast_s": max_coast_s,
        "ok_sig_p": statistics.median(ok_sig_p) if ok_sig_p else None,
        "coast_sig_p": max(coast_sig_p) if coast_sig_p else None,
    }


def discover_runs(root):
    """Find all (run, seq, dirpath) under root containing events.log."""
    root_abs = os.path.abspath(root)
    found = []
    for dirpath, _, files in os.walk(root_abs):
        if "events.log" not in files:
            continue
        if os.path.abspath(dirpath) == root_abs:
            continue
        seq = os.path.basename(dirpath)
        parent_dir = os.path.dirname(dirpath)
        run = os.path.relpath(parent_dir, root_abs)
        found.append((run, seq, dirpath))
    found.sort(key=lambda item: (item[0], item[1]))
    return found


def build_rows(root, metric_csv, sim3_csv, kf_csv):
    """Collect and merge per-(run, seq) records."""
    metrics = read_eval_csv(metric_csv)
    sim3 = read_eval_csv(sim3_csv)
    kf = read_eval_csv(kf_csv)

    rows = []
    for run, seq, dirpath in discover_runs(root):
        key = (run, seq)
        ev = parse_events_log(os.path.join(dirpath, "events.log"))
        st = parse_state_csv(os.path.join(dirpath, "state.csv"))

        m_row = metrics.get(key, {})
        s_row = sim3.get(key, {})
        k_row = kf.get(key, {})

        cov = fnum(m_row.get("coverage"))
        ate6 = fnum(m_row.get("ate6"))
        kf_ate6 = fnum(k_row.get("kf_ate6"))
        if kf_ate6 is None:
            kf_ate6 = fnum(k_row.get("ate6"))
        sdrift90 = fnum(s_row.get("sdrift90"))
        if sdrift90 is None:
            sdrift90 = fnum(m_row.get("sdrift90"))
        collapse = None if sdrift90 is None else (sdrift90 > COLLAPSE_SDRIFT90)

        rows.append(
            {
                "run": run,
                "seq": seq,
                "collapse": collapse,
                "resets": ev["resets"],
                "health": ev["health_resets"],
                "cov": cov,
                "ate6": ate6,
                "kf_ate6": kf_ate6,
                "sdrift90": sdrift90,
                "coast_out": ev["coast_out"],
                "coast_rec": ev["coast_rec"],
                "max_coast_s": st["max_coast_s"],
                "sm_freeze": ev["submap_frozen"],
                "sm_reloc": ev["submap_reloc"],
                "sm_merge": ev["submap_merge"],
                "reloc_lost": ev["reloc_lost"],
                "ok_sig_p": st["ok_sig_p"],
                "coast_sig_p": st["coast_sig_p"],
                "state_counts": st["state_counts"],
            }
        )
    return rows


def render_markdown(rows):
    """Render the per-sequence table and per-run summary footer."""
    lines = [
        "| run | seq | collapse | resets | health | cov | ate6 | kf_ate6 | sdrift90 | coast_out | coast_rec | max_coast_s | sm_freeze | sm_reloc | sm_merge | ok_sig_p | coast_sig_p |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        col_str = "-" if r["collapse"] is None else ("YES" if r["collapse"] else "no")
        lines.append(
            "| "
            + " | ".join(
                [
                    r["run"],
                    r["seq"],
                    col_str,
                    str(r["resets"]),
                    str(r["health"]),
                    fmt(r["cov"], ".2f"),
                    fmt(r["ate6"], ".3f"),
                    fmt(r["kf_ate6"], ".3f"),
                    fmt(r["sdrift90"], ".1f"),
                    str(r["coast_out"]),
                    str(r["coast_rec"]),
                    fmt(r["max_coast_s"], ".2f"),
                    str(r["sm_freeze"]),
                    str(r["sm_reloc"]),
                    str(r["sm_merge"]),
                    fmt(r["ok_sig_p"], ".3f"),
                    fmt(r["coast_sig_p"], ".3f"),
                ]
            )
            + " |"
        )

    by_run = defaultdict(list)
    for r in rows:
        by_run[r["run"]].append(r)

    lines.append("")
    lines.append("### Summary by run")
    lines.append("")
    lines.append("| run | runs | collapses | resets | health | sm_reloc | sm_merge | mean_cov | gmean_ate6 | gmean_kf_ate6 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|")
    for run in sorted(by_run):
        rs = by_run[run]
        has_collapse = any(r["collapse"] is not None for r in rs)
        n_collapse = str(sum(1 for r in rs if r["collapse"] is True)) if has_collapse else "-"
        covs = [r["cov"] for r in rs if r["cov"] is not None]
        mean_cov = sum(covs) / len(covs) if covs else None
        g_ate6 = geom_mean(r["ate6"] for r in rs)
        g_kf_ate6 = geom_mean(r["kf_ate6"] for r in rs)
        lines.append(
            "| "
            + " | ".join(
                [
                    run,
                    str(len(rs)),
                    n_collapse,
                    str(sum(r["resets"] for r in rs)),
                    str(sum(r["health"] for r in rs)),
                    str(sum(r["sm_reloc"] for r in rs)),
                    str(sum(r["sm_merge"] for r in rs)),
                    fmt(mean_cov, ".2f"),
                    fmt(g_ate6, ".3f"),
                    fmt(g_kf_ate6, ".3f"),
                ]
            )
            + " |"
        )

    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", required=True, help="Root directory containing <run>/<seq>/ directories")
    ap.add_argument("--metric", help="Optional tools/eval.py metric CSV")
    ap.add_argument("--sim3", help="Optional tools/eval.py --sim3 CSV (for sdrift90 collapse check)")
    ap.add_argument("--kf", help="Optional tools/eval.py --traj kf_traj.txt CSV (for kf_ate6)")
    ap.add_argument("--out", help="Optional markdown output file path")
    args = ap.parse_args()

    rows = build_rows(args.root, args.metric, args.sim3, args.kf)
    md = render_markdown(rows)
    if args.out:
        out_dir = os.path.dirname(os.path.abspath(args.out))
        os.makedirs(out_dir, exist_ok=True)
        with open(args.out, "w") as f:
            f.write(md)
    print(md, end="")


if __name__ == "__main__":
    main()
