#!/usr/bin/env python3
"""Comparison tables from tools/eval.py CSVs (dev_plan M0, reports/M<n>.md).

  summarize.py --csv a.csv [b.csv ...] --ref NAME --cmp NAME[,NAME...] [--metrics ...] [--out x.md]

For every metric: one row per sequence with the value of each run name and its change vs the
reference ((x / ref - 1), %), and the geometric mean of the ratios over the sequences both
have (references below 1e-6 are not compared). Then a stability table over every run group (first path component of the run name:
e.g. all perturbations "<name>/o1_s2" count under <name>) and a timing table of the clean runs (run names without "/") that recorded algorithm time.
"""
import argparse
import csv
import math
from collections import defaultdict

DEFAULT_METRICS = ["ate4", "rpe1_t50", "rpe5_t50", "rpe10_t50", "rpe5_r50", "rev_t50", "rev_t90", "rev_r50"]


def fnum(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", nargs="+", required=True)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--cmp", required=True)
    ap.add_argument("--metrics", default=",".join(DEFAULT_METRICS))
    ap.add_argument("--title", default="")
    ap.add_argument("--out")
    a = ap.parse_args()
    rows = []
    for p in a.csv:
        with open(p) as f:
            rows += list(csv.DictReader(f))
    by = defaultdict(dict)
    for r in rows:
        by[r["name"]][r["sequence"]] = r
    names = [a.ref] + [n for n in a.cmp.split(",") if n]
    seqs = sorted({s for n in names for s in by.get(n, {})})
    L = []
    if a.title:
        L.append(f"# {a.title}\n")
    L.append(f"reference: `{a.ref}`; change = x / ref - 1; geo. mean over sequences both runs have\n")
    for m in a.metrics.split(","):
        L.append(f"### {m}\n")
        L.append("| seq | " + " | ".join(f"`{n}`" for n in names) + " |")
        L.append("|---|" + "---|" * len(names))
        logs = defaultdict(list)
        for s in seqs:
            ref = fnum(by.get(a.ref, {}).get(s, {}).get(m))
            cells = []
            for n in names:
                v = fnum(by.get(n, {}).get(s, {}).get(m))
                if v is None:
                    cells.append("-")
                elif n == a.ref or ref is None or ref < 1e-6 or v < 1e-6:
                    cells.append(f"{v:.3f}")
                else:
                    cells.append(f"{v:.3f} ({100 * (v / ref - 1):+.0f}%)")
                    logs[n].append(math.log(v / ref))
            L.append(f"| {s} | " + " | ".join(cells) + " |")
        L.append("| geo. mean change | - | " + " | ".join(
            (f"{100 * (math.exp(sum(logs[n]) / len(logs[n])) - 1):+.1f}% ({len(logs[n])})" if logs[n] else "-") for n in names[1:]) + " |\n")

    # stability over run groups
    groups = defaultdict(list)
    for r in rows:
        groups[r["name"].split("/")[0]].append(r)
    L.append("### stability (all run groups in the CSVs)\n")
    L.append("| group | runs | runs with reset | resets | coverage min / mean |")
    L.append("|---|---|---|---|---|")
    for g in sorted(groups):
        rs = groups[g]
        cov = [fnum(r["coverage"]) for r in rs if fnum(r["coverage"]) is not None]
        nr = [int(r["n_reset"]) for r in rs]
        L.append(f"| `{g}` | {len(rs)} | {sum(1 for x in nr if x > 0)} | {sum(nr)} | "
                 + (f"{min(cov):.2f} / {sum(cov) / len(cov):.2f}" if cov else "-") + " |")
    L.append("")

    # timing (runs that wrote timing.csv)
    tim = [n for n in sorted(by) if "/" not in n and any((fnum(r.get("frame_ms90")) or 0) > 0.01 for r in by[n].values())]
    if tim:
        L.append("### timing (algorithm ms without image I/O, per frame p50 / p90 / max; keyframe p50; n_kf)\n")
        L.append("| run | seq | frame p50 | p90 | max | kf p50 | n_kf |")
        L.append("|---|---|---|---|---|---|---|")
        for n in tim:
            for s in sorted(by[n]):
                r = by[n][s]
                L.append(f"| `{n}` | {s} | {fnum(r['frame_ms50']) or 0:.2f} | {fnum(r['frame_ms90']) or 0:.2f} | "
                         f"{fnum(r['frame_msmax']) or 0:.2f} | {fnum(r['kf_ms50']) or 0:.2f} | {r['n_kf']} |")
        L.append("")
    text = "\n".join(L)
    if a.out:
        open(a.out, "w").write(text)
    print(text)


if __name__ == "__main__":
    main()
