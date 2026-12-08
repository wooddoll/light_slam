#!/usr/bin/env python3
"""Summarise scripts/run_seg.sh runs: initialisations, resets, quick fails, tracked share.

  tools/seg_summary.py results/runs/NAME.s [results/runs/OTHER.s ...]

quick fail = a reset with <= 5 keyframes since the last init (the post-init reset).
settle = seconds from the first frame to the first init that survives 3 s (or the segment end).
"""
import re, sys, glob, os, statistics as st
from collections import defaultdict

def run_stats(d):
    ev = open(f"{d}/events.log").read().splitlines()
    rows = open(f"{d}/timing.csv").read().splitlines()[1:]
    if not rows: return None
    t_first, t_last = float(rows[0].split(',')[0]), float(rows[-1].split(',')[0])
    inits, resets, qf = [], [], 0
    for l in ev:
        m = re.match(r"init at ([0-9.]+[0-9])", l)
        if m: inits.append(float(m.group(1)))
        m = re.match(r"reset at ([0-9.]+) \(tracking lost, (\d+) keyframes", l)
        if m:
            resets.append(float(m.group(1)))
            qf += int(m.group(2)) <= 5
    settle = t_last - t_first
    for ti in inits:
        nxt = [r for r in resets if r > ti]
        if (nxt[0] if nxt else t_last) - ti >= 3 or not nxt:
            settle = ti - t_first; break
    m = re.search(r"(\d+) frames, (\d+) poses written", open(f"{d}/events.log").read())
    tracked = int(m.group(2)) / max(1, int(m.group(1))) if m else float('nan')
    return dict(init=len(inits), reset=len(resets), qf=qf, settle=settle, tracked=tracked)

def main():
    print("| set | segment | runs | inits | resets | quick fails | settle s p50/max | tracked p50/min |")
    print("|---|---|---|---|---|---|---|---|")
    tot = defaultdict(lambda: defaultdict(float))
    for root in sys.argv[1:]:
        name = os.path.basename(root.rstrip('/'))
        for seg in sorted(glob.glob(f"{root}/*@*")):
            rs = [r for r in (run_stats(d) for d in sorted(glob.glob(f"{seg}/o*_s*"))) if r]
            if not rs: continue
            S = lambda k: sum(r[k] for r in rs)
            se = [r['settle'] for r in rs]; tr = [r['tracked'] for r in rs]
            print(f"| `{name}` | {os.path.basename(seg)} | {len(rs)} | {S('init')} | {S('reset')} | {S('qf')} | "
                  f"{st.median(se):.1f} / {max(se):.1f} | {st.median(tr):.2f} / {min(tr):.2f} |")
            for k in ('init', 'reset', 'qf'): tot[name][k] += S(k)
            tot[name]['tracked'] += sum(tr); tot[name]['n'] += len(rs)
    for name, t in tot.items():
        print(f"| `{name}` | **all** | {int(t['n'])} | {int(t['init'])} | {int(t['reset'])} | {int(t['qf'])} | | mean {t['tracked']/t['n']:.2f} |")

main()
