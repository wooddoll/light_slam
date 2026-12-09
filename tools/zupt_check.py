#!/usr/bin/env python3
"""ZUPT still detection against the GT speed (M3 step 4c, results/M3/imu_k.md section 4).

    zupt_check.py RUN_DIR [RUN_DIR ...] [--hold 0.3] [--px 0.3]

Needs a run with vi.zupt=1 (timing.csv columns flow_med and flow_p90: median / p90 KLT flow per
frame, px). The runs behind imu_k.md section 4 are results/runs/zq_log/<seq>, made with
    run_set.sh zq_log --seqs "MH_01_easy MH_04_difficult office1-6 office1-7 cafe1-2 cid_office_3" -- \
        --config /light_slam/config/m2_gftt.cfg --set vi.init=1 --set vi.check_s=5 --set vi.gate=1 \
        --set vi.ba=1 --set vi.realign=1 --set vi.zupt=1
(binary build_snap/run_seq_g33, commit 8d851cb-dirty; the code is in 85d2e3e).

GT speed: central difference of the GT positions, interpolated at the frame times.
  still   GT speed < 0.01 m/s;  moving  GT speed > 0.05 m/s
For each rule (flow quantile < px), a frame is detected still once the rule has held for --hold s
(the vi.zupt_s persistence). Printed: still-frame flow (p50 / p95), recall on still frames, false
detections on moving frames, and the share of frames with exactly zero p90 flow.
"""
import argparse
import csv
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402


def held(mask, t, hold):
    n = max(1, int(round(hold / np.median(np.diff(t)))))
    out, c = np.zeros(len(mask), bool), 0
    for i, x in enumerate(mask):
        c = c + 1 if x else 0
        out[i] = c >= n
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--hold", type=float, default=0.3)
    ap.add_argument("--px", type=float, default=0.3)
    a = ap.parse_args()
    for d in a.runs:
        d = d.rstrip("/")
        seq = os.path.basename(d)
        rows = [r for r in csv.DictReader(open(os.path.join(d, "timing.csv"))) if r.get("flow_p90") not in (None, "")]
        if not rows:
            print(f"{seq}: no flow columns (run with vi.zupt=1)")
            continue
        t = np.array([float(r["t"]) for r in rows])
        fm = np.array([float(r["flow_med"]) for r in rows])
        f9 = np.array([float(r["flow_p90"]) for r in rows])
        g = ev.read_gt(seq)
        v = np.linalg.norm(np.gradient(g[1], g[0], axis=0), axis=1)
        vs = np.interp(t, g[0], v, left=np.nan, right=np.nan)
        ok = np.isfinite(vs)
        st, mv = ok & (vs < 0.01), ok & (vs > 0.05)
        q = lambda x, p: np.percentile(x, p) if len(x) else float("nan")
        line = [f"{seq:16s} still {st.sum():5d} fr, flow med p50/p95 {q(fm[st], 50):.2f}/{q(fm[st], 95):.2f}, "
                f"p90 p50/p95 {q(f9[st], 50):.2f}/{q(f9[st], 95):.2f}; zero-p90 frames {np.mean(f9 == 0) * 100:.1f}%"]
        for name, m in (("med", fm < a.px), ("p90", f9 < a.px)):
            s = held(m, t, a.hold)
            rec = np.mean(s[st]) * 100 if st.any() else float("nan")
            line.append(f"  {name} < {a.px}: recall {rec:.0f}%, false {np.mean(s[mv]) * 100:.1f}%")
        print("\n".join(line))


if __name__ == "__main__":
    main()
