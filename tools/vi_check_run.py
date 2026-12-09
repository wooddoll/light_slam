#!/usr/bin/env python3
"""vi.check_s scales of one run against the GT local scale (M3 5c re-alignment diagnosis).

    vi_check_run.py RUN_DIR [RUN_DIR ...]

For every "vi check at <t>: ... over W s, scale S, gravity G deg" in RUN_DIR/events.log, the GT
local scale is GT path length / estimated path length over the same window [t - W, t] (cut at the
last reset or world frame change). A check is trustworthy when S follows the GT local scale
(results/M3/vi_init.md 3c: |log| p90 5 %); check gravity is printed but does not follow the GT.
Resets, "frame change" (vi init / vi realign) and "vi realign keep gravity" lines are echoed.
Times are seconds from the first pose. Uses tools/eval.py for GT and trajectory reading.
"""
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval as ev  # noqa: E402

LINE = re.compile(r"(reset at|frame change at|vi check at|vi realign keep gravity:) ?([0-9.]*)(.*)")
CHECK = re.compile(r": status (-?\d+), (\d+) keyframes over ([0-9.]+) s, scale (-?[0-9.]+), gravity (-?[0-9.]+)")


def main():
    for d in sys.argv[1:]:
        d = d.rstrip("/")
        seq = os.path.basename(d)
        gt = ev.read_gt(seq)
        t, P, _ = ev.read_tum(os.path.join(d, "traj.txt"))
        Pg, _, ok = ev.associate(t, gt)
        print(f"== {d}")
        print("   t s  check  GT local  gravity deg")
        seg0, t0 = -1.0, t[0]
        for ln in open(os.path.join(d, "events.log")):
            m = LINE.match(ln)
            if not m:
                continue
            if m.group(1) != "vi check at":
                if m.group(2):
                    seg0 = float(m.group(2))
                at = f"{seg0 - t0:.1f} " if m.group(2) else ""
                print(f"  -- {m.group(1)} {at}{m.group(3).strip()[:60]}")
                continue
            c = CHECK.match(m.group(3))
            if not c or c.group(1) != "0":
                continue
            tc, w, s = float(m.group(2)), float(c.group(3)), float(c.group(4))
            i = np.flatnonzero((t >= max(seg0, tc - w)) & (t <= tc) & ok)
            if len(i) < 5:
                continue
            le = np.linalg.norm(np.diff(P[i], axis=0), axis=1).sum()
            lg = np.linalg.norm(np.diff(Pg[i], axis=0), axis=1).sum()
            print(f"{tc - t0:6.1f}  {s:.3f}  {lg / le:.3f}     {c.group(5)}")


if __name__ == "__main__":
    main()
