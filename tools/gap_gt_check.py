#!/usr/bin/env python3
"""Compare IMU gap/recovery telemetry with EuRoC ground truth.

The run must be produced with LS_BA_IMU_SHADOW set. Ground-truth velocity and bias are compared
after aligning each frame-change/reset segment from the estimated to the GT world. The effective
bias directly absorbs the instantaneous gravity-prediction difference between estimated and GT
body attitudes.

Example:
  python3 tools/gap_gt_check.py \
    --run MH03_o0_s3:results/runs/.../MH03_o0_s3:MH_03_medium \
    --out results/runs/.../gap_gt
"""

import argparse
import bisect
import csv
import math
import os
import re
from dataclasses import dataclass

import numpy as np

from eval import align, associate, pct, read_cuts, read_gt, read_tum, rot_deg


G_UP = np.array([0.0, 0.0, 9.81])
GAP_RE = re.compile(r"vi propagate gap at ([0-9.]+):")
RELOC_RE = re.compile(r"reloc (lost|prev|submap) at ([0-9.]+):")
RESET_RE = re.compile(r"reset at ([0-9.]+)")
INIT_RE = re.compile(r"frame change at ([0-9.]+): vi init")
STOP_RE = re.compile(
    r"vi gap rec ba converged at ([0-9.]+) \(age ([0-9.]+) s, ba_std ([0-9.]+), "
    r"dba3 ([0-9.]+), k ([0-9]+)\)"
)


@dataclass
class Trigger:
    t: float
    kind: str
    episode: int
    gate: bool
    recovery: bool


def read_extended_gt(seq):
    base = os.environ.get("LS_DATA", os.path.expanduser("~/Workspace/vio_data"))
    path = os.path.join(base, "euroc", seq, "gt_openvins.csv")
    data = np.loadtxt(path, delimiter=",", comments="#")
    if data.shape[1] < 17:
        raise ValueError(f"{path}: expected pose, velocity, gyro bias, and accel bias")
    return data


def interp_gt(gt, t):
    ts = gt[:, 0] * 1e-9
    i = int(np.searchsorted(ts, t))
    if i <= 0 or i >= len(ts):
        return None
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return {
        "p": gt[i - 1, 1:4] * (1.0 - a) + gt[i, 1:4] * a,
        "v": gt[i - 1, 8:11] * (1.0 - a) + gt[i, 8:11] * a,
        "bg": gt[i - 1, 11:14] * (1.0 - a) + gt[i, 11:14] * a,
        "ba": gt[i - 1, 14:17] * (1.0 - a) + gt[i, 14:17] * a,
    }


def run_option(run_dir, key, default):
    path = os.path.join(run_dir, "run.txt")
    if not os.path.exists(path):
        return default
    m = re.search(rf"^{re.escape(key)} = (\S+)", open(path).read(), re.MULTILINE)
    return m.group(1) if m else default


def parse_triggers(run_dir, kf_rows):
    events = open(os.path.join(run_dir, "events.log"), errors="replace").read()
    reloc_enabled = run_option(run_dir, "vi.ba_gap_rec_reloc", "0") == "1"
    raw = [(float(m[1]), "gap", True) for m in GAP_RE.finditer(events)]
    raw += [
        (float(m[2]), f"reloc_{m[1]}", m[1] == "lost" or reloc_enabled)
        for m in RELOC_RE.finditer(events)
    ]
    raw += [(float(m[1]), "reset", False) for m in RESET_RE.finditer(events)]
    raw += [(float(m[1]), "vi_init", True) for m in INIT_RE.finditer(events)]

    # A long gap is armed at the gap KF, then trigger_vi_gap_rec() runs again on the first normal
    # KF (imu_after_gap). Shadow KF rows repeat that KF across local BA windows, so de-duplicate.
    seen = set()
    for row in kf_rows:
        if int(row["imu_after_gap"]) != 1:
            continue
        key = (int(row["kf_id"]), round(float(row["kf_t"]), 6))
        if key not in seen:
            seen.add(key)
            raw.append((float(row["kf_t"]), "post_gap", True))

    merged = {}
    for t, kind, gate in raw:
        key = round(t, 6)
        merged.setdefault(key, {"kinds": set(), "gate": False})
        merged[key]["kinds"].add(kind)
        merged[key]["gate"] |= gate
    out = []
    had_recovery_trigger = False
    for i, (t, info) in enumerate(sorted(merged.items())):
        kinds = info["kinds"]
        recovery = info["gate"] and (
            any(k != "vi_init" for k in kinds) or had_recovery_trigger
        )
        if "reset" in kinds or "reloc_lost" in kinds:
            had_recovery_trigger = True
        elif "vi_init" in kinds:
            had_recovery_trigger = True
        out.append(Trigger(t, "+".join(sorted(kinds)), i, info["gate"], recovery))
    return out


def load_alignment(run_dir, seq):
    traj_t, traj_p, traj_r = read_tum(os.path.join(run_dir, "traj.txt"))
    gt = read_gt(seq)
    if gt is None:
        raise ValueError(f"no GT for {seq}")
    resets, frame_changes = read_cuts(run_dir)
    cuts = sorted([x - 1e-6 for x in resets] + [x - 1e-6 for x in frame_changes])
    pg, rg, ok = associate(traj_t, gt)
    segments = []
    lo = -math.inf
    for hi in cuts + [math.inf]:
        idx = np.where((traj_t > lo) & (traj_t <= hi))[0]
        valid = idx[ok[idx]]
        if len(valid) >= 10:
            r, _, trans, s_raw = align(traj_p[valid], pg[valid], False)
            segments.append((lo, hi, {
                "R": r,
                "s": s_raw,
                "trans": trans,
                "valid": valid,
                "lo": lo,
                "hi": hi,
            }))
        lo = hi
    return traj_t, traj_p, traj_r, pg, rg, segments


def segment_alignment(alignment, t):
    traj_t, traj_p, traj_r, pg, rg, segments = alignment
    for lo, hi, a in segments:
        if lo < t <= hi:
            nearest = int(a["valid"][np.argmin(np.abs(traj_t[a["valid"]] - t))])
            mapped_p = a["s"] * a["R"] @ traj_p[nearest] + a["trans"]
            mapped_r = a["R"] @ traj_r[nearest]
            return {
                **a,
                "pose_err": float(np.linalg.norm(mapped_p - pg[nearest])),
                "rot_err_deg": rot_deg(mapped_r.T @ rg[nearest]),
            }
    return None


def load_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def collect_case(name, run_dir, seq):
    ba_rows = load_csv(os.path.join(run_dir, "ba_shadow.csv"))
    kf_rows = load_csv(os.path.join(run_dir, "ba_shadow.csv.kf.csv"))
    by_ba = {}
    for row in kf_rows:
        by_ba.setdefault(int(row["ba_idx"]), []).append(row)
    triggers = parse_triggers(run_dir, kf_rows)
    gt_ext = read_extended_gt(seq)
    gt_t = gt_ext[:, 0] * 1e-9
    gt_pose = read_gt(seq)
    if gt_pose is None:
        raise ValueError(f"no GT pose for {seq}")
    alignment = load_alignment(run_dir, seq)
    gap_rec_s = float(run_option(run_dir, "vi.ba_gap_rec_s", "15"))
    stop_k = int(run_option(run_dir, "vi.ba_gap_rec_stop_k", "0"))
    stop_events = [
        {
            "t": float(m[1]), "age": float(m[2]), "ba_std": float(m[3]),
            "dba3": float(m[4]), "k": int(m[5]),
        }
        for m in STOP_RE.finditer(open(os.path.join(run_dir, "events.log"), errors="replace").read())
    ]

    current_rows = []
    previous_ba = []
    previous_episode = None
    for row in ba_rows:
        ba_idx, cur_id, t = int(row["ba_idx"]), int(row["cur_id"]), float(row["cur_t"])
        window = by_ba.get(ba_idx, [])
        current = next((r for r in window if int(r["kf_id"]) == cur_id), None)
        if current is None:
            continue
        bas = np.array([[float(r["ba_imu_x"]), float(r["ba_imu_y"]), float(r["ba_imu_z"])] for r in window])
        if len(bas) > 1:
            ba_std = float(np.linalg.norm(np.sqrt(np.mean((bas - bas.mean(axis=0)) ** 2, axis=0))))
        else:
            ba_std = 1e9
        ba = np.array([float(row["cur_ba_x"]), float(row["cur_ba_y"]), float(row["cur_ba_z"])])
        # Use the actual optimized latest-KF state from the KF-level shadow row for velocity.
        v = np.array([float(current["v_imu_x"]), float(current["v_imu_y"]), float(current["v_imu_z"])])
        bg = np.array([float(row["cur_bg_x"]), float(row["cur_bg_y"]), float(row["cur_bg_z"])])

        before = [tr for tr in triggers if tr.t <= t + 1e-6]
        if not before:
            continue
        trigger = before[-1]
        if trigger.episode != previous_episode:
            previous_ba.clear()
            previous_episode = trigger.episode
        history = next((x for x in reversed(previous_ba) if x[0] <= t - 3.0), None)
        dba3 = float(np.linalg.norm(ba - history[1])) if history is not None else math.nan
        if previous_ba:
            ba_jmp = float(np.linalg.norm(ba - previous_ba[-1][1]))
        else:
            ba_jmp = math.nan
        previous_ba.append((t, ba))
        while previous_ba and previous_ba[0][0] < t - 30.0:
            previous_ba.pop(0)

        age = t - trigger.t
        if age > 25.0:
            continue

        gs = interp_gt(gt_ext, t)
        seg = segment_alignment(alignment, t)
        if gs is None or seg is None:
            continue
        j = int(np.searchsorted(gt_t, t))
        if j <= 0 or j >= len(gt_t):
            continue
        _, gt_r, valid = associate(np.array([t]), gt_pose)
        if not valid[0]:
            continue
        gt_body_r = gt_r[0]
        nearest_traj = int(np.argmin(np.abs(alignment[0] - t)))
        est_body_r = alignment[2][nearest_traj]
        v_mapped = seg["s"] * seg["R"] @ v
        # Both biases are in the IMU body. At rest, a gravity-frame tilt contributes
        # R_est^T*g_up - R_gt^T*g_up to the observed accelerometer bias.
        ba_eff = gs["ba"] + gt_body_r.T @ G_UP - est_body_r.T @ G_UP
        i_stop = bisect.bisect_left([x["t"] for x in stop_events], t)
        nearby_stops = stop_events[max(0, i_stop - 1):i_stop + 1]
        stop = next((x for x in nearby_stops if abs(x["t"] - t) < 0.001), None)
        current_rows.append({
            "case": name,
            "sequence": seq,
            "episode": trigger.episode,
            "trigger_t": trigger.t,
            "trigger": trigger.kind,
            "t": t,
            "age": age,
            "ba_idx": ba_idx,
            "n_free": int(row["n_free"]),
            "n_imu": int(row["n_imu"]),
            "live_rej": int(row["live_rej"]),
            "gate_active": int(trigger.gate and 0.0 <= age <= gap_rec_s),
            "recovery": int(trigger.recovery),
            "ba_std": ba_std,
            "dba3": dba3,
            "ba_jmp": ba_jmp,
            "dba_gt": float(np.linalg.norm(ba - gs["ba"])),
            "dba_eff": float(np.linalg.norm(ba - ba_eff)),
            "dbg_gt": float(np.linalg.norm(bg - gs["bg"])),
            "dv_gt": float(np.linalg.norm(v_mapped - gs["v"])),
            "pose_err": seg["pose_err"],
            "rot_err_deg": seg["rot_err_deg"],
            "scale": seg["s"],
            "stop_event": int(stop is not None),
            "stop_k": stop_k,
            "stop_age": stop["age"] if stop else math.nan,
            "ba_est_x": ba[0], "ba_est_y": ba[1], "ba_est_z": ba[2],
            "bg_est_x": bg[0], "bg_est_y": bg[1], "bg_est_z": bg[2],
            "v_est_x": v[0], "v_est_y": v[1], "v_est_z": v[2],
            "v_map_x": v_mapped[0], "v_map_y": v_mapped[1], "v_map_z": v_mapped[2],
            "ba_gt_x": gs["ba"][0], "ba_gt_y": gs["ba"][1], "ba_gt_z": gs["ba"][2],
            "ba_eff_x": ba_eff[0], "ba_eff_y": ba_eff[1], "ba_eff_z": ba_eff[2],
            "bg_gt_x": gs["bg"][0], "bg_gt_y": gs["bg"][1], "bg_gt_z": gs["bg"][2],
            "v_gt_x": gs["v"][0], "v_gt_y": gs["v"][1], "v_gt_z": gs["v"][2],
        })
    return current_rows


def summarize(rows, out_dir):
    def strict_gt(r):
        return r["dba_eff"] < 0.05 and r["dv_gt"] < 0.08

    def strict_scale_gt(r):
        s = r["scale"]
        return strict_gt(r) and s > 0.0 and abs(math.log(s)) < 0.03

    cols = list(rows[0]) if rows else []
    with open(os.path.join(out_dir, "gt_recovery.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)

    lines = [
        "# IMU gap/reset GT convergence",
        "",
        "Rows cover the first 25 seconds after each latest event. Runtime gate rows are marked",
        "separately; reset events themselves are not gate triggers. `ba_eff` is GT accel bias plus",
        "the instantaneous body-frame gravity prediction difference. `dv_gt` uses the segment",
        "Sim3/SE3 pose alignment.",
        "",
        "| case | N | ba_gt p50/p90 | ba_eff p50/p90 | dv_gt p50/p90 | pose p50/p90 | rot p50/p90 |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for case in sorted({r["case"] for r in rows}):
        rr = [r for r in rows if r["case"] == case]
        vals = []
        for key in ("dba_gt", "dba_eff", "dv_gt", "pose_err", "rot_err_deg"):
            x = [r[key] for r in rr if math.isfinite(r[key])]
            vals.append(f"{pct(x, 50):.4f} / {pct(x, 90):.4f}")
        lines.append(f"| `{case}` | {len(rr)} | {' | '.join(vals)} |")
    lines.append("")
    lines.append("## Candidate GT convergence labels")
    lines.append("")
    gate_rows = [r for r in rows if r["gate_active"] and r["recovery"]]
    for e_ba in (0.05, 0.10, 0.15):
        for e_v in (0.08, 0.10):
            good = [r for r in gate_rows if r["dba_eff"] < e_ba and r["dv_gt"] < e_v]
            bad = [r for r in gate_rows if r["dba_eff"] >= e_ba or r["dv_gt"] >= e_v]
            std_g = [r["ba_std"] for r in good if math.isfinite(r["ba_std"])]
            std_b = [r["ba_std"] for r in bad if math.isfinite(r["ba_std"])]
            d3g = [r["dba3"] for r in good if math.isfinite(r["dba3"])]
            d3b = [r["dba3"] for r in bad if math.isfinite(r["dba3"])]
            lines.append(
                f"- `dba_eff < {e_ba:.2f}` + `dv_gt < {e_v:.2f}`: {len(good)}/{len(gate_rows)} "
                f"active recovery samples; "
                f"`ba_std` good/bad p50 `{pct(std_g, 50):.4f}/{pct(std_b, 50):.4f}`, "
                f"`dba3` good/bad p50 `{pct(d3g, 50):.4f}/{pct(d3b, 50):.4f}`"
            )
    stops = [r for r in rows if r["stop_event"]]
    if stops:
        lines += ["", "## Candidate early-stop events", ""]
        lines.append(
            "| case | stop t | age | ba_eff err | dv GT | pose | rot | ba_std | dba3 | "
            "strict GT K=3 |"
        )
        lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for r in sorted(stops, key=lambda x: (x["case"], x["t"])):
            history = [
                x for x in rows
                if x["case"] == r["case"] and x["episode"] == r["episode"] and x["t"] <= r["t"]
            ][-3:]
            strict_k3 = len(history) == 3 and all(strict_gt(x) for x in history)
            lines.append(
                f"| `{r['case']}` | {r['t']:.3f} | {r['stop_age']:.2f} | "
                f"{r['dba_eff']:.3f} | {r['dv_gt']:.3f} | {r['pose_err']:.3f} | "
                f"{r['rot_err_deg']:.2f} | {r['ba_std']:.3f} | {r['dba3']:.3f} | "
                f"{'pass' if strict_k3 else 'fail'} |"
            )
        lines.append("")
        n_strict = 0
        for r in stops:
            history = [
                x for x in rows
                if x["case"] == r["case"] and x["episode"] == r["episode"] and x["t"] <= r["t"]
            ][-3:]
            n_strict += len(history) == 3 and all(strict_gt(x) for x in history)
        lines.append(
            f"`{n_strict}/{len(stops)}` runtime stop events passed the strict GT K=3 label."
        )

    snapshots = []
    for key in sorted({(r["case"], r["episode"]) for r in rows if r["recovery"]}):
        rr = [r for r in rows if (r["case"], r["episode"]) == key]
        if max(r["age"] for r in rr) < 14.9:
            continue
        snapshots.append(min(rr, key=lambda r: abs(r["age"] - 15.0)))
    if snapshots:
        lines += ["", "## 15-second snapshots", ""]
        lines.append(
            "| case | trigger | trigger t | age | ba_eff err | dv GT | scale | ba_std | strict GT K=3 | strict+scale K=3 |"
        )
        lines.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|")
        for r in snapshots:
            history = [
                x for x in rows
                if x["case"] == r["case"] and x["episode"] == r["episode"] and x["t"] <= r["t"]
            ][-3:]
            strict_k3 = len(history) == 3 and all(strict_gt(x) for x in history)
            strict_sc_k3 = len(history) == 3 and all(strict_scale_gt(x) for x in history)
            lines.append(
                f"| `{r['case']}` | `{r['trigger']}` | {r['trigger_t']:.3f} | "
                f"{r['age']:.2f} | {r['dba_eff']:.3f} | {r['dv_gt']:.3f} | {r['scale']:.3f} | "
                f"{r['ba_std']:.3f} | {'pass' if strict_k3 else 'fail'} | {'pass' if strict_sc_k3 else 'fail'} |"
            )
    with open(os.path.join(out_dir, "gt_recovery.md"), "w") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="append", required=True,
                    help="case:run_dir:sequence; run_dir must contain LS_BA_IMU_SHADOW CSVs")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rows = []
    for spec in args.run:
        name, run_dir, seq = spec.split(":", 2)
        rows.extend(collect_case(name, run_dir, seq))
    rows.sort(key=lambda r: (r["case"], r["t"]))
    summarize(rows, args.out)
    print(
        f"GT recovery rows: {len(rows)}; "
        f"{len({(r['case'], r['episode']) for r in rows})} case/episode ids"
    )
    print(f"wrote {args.out}/gt_recovery.csv and {args.out}/gt_recovery.md")


if __name__ == "__main__":
    main()
