#!/usr/bin/env python3
"""Replay held-out predictions from LS_BA_RECOVERY_SHADOW CSVs without changing SLAM."""

import argparse
import csv
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from eval import DATA, associate, read_cuts, read_gt, rot_deg
from gap_gt_check import load_csv

POSE_FILE = "recovery_visual.csv"
MIN_DT, MAX_DT = 0.5, 1.25
MIN_OBS = 25
MIN_TRAVEL = 0.15
MIN_EXCITATION = 0.25
G = np.array([0., 0., -9.81])


def vector(row, prefix):
    return np.array([float(row[prefix + axis]) for axis in "xyz"])


def pose(row):
    return vector(row, "p"), Rotation.from_quat([float(row["q" + axis]) for axis in "xyzw"]).as_matrix()


class Imu:
    def __init__(self, path, shift, removed=None):
        samples = np.loadtxt(path, delimiter=",", comments="#", usecols=range(7))
        self.t = samples[:, 0] * 1e-9 - shift
        self.values = samples[:, 1:]
        self.removed = removed
        steps = np.diff(self.t)
        if not len(steps) or not np.all(np.isfinite(samples)) or np.any(steps <= 0):
            raise ValueError(f"{path}: invalid IMU samples")
        self.max_step = 3 * np.median(steps)
        if removed:
            keep = (self.t < removed[0]) | (self.t >= removed[1])
            self.t, self.values = self.t[keep], self.values[keep]
            if len(self.t) < 2:
                raise ValueError(f"{path}: insufficient IMU coverage after injected gap")

    def window(self, start, end):
        if start < self.t[0] or end > self.t[-1] or start >= end:
            return None
        if self.removed and start < self.removed[1] and end >= self.removed[0]:
            return None
        i, j = np.searchsorted(self.t, [start, end])
        if np.any(np.diff(self.t[max(0, i - 1):j + 1]) > self.max_step):
            return None
        t = np.r_[start, self.t[i:j][self.t[i:j] > start], end]
        x = np.column_stack([np.interp(t, self.t, col) for col in self.values.T])
        return np.diff(t), (x[:-1] + x[1:]) / 2


def integrate(state, imu_window):
    dt, samples = imu_window
    _, orientation = pose(state)
    omega = (samples[:, :3] - vector(state, "bg")) * dt[:, None]
    rotations = Rotation.from_rotvec(np.concatenate([omega, omega / 2])).as_matrix()
    full, half = np.split(rotations, 2)
    rotation = np.eye(3)
    mid = np.empty((len(dt), 3, 3))
    for i in range(len(dt)):
        mid[i] = rotation @ half[i]
        rotation = rotation @ full[i]
    return orientation, rotation, mid


def predict(state, imu_window):
    """Freeze the source state; integrate only IMU samples after its timestamp."""
    dt, samples = imu_window
    orientation, rotation, mid = integrate(state, imu_window)
    world_a = (orientation @ mid @ (samples[:, 3:] - vector(state, "ba"))[:, :, None]).squeeze(-1) + G
    t = float(np.sum(dt))
    dp = vector(state, "v") * t + np.sum(world_a * (dt * (t - np.cumsum(dt) + dt / 2))[:, None], axis=0)
    centered = world_a - np.average(world_a, weights=dt, axis=0)
    variance = (centered.T * dt) @ centered / t
    transverse_excitation = math.sqrt(max(0., np.linalg.eigvalsh(variance)[1]))
    return orientation.T @ dp, rotation, transverse_excitation


def inspect_probe(start, end, states, visual, imu):
    by_kf = visual.get(end, {})
    a = by_kf.get(states[start]["live"]["kf_id"])
    b = by_kf.get(states[end]["live"]["kf_id"])
    out = {"start": start, "end": end}
    if not a or not b or any(r["ok"] != "1" or int(r["n_obs"]) < MIN_OBS for r in (a, b)):
        return dict(out, status="visual_unavailable")
    if any(states[start][mode]["ok"] != "1" for mode in ("live", "normal")):
        return dict(out, status="source_rejected")
    window = imu.window(start, end)
    if window is None:
        return dict(out, status="imu_unavailable")

    p0, r0 = pose(a)
    p1, r1 = pose(b)
    vis_dp, vis_dr = r0.T @ (p1 - p0), r0.T @ r1
    live_dp, live_dr, excitation = predict(states[start]["live"], window)
    normal_dp, normal_dr, _ = predict(states[start]["normal"], window)
    distance = float(np.linalg.norm(vis_dp))
    live_error, normal_error = (float(np.linalg.norm(dp - vis_dp)) for dp in (live_dp, normal_dp))
    live_rot, normal_rot = (rot_deg(dr.T @ vis_dr) for dr in (live_dr, normal_dr))
    if distance < MIN_TRAVEL or excitation < MIN_EXCITATION:
        status = "low_excitation"
    elif not position_ok(normal_error, live_error, distance) or normal_rot > 3.0 or normal_rot > live_rot + 0.75:
        status = "prediction_disagrees"
    else:
        status = "pass"
    return dict(out, status=status, distance=distance, excitation=excitation,
                live_step=float(np.linalg.norm(live_dp)), normal_step=float(np.linalg.norm(normal_dp)),
                live_error=live_error, normal_error=normal_error, live_rot=live_rot, normal_rot=normal_rot)


def position_ok(normal_error, live_error, distance):
    return normal_error <= 0.025 + 0.08 * distance and normal_error <= live_error + 0.02


def probes(states, visual, imu, cuts=(), inspect=None):
    """Yield disjoint chronological intervals or an explicit missing-evidence result."""
    if inspect is None:
        inspect = lambda start, end: inspect_probe(start, end, states, visual, imu)
    times = sorted(states)
    i = 0
    for j in range(1, len(times)):
        dt = times[j] - times[i]
        if dt < MIN_DT:
            continue
        if any(times[i] < cut <= times[j] for cut in cuts):
            yield {"start": times[i], "end": times[j], "status": "frame_cut"}
        elif dt > MAX_DT:
            yield {"start": times[i], "end": times[j], "status": "no_pair"}
        else:
            yield inspect(times[i], times[j])
        i = j


def choose(probe_rows, deadline, consecutive=2):
    streak = 0
    for row in probe_rows:
        if row["end"] >= deadline:
            break
        streak = streak + 1 if row["status"] == "pass" else 0
        if streak >= consecutive:
            return row["end"]
    return None


def audit(probe_rows, decision, gt):
    if decision is None:
        return "not_selected", math.nan, math.nan, math.nan
    # Evaluate the next probe, not the probe(s) that selected the decision.
    row = next((r for r in probe_rows if r["start"] >= decision - 1e-6), None)
    if row is None or row["start"] - decision > MAX_DT or "normal_step" not in row:
        return "no_future_probe", math.nan, math.nan, math.nan
    gt_pos, _, good = associate(np.array([row["start"], row["end"]]), gt)
    if not np.all(good):
        return "no_gt", math.nan, math.nan, math.nan
    distance = float(np.linalg.norm(gt_pos[1] - gt_pos[0]))
    live, normal = (abs(row[f"{mode}_step"] - distance) for mode in ("live", "normal"))
    if distance < MIN_TRAVEL:
        return "low_gt_motion", distance, live, normal
    passed = position_ok(normal, live, distance)
    return "pass" if passed else "fail", distance, live, normal


def audit_stereo(rows, gt):
    """Audit the independent reference itself; never feed this into the decision."""
    measured = [r for r in rows if "stereo_step" in r]
    if not measured:
        return
    times = np.array([t for r in measured for t in (r["start"], r["end"])])
    positions, _, valid = associate(times, gt)
    for i, row in enumerate(measured):
        j = 2 * i
        if valid[j:j + 2].all():
            distance = float(np.linalg.norm(positions[j + 1] - positions[j]))
            row["stereo_gt_step"] = distance
            row["stereo_gt_error"] = abs(row["stereo_step"] - distance)


def read_case(run_dir, independent=False):
    events = (run_dir / "events.log").read_text()
    if "poses written" not in events:
        raise ValueError(f"{run_dir}: replay is incomplete")
    info = (run_dir / "run.txt").read_text()
    match = re.search(
        r"^sequence = (\S+) \((\S+), [^\n]* imu td ([\d.eE+-]+) ms\)", info, re.M
    )
    if match is None:
        raise ValueError(f"{run_dir}: cannot read sequence and IMU time shift")
    seq, dataset, shift = match.groups()
    imu_root = Path(DATA) / dataset
    imu_path = imu_root / seq / "mav0/imu0/data.csv"
    if dataset == "uzhfpv" and not imu_path.exists():
        imu_path = imu_root / ("uzh_" + seq) / "mav0/imu0/data.csv"
    removed = None
    gap = re.search(r"^perturb = .* gap ([\d.eE+-]+),([\d.eE+-]+)", info, re.M)
    if gap:
        start, duration = map(float, gap.groups())
        if start >= 0 and duration > 0:
            with (imu_path.parents[2] / "mav0/cam0/data.csv").open() as stream:
                first = next(line for line in stream if line.strip() and not line.startswith("#"))
            start += float(first.split(",", 1)[0]) * 1e-9
            removed = (start, start + duration)
    imu = Imu(imu_path, float(shift) / 1000, removed)
    gt = read_gt(seq)
    if gt is None:
        raise ValueError(f"{run_dir}: no GT for {seq}")
    path = run_dir / POSE_FILE
    resets, frame_changes = read_cuts(run_dir)
    cuts = sorted(resets + frame_changes)
    state_path = run_dir / (POSE_FILE + ".states.csv")
    if path.exists() != state_path.exists():
        raise ValueError(f"{run_dir}: incomplete recovery telemetry")
    if independent:
        from gap_recovery_evidence import independent_probe

        make_inspector = independent_probe(imu_path.parents[2], dataset, info, removed, run_dir / "timing.csv")
    else:
        make_inspector = None
    if not path.exists():
        return {}, {}, gt, imu, cuts, make_inspector
    visual = defaultdict(dict)
    for r in load_csv(path):
        visual[float(r["t"])][r["kf_id"]] = r
    states = defaultdict(lambda: defaultdict(dict))
    for r in load_csv(state_path):
        states[(float(r["trigger_t"]), float(r["until"]))][float(r["t"])][r["mode"]] = r
    return states, visual, gt, imu, cuts, make_inspector


def write_rows(path, rows):
    with path.open("w", newline="") as stream:
        fields = list(dict.fromkeys(key for row in rows for key in row))
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="output of scripts/run_recovery_shadow.sh")
    parser.add_argument("--independent", action="store_true", help="use independent stereo and bias information")
    args = parser.parse_args()
    cases, episodes, samples = [], [], []
    for run_path in sorted(args.root.glob("*/*/run.txt")):
        split, case = run_path.relative_to(args.root).parts[:2]
        if split == "baseline":
            continue
        states, visual, gt, imu, cuts, make_inspector = read_case(run_path.parent, args.independent)
        cases.append(dict(split=split, case=case, episodes=len(states)))
        for (start, deadline), state in sorted(states.items()):
            if not all(set(row) == {"live", "normal"} for row in state.values()):
                raise ValueError(f"{run_path.parent}: incomplete live/normal state pair")
            inspect = make_inspector(state, imu, cuts) if make_inspector else None
            rows = list(probes(state, visual, imu, cuts, inspect))
            if args.independent:
                audit_stereo(rows, gt)
            samples.extend(dict(split=split, case=case, trigger=start, **r) for r in rows)
            decision = choose(rows, deadline)
            timer = deadline if max(state) >= deadline else None
            result = dict(split=split, case=case, trigger=start, deadline=deadline, probes=len(rows),
                          early_age=decision - start if decision is not None else math.nan,
                          timer_reached=int(timer is not None))
            for name, when in (("shadow", decision), ("timer", timer)):
                outcome, distance, live, normal = audit(rows, when, gt)
                result.update({name + "_audit": outcome, name + "_gt_step": distance,
                               name + "_live_step_err": live, name + "_normal_step_err": normal})
            episodes.append(result)
    if not cases:
        parser.error("no replay results under root")
    prefix = "independent_" if args.independent else ""
    for name, rows in (("cases", cases), ("probes", samples), ("episodes", episodes)):
        write_rows(args.root / f"{prefix}{name}.csv", rows)
    for split in sorted({c["split"] for c in cases}):
        c = [r for r in cases if r["split"] == split]
        e = [r for r in episodes if r["split"] == split]
        s = Counter(r["status"] for r in samples if r["split"] == split)
        print(f"{split}: runs={len(c)} episodes={len(e)} probes={dict(s)}")
        print(f"  early: {dict(Counter(r['shadow_audit'] for r in e))}, "
              f"timer: {dict(Counter(r['timer_audit'] for r in e))}")


if __name__ == "__main__":
    main()
