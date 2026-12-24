"""Data-only accelerometer bias information and independent recovery decisions."""

import math
import re

import numpy as np

from eval import rot_deg
from gap_recovery_probe import MIN_TRAVEL, integrate, position_ok, predict
from gap_recovery_stereo import Stereo

WINDOW_S = 4.0
MIN_PAIRS = 5
MAX_BIAS_SIGMA = 0.10  # m/s^2; pilot threshold, not a calibrated confidence interval
STEREO_SIGMA = 0.025  # m; approximate independent short-baseline translation noise floor


def bias_sigma(bias, nuisance, sigma):
    """Worst-direction linearized bias error scale after eliminating nuisance columns."""
    bias = bias / sigma[:, None]
    nuisance = nuisance / sigma[:, None]
    # Normalize nuisance columns before identifying their span; units differ.
    norms = np.linalg.norm(nuisance, axis=0)
    nuisance = nuisance[:, norms > 0] / norms[norms > 0]
    u, s, _ = np.linalg.svd(nuisance, full_matrices=False)
    identifiable = u[:, s > s[0] * 1e-8] if len(s) else u
    reduced = bias - identifiable @ (identifiable.T @ bias)
    singular = np.linalg.svd(reduced, compute_uv=False)
    if len(singular) < 3 or singular[-1] <= max(1e-8, singular[0] * 1e-8):
        return math.inf
    return 1.0 / singular[-1]


def information(state, window, start, observations):
    """Adjacent stereo displacements in one anchored IMU frame; no live scale or poses."""
    dt, _ = window
    orientation, _, mid = integrate(state, window)
    time = np.r_[0., np.cumsum(dt)]
    # Negative double integral of R(t): derivative of position w.r.t. constant body bias.
    vb = np.cumsum(-mid * dt[:, None, None], axis=0)
    pb = np.concatenate((np.zeros((1, 3, 3)), np.cumsum(
        (vb + 0.5 * mid * dt[:, None, None]) * dt[:, None, None], axis=0)))
    tilt = orientation.T[:, :2]  # tangent to gravity in the anchored body frame
    jba, nuisance, weights = [], [], []
    for t0, t1, displacement, links in observations:
        a, b = t0 - start, t1 - start
        # Interpolate the integrated Jacobian at each camera stamp.
        j0, j1 = (np.array([np.interp(t, time, col) for col in pb.reshape(-1, 9).T]).reshape(3, 3)
                  for t in (a, b))
        jba.append(j1 - j0)
        nuisance.append(np.column_stack(((b - a) * np.eye(3), 0.5 * (b * b - a * a) * tilt, displacement)))
        weights.append(links * STEREO_SIGMA + 0.03 * np.linalg.norm(displacement))
    return bias_sigma(np.vstack(jba), np.vstack(nuisance), np.repeat(weights, 3))


def evaluate_stereo(stereo, state, imu, cuts):
    times = sorted(state)
    episode_start = times[0]
    observations = []
    last_visual = None

    def inspect(start, end):
        nonlocal last_visual
        row = dict(start=start, end=end)
        if last_visual is None or last_visual != start:
            observations.clear()
        last_visual = None
        window = imu.window(start, end)
        if window is None:
            observations.clear()
            return dict(row, status="imu_unavailable")
        for mode in ("live", "normal"):
            if state[start][mode]["ok"] != "1":
                observations.clear()
                return dict(row, status="source_rejected")
            dp, dr, _ = predict(state[start][mode], window)
            row[mode + "_step"] = float(np.linalg.norm(dp))
            if mode == "live":
                live_dp, live_dr = dp, dr
            else:
                normal_dp, normal_dr = dp, dr

        measured = stereo.measure(start, end)
        if measured is None:
            observations.clear()
            return dict(row, status="stereo_unavailable")
        last_visual = end
        dp, dr, tracks, links = measured
        distance = float(np.linalg.norm(dp))
        live_error, normal_error = (float(np.linalg.norm(x - dp)) for x in (live_dp, normal_dp))
        normal_rot, live_rot = rot_deg(normal_dr.T @ dr), rot_deg(live_dr.T @ dr)
        row.update(stereo_step=distance, stereo_tracks=tracks, stereo_links=links, live_error=live_error, normal_error=normal_error,
                   live_rot=live_rot, normal_rot=normal_rot)

            # Score identifiability on observations ending at start, never on this validation interval.
        history = [obs for obs in observations if obs[0] >= max(episode_start, start - WINDOW_S)]
        observations[:] = history + [(start, end, dp, dr, links)]
        sigma = math.inf
        # Each relative stereo pose has three translation rows; require several distinct baselines.
        if len(history) >= MIN_PAIRS and not any(history[0][0] < cut <= start for cut in cuts):
            anchor = history[0][0]
            training = imu.window(anchor, start)
            if training is not None:
                rotation = np.eye(3)
                aligned = []
                for a, b, delta, relative_rot, n_links in history:
                    aligned.append((a, b, rotation @ delta, n_links))
                    rotation = rotation @ relative_rot
                sigma = information(state[anchor]["normal"], training, anchor, aligned)
        row.update(bias_sigma=sigma, information_pairs=len(history))
        # Short stereo chains share intermediate frames; use them only when their
        # conservative accumulated translation floor fits the existing tolerance.
        if distance < MIN_TRAVEL or links * STEREO_SIGMA > 0.025 + 0.08 * distance:
            return dict(row, status="stereo_low_precision")
        # A measurable disagreement stays a veto even if the bias is also unobservable.
        if not position_ok(normal_error, live_error, distance) or normal_rot > 3.0 or normal_rot > live_rot + 0.75:
            return dict(row, status="prediction_disagrees")
        if sigma > MAX_BIAS_SIGMA:
            return dict(row, status="insufficient_information")
        return dict(row, status="pass")

    return inspect


def independent_probe(root, dataset, info, removed, timing_file):
    if dataset not in ("euroc", "uzhfpv"):
        raise ValueError(f"{root}: independent stereo unsupported for {dataset}")
    unavailable = [removed] if removed else []
    blackout = re.search(r"^perturb = .*? blackout (.+)$", info, re.M)
    if blackout:
        with (root / "mav0/cam0/data.csv").open() as stream:
            first = next(line for line in stream if line.strip() and not line.startswith("#"))
        start = int(first.split(",", 1)[0]) * 1e-9
        for interval in blackout[1].split():
            offset, duration = map(float, interval.split(","))
            unavailable.append((start + offset, start + offset + duration))
    stereo = Stereo(root, dataset, unavailable)
    stereo.delivered = np.loadtxt(timing_file, delimiter=",", skiprows=1, usecols=0, ndmin=1)
    return lambda state, imu, cuts: evaluate_stereo(stereo, state, imu, cuts)
