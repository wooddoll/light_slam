"""Map-independent stereo measurements for the offline recovery probe."""

import csv
from functools import lru_cache

import cv2
import numpy as np
import yaml


def load_camera(root, i, calibration):
    if calibration is None:
        path = root / f"mav0/cam{i}/sensor.yaml"
        data = yaml.safe_load(path.read_text())
        distortion = data["distortion_coefficients"]
        transform = data["T_BS"]["data"]
    else:
        data = calibration[f"cam{i}"]
        distortion = data["distortion"]
        transform = data[f"T_imu_cam{i}"]
    fx, fy, cx, cy = data["intrinsics"]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
    model = data["distortion_model"].lower()
    if model not in ("kannala brandt4", "radial-tangential"):
        raise ValueError(f"{root}: unsupported stereo distortion {model}")
    return K, np.asarray(distortion), np.reshape(transform, (4, 4)), model == "kannala brandt4"


def body_motion(cam_transform, next_from_start):
    """Return end body pose in start body coordinates, including the lever arm."""
    relative = cam_transform @ np.linalg.inv(next_from_start) @ np.linalg.inv(cam_transform)
    return relative[:3, 3], relative[:3, :3]


class Stereo:
    def __init__(self, root, dataset, unavailable=()):
        # The operational UZH calibration was refitted against GT; use the original calibration.
        original = yaml.safe_load((root / "calib_kalibr.yaml").read_text()) if dataset == "uzhfpv" else None
        self.cams = [load_camera(root, i, original) for i in range(2)]
        self.root = root
        self.unavailable = unavailable
        self.frames = []
        for i in range(2):
            with (root / f"mav0/cam{i}/data.csv").open(newline="") as stream:
                self.frames.append({int(t): name.strip() for t, name in
                                    csv.reader(line for line in stream if not line.startswith("#") and line.strip())})
        self.times = [np.array(sorted(f), dtype=np.int64) for f in self.frames]
        self.orb = cv2.ORB_create(nfeatures=1600, fastThreshold=12)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.delivered = np.empty(0)

    def available(self, t):
        return not any(lo <= t < hi for lo, hi in self.unavailable)

    def intermediate(self, start, end):
        if not len(self.delivered):
            return []
        n = int(np.ceil((end - start) / 0.18))
        chosen = []
        for t in np.linspace(start, end, n + 1)[1:-1]:
            j = int(np.searchsorted(self.delivered, t))
            close = self.delivered[max(0, j - 1):j + 1]
            stamp = min((x for x in close if self.available(x)), key=lambda x: abs(x - t), default=end)
            if start + 1e-4 < stamp < end - 1e-4 and (not chosen or stamp > chosen[-1]):
                chosen.append(float(stamp))
        return chosen

    @lru_cache(maxsize=24)
    def features(self, camera, t):
        ts = self.times[camera]
        offset = int(round(t * 1e9))
        j = int(np.searchsorted(ts, offset))
        close = ts[max(0, j - 1):j + 1]
        if not len(close):
            return None
        stamp = int(min(close, key=lambda x: abs(int(x) - offset)))
        if abs(stamp - offset) > (100_000 if camera == 0 else 1_000_000):
            return None
        path = self.root / f"mav0/cam{camera}/data" / self.frames[camera][stamp]
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"cannot read stereo image {path}")
        keys, descriptors = self.orb.detectAndCompute(image, None)
        if descriptors is None or len(keys) < 2:
            return None
        pixels = np.array([k.pt for k in keys], dtype=np.float64).reshape(-1, 1, 2)
        K, D, _, fisheye = self.cams[camera]
        undistort = cv2.fisheye.undistortPoints if fisheye else cv2.undistortPoints
        return undistort(pixels, K, D).reshape(-1, 2), descriptors, pixels.reshape(-1, 2), image.shape

    def matches(self, a, b):
        def good(x, y):
            return {m.queryIdx: m.trainIdx for pair in self.matcher.knnMatch(x, y, k=2)
                    if len(pair) == 2 for m, n in [pair] if m.distance < 0.8 * n.distance}

        reverse = good(b, a)
        return {i: j for i, j in good(a, b).items() if reverse.get(j) == i}

    def measure_pair(self, start, end):
        if not (self.available(start) and self.available(end)):
            return None
        left, right, future = self.features(0, start), self.features(1, start), self.features(0, end)
        if left is None or right is None or future is None:
            return None
        lr = self.matches(left[1], right[1])
        lf = self.matches(left[1], future[1])
        shared = sorted(lr.keys() & lf.keys())
        if len(shared) < 18:
            return None
        x0, x1 = left[0][shared], right[0][[lr[i] for i in shared]]
        xf = future[0][[lf[i] for i in shared]]
        K, _, body_from_cam, _ = self.cams[0]
        camera1_from_0 = np.linalg.solve(self.cams[1][2], body_from_cam)
        h = cv2.triangulatePoints(np.eye(3, 4), camera1_from_0[:3], x0.T, x1.T).T
        finite = (np.abs(h[:, 3]) > 1e-10) & np.all(np.isfinite(h), axis=1)
        xyz = h[finite, :3] / h[finite, 3:]
        right_xyz = xyz @ camera1_from_0[:3, :3].T + camera1_from_0[:3, 3]
        mask = (xyz[:, 2] > 0.15) & (right_xyz[:, 2] > 0.15)
        focal = min(K[0, 0], K[1, 1])
        for points, xy in ((xyz, x0[finite]), (right_xyz, x1[finite])):
            positive = points[mask]
            mask[mask] = np.linalg.norm(positive[:, :2] / positive[:, 2:] - xy[mask], axis=1) < 1.5 / focal
        rays0 = np.c_[x0[finite], np.ones(len(xyz))]
        rays1 = np.c_[x1[finite], np.ones(len(xyz))] @ camera1_from_0[:3, :3]
        sine = np.linalg.norm(np.cross(rays0, rays1), axis=1) / (
            np.linalg.norm(rays0, axis=1) * np.linalg.norm(rays1, axis=1))
        mask &= sine > np.sin(np.deg2rad(0.75))
        xyz, uv = xyz[mask], xf[finite][mask]
        if len(xyz) < 18:
            return None
        ok, rv, tv, inliers = cv2.solvePnPRansac(
            xyz, uv, np.eye(3), None, iterationsCount=200, reprojectionError=2.5 / focal,
            confidence=0.999, flags=cv2.SOLVEPNP_EPNP)
        if not ok or inliers is None or len(inliers) < max(18, 0.45 * len(xyz)):
            return None
        inliers = inliers.ravel()
        pixels = future[2][[lf[i] for i in shared]][finite][mask][inliers]
        height, width = future[3]
        cells = np.floor(pixels / [width, height] * 4).astype(int)
        if len(np.unique(cells, axis=0)) < 5:
            return None
        rv, tv = cv2.solvePnPRefineLM(xyz[inliers], uv[inliers], np.eye(3), None, rv, tv)
        transform = np.eye(4)
        transform[:3, :3], transform[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
        if not np.all(np.isfinite(transform)):
            return None
        dp, dr = body_motion(body_from_cam, transform)
        return dp, dr, len(inliers)

    def measure(self, start, end):
        direct = self.measure_pair(start, end)
        if direct is not None:
            return (*direct, 1)
        middle = self.intermediate(start, end)
        if not middle:
            return None
        times = [start, *middle, end]
        p, r = np.zeros(3), np.eye(3)
        counts = []
        for a, b in zip(times, times[1:]):
            if b - a > 0.30:
                return None
            step = self.measure_pair(a, b)
            if step is None:
                return None
            dp, dr, n = step
            p, r = p + r @ dp, r @ dr
            counts.append(n)
        return p, r, min(counts), len(counts)
