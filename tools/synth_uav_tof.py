#!/usr/bin/env python3
"""Build an ASL depth0 stream without modifying the source sequence.

EuRoC Vicon uses the Leica scan rendered into the simulated camera via a nearest
surface Z-buffer. Machine Hall and UZH-FPV use rectified stereo SGBM.
"""
import argparse
from bisect import bisect_left
from pathlib import Path
import tempfile

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import yaml


def camera_calibration(seq, i):
    name = f"cam{i}"
    if (seq / "calib.yaml").exists():
        camera = yaml.safe_load((seq / "calib.yaml").read_text())[name]
        transform = camera[f"T_imu_{name}"]
        distortion = camera["distortion"]
    else:
        camera = yaml.safe_load((seq / "mav0" / name / "sensor.yaml").read_text())
        transform = camera["T_BS"]["data"]
        distortion = camera["distortion_coefficients"]
    fx, fy, cx, cy = camera["intrinsics"]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
    model = camera["distortion_model"].lower()
    return (K, np.asarray(distortion[:4]), tuple(camera["resolution"]),
            np.asarray(transform).reshape(4, 4), "equidistant" in model or "kannala" in model)


def read_index(camera_dir):
    with (camera_dir / "data.csv").open() as index:
        images = []
        for row in index:
            if row.strip() and not row.startswith("#"):
                stamp, name = row.strip().split(",", 1)
                images.append((int(stamp), camera_dir / "data" / name.strip()))
        return sorted(images)


def rate_limited(images, rate_hz):
    if rate_hz == 0:
        yield from images
        return
    first = images[0][0]
    next_tick = 0
    period = 1e9 / rate_hz
    for i, (stamp, path) in enumerate(images):
        elapsed = stamp - first
        boundary = (elapsed + images[i + 1][0] - first) / 2 if i + 1 < len(images) else elapsed
        if next_tick <= boundary:
            yield stamp, path
            next_tick = (int(boundary / period) + 1) * period


def stereo_source(seq, left, output_size, min_m):
    K0, d0, size0, T_bc0, fisheye0 = left
    K1, d1, size1, T_bc1, fisheye1 = camera_calibration(seq, 1)
    if size0 != size1 or fisheye0 != fisheye1:
        raise ValueError("SGBM needs two cameras with the same image size and distortion model")
    T_10 = np.linalg.inv(T_bc1) @ T_bc0
    R, t = T_10[:3, :3], T_10[:3, 3]
    if fisheye0:
        R0, R1, P0, P1, _ = cv2.fisheye.stereoRectify(
            K0, d0, K1, d1, size0, R, t, flags=cv2.CALIB_ZERO_DISPARITY, newImageSize=output_size)
        remap_init = cv2.fisheye.initUndistortRectifyMap
    else:
        R0, R1, P0, P1, _, _, _ = cv2.stereoRectify(
            K0, d0, K1, d1, size0, R, t, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0, newImageSize=output_size)
        remap_init = cv2.initUndistortRectifyMap
    if abs(P1[1, 3]) > 1e-8 or abs(P1[0, 3]) < 1e-8:
        raise ValueError("SGBM needs a horizontal rectified stereo baseline")
    maps = [remap_init(K, d, rot, proj[:, :3], output_size, cv2.CV_16SC2)
            for K, d, rot, proj in [(K0, d0, R0, P0), (K1, d1, R1, P1)]]
    # Disparity d = fx * baseline / z, with a signed baseline for the chosen camera order.
    fb = float(-P1[0, 3])
    disparities = int(np.ceil(abs(fb) / min_m / 16)) * 16
    disparities = min(disparities, (output_size[0] // 32) * 16)
    if disparities < 16:
        raise ValueError("rectified image is too narrow for SGBM")
    minimum = 0 if fb > 0 else -disparities
    matcher = cv2.StereoSGBM_create(
        minDisparity=minimum, numDisparities=disparities, blockSize=5,
        P1=8 * 25, P2=32 * 25, disp12MaxDiff=1, uniquenessRatio=10,
        speckleWindowSize=70, speckleRange=2)
    right = read_index(seq / "mav0" / "cam1")
    right_times = [row[0] for row in right]
    T_cam0_depth = np.eye(4)
    T_cam0_depth[:3, :3] = R0.T

    def render(stamp, left_path):
        i = bisect_left(right_times, stamp)
        candidates = [j for j in (i - 1, i) if 0 <= j < len(right)]
        if not candidates:
            return None
        j = min(candidates, key=lambda k: abs(right_times[k] - stamp))
        if abs(right_times[j] - stamp) > 1e6:
            return None
        images = [cv2.imread(str(path), cv2.IMREAD_GRAYSCALE) for path in (left_path, right[j][1])]
        if any(im is None for im in images):
            raise OSError(f"could not read stereo pair at {stamp}")
        rec = [cv2.remap(im, *m, cv2.INTER_LINEAR) for im, m in zip(images, maps)]
        disp = matcher.compute(*rec).astype(np.float32) / 16
        valid = (disp > minimum - 1) & (disp * fb > 0)
        return np.divide(fb, disp, out=np.zeros_like(disp), where=valid)

    return render, P0[:, :3], T_cam0_depth


def read_leica(path):
    with path.open() as stream:
        for row in stream:
            if row.strip() == "end_header":
                break
        xyz = np.loadtxt(stream, dtype=np.float32, usecols=(0, 1, 2))
    # Keep one surfel per 2 cm voxel; lidar return density varies greatly across the room.
    grid = np.floor(xyz / 0.02).astype(np.int32)
    _, keep = np.unique(grid, axis=0, return_index=True)
    sensor_yaml = path.with_name("sensor.yaml")
    transform = np.asarray(yaml.safe_load(sensor_yaml.read_text())["T_WR"]["data"]).reshape(4, 4)
    return xyz[keep] @ transform[:3, :3].T + transform[:3, 3]


def leica_source(seq, left, output_size, max_m):
    K0, _, size, T_bc, _ = left
    width, height = output_size
    K = K0.copy()
    K[0] *= width / size[0]
    K[1] *= height / size[1]
    cloud = read_leica(seq / "mav0" / "pointcloud0" / "data.ply")
    tree = cKDTree(cloud)
    # The original EuRoC Vicon poses share the survey world frame with the Leica scan.
    path = seq / "mav0" / "state_groundtruth_estimate0" / "data.csv"
    with path.open() as stream:
        rows = [row.strip().split(",")[:8] for row in stream if row.strip() and not row.startswith("#")]
    origin = int(rows[0][0])
    poses = np.asarray([[int(row[0]) - origin, *map(float, row[1:])] for row in rows])
    times = poses[:, 0] * 1e-9
    orientations = Slerp(times, Rotation.from_quat(poses[:, [5, 6, 7, 4]]))
    corners_x = max(K[0, 2], width - K[0, 2]) / K[0, 0]
    corners_y = max(K[1, 2], height - K[1, 2]) / K[1, 1]
    radius = max_m * np.sqrt(1 + corners_x**2 + corners_y**2)

    def render(stamp, _):
        t = (stamp - origin) * 1e-9
        if t < times[0] or t > times[-1]:
            return None
        j = min(max(1, np.searchsorted(times, t)), len(times) - 1)
        if times[j] - times[j - 1] > 0.06:
            return None
        R_wb = orientations(t).as_matrix()
        pos = np.array([np.interp(t, times, poses[:, i]) for i in (1, 2, 3)])
        center = pos + R_wb @ T_bc[:3, 3]
        R_wc = R_wb @ T_bc[:3, :3]
        camera = (cloud[tree.query_ball_point(center, radius)] - center) @ R_wc
        camera = camera[(camera[:, 2] >= 0.1) & (camera[:, 2] <= max_m + 0.04)]
        if len(camera) == 0:
            return None
        z = camera[:, 2]
        x, y = np.rint(camera[:, :2] / z[:, None] * (K[0, 0], K[1, 1]) + (K[0, 2], K[1, 2])).astype(int).T
        keep = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        out = np.full(width * height, np.inf, np.float32)
        np.minimum.at(out, y[keep] * width + x[keep], z[keep])
        # Cover one adjacent pixel per surfel to limit holes at the 2 cm sampling density.
        out = cv2.erode(out.reshape(height, width), np.ones((3, 3), np.uint8))
        out[~np.isfinite(out)] = 0
        return out

    return render, K, np.eye(4)


def model_tof(z, K, args, rng):
    height, width = z.shape
    hx, hy = np.tan(np.deg2rad([args.fov_x, args.fov_y]) / 2)
    uu = np.abs((np.arange(width) - K[0, 2]) / K[0, 0]) <= hx
    vv = np.abs((np.arange(height) - K[1, 2]) / K[1, 1]) <= hy
    valid = (z >= args.min_m) & (z <= args.max_m) & uu[None, :] & vv[:, None]
    if args.noise:
        kernel = np.ones((3, 3), np.uint8)
        near = cv2.erode(np.where(valid, z, np.inf), kernel)
        far = cv2.dilate(np.where(valid, z, 0), kernel)
        flying = valid & (far - near > 0.08 * z) & (rng.random(z.shape) < args.flying)
        z[flying] = near[flying] + (far[flying] - near[flying]) * rng.uniform(0.2, 0.8, flying.sum())
        z[valid] += rng.normal(0, 0.01 + 0.01 * z[valid])
        # Drop contiguous patches of valid pixels, using a seeded random tile mask.
        if args.dropout:
            mask = rng.random(((height + 11) // 12, (width + 11) // 12)) < args.dropout
            valid &= ~np.repeat(np.repeat(mask, 12, axis=0), 12, axis=1)[:height, :width]
    if args.outlier_rate:
        corrupted = valid & (rng.random(z.shape) < args.outlier_rate)
        z[corrupted] += rng.uniform(-args.outlier_m, args.outlier_m, corrupted.sum())
    valid &= (z >= args.min_m) & (z <= args.max_m)
    return np.rint(np.where(valid, z, 0) * 1000).astype(np.uint16)


def write_stream(args):
    seq = args.seq.resolve()
    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(f"output stream already exists: {output}")
    left = camera_calibration(seq, 0)
    size = tuple(round(v * args.scale) for v in left[2])
    if min(size) < 2:
        raise ValueError("depth resolution must be at least 2 by 2")
    use_leica = args.source == "leica" or (args.source == "auto" and (seq / "mav0/pointcloud0/data.ply").is_file())
    if use_leica:
        render, K, transform = leica_source(seq, left, size, args.max_m)
    else:
        render, K, transform = stereo_source(seq, left, size, args.min_m)
    camera_dir = seq / "mav0" / "cam0"
    images = read_index(camera_dir)
    if not images:
        raise ValueError(f"empty camera index: {camera_dir}")
    rows = []
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".depth0-", dir=output.parent) as tmp:
        staged = Path(tmp) / "depth0"
        data = staged / "data"
        data.mkdir(parents=True)
        rng = np.random.default_rng(args.seed)
        for stamp, path in rate_limited(images, args.rate_hz):
            if args.max_frames and len(rows) >= args.max_frames:
                break
            depth = render(stamp, path)
            if depth is None:
                continue
            image = model_tof(depth, K, args, rng)
            name = f"{stamp}.png"
            if not cv2.imwrite(str(data / name), image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError(f"could not write {data / name}")
            rows.append(f"{stamp},{name}\n")
        if not rows:
            raise RuntimeError("no depth frames were generated")
        (staged / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(rows))
        width, height = size
        source = "EuRoC Leica point cloud" if use_leica else "rectified stereo SGBM"
        extrinsics = ",\n".join("  [" + ", ".join(f"{x:.12g}" for x in row) + "]" for row in transform)
        (staged / "sensor.yaml").write_text(
            f"# Synthetic depth from {source}\n"
            f"sensor_type: depth\nresolution: [{width}, {height}]\ndepth_factor: 1000\n"
            f"distortion_model: none\nintrinsics: [{K[0, 0]:.12g}, {K[1, 1]:.12g}, {K[0, 2]:.12g}, {K[1, 2]:.12g}]\n"
            f"T_cam0_depth: [\n{extrinsics}\n]\n")
        staged.rename(output)
    print(f"{seq.name}: {len(rows)} frames from {source} → {output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seq", required=True, type=Path, help="EuRoC or UZH-FPV ASL sequence")
    parser.add_argument("--output", required=True, type=Path, help="destination depth0 directory")
    parser.add_argument("--source", choices=("auto", "leica", "stereo"), default="auto")
    parser.add_argument("--rate-hz", type=float, default=15, help="nominal output rate; 0 uses all frames")
    parser.add_argument("--scale", type=float, default=0.5, help="depth resolution relative to cam0")
    parser.add_argument("--min-m", type=float, default=0.3)
    parser.add_argument("--max-m", type=float, default=3.5)
    parser.add_argument("--fov-x", type=float, default=60)
    parser.add_argument("--fov-y", type=float, default=45)
    parser.add_argument("--dropout", type=float, default=0.1)
    parser.add_argument("--flying", type=float, default=0.1)
    parser.add_argument("--no-noise", dest="noise", action="store_false", help="skip noise, flying pixels and dropout")
    parser.add_argument("--outlier-rate", type=float, default=0, help="fraction of valid pixels to corrupt")
    parser.add_argument("--outlier-m", type=float, default=1.5)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--max-frames", type=int, default=0, help="limit generated frames for a smoke test")
    args = parser.parse_args()
    if not (0 < args.scale <= 1 and 0 < args.min_m < args.max_m <= 65.535 and args.rate_hz >= 0 and
            0 < args.fov_x < 180 and 0 < args.fov_y < 180 and 0 <= args.dropout <= 1 and
            0 <= args.flying <= 1 and 0 <= args.outlier_rate <= 1 and args.outlier_m >= 0 and
            args.max_frames >= 0 and args.seed >= 0):
        parser.error("invalid rate, resolution, depth, FoV, corruption or frame limit")
    cv2.setNumThreads(1)
    write_stream(args)


if __name__ == "__main__":
    main()
