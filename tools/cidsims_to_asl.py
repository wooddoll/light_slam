#!/usr/bin/env python3
"""Convert one CID-SIMS sequence zip (ground robot, RealSense color + IMU, wheel odometry) to
the EuRoC/ASL layout read by slam/dataset.cpp (calib.yaml + gt_imu.csv, like the OpenLORIS sets).

    cidsims_to_asl.py --zip apartment1_3.zip --calib calibration.yaml --out <dir>/cid_apartment1_3

Writes:
  mav0/cam0/data/<ns>.png   color/*.png converted to 8-bit gray (associations.txt stamps)
  mav0/imu0/data.csv        imu.txt (t gx gy gz ax ay az, 200 Hz) in ns, ASL column order (w then a)
  mav0/odom0/data.csv       odom.txt unchanged except ns stamps (t x y z qx qy qz qw vx vy vz wx wy wz)
  gt_imu.csv                groundtruth.txt (TUM, ~84 Hz) in the EuRoC csv order (t ns, p, q wxyz)
  calib.yaml                cam0 radtan intrinsics, T_imu_cam0 = inv(T_ItoC), "dataset: cidsims"

GT frame: the GT angular rate matches the raw gyro with zero time shift (rms 0.03 rad/s, y axis
corr 0.996); T_ItoC is identity within 0.5 deg, so the rate test cannot tell the IMU from the camera
frame. The GT is taken as the IMU pose (lever arm 3 cm). Depth and mask images are not converted.
Camera-IMU time offset: calibration timeshift_CtoI (t_imu = t_cam + shift) is the loader's imu_td.
"""
import argparse
import io
import re
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image


def ns(s):
    a, _, b = s.partition(".")
    return int(a) * 1_000_000_000 + int((b + "000000000")[:9])


def nums(txt, key, n):
    m = re.compile(r"data\s*:\s*\[([^\]]*)\]", re.S).search(txt, txt.index(key + ":"))  # opencv-matrix
    v = [float(x) for x in re.findall(r"[-+0-9.eE]+", m.group(1))]
    assert len(v) >= n, key
    return v[:n]


def num(txt, key):
    return float(re.search(re.escape(key) + r"\s*:\s*([-+0-9.eE]+)", txt).group(1))


_Z = None


def _open(zp):
    global _Z
    _Z = zipfile.ZipFile(zp)  # once per worker: the central directory of ~20k entries is slow to parse


def gray(job):
    name, out = job
    Image.open(io.BytesIO(_Z.read(name))).convert("L").save(out, compress_level=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--zip", type=Path, required=True)
    ap.add_argument("--calib", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--mount", choices=("high", "low"), default="high", help="camera mount in calibration.yaml (T_CHtoW vs T_CLtoW)")
    ap.add_argument("-j", type=int, default=4)
    a = ap.parse_args()
    z = zipfile.ZipFile(a.zip)
    root = a.zip.stem + "/"
    mav = a.out / "mav0"
    for d in ("cam0/data", "imu0", "odom0"):
        (mav / d).mkdir(parents=True, exist_ok=True)

    # images: associations.txt "t_color t_depth"; file color/<t>.png
    names = set(z.namelist())
    rows, jobs = [], []
    for line in z.read(root + "associations.txt").decode().split("\n"):
        f = line.split()
        if not f:
            continue
        src = f"{root}color/{f[0]}.png"
        if src not in names:
            continue
        t = ns(f[0])
        dst = mav / "cam0" / "data" / f"{t}.png"
        rows.append(f"{t},{t}.png")
        if not dst.exists():
            jobs.append((src, str(dst)))
    with ProcessPoolExecutor(a.j, initializer=_open, initargs=(str(a.zip),)) as ex:
        list(ex.map(gray, jobs, chunksize=64))
    (mav / "cam0" / "data.csv").write_text("#timestamp [ns],filename\n" + "\n".join(rows) + "\n")

    imu = [l.split() for l in z.read(root + "imu.txt").decode().split("\n") if l.strip()]
    with open(mav / "imu0" / "data.csv", "w") as f:
        f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        for v in imu:
            f.write(f"{ns(v[0])}," + ",".join(v[1:7]) + "\n")

    with open(mav / "odom0" / "data.csv", "w") as f:
        f.write("#timestamp [ns],x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz (raw odom.txt)\n")
        for l in z.read(root + "odom.txt").decode().split("\n"):
            v = l.split()
            if v:
                f.write(f"{ns(v[0])}," + ",".join(v[1:]) + "\n")

    with open(a.out / "gt_imu.csv", "w") as f:
        f.write("#timestamp [ns], p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z []  (IMU, CID-SIMS groundtruth.txt)\n")
        for l in z.read(root + "groundtruth.txt").decode().split("\n"):
            v = l.split()
            if len(v) >= 8:
                f.write(f"{ns(v[0])},{v[1]},{v[2]},{v[3]},{v[7]},{v[4]},{v[5]},{v[6]}\n")

    c = a.calib.read_text()
    K, D = nums(c, "cam_k", 4), nums(c, "cam_d", 4)
    T = np.eye(4)
    T[:3, :] = np.array(nums(c, "T_ItoC", 12)).reshape(3, 4)
    Tic = np.linalg.inv(T)  # T_ItoC maps IMU points to the camera; T_imu_cam0 maps camera points to the IMU
    Tcw = np.eye(4)
    Tcw[:3, :] = np.array(nums(c, "T_CHtoW" if a.mount == "high" else "T_CLtoW", 12)).reshape(3, 4)
    Tbi = Tcw @ T
    u, _, vt = np.linalg.svd(Tbi[:3, :3])
    Tbi[:3, :3] = u @ vt
    if np.linalg.det(Tbi[:3, :3]) < 0:
        u[:, -1] *= -1
        Tbi[:3, :3] = u @ vt
    Tbi[2, 3] += num(c, "wheel_r")  # shift z from wheel axis to floor plane
    fmt_m = lambda M: ",\n".join("    [" + ", ".join(f"{x:.9f}" for x in r) + "]" for r in M)
    mrows = fmt_m(Tic)
    tbi_rows = fmt_m(Tbi)
    shift = num(c, "timeshift_CtoI")
    (a.out / "calib.yaml").write_text(
        f"# CID-SIMS {a.zip.name} ({a.mount} mount), RealSense color + IMU (tools/cidsims_to_asl.py). T_a_b maps b coordinates to a.\n"
        f"dataset: cidsims\n"
        f"imu_td: [{shift:.10f}]  # timeshift_CtoI: t_imu = t_cam + imu_td\n"
        f"cam0:\n"
        f"  resolution: [640, 480]\n"
        f"  distortion_model: \"radtan\"\n"
        f"  intrinsics: [{', '.join(f'{x:.6f}' for x in K)}]  # fx fy cx cy\n"
        f"  distortion: [{', '.join(f'{x:.9g}' for x in D)}]\n"
        f"  T_imu_cam0: [\n{mrows}]\n"
        f"imu:\n"
        f"  noise: [{num(c, 'gyroscope_noise_density'):g}, {num(c, 'gyroscope_random_walk'):g}, {num(c, 'accelerometer_noise_density'):g}, {num(c, 'accelerometer_random_walk'):g}]  # gyr_n gyr_w acc_n acc_w\n"
        f"  T_base_imu: [\n{tbi_rows}]\n")
    print(f"{a.out}: {len(jobs)} images converted, {len(imu)} imu samples")


if __name__ == "__main__":
    main()
