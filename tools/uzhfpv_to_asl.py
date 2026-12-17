#!/usr/bin/env python3
"""Convert one UZH-FPV Snapdragon bag (ROS1, drone racing, stereo fisheye + 500 Hz IMU) to the ASL
layout read by slam/dataset.cpp (calib.yaml + gt_imu.csv, like the OpenLORIS / CID-SIMS sets).

    uzhfpv_to_asl.py --bag indoor_forward_5_snapdragon_with_gt.bag \
        --calib ~/Workspace/open_vins/config/uzhfpv_indoor \
        --gt ~/Workspace/open_vins/ov_data/uzhfpv_indoor/indoor_forward_5_snapdragon_with_gt.txt \
        --out ~/Workspace/vio_data/uzhfpv/uzh_indoor_forward_5

Writes:
  mav0/cam{0,1}/data/<ns>.png  /snappy_cam/stereo_{l,r} (mono8 640x480, header stamps)
  mav0/imu0/data.csv           /snappy_imu (500 Hz) in ns, ASL column order (w then a)
  gt_imu.csv                   OpenVINS ov_data GT (IMU pose, 500 Hz) in the EuRoC csv order (t ns, p, q wxyz)
  calib.yaml                   Kalibr equidistant (= KB4) intrinsics, T_imu_cam = inv(T_cam_imu),
                               "dataset: uzhfpv", imu_td = Kalibr timeshift_cam_imu (t_imu = t_cam + shift)

The bag /groundtruth/pose is the Leica prism, not the IMU; the OpenVINS GT (same as EuRoC
gt_openvins.csv) is used instead. The GT covers only the flight (about 30 s after the bag start).
"""
import argparse
import re
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.highlevel import AnyReader


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def kalibr_cam(txt, i):
    a = txt.index(f"cam{i}:")
    b = txt.find("\ncam", a + 1)
    s = txt[a:b if b > 0 else len(txt)]
    rows = re.findall(r"-\s*\[([^\]]*)\]", s[s.index("T_cam_imu:"):])[:4]
    T = np.array([[float(x) for x in r.split(",")] for r in rows])
    vec = lambda k: [float(x) for x in re.search(k + r":\s*\[([^\]]*)\]", s, re.S).group(1).replace("\n", " ").split(",")]
    assert "equidistant" in s, f"cam{i}: only the equidistant model is mapped"
    return dict(T_imu_cam=np.linalg.inv(T), K=vec("intrinsics"), D=vec("distortion_coeffs"), res=vec("resolution"),
                shift=float(re.search(r"timeshift_cam_imu:\s*([-+0-9.eE]+)", s).group(1)))


def mat(T):
    return "[\n" + ",\n".join("    [" + ", ".join(f"{x:.9f}" for x in r) + "]" for r in T) + "]"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--calib", required=True, help="OpenVINS config dir with kalibr_imucam_chain.yaml")
    ap.add_argument("--gt", required=True, help="OpenVINS ov_data GT txt (t s, p, q xyzw)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    txt = Path(a.calib, "kalibr_imucam_chain.yaml").read_text()
    cams = [kalibr_cam(txt, 0), kalibr_cam(txt, 1)]

    topics = {"/snappy_cam/stereo_l": 0, "/snappy_cam/stereo_r": 1}
    for i in (0, 1):
        (out / f"mav0/cam{i}/data").mkdir(parents=True, exist_ok=True)
    (out / "mav0/imu0").mkdir(parents=True, exist_ok=True)
    stamps = ([], [])
    imu = []
    with AnyReader([Path(a.bag)]) as r:
        conns = [c for c in r.connections if c.topic in topics or c.topic == "/snappy_imu"]
        for c, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            t = ns(m.header.stamp)
            if c.topic == "/snappy_imu":
                w, acc = m.angular_velocity, m.linear_acceleration
                imu.append((t, w.x, w.y, w.z, acc.x, acc.y, acc.z))
                continue
            i = topics[c.topic]
            assert m.encoding == "mono8" and m.step == m.width, m.encoding
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
            Image.fromarray(img).save(out / f"mav0/cam{i}/data/{t}.png", compress_level=1)
            stamps[i].append(t)
    for i in (0, 1):
        with open(out / f"mav0/cam{i}/data.csv", "w") as f:
            f.write("#timestamp [ns],filename\n")
            for t in sorted(stamps[i]):
                f.write(f"{t},{t}.png\n")
    imu.sort()
    with open(out / "mav0/imu0/data.csv", "w") as f:
        f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        for s in imu:
            f.write(f"{s[0]}," + ",".join(f"{x:.9g}" for x in s[1:]) + "\n")

    gt = np.loadtxt(a.gt, comments="#")
    with open(out / "gt_imu.csv", "w") as f:
        f.write("#timestamp [ns],p_x,p_y,p_z,q_w,q_x,q_y,q_z\n")
        for g in gt:
            f.write(f"{int(round(g[0] * 1e9))},{g[1]:.6f},{g[2]:.6f},{g[3]:.6f},{g[7]:.6f},{g[4]:.6f},{g[5]:.6f},{g[6]:.6f}\n")

    lines = [f"# UZH-FPV {Path(a.bag).name}, Snapdragon stereo, from {a.calib} (tools/uzhfpv_to_asl.py). T_a_b maps b to a.",
             "dataset: uzhfpv",
             f"imu_td: [{cams[0]['shift']:.9f}]  # Kalibr timeshift_cam_imu cam0 (t_imu = t_cam + shift)"]
    for i, c in enumerate(cams):
        lines += [f"cam{i}:", f"  resolution: [{int(c['res'][0])}, {int(c['res'][1])}]",
                  '  distortion_model: "Kannala Brandt4"',
                  "  intrinsics: [" + ", ".join(f"{x:.9f}" for x in c["K"]) + "]  # fx fy cx cy",
                  "  distortion: [" + ", ".join(f"{x:.12g}" for x in c["D"]) + "]",
                  f"  T_imu_cam{i}: " + mat(c["T_imu_cam"])]
    lines += ["imu:", "  rate_hz: 500"]
    (out / "calib.yaml").write_text("\n".join(lines) + "\n")
    print(f"{out.name}: cam0 {len(stamps[0])}, cam1 {len(stamps[1])}, "
          f"paired {len(set(stamps[0]) & set(stamps[1]))}, imu {len(imu)}, gt {len(gt)}")


if __name__ == "__main__":
    main()
