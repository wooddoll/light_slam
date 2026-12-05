#!/usr/bin/env python3
"""ORB-SLAM3 final trajectory (SaveTrajectoryEuRoC: "t_ns tx ty tz qx qy qz qw") -> TUM body poses.

For the pure monocular sensor ORB-SLAM3 writes camera poses T_wc; --cam-to-body SENSOR_YAML
(EuRoC cam0 sensor.yaml, T_BS = T_bc) converts them to body poses T_wb = T_wc T_bc^-1, the frame
light_slam and the vio_test baselines output. Inertial modes already write body poses (omit it).

  orb_final_to_tum.py final_traj_euroc.txt traj.txt [--cam-to-body sensor.yaml]
"""
import argparse
import re

import numpy as np
from scipy.spatial.transform import Rotation


def read_tbc(path):
    txt = open(path).read()
    m = re.search(r"T_BS:.*?data:\s*\[([^\]]*)\]", txt, re.S)
    return np.array([float(x) for x in m.group(1).split(",")]).reshape(4, 4)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--cam-to-body")
    a = ap.parse_args()
    Tcb = np.linalg.inv(read_tbc(a.cam_to_body)) if a.cam_to_body else np.eye(4)
    with open(a.dst, "w") as f:
        for line in open(a.src):
            v = line.split()
            if len(v) != 8:
                continue
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat([float(x) for x in v[4:8]]).as_matrix()
            T[:3, 3] = [float(x) for x in v[1:4]]
            T = T @ Tcb
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            f.write(f"{float(v[0]) * 1e-9:.9f} {T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")


if __name__ == "__main__":
    main()
