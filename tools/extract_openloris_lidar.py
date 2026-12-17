#!/usr/bin/env python3
"""Extract 2D LaserScan (/scan) and T_imu_laser (/tf_static) from OpenLORIS-Scene ROS1 bags.

Writes compact binary files <out_dir>/<seq>.l2d (magic 'L2D001') with zero ROS dependencies:
  Header:
    magic[8]        = b'L2D001\0\0'
    T_imu_laser[16] = 4x4 row-major float64 (body/IMU <- laser)
    n_scans         = uint32
  Per scan (sorted by timestamp):
    t               = float64 (seconds, ROS header stamp)
    angle_min       = float32 (rad)
    angle_inc       = float32 (rad)
    time_inc        = float32 (s)
    range_min       = float32 (m)
    range_max       = float32 (m)
    n_beams         = uint32
    ranges[n_beams] = float32 (m)
"""
import argparse
import bz2
import glob
import os
import struct
import numpy as np


def parse_hdr(b: bytes) -> dict:
    p, d = 0, {}
    n = len(b)
    while p < n:
        l = struct.unpack_from("<I", b, p)[0]
        p += 4
        kv = b[p : p + l]
        p += l
        eq = kv.find(b"=")
        if eq > 0:
            d[kv[:eq].decode("utf-8", "ignore")] = kv[eq + 1 :]
    return d


def quat_to_mat4(tx, ty, tz, qx, qy, qz, qw) -> np.ndarray:
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    T = np.eye(4, dtype=np.float64)
    T[0, 0] = 1 - 2 * (qy * qy + qz * qz)
    T[0, 1] = 2 * (qx * qy - qz * qw)
    T[0, 2] = 2 * (qx * qz + qy * qw)
    T[1, 0] = 2 * (qx * qy + qz * qw)
    T[1, 1] = 1 - 2 * (qx * qx + qz * qz)
    T[1, 2] = 2 * (qy * qz - qx * qw)
    T[2, 0] = 2 * (qx * qz - qy * qw)
    T[2, 1] = 2 * (qy * qz + qx * qw)
    T[2, 2] = 1 - 2 * (qx * qx + qy * qy)
    T[0, 3], T[1, 3], T[2, 3] = tx, ty, tz
    return T


def extract_bag(bag_path: str, out_path: str) -> None:
    tfs = {}
    scans = []
    with open(bag_path, "rb") as f:
        f.readline()
        hl = struct.unpack("<I", f.read(4))[0]
        bh = parse_hdr(f.read(hl))
        dl = struct.unpack("<I", f.read(4))[0]
        f.seek(dl, 1)
        idx_pos = struct.unpack("<Q", bh["index_pos"])[0]

        conns = {}
        f.seek(idx_pos)
        while True:
            b4 = f.read(4)
            if len(b4) < 4:
                break
            hl = struct.unpack("<I", b4)[0]
            h = parse_hdr(f.read(hl))
            dl = struct.unpack("<I", f.read(4))[0]
            f.seek(dl, 1)
            op = h.get("op", b"")[0] if h.get("op") else 0
            if op == 7:
                cid = struct.unpack("<I", h["conn"])[0]
                topic = h["topic"].decode("utf-8", "ignore")
                if topic in ("/scan", "/tf_static"):
                    conns[cid] = topic

        # Scan all chunks up to index_pos
        f.seek(0)
        f.readline()
        hl = struct.unpack("<I", f.read(4))[0]
        f.seek(hl, 1)
        dl = struct.unpack("<I", f.read(4))[0]
        f.seek(dl, 1)

        while f.tell() < idx_pos:
            b4 = f.read(4)
            if len(b4) < 4:
                break
            hl = struct.unpack("<I", b4)[0]
            h = parse_hdr(f.read(hl))
            dl = struct.unpack("<I", f.read(4))[0]
            op = h.get("op", b"")[0] if h.get("op") else 0
            if op != 5:
                f.seek(dl, 1)
                continue
            data = f.read(dl)
            comp = h.get("compression", b"none").decode("utf-8", "ignore")
            raw = bz2.decompress(data) if comp == "bz2" else data
            p = 0
            n_raw = len(raw)
            while p < n_raw:
                rhl = struct.unpack_from("<I", raw, p)[0]
                p += 4
                rh = parse_hdr(raw[p : p + rhl])
                p += rhl
                rdl = struct.unpack_from("<I", raw, p)[0]
                p += 4
                rop = rh.get("op", b"")[0] if rh.get("op") else 0
                if rop == 2:
                    cid = struct.unpack("<I", rh["conn"])[0]
                    topic = conns.get(cid)
                    if topic == "/tf_static" and not tfs:
                        q = p
                        n_tf = struct.unpack_from("<I", raw, q)[0]
                        q += 4
                        for _ in range(n_tf):
                            q += 12  # seq, sec, nsec
                            flen = struct.unpack_from("<I", raw, q)[0]
                            q += 4
                            parent = raw[q : q + flen].decode("utf-8", "ignore")
                            q += flen
                            clen = struct.unpack_from("<I", raw, q)[0]
                            q += 4
                            child = raw[q : q + clen].decode("utf-8", "ignore")
                            q += clen
                            vals = struct.unpack_from("<7d", raw, q)
                            q += 56
                            tfs[(parent, child)] = quat_to_mat4(*vals)
                    elif topic == "/scan":
                        q = p
                        _, sec, nsec = struct.unpack_from("<III", raw, q)
                        q += 12
                        flen = struct.unpack_from("<I", raw, q)[0]
                        q += 4 + flen
                        amin, amax, ainc, tinc, stime, rmin, rmax = struct.unpack_from("<7f", raw, q)
                        q += 28
                        nr = struct.unpack_from("<I", raw, q)[0]
                        q += 4
                        ranges = raw[q : q + 4 * nr]
                        t = float(sec) + float(nsec) * 1e-9
                        scans.append((t, amin, ainc, tinc, rmin, rmax, nr, ranges))
                p += rdl

    # Compose T_imu_laser = (T_base_t265 * T_t265_imu)^-1 * T_base_laser
    T_base_f1 = tfs[("base_link", "t265_fisheye1")]
    T_f1_imu = tfs[("t265_fisheye1", "t265_imu")]
    T_base_laser = tfs[("base_link", "laser")]
    T_base_imu = T_base_f1 @ T_f1_imu
    T_imu_laser = np.linalg.inv(T_base_imu) @ T_base_laser

    scans.sort(key=lambda s: s[0])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "wb") as out:
        out.write(b"L2D001\x00\x00")
        out.write(T_imu_laser.astype("<f8").tobytes())
        out.write(struct.pack("<I", len(scans)))
        for t, amin, ainc, tinc, rmin, rmax, nr, ranges in scans:
            out.write(struct.pack("<d5fI", t, amin, ainc, tinc, rmin, rmax, nr))
            out.write(ranges)
    dt = scans[-1][0] - scans[0][0] if len(scans) >= 2 else 0.0
    hz = (len(scans) - 1) / dt if dt > 0 else 0.0
    print(f"extracted {os.path.basename(out_path)}: {len(scans)} scans ({hz:.1f} Hz, {dt:.1f} s)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bags", default="/home/wooddoll/Workspace/vio_data/OpenLORIS-Scene/bags")
    ap.add_argument("--out", default="/home/wooddoll/Workspace/light_slam/data/openloris_lidar")
    ap.add_argument("--seqs", nargs="*", default=[])
    args = ap.parse_args()

    paths = sorted(glob.glob(os.path.join(args.bags, "*.bag")))
    if args.seqs:
        wanted = set(args.seqs)
        paths = [p for p in paths if os.path.splitext(os.path.basename(p))[0] in wanted]
    for p in paths:
        seq = os.path.splitext(os.path.basename(p))[0]
        extract_bag(p, os.path.join(args.out, seq + ".l2d"))


if __name__ == "__main__":
    main()
