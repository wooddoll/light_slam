#!/usr/bin/env python3
"""Extract HW Depth (16-bit mm PNG) for UGV datasets (OpenLORIS D400 & CID-SIMS) into ASL layout.

Writes into each converted ASL sequence directory under LS_DATA (default ~/Workspace/vio_data):
  <seq_dir>/mav0/depth0/data/<t_ns>.png   16-bit unsigned PNG (millimeters, depth_factor = 1000)
  <seq_dir>/mav0/depth0/data.csv          #timestamp [ns],filename
  <seq_dir>/mav0/depth0/sensor.yaml       intrinsics, depth_factor, T_cam0_depth, T_imu_depth

Zero ROS dependencies: parses OpenLORIS ROS1 .bag directly (same reader as extract_openloris_lidar.py)
and copies already-compressed 16-bit PNGs from CID-SIMS .zip archives without re-encoding.
"""
import argparse
import bz2
import glob
import os
import re
import struct
import time
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image


def ns_from_sec_str(s: str) -> int:
    a, _, b = s.partition(".")
    return int(a) * 1_000_000_000 + int((b + "000000000")[:9])


def fmt_mat4(M: np.ndarray) -> str:
    rows = []
    for r in range(4):
        rows.append("  [" + ", ".join(f"{M[r, c]:.9f}" for c in range(4)) + "]")
    return "[\n" + ",\n".join(rows) + "\n]"


def parse_yaml_mat4(txt: str, key: str) -> np.ndarray:
    m = re.search(rf"{re.escape(key)}\s*:\s*\[(\s*\[[^\]]*\](?:\s*,\s*\[[^\]]*\]){{3}}\s*)\]", txt, re.S)
    if not m:
        raise ValueError(f"missing matrix {key}")
    vals = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", m.group(1))]
    assert len(vals) == 16, f"{key}: expected 16 floats, got {len(vals)}"
    return np.array(vals, dtype=np.float64).reshape(4, 4)


def parse_cv_mat(txt: str, key: str, n: int) -> np.ndarray:
    idx = txt.index(key + ":")
    m = re.search(r"data\s*:\s*\[([^\]]*)\]", txt[idx:], re.S)
    assert m, f"missing opencv-matrix {key}"
    vals = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", m.group(1))]
    assert len(vals) >= n, f"{key}: expected {n}, got {len(vals)}"
    return np.array(vals[:n], dtype=np.float64)


# ---------------- CID-SIMS ----------------

def extract_one_cidsims(args):
    zip_path, calib_txt, out_seq_dir = args
    t0 = time.time()
    seq_name = Path(out_seq_dir).name
    depth_dir = Path(out_seq_dir) / "mav0" / "depth0"
    data_dir = depth_dir / "data"
    data_dir.mkdir(parents=True, exist_ok=True)

    K = parse_cv_mat(calib_txt, "cam_k", 4)
    D = parse_cv_mat(calib_txt, "cam_d", 4)
    T_ItoC = parse_cv_mat(calib_txt, "T_ItoC", 16).reshape(4, 4)
    T_DtoC = parse_cv_mat(calib_txt, "T_DtoC", 16).reshape(4, 4)
    T_imu_cam0 = np.linalg.inv(T_ItoC)
    T_cam0_depth = T_DtoC
    T_imu_depth = T_imu_cam0 @ T_cam0_depth

    rows = []
    n_written = 0
    with zipfile.ZipFile(zip_path) as z:
        prefix = Path(zip_path).stem
        assoc_name = f"{prefix}/associations.txt"
        assoc = z.read(assoc_name).decode().splitlines()
        names = set(z.namelist())
        for line in assoc:
            parts = line.strip().split()
            if len(parts) < 2:
                continue
            t_cam_s, t_dep_s = parts[0], parts[1]
            # Depth is stored under <prefix>/depth/<t_dep_s>.png
            src = f"{prefix}/depth/{t_dep_s}.png"
            if src not in names:
                continue
            t_ns = ns_from_sec_str(t_dep_s)
            fn = f"{t_ns}.png"
            dst = data_dir / fn
            if not dst.exists():
                dst.write_bytes(z.read(src))
            rows.append((t_ns, fn))
            n_written += 1

    rows.sort(key=lambda x: x[0])
    with open(depth_dir / "data.csv", "w") as f:
        f.write("#timestamp [ns],filename\n")
        for t_ns, fn in rows:
            f.write(f"{t_ns},{fn}\n")

    sensor_yaml = (
        f"# CID-SIMS {seq_name} HW Depth (RealSense RGB-D aligned to color/cam0)\n"
        f"sensor_type: depth\n"
        f"frame: depth0\n"
        f"resolution: [640, 480]\n"
        f"depth_factor: 1000.0  # value / depth_factor = meters (16-bit mm)\n"
        f"distortion_model: radtan\n"
        f"intrinsics: [{K[0]:.9f}, {K[1]:.9f}, {K[2]:.9f}, {K[3]:.9f}]  # fx fy cx cy\n"
        f"distortion: [{D[0]:.9f}, {D[1]:.9f}, {D[2]:.9f}, {D[3]:.9f}]\n"
        f"T_cam0_depth: {fmt_mat4(T_cam0_depth)}\n"
        f"T_imu_depth: {fmt_mat4(T_imu_depth)}\n"
    )
    (depth_dir / "sensor.yaml").write_text(sensor_yaml)
    dt = time.time() - t0
    return seq_name, n_written, dt


# ---------------- OpenLORIS-Scene (ROS1 bag /d400/depth/image_raw) ----------------

def parse_ros_hdr(b: bytes) -> dict:
    p, d = 0, {}
    n = len(b)
    while p < n:
        l = struct.unpack_from("<I", b, p)[0]
        p += 4
        kv = b[p : p + l]
        p += l
        eq = kv.find(b"=")
        if eq > 0:
            d[kv[:eq]] = kv[eq + 1 :]
    return d


def read_ros_str(b: bytes, p: int):
    l = struct.unpack_from("<I", b, p)[0]
    p += 4
    return b[p : p + l].decode("ascii", "ignore"), p + l


def extract_one_openloris(args):
    bag_path, out_seq_dir = args
    t0 = time.time()
    seq_name = Path(bag_path).stem
    depth_dir = Path(out_seq_dir) / "mav0" / "depth0"
    data_dir = depth_dir / "data"
    data_dir.mkdir(parents=True, exist_ok=True)

    calib_txt = (Path(out_seq_dir) / "calib.yaml").read_text()
    T_base_imu = parse_yaml_mat4(calib_txt, "T_base_imu")
    T_base_cam0 = parse_yaml_mat4(calib_txt, "T_base_cam0")
    T_base_d400_color = parse_yaml_mat4(calib_txt, "base_link__d400_color")
    T_d400_color_depth = parse_yaml_mat4(calib_txt, "d400_color__d400_depth")
    T_base_depth = T_base_d400_color @ T_d400_color_depth
    T_cam0_depth = np.linalg.inv(T_base_cam0) @ T_base_depth
    T_imu_depth = np.linalg.inv(T_base_imu) @ T_base_depth

    conns = {}
    info = None
    rows = []

    with open(bag_path, "rb") as f:
        magic = f.read(13)
        assert magic == b"#ROSBAG V2.0\n", f"bad rosbag magic in {bag_path}"
        hl = struct.unpack("<I", f.read(4))[0]
        f.read(hl)
        dl = struct.unpack("<I", f.read(4))[0]
        f.read(dl)

        while True:
            b = f.read(4)
            if not b:
                break
            hl = struct.unpack("<I", b)[0]
            h = parse_ros_hdr(f.read(hl))
            dl = struct.unpack("<I", f.read(4))[0]
            op = h.get(b"op", b"\x00")[0]
            if op != 5:  # only CHUNK records
                f.seek(dl, os.SEEK_CUR)
                continue
            data = f.read(dl)
            comp = h.get(b"compression", b"none")
            raw = bz2.decompress(data) if comp == b"bz2" else data

            p = 0
            n_raw = len(raw)
            while p < n_raw:
                rhl = struct.unpack_from("<I", raw, p)[0]
                p += 4
                rh = parse_ros_hdr(raw[p : p + rhl])
                p += rhl
                rdl = struct.unpack_from("<I", raw, p)[0]
                p += 4
                rop = rh.get(b"op", b"\x00")[0]
                if rop == 7:  # CONNECTION
                    cid = struct.unpack("<I", rh[b"conn"])[0]
                    conns[cid] = rh.get(b"topic", b"").decode("ascii", "ignore")
                elif rop == 2:  # MESSAGE_DATA
                    cid = struct.unpack("<I", rh[b"conn"])[0]
                    topic = conns.get(cid, "")
                    if topic == "/d400/depth/camera_info" and info is None:
                        rd = raw[p : p + rdl]
                        q = 12
                        fid, q = read_ros_str(rd, q)
                        H, W = struct.unpack_from("<II", rd, q)
                        q += 8
                        dmod, q = read_ros_str(rd, q)
                        dn = struct.unpack_from("<I", rd, q)[0]
                        q += 4
                        D = struct.unpack_from(f"<{dn}d", rd, q)
                        q += 8 * dn
                        K = struct.unpack_from("<9d", rd, q)
                        info = (fid, W, H, dmod, D, (K[0], K[4], K[2], K[5]))
                    elif topic == "/d400/depth/image_raw":
                        rd = raw[p : p + rdl]
                        _seq, sec, nsec = struct.unpack_from("<III", rd, 0)
                        t_ns = int(sec) * 1_000_000_000 + int(nsec)
                        q = 12
                        _fid, q = read_ros_str(rd, q)
                        H, W = struct.unpack_from("<II", rd, q)
                        q += 8
                        enc, q = read_ros_str(rd, q)
                        big, step = struct.unpack_from("<BI", rd, q)
                        q += 5
                        nbytes = struct.unpack_from("<I", rd, q)[0]
                        q += 4
                        dtype = ">u2" if big else "<u2"
                        arr = np.frombuffer(rd, dtype=dtype, count=H * W, offset=q).reshape(H, W)
                        if big:
                            arr = arr.astype(np.uint16)
                        fn = f"{t_ns}.png"
                        dst = data_dir / fn
                        if not dst.exists():
                            Image.fromarray(arr).save(dst, compress_level=1)
                        rows.append((t_ns, fn))
                p += rdl

    rows.sort(key=lambda x: x[0])
    # Deduplicate identical timestamps if any
    uniq = []
    prev_t = -1
    for t_ns, fn in rows:
        if t_ns != prev_t:
            uniq.append((t_ns, fn))
            prev_t = t_ns

    with open(depth_dir / "data.csv", "w") as f:
        f.write("#timestamp [ns],filename\n")
        for t_ns, fn in uniq:
            f.write(f"{t_ns},{fn}\n")

    assert info is not None, f"missing /d400/depth/camera_info in {bag_path}"
    fid, W, H, dmod, D, K = info
    d_str = ", ".join(f"{v:.9f}" for v in D)
    sensor_yaml = (
        f"# OpenLORIS-Scene {seq_name}.bag HW Depth (/d400/depth/image_raw, RealSense D435i)\n"
        f"sensor_type: depth\n"
        f"frame: {fid}\n"
        f"resolution: [{W}, {H}]\n"
        f"depth_factor: 1000.0  # value / depth_factor = meters (16-bit mm)\n"
        f"distortion_model: \"{dmod}\"\n"
        f"intrinsics: [{K[0]:.9f}, {K[1]:.9f}, {K[2]:.9f}, {K[3]:.9f}]  # fx fy cx cy\n"
        f"distortion: [{d_str}]\n"
        f"T_cam0_depth: {fmt_mat4(T_cam0_depth)}\n"
        f"T_imu_depth: {fmt_mat4(T_imu_depth)}\n"
        f"T_base_depth: {fmt_mat4(T_base_depth)}\n"
    )
    (depth_dir / "sensor.yaml").write_text(sensor_yaml)
    dt = time.time() - t0
    return seq_name, len(uniq), dt


def main():
    ap = argparse.ArgumentParser(description="Extract UGV HW Depth (OpenLORIS D400 + CID-SIMS) into ASL depth0")
    ap.add_argument("--data-root", default=os.environ.get("LS_DATA", os.path.expanduser("~/Workspace/vio_data")))
    ap.add_argument("--dataset", choices=["all", "cidsims", "openloris"], default="all")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()

    root = Path(args.data_root)

    if args.dataset in ("all", "cidsims"):
        calib_txt = (root / "CID-SIMS" / "calibration.yaml").read_text()
        zips = sorted(glob.glob(str(root / "CID-SIMS" / "*" / "*.zip")))
        tasks = []
        for zp in zips:
            seq = "cid_" + Path(zp).stem
            out_dir = root / "cid_sims" / seq
            if out_dir.is_dir():
                tasks.append((zp, calib_txt, str(out_dir)))
        print(f"=== Extracting CID-SIMS depth ({len(tasks)} seqs, jobs={args.jobs}) ===", flush=True)
        t0 = time.time()
        with ProcessPoolExecutor(max_workers=args.jobs) as ex:
            for seq, n, dt in ex.map(extract_one_cidsims, tasks):
                print(f"  [cidsims] {seq:18s}: {n:5d} frames ({dt:.1f}s)", flush=True)
        print(f"  CID-SIMS done in {time.time() - t0:.1f}s", flush=True)

    if args.dataset in ("all", "openloris"):
        bags = sorted(glob.glob(str(root / "OpenLORIS-Scene" / "bags" / "*.bag")))
        tasks = []
        for bp in bags:
            seq = Path(bp).stem
            out_dir = root / "openloris" / "t265" / seq
            if out_dir.is_dir():
                tasks.append((bp, str(out_dir)))
        print(f"=== Extracting OpenLORIS D400 depth ({len(tasks)} seqs, jobs={args.jobs}) ===", flush=True)
        t0 = time.time()
        with ProcessPoolExecutor(max_workers=args.jobs) as ex:
            for seq, n, dt in ex.map(extract_one_openloris, tasks):
                print(f"  [openloris] {seq:16s}: {n:5d} frames ({dt:.1f}s)", flush=True)
        print(f"  OpenLORIS done in {time.time() - t0:.1f}s", flush=True)


if __name__ == "__main__":
    main()
