#!/usr/bin/env python3
"""Draw FoV (시야각 X도) circles on a camera image using calib.yaml (KB4 or radtan).

Examples:
  # Default multi-FoV overlay on an OpenLORIS sequence (auto-picks calib.yaml + mid frame)
  python3 tools/draw_fov_circles.py --seq ~/Workspace/vio_data/openloris/t265/cafe1-2 \
      --fovs 120,130,140,150,155,160,165,170 --out fov_cafe1-2.png

  # Single FoV X deg on a specific image
  python3 tools/draw_fov_circles.py --calib calib.yaml --img frame.png --fovs 150 --out out.png
"""
import argparse
import glob
import math
import os
import re
import sys
from PIL import Image, ImageDraw


def parse_calib(path, cam_name="cam0"):
    with open(path, "r") as f:
        text = f.read()
    # Extract block for cam_name (cam0 or cam1)
    m = re.search(rf"^{re.escape(cam_name)}:\s*\n(.*?)(?=^\S|\Z)", text, re.M | re.S)
    block = m.group(1) if m else text
    dm = re.search(r'distortion_model:\s*"?([^"\n#]+)"?', block)
    intr = re.search(r"intrinsics:\s*\[([^\]]+)\]", block)
    dist = re.search(r"distortion(?:_coeffs)?:\s*\[([^\]]+)\]", block)
    if not intr:
        raise ValueError(f"Could not parse intrinsics from {path} ({cam_name})")
    fx, fy, cx, cy = [float(x) for x in intr.group(1).split(",")[:4]]
    d = [float(x) for x in dist.group(1).split(",")[:4]] if dist else [0.0, 0.0, 0.0, 0.0]
    while len(d) < 4:
        d.append(0.0)
    model = dm.group(1).strip() if dm else "radtan"
    return model, (fx, fy, cx, cy), d


def fov_to_radii(fov_deg, model, intr, d):
    """Return (rx_px, ry_px, td_norm) for full FoV angle fov_deg (half-angle theta = fov_deg / 2)."""
    fx, fy, _, _ = intr
    t = math.radians(fov_deg * 0.5)
    if "kannala" in model.lower() or "kb4" in model.lower() or "equidistant" in model.lower():
        t2 = t * t
        t4 = t2 * t2
        td = t * (1.0 + d[0] * t2 + d[1] * t4 + d[2] * t4 * t2 + d[3] * t4 * t4)
        return fx * td, fy * td, td
    # radtan (approximate symmetric radial distortion at azimuth 0)
    if t >= math.pi * 0.499:
        return float("inf"), float("inf"), float("inf")
    r = math.tan(t)
    r2 = r * r
    rd = r * (1.0 + d[0] * r2 + d[1] * r2 * r2)
    return fx * rd, fy * rd, rd


def find_seq_image(seq_dir, cam_name="cam0", idx=None):
    patterns = [
        os.path.join(seq_dir, "mav0", cam_name, "data", "*.png"),
        os.path.join(seq_dir, cam_name, "data", "*.png"),
        os.path.join(seq_dir, "*.png"),
    ]
    imgs = []
    for pat in patterns:
        imgs = sorted(glob.glob(pat))
        if imgs:
            break
    if not imgs:
        raise FileNotFoundError(f"No PNG images found under {seq_dir} ({cam_name})")
    if idx is None:
        idx = len(imgs) // 2
    idx = max(0, min(len(imgs) - 1, idx))
    return imgs[idx]


def main():
    ap = argparse.ArgumentParser(description="Draw FoV (시야각 X도) circles on an image using calib.yaml")
    ap.add_argument("--seq", help="Sequence directory (auto-finds calib.yaml and middle frame)")
    ap.add_argument("--calib", help="Path to calib.yaml (overrides --seq)")
    ap.add_argument("--img", help="Path to input image (overrides --seq)")
    ap.add_argument("--cam", default="cam0", help="Camera name in calib.yaml (default: cam0)")
    ap.add_argument("--frame-idx", type=int, default=None, help="Frame index when using --seq (default: middle)")
    ap.add_argument("--fovs", default="120,130,140,150,155,160,165,170",
                    help="Comma-separated full FoV angles in degrees (e.g. 140,150,160)")
    ap.add_argument("--patch-pad", type=int, default=0,
                    help="Also draw dashed inner circle shrunk by N px (e.g. 18 for BRIEF border)")
    ap.add_argument("--out", default="fov_circles.png", help="Output PNG path")
    args = ap.parse_args()

    if not args.seq and (not args.calib or not args.img):
        ap.error("Provide --seq DIR or both --calib FILE and --img FILE")

    calib_path = args.calib or os.path.join(args.seq, "calib.yaml")
    img_path = args.img or find_seq_image(args.seq, args.cam, args.frame_idx)

    model, intr, d = parse_calib(calib_path, args.cam)
    fx, fy, cx, cy = intr
    fovs = [float(x.strip()) for x in args.fovs.split(",") if x.strip()]

    im = Image.open(img_path).convert("RGB")
    draw = ImageDraw.Draw(im)
    w, h = im.size

    # Draw principal point crosshair
    draw.line([(cx - 8, cy), (cx + 8, cy)], fill=(255, 255, 0), width=1)
    draw.line([(cx, cy - 8), (cx, cy + 8)], fill=(255, 255, 0), width=1)

    palette = [
        (0, 255, 255),    # cyan
        (0, 255, 0),      # green
        (170, 255, 0),    # lime
        (255, 255, 0),    # yellow
        (255, 165, 0),    # orange
        (255, 80, 80),    # light red
        (255, 0, 255),    # magenta
        (180, 120, 255),  # violet
    ]

    print(f"Image : {img_path} ({w}x{h})")
    print(f"Calib : {calib_path} ({args.cam}, {model})")
    print(f"Intr  : fx={fx:.2f}, fy={fy:.2f}, cx={cx:.2f}, cy={cy:.2f}, d={d}")
    print(f"{'FoV(deg)':>9s} | {'half(deg)':>9s} | {'td(r/f)':>8s} | {'rx(px)':>7s} | {'ry(px)':>7s} | {'margin_x':>8s}")
    print("-" * 64)

    for idx, fov in enumerate(fovs):
        rx, ry, td = fov_to_radii(fov, model, intr, d)
        col = palette[idx % len(palette)]
        margin_x = min(cx, w - 1 - cx) - rx
        print(f"{fov:9.1f} | {fov*0.5:9.1f} | {td:8.4f} | {rx:7.1f} | {ry:7.1f} | {margin_x:8.1f}")
        if not math.isfinite(rx):
            continue
        draw.ellipse([cx - rx, cy - ry, cx + rx, cy + ry], outline=col, width=2)
        # Place label along alternating angles so labels don't overlap
        ang = math.radians(-75 + (idx % 6) * 26)
        lx = cx + rx * math.cos(ang)
        ly = cy + ry * math.sin(ang)
        lx = max(4, min(w - 90, lx))
        ly = max(4, min(h - 14, ly))
        label = f"{fov:g}deg (r={rx:.0f})"
        draw.rectangle([lx - 2, ly - 1, lx + len(label) * 6 + 2, ly + 11], fill=(0, 0, 0))
        draw.text((lx, ly), label, fill=col)

        if args.patch_pad > 0 and rx > args.patch_pad:
            prx, pry = rx - args.patch_pad, ry - args.patch_pad
            for deg in range(0, 360, 6):
                a0, a1 = math.radians(deg), math.radians(deg + 3)
                p0 = (cx + prx * math.cos(a0), cy + pry * math.sin(a0))
                p1 = (cx + prx * math.cos(a1), cy + pry * math.sin(a1))
                draw.line([p0, p1], fill=col, width=1)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    im.save(args.out)
    print(f"\nSaved: {os.path.abspath(args.out)}")


if __name__ == "__main__":
    main()
