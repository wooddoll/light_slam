#!/usr/bin/env python3
"""Per-sequence motion / image statistics of EuRoC (docs/datasets.md 2.2): gyro rate, GT speed,
Laplacian sharpness, brightness and frame-to-frame brightness jumps. Run inside the container:
  docker/run.sh python3 tools/seq_stats.py MH_01_easy ..."""
import os,cv2,numpy as np,csv,sys
D="/data/euroc"
seqs=sys.argv[1:]
print("| seq | gyro p50 / p90 deg/s | time >60 deg/s % | speed p50 / p90 m/s | sharp p50 | sharp p10/p50 | mean bright p50 [p5, p95] | bright jump >8%/frame (per 100 frames) | exposure-like steps |")
print("|---|---|---|---|---|---|---|---|---|")
for s in seqs:
    g=np.array([[float(x) for x in l.split(',')[1:4]] for l in open(f"{D}/{s}/mav0/imu0/data.csv") if l[0]!='#'])
    gn=np.degrees(np.linalg.norm(g,axis=1))
    gt=np.array([[float(x) for x in l.split(',')[:4]] for l in open(f"{D}/{s}/gt_openvins.csv") if l[0]!='#' and l[0].isdigit()])
    # gt: t, px, py, pz (check)
    t=gt[:,0]; t=t*1e-9 if t[0]>1e12 else t
    v=np.linalg.norm(np.diff(gt[:,1:4],axis=0),axis=1)/np.maximum(np.diff(t),1e-6)
    fs=sorted(os.listdir(f"{D}/{s}/mav0/cam0/data"))
    sh=[];mb=[]
    for f in fs[::2]:
        im=cv2.imread(f"{D}/{s}/mav0/cam0/data/{f}",0)
        small=cv2.resize(im,None,fx=0.5,fy=0.5).astype(np.float32)
        sh.append(cv2.Laplacian(small,cv2.CV_32F).var()); mb.append(small.mean())
    sh=np.array(sh);mb=np.array(mb)
    j=np.abs(np.diff(np.log(mb)))
    print(f"| {s} | {np.median(gn):.0f} / {np.percentile(gn,90):.0f} | {100*np.mean(gn>60):.0f} | {np.median(v):.2f} / {np.percentile(v,90):.2f} | {np.median(sh):.0f} | {np.percentile(sh,10)/np.median(sh):.2f} | {np.median(mb):.0f} [{np.percentile(mb,5):.0f}, {np.percentile(mb,95):.0f}] | {100*np.mean(j>0.08):.1f} | {np.sum(j>0.15)} |",flush=True)
