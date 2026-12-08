#!/usr/bin/env python3
"""Sharpness of near-still frames (gyro < 15 deg/s within +-20 ms) against fast ones (> 60 deg/s),
separating defocus / exposure blur from motion blur (docs/datasets.md 2.2). Inside the container:
  docker/run.sh python3 tools/still_sharpness.py V1_01_easy ..."""
import os,cv2,numpy as np,bisect,sys
D="/data/euroc"
print("| seq | frames with gyro < 15 deg/s | sharp p50 there | sharp p50 at > 60 deg/s | slow-frame sharp p10 | slow & brightness jump > 8% share |")
print("|---|---|---|---|---|---|")
for s in sys.argv[1:]:
    imu=np.array([[float(x) for x in l.split(',')[:4]] for l in open(f"{D}/{s}/mav0/imu0/data.csv") if l[0]!='#'])
    ti=imu[:,0]*1e-9; gn=np.degrees(np.linalg.norm(imu[:,1:4],axis=1))
    fs=sorted(os.listdir(f"{D}/{s}/mav0/cam0/data"))
    slow=[];fast=[];jump=0;prev=None
    for f in fs[::2]:
        t=int(f[:-4])*1e-9; k=bisect.bisect_left(ti,t)
        w=gn[max(0,k-4):k+4].max()  # +-20 ms around exposure
        im=cv2.resize(cv2.imread(f"{D}/{s}/mav0/cam0/data/{f}",0),None,fx=0.5,fy=0.5).astype(np.float32)
        sh=cv2.Laplacian(im,cv2.CV_32F).var(); m=im.mean()
        if w<15:
            slow.append(sh)
            if prev and abs(np.log(m/prev))>0.08: jump+=1
        elif w>60: fast.append(sh)
        prev=m
    sl=np.array(slow)
    print(f"| {s} | {len(sl)} | {np.median(sl):.0f} | {np.median(fast) if fast else float('nan'):.0f} | {np.percentile(sl,10):.0f} | {100*jump/max(1,len(sl)):.1f}% |",flush=True)
