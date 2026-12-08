#!/usr/bin/env python3
"""vi.check_s diagnostics against the GT (M3 step 3c): for every "vi check at" of the runs under
results/runs/v_init.p and results/runs/v_init, the GT local scale (GT / est path length over the
check window inside the same segment; the check estimates it) and the GT gravity error of the
aligned world at the check time. Writes results/tmp_sharp/ckgt.csv and prints the agreement.
"""
import re,glob,math,sys,os
sys.path.insert(0,'tools'); import eval as ev
import numpy as np
R=re.compile(r"(reset at|frame change at|vi check at) ([0-9.]+)(?:: status (-?\d+), (\d+) keyframes over ([0-9.]+) s, scale (-?[0-9.]+), gravity (-?[0-9.]+))?")
rows=[]
for evp in sorted(glob.glob('results/runs/v_init.p/*/*/events.log')+glob.glob('results/runs/v_init/*/events.log')):
    d=os.path.dirname(evp); seq=os.path.basename(d); run=d.split('/')[-2]
    gt=ev.read_gt(seq); t,P,Q=ev.read_tum(d+'/traj.txt'); Pg,Rg,ok=ev.associate(t,gt)
    seg0=-1
    for m in R.finditer(open(evp).read()):
        if m.group(1)!='vi check at': seg0=float(m.group(2)); continue
        tc=float(m.group(2)); st=int(m.group(3)); w=float(m.group(5)); s=float(m.group(6)); g=float(m.group(7))
        a=max(seg0, tc-w); msk=(t>=a)&(t<=tc)&ok
        i=np.flatnonzero(msk)
        if len(i)<20: continue
        le=np.linalg.norm(np.diff(P[i],axis=0),axis=1).sum(); lg=np.linalg.norm(np.diff(Pg[i],axis=0),axis=1).sum()
        if lg<0.5: continue
        # true gravity error of the aligned world at tc: angle between est and GT body up
        j=i[-1]; ue=Q[j].T@np.array([0,0,1.]); ug=Rg[j].T@np.array([0,0,1.])
        gt_g=math.degrees(math.acos(max(-1,min(1,ue@ug))))
        rows.append((run,seq,tc,st,s,lg/le,g,gt_g))
import csv
w=csv.writer(open('results/tmp_sharp/ckgt.csv','w')); w.writerow(['run','seq','t','status','check_scale','gt_scale','check_grav','gt_grav']); w.writerows(rows)
ok=[r for r in rows if r[3]==0]
e=np.array([math.log(r[4]/r[5]) for r in ok])
print(len(rows),"checks; log(check/gt) p50 %.3f p90 abs %.3f p99 abs %.3f"%(np.median(e),np.percentile(abs(e),90),np.percentile(abs(e),99)))
gg=np.array([(r[6],r[7]) for r in ok])
print("grav check vs gt corr %.2f; gt grav p50 %.2f p90 %.2f max %.2f"%(np.corrcoef(gg.T)[0,1],np.median(gg[:,1]),np.percentile(gg[:,1],90),gg[:,1].max()))
# worst disagreement
for r in sorted(ok,key=lambda r:-abs(math.log(r[4]/r[5])))[:10]: print([r[0],r[1][:5],round(r[2]%1000,1),round(r[4],3),round(r[5],3),round(r[6],1),round(r[7],1)])
print("MH_05 high check gravity:")
for r in sorted(ok,key=lambda r:-r[6])[:8]: print([r[0],r[1][:5],round(r[2]%1000,1),round(r[4],3),round(r[5],3),round(r[6],1),round(r[7],1)])
