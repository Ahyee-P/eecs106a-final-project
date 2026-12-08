"""IK sweep: sigma_min of the fingertip Jacobian vs distance from the base axis.
Run from the repo root: python3 tools/placement_analysis/sweep.py  (writes sweep.json)
"""
import os, sys
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
from scipy.optimize import least_squares
from kin import fk, jac_s, adj
TIP=0.160
WOOD=-0.20784
def ik(r, z_tool0, seed, yaw=0.0):
    # tool0 at radius r along +y-ish direction (base symmetric), tool z pointing down
    tgt=np.array([0.0, r, z_tool0])
    def res(q):
        g=fk(q); e=g[:3,3]-tgt
        zax=g[:3,2]; o=zax-np.array([0,0,-1.0])
        return np.hstack([e*10, o])
    lb=[-2*np.pi,-2*np.pi,-np.pi,-2*np.pi,-2*np.pi,-2*np.pi]; ub=[2*np.pi,2*np.pi,np.pi,2*np.pi,2*np.pi,2*np.pi]
    seed=np.clip(seed,np.array(lb)+1e-6,np.array(ub)-1e-6)
    sol=least_squares(res, seed, bounds=(lb,ub), xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=2000)
    return sol.x, np.linalg.norm(res(sol.x)[:3])/10
def sigma_min(q):
    g=fk(q); Jb=np.linalg.inv(adj(g))@jac_s(q)   # body Jacobian at tool0
    # move reference point to the fingertip TCP (TIP along tool z)
    T=np.eye(4); T[2,3]=TIP
    Jt=np.linalg.inv(adj(T))@Jb
    return np.linalg.svd(Jt,compute_uv=False).min(), np.linalg.svd(Jt[:3],compute_uv=False).min()
seed0=np.array([4.847-2*np.pi, -1.432, -1.379, -1.956, 1.535, -2.973])  # scan_full family
levels={"grasp (tip 7 mm above wood)":WOOD+0.007+TIP,"transit (tip 120 mm)":WOOD+0.120+TIP,"scan (tool0 z=0.606)":0.606}
out={}
for name,zt in levels.items():
    rows=[]; seed=seed0.copy()
    for r in np.arange(0.95,0.05,-0.01):
        best=None
        for s in (seed, seed0):
            q,err=ik(r,zt,s)
            if best is None or err<best[1]: best=(q,err)
        q,err=best
        ok=bool(np.all(np.isfinite(q))) and err<1e-4
        smin,spos=sigma_min(q) if ok else (0,0)
        rows.append((round(r,2),ok,smin,spos,q[2]))
        if ok: seed=q
    out[name]=rows[::-1]
import json; json.dump({k:[list(map(float,x)) for x in v] for k,v in out.items()},open(os.path.join(HERE,'sweep.json'),'w'))
for name,rows in out.items():
    print(name)
    for r,ok,s,sp,el in rows:
        if round(r*100)%5==0: print(f"  r={r:.2f} ok={ok} smin={s:.3f} spos={sp:.3f} elbow={el:+.2f}")
