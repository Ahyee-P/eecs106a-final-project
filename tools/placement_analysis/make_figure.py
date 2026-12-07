"""Placement-region figure (heatmap + yaw band). Run sweep.py first.
Run from anywhere: python3 tools/placement_analysis/make_figure.py
"""
import json,numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Circle, Polygon
import os,yaml
HERE=os.path.dirname(os.path.abspath(__file__)); ROOT=os.path.dirname(os.path.dirname(HERE))
B=yaml.safe_load(open(os.path.join(ROOT,'src/cc_bringup/config/board_geometry.yaml')))
H=np.array([[h['x'],h['y']] for h in B['holes']]); S=json.load(open(os.path.join(HERE,'sweep.json')))
g=np.array(S['grasp (tip 7 mm above wood)']); rs=g[:,0]; sg=np.where(g[:,1]>0,g[:,2],0); peak=sg.max()
def sig(r): return np.interp(r,rs,sg,left=0,right=0)/peak
RIN,ROUT=0.25,0.87
cmap=LinearSegmentedColormap.from_list('b',['#ffffff','#cce3fd','#84b9f3','#338ced','#1b64be','#0e3d7e'])
ink='#1f2328'; mute='#6b7280'
fig,ax=plt.subplots(1,2,figsize=(13,5.6),gridspec_kw={'width_ratios':[1.35,1]})
# Panel A: worst-hole manipulability if board centred at (x,y) with a valley facing the robot
xs=np.linspace(-1.0,1.0,241); ys=np.linspace(-0.05,1.05,133); Z=np.zeros((len(ys),len(xs)))
for i,y in enumerate(ys):
    for j,x in enumerate(xs):
        d=np.hypot(x,y); th=np.arctan2(y,x)
        R=np.array([[np.cos(th),-np.sin(th)],[np.sin(th),np.cos(th)]])
        P=(H@R.T)+[x,y]; r=np.linalg.norm(P,axis=1)
        Z[i,j]=sig(r).min()
a=ax[0]; im=a.imshow(Z,origin='lower',extent=[xs[0],xs[-1],ys[0],ys[-1]],cmap=cmap,vmin=0,vmax=1,aspect='equal')
t=np.linspace(0,np.pi,200)
for rad in (0.476,0.574):
    a.plot(rad*np.cos(t),rad*np.sin(t),color=ink,lw=2)
a.fill_between([],[])
a.add_patch(Circle((0,0),0.075,color=ink)); a.text(0.11,0.0,'robot base',ha='left',va='center',fontsize=10,color=ink)
# Session 1 board outline (holes) at measured pose
c=np.array([0.00936,0.51248]); yaw=np.radians(88.866)
R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]]); P=H@R.T+c
a.scatter(P[:,0],P[:,1],s=6,color='#e8590c',zorder=3)
a.scatter([c[0]],[c[1]],s=40,color='#e8590c',edgecolor='white',linewidth=1.5,zorder=4)
a.annotate('Session 1 board\n(centre 0.513 m)',xy=(c[0],c[1]),xytext=(0.55,0.95),fontsize=10,color=ink,arrowprops=dict(arrowstyle='-',color=mute,lw=1))
a.annotate('allowed centre band\n0.476 – 0.574 m',xy=(-0.45,0.20),xytext=(-0.98,0.92),fontsize=10,color=ink,arrowprops=dict(arrowstyle='-',color=mute,lw=1))
a.set_xlabel('x (m, base frame)',color=mute); a.set_ylabel('y (m)',color=mute)
a.set_title('Worst-hole manipulability if the board centre is here\n(star valley facing the robot)',fontsize=12,color=ink,loc='left')
cb=fig.colorbar(im,ax=a,fraction=0.035,pad=0.02); cb.set_label('min over 121 holes of σ_min / peak',color=mute)
for s in a.spines.values(): s.set_color('#d0d7de')
# Panel B: allowed centre distance vs yaw error
def rr(d,rel):
    q=np.radians(rel); R=np.array([[np.cos(q),-np.sin(q)],[np.sin(q),np.cos(q)]])
    r=np.linalg.norm(H@R.T+[d,0],axis=1); return r.min(),r.max()
rels=np.arange(-30,30.5,0.5); lo=[];hi=[]
for rel in rels:
    ds=[d for d in np.arange(0.40,0.65,0.001) if (lambda m:m[0]>=RIN and m[1]<=ROUT)(rr(d,rel))]
    lo.append(min(ds) if ds else np.nan); hi.append(max(ds) if ds else np.nan)
b=ax[1]; b.fill_between(rels,lo,hi,color='#338ced',alpha=0.85,linewidth=0)
b.axhline(0.5125,color='#e8590c',lw=2); b.scatter([-0.09],[0.5125],color='#e8590c',s=40,zorder=3,edgecolor='white')
b.text(16,0.5155,'Session 1',color=ink,fontsize=10)
b.set_xlim(-30,30); b.set_ylim(0.43,0.62)
b.set_xlabel('board yaw error from "valley faces robot" (deg)',color=mute); b.set_ylabel('distance of board centre from base (m)',color=mute)
b.set_title('Allowed region shrinks fast with yaw error',fontsize=12,color=ink,loc='left')
b.grid(color='#eaeef2',lw=1); [s.set_color('#d0d7de') for s in b.spines.values()]
fig.text(0.01,0.01,f'Reachable = every hole between {RIN:.2f} and {ROUT:.2f} m from the base axis (σ_min ≥ ~35% of peak at grasp and transit height). UR7e POE model from lab URDF; IK with tool pointing down.',fontsize=9,color=mute)
plt.tight_layout(rect=[0,0.04,1,1]); plt.savefig(os.path.join(ROOT,'docs/figures/placement_region.png'),dpi=200,facecolor='white')
