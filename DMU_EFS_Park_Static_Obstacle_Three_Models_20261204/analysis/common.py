from pathlib import Path
import sys,json,hashlib
sys.dont_write_bytecode=True
import numpy as np
import pandas as pd
from scipy.io import loadmat,savemat
from geometry import bracket,rectangle_clearance
R=Path(__file__).resolve().parent.parent
S=R.parent/'DMU_EFS_Park_Static_Obstacle_Experiments_Final'
A=R.parent/'DMU_EFS_Park_Obstacle_Map_Audit_20261203'
IDS=['B03','B08','B00']
SC=['narrow_perpendicular','irregular_obstacles','cluttered_entry','asymmetric_left','asymmetric_right']
V=dict(front=3.44,rear=1.015,width=1.916,wheelbase=2.5,maxSteer=np.deg2rad(35))
KMAX=np.tan(V['maxSteer'])/2.5
def sha(f):
    with Path(f).open('rb') as g:return hashlib.file_digest(g,'sha256').hexdigest()
class Inputs:
    def __init__(self):self.files={}
    def read(self,f):
        f=Path(f);self.files[str(f.relative_to(R.parent))]=sha(f);return f
    def save(self):write_json('input_hashes.json',self.files)
def write_json(p,x):
    p=R/p;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(json_clean(x),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
def json_clean(x):
    if isinstance(x,np.ndarray):return json_clean(x.tolist())
    if isinstance(x,np.generic):return json_clean(x.item())
    if isinstance(x,float) and not np.isfinite(x):return None
    if isinstance(x,dict):return {k:json_clean(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [json_clean(v) for v in x]
    return x
def write_csv(p,x):
    p=R/p;p.parent.mkdir(parents=True,exist_ok=True);pd.DataFrame(x).to_csv(p,index=False,encoding='utf-8-sig')
def arr(x):
    a=np.asarray(x);return a if a.ndim==2 and a.shape[0]>=2 and a.shape[1]>=3 else np.empty((0,0))
def wrap(a):return np.arctan2(np.sin(a),np.cos(a))
def unique_arc(q):
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1))];keep=np.r_[True,np.diff(s)>1e-10]
    return s[keep]/s[-1],q[keep],float(s[-1])
def align(q,b):
    u,x,l=unique_arc(q);v,y,lb=unique_arc(b);knots=np.unique(np.r_[u,v]);x0=np.column_stack([np.interp(knots,u,x[:,i]) for i in [0,1]]);y0=np.column_stack([np.interp(knots,v,y[:,i]) for i in [0,1]])
    delta=x0-y0;norm=np.linalg.norm(delta,axis=1)
    # Gauss integration on union of knots; max is exact for piecewise affine XY.
    nodes,weights=np.polynomial.legendre.leggauss(8);t=(nodes+1)/2
    sample=delta[:-1,None,:]+t[None,:,None]*(delta[1:]-delta[:-1])[:,None,:]
    mean=float(np.sum(np.diff(knots)*np.sum(np.linalg.norm(sample,axis=2)*weights[None,:]/2,axis=1)))
    h1=np.interp(knots,u,np.unwrap(x[:,2]));h0=np.interp(knots,v,np.unwrap(y[:,2]));hd=float(np.max(abs(wrap(h1-h0))))
    return dict(MeanOffset_m=mean,MaxOffset_m=float(norm.max()),LengthDelta_m=l-lb,MaxHeadingOffset_rad=hd),np.column_stack([knots,norm])
def path_metrics(q):
    ds=np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1);moving=ds>1e-9;gear=q[:-1,3][moving] if q.shape[1]>=4 else np.array([])
    return dict(Length_m=float(ds.sum()),GearSwitches=int(np.sum(np.diff(gear)!=0)))
def body(q,obs):return bracket(q[:,:3],obs,V) if len(q) else dict(LB=np.nan,UB=np.nan)
def box_edges(box):
    l,b,r,t=box;return np.array([[l,b,r,b],[r,b,r,t],[r,t,l,t],[l,t,l,b]])
def reference_compare(a,b):
    if not len(a) or not len(b):return dict(DurationDelta_s=np.nan,MaxSpeedProfileDelta_m_s=np.nan,MaxArrivalTimeProfileDelta_s=np.nan)
    def profile(x):
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(x[:,1:3],axis=0),axis=1))];keep=np.r_[True,np.diff(s)>1e-10];return s[keep]/s[-1],x[keep]
    u,x=profile(a);v,y=profile(b);z=np.unique(np.r_[u,v]);return dict(DurationDelta_s=float(a[-1,0]-b[-1,0]),MaxSpeedProfileDelta_m_s=float(np.max(abs(np.interp(z,u,x[:,4])-np.interp(z,v,y[:,4])))),MaxArrivalTimeProfileDelta_s=float(np.max(abs(np.interp(z,u,x[:,0])-np.interp(z,v,y[:,0])))))
