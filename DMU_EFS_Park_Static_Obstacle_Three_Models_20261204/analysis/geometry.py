"""Independent rectangle/segment geometry. No planning/optimizer calls."""
import math
import numpy as np

def corners(q,v):
    q=np.atleast_2d(q);a=np.array([[v['front'],v['width']/2],[v['front'],-v['width']/2],[-v['rear'],-v['width']/2],[-v['rear'],v['width']/2]])
    c=np.cos(q[:,2,None]);s=np.sin(q[:,2,None])
    return np.stack([q[:,0,None]+c*a[:,0]-s*a[:,1],q[:,1,None]+s*a[:,0]+c*a[:,1]],axis=-1)

def point_segment(p,a,b):
    d=b-a;t=np.clip(np.sum((p-a)*d,axis=-1)/np.maximum(np.sum(d*d,axis=-1),1e-300),0,1)
    return np.linalg.norm(p-a-t[...,None]*d,axis=-1)

def rectangle_clearance(q,obs,v,per_obstacle=False):
    """Transform segments into vehicle frame; slab intersection + Euclidean gap."""
    q=np.atleast_2d(q);obs=np.atleast_2d(obs);c=np.cos(q[:,2,None]);s=np.sin(q[:,2,None])
    def local(p):
        d=p[None,:,:]-q[:,None,:2]
        return np.stack([c*d[:,:,0]+s*d[:,:,1],-s*d[:,:,0]+c*d[:,:,1]],axis=-1)
    a=local(obs[:,:2]);b=local(obs[:,2:]);d=b-a
    lo=np.array([-v['rear'],-v['width']/2]);hi=np.array([v['front'],v['width']/2])
    parallel=abs(d)<1e-14
    safe_d=np.where(parallel,1,d)
    t1=(lo-a)/safe_d;t2=(hi-a)/safe_d
    tlo=np.where(parallel,-np.inf,np.minimum(t1,t2));thi=np.where(parallel,np.inf,np.maximum(t1,t2))
    hit=(np.maximum(tlo.max(axis=-1),0)<=np.minimum(thi.min(axis=-1),1))&~np.any(parallel&((a<lo)|(a>hi)),axis=-1)
    endpoint_gap=lambda p:np.linalg.norm(np.maximum(np.maximum(lo-p,p-hi),0),axis=-1)
    gap=np.minimum(endpoint_gap(a),endpoint_gap(b))
    for p in np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]]):gap=np.minimum(gap,point_segment(p,a,b))
    gap[hit]=0
    return gap if per_obstacle else gap.min(axis=1)

def middle(a,b,mode):
    angle=np.arctan2(np.sin(b[:,2]-a[:,2]),np.cos(b[:,2]-a[:,2]))
    m=(a+b)/2;m[:,2]=a[:,2]+angle/2
    if mode=='arc':
        d=b[:,:2]-a[:,:2];m[:,:2]+=.5*np.tan(angle/4)[:,None]*np.column_stack([d[:,1],-d[:,0]])
    return m

def continuous_min(q,obs,v,mode='linear',tol=2e-4):
    """Global minimum bracket, Hausdorff/Lipschitz bound on full rectangular body.

    Linear: translation and shortest-angle rotation. Arc: constant-curvature
    positional connector and same angle change. Both have saved poses as nodes.
    No negative lower bound is presented as an observed collision.
    """
    q=np.asarray(q)[:,:3];d=rectangle_clearance(q,obs,v);i=int(np.argmin(d));ub=float(d[i]);witness=q[i].copy();evaluations=len(q)
    a=q[:-1].copy();b=q[1:].copy();da=d[:-1];db=d[1:];floor=math.inf
    rho=math.hypot(max(v['front'],v['rear']),v['width']/2)
    for depth in range(28):
        if ub==0:return dict(LB=0.,UB=0.,Pose=witness.tolist(),Evaluations=evaluations,Converged=True)
        if not len(a):return dict(LB=min(floor,ub),UB=ub,Pose=witness.tolist(),Evaluations=evaluations,Converged=True)
        ang=abs(np.arctan2(np.sin(b[:,2]-a[:,2]),np.cos(b[:,2]-a[:,2])));travel=np.linalg.norm(b[:,:2]-a[:,:2],axis=1)
        if mode=='arc':travel*=np.divide(ang,2*np.sin(ang/2),out=np.ones_like(ang),where=ang>1e-9)
        lower=np.maximum(0,np.minimum(da,db)-.5*(travel+rho*ang))
        lb=min(floor,float(lower.min()),ub)
        if ub-lb<=tol:return dict(LB=lb,UB=ub,Pose=witness.tolist(),Evaluations=evaluations,Converged=True)
        active=lower<ub-tol
        if (~active).any():floor=min(floor,float(lower[~active].min()))
        a=a[active];b=b[active];da=da[active];db=db[active]
        m=middle(a,b,mode);dm=rectangle_clearance(m,obs,v);evaluations+=len(m)
        if len(dm) and dm.min()<ub:i=int(dm.argmin());ub=float(dm[i]);witness=m[i].copy()
        a,b=np.concatenate([a,m]),np.concatenate([m,b]);da,db=np.concatenate([da,dm]),np.concatenate([dm,db])
    return dict(LB=lb,UB=ub,Pose=witness.tolist(),Evaluations=evaluations,Converged=False)

def bracket(q,obs,v,tol=2e-4):
    values=[continuous_min(q,obs,v,m,tol) for m in ['linear','arc']]
    out=min(values,key=lambda r:r['UB']).copy();out['LB']=min(r['LB'] for r in values);out['Converged']=all(r['Converged'] for r in values)
    out['InterpolationDifference_m']=abs(values[0]['UB']-values[1]['UB']);return out

def classify(b,threshold=.15,far=1.):
    if b['UB']==0:return 'collision'
    if b['UB']<threshold:return 'below_safety_threshold'
    if b['LB']>=far:return 'far_safe'
    if b['LB']>=threshold:return 'safe'
    return 'unresolved'

def dense_sweep(q,v,max_motion=.025):
    """Discrete full-body cover with per-sample isotropic expansion radii.

    Every interpolated body is within radius (half step translation+rotation
    motion bound) of an endpoint rectangle. Arc sagitta is included separately.
    """
    out=[q[0,:3]];radii=[0.];rho=math.hypot(max(v['front'],v['rear']),v['width']/2)
    for a,b in zip(q[:-1,:3],q[1:,:3]):
        ang=float(np.arctan2(np.sin(b[2]-a[2]),np.cos(b[2]-a[2])));dist=float(np.linalg.norm(b[:2]-a[:2]));arc=dist*abs(ang)/(2*math.sin(abs(ang)/2)) if abs(ang)>1e-9 else dist
        n=max(1,int(math.ceil((arc+rho*abs(ang))/max_motion)))
        radius=.5*(arc+rho*abs(ang))/n+dist*abs(math.tan(ang/4))/2
        radii[-1]=max(radii[-1],radius)
        for j in range(1,n+1):
            t=j/n;m=a+(b-a)*t;m[2]=a[2]+t*ang;out.append(m);radii.append(radius)
    out=np.array(out);return out,corners(out,v),np.array(radii)

def test():
    v=dict(front=2.,rear=1.,width=2.);q=np.array([[0.,0.,0.]])
    cases=[([3,-3,3,3],1.),([0,-.5,0,.5],0.),([-3,0,3,0],0.),([3,3,3,3],math.sqrt(5)),([-3,1,3,1],0.)]
    for o,d in cases:assert abs(rectangle_clearance(q,np.array([o]),v)[0]-d)<1e-12
    # Endpoints clear, translating complete body collides between them.
    p=np.array([[-4.,0,0],[4.,0,0]]);o=np.array([[0,-.5,0,.5]])
    assert continuous_min(p,o,v)['UB']==0
    # Rear axle remains clear but front corner intersects.
    assert rectangle_clearance(q,np.array([[1.8,.8,2.2,.8]]),v)[0]==0
