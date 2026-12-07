"""Independent evaluation, not a planner. Filled boxes include containment."""
from common import *
from geometry import corners,middle,point_segment
from physical_checks import physical_checks
from scipy.spatial import cKDTree
import time

def solid_distances(q,obs,boxes):
    q=np.atleast_2d(q);d=rectangle_clearance(q,obs,V)
    if not len(boxes):return d
    car=corners(q,V);c=np.cos(q[:,2]);s=np.sin(q[:,2]);axes=np.stack([np.column_stack([c,s]),np.column_stack([-s,c]),np.tile([1.,0.],(len(q),1)),np.tile([0.,1.],(len(q),1))],axis=1)
    cp=np.einsum('nkd,nad->nak',car,axes)
    for l,b,r,t in boxes:
        bb=np.array([[l,b],[r,b],[r,t],[l,t]]);bp=np.einsum('kd,nad->nak',bb,axes)
        overlap=((cp.min(axis=2)<=bp.max(axis=2)+1e-12)&(bp.min(axis=2)<=cp.max(axis=2)+1e-12)).all(axis=1)
        d[overlap]=0.
    return d

def one_min(q,obs,boxes,mode,tol):
    d=solid_distances(q,obs,boxes);i=int(d.argmin());ub=float(d[i]);pose=q[i].copy();a=q[:-1].copy();b=q[1:].copy();da=d[:-1];db=d[1:];floor=np.inf;rho=np.hypot(3.44,.958);lb=0.
    for depth in range(27):
        if ub==0:return dict(LB=0.,UB=0.,Pose=pose.tolist(),Converged=True)
        if not len(a):return dict(LB=min(floor,ub),UB=ub,Pose=pose.tolist(),Converged=True)
        ang=abs(wrap(b[:,2]-a[:,2]));travel=np.linalg.norm(b[:,:2]-a[:,:2],axis=1)
        if mode=='arc':travel*=np.divide(ang,2*np.sin(ang/2),out=np.ones_like(ang),where=ang>1e-9)
        lower=np.maximum(0,np.minimum(da,db)-.5*(travel+rho*ang));lb=min(floor,float(lower.min()),ub)
        if ub-lb<=tol:return dict(LB=lb,UB=ub,Pose=pose.tolist(),Converged=True)
        active=lower<ub-tol
        if (~active).any():floor=min(floor,float(lower[~active].min()))
        a=a[active];b=b[active];da=da[active];db=db[active]
        if len(a)>500000:break
        m=middle(a,b,mode);dm=solid_distances(m,obs,boxes)
        if len(dm) and dm.min()<ub:i=int(dm.argmin());ub=float(dm[i]);pose=m[i].copy()
        a,b=np.concatenate([a,m]),np.concatenate([m,b]);da,db=np.concatenate([da,dm]),np.concatenate([dm,db])
    return dict(LB=lb,UB=ub,Pose=pose.tolist(),Converged=False)

def certificate(q,obs,boxes,threshold):
    if not len(q):return dict(LB=np.nan,UB=np.nan,Pose=[],Converged=False,Status='missing',ThresholdCertified=False,ObservedCollision=False)
    if not np.isfinite(q).all():return dict(LB=np.nan,UB=np.nan,Pose=[],Converged=False,Status='invalid_nonfinite',ThresholdCertified=False,ObservedCollision=False)
    q=np.asarray(q)[:,:3];boxes=np.asarray(boxes).reshape(-1,4)
    def both(tol):
        vals=[one_min(q,obs,boxes,m,tol) for m in ['linear','arc']];r=min(vals,key=lambda x:x['UB']).copy();r['LB']=min(x['LB'] for x in vals);r['Converged']=all(x['Converged'] for x in vals);return r
    r=both(1e-5)
    if r['LB']<threshold<=r['UB']:r=both(1e-7)
    r.update(ThresholdCertified=bool(r['LB']>=threshold),ObservedCollision=r['UB']==0.,Status='collision' if r['UB']==0 else 'below_threshold' if r['UB']<threshold else 'certified' if r['LB']>=threshold else 'unresolved')
    return r

def dense_polyline(q,step=.002):
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1))];keep=np.r_[True,np.diff(s)>1e-10];s=s[keep];q=q[keep,:2];u=np.unique(np.r_[s,np.linspace(0,s[-1],int(np.ceil(s[-1]/step))+1)])
    return np.column_stack([np.interp(u,s,q[:,k]) for k in [0,1]])
def hausdorff(q,b):
    if not len(q) or not len(b):return dict(Hausdorff_est_m=np.nan,Hausdorff_LB_m=np.nan,Hausdorff_UB_m=np.nan)
    z,_=align(q,b)
    if z['MaxOffset_m']<1e-12 and abs(z['LengthDelta_m'])<1e-12:return dict(Hausdorff_est_m=0.,Hausdorff_LB_m=0.,Hausdorff_UB_m=0.)
    x=dense_polyline(q);y=dense_polyline(b)
    def directed(x,y):
        _,idx=cKDTree(y).query(x);left=np.maximum(idx-1,0);right=np.minimum(idx+1,len(y)-1)
        return float(np.minimum(point_segment(x,y[left],y[idx]),point_segment(x,y[idx],y[right])).max())
    h=max(directed(x,y),directed(y,x));return dict(Hausdorff_est_m=h,Hausdorff_LB_m=max(0.,h-.001),Hausdorff_UB_m=h+.001)

def records(x):return [x] if isinstance(x,dict) else list(np.asarray(x,dtype=object).ravel()) if np.asarray(x).size else []
def native_diagnostics(x,path='r'):
    out=[]
    if isinstance(x,dict):
        for k,v in x.items():
            name=path+'.'+k
            if isinstance(v,str) and v.strip() and any(t in k.lower() for t in ['reason','failure','termination','status','message']):out.append(dict(Field=name,Value=v))
            elif isinstance(v,dict):out.extend(native_diagnostics(v,name))
    return out
def analytic_time(tr,q):
    if not isinstance(tr,dict) or 'segments' not in tr:return False
    for seg in records(tr['segments']):
        t=float(seg['duration']);s=float(seg['length']);p=q[int(seg['firstPathRow'])-1:int(seg['lastPathRow'])];ds=np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1)
        if not len(ds) or np.any(ds<=1e-9):return False
        bounds=[1.875*s/t,10/np.sqrt(3)*s/t**2,60*s/t**3,2.5*max(abs(np.diff(p[:,4]))/ds)*1.875*s/t]
        if np.any(np.array(bounds)>np.array([1,.6,1,.6])+1e-8):return False
    for ev in records(tr.get('stationaryEvents',[])):
        if 1.875*abs(ev['newSteer']-ev['oldSteer'])/(ev['endTime']-ev['startTime'])>.6+1e-8:return False
    return True

def audit_data(d,j,mapdef,origin='NEW_EXECUTION'):
    tic=time.perf_counter();q=arr(d.get('physical',[]));trdict=d.get('tr',{});trackdict=d.get('tracking',{});tr=arr(trdict.get('samples',[])) if isinstance(trdict,dict) else np.empty((0,0));act=arr(trackdict.get('samples',[])) if isinstance(trackdict,dict) else np.empty((0,0));ar=arr(trackdict.get('reference',[])) if isinstance(trackdict,dict) else np.empty((0,0))
    sc=d['sc'];obs=np.asarray(mapdef['obstacles']);boxes=np.asarray(mapdef['NewRectangles']).reshape(-1,4);added=obs[6:]
    pc=certificate(q,obs,boxes,.17);tc=certificate(act[:,1:4] if len(act) else act,obs,boxes,.15)
    pa=certificate(q,added,boxes,.17) if len(added) else None;ta=certificate(act[:,1:4] if len(act) else act,added,boxes,.15) if len(added) else None
    motion=physical_checks(q,tr,act,ar,sc) if len(q) and q.shape[1]>=5 else dict(AllSavedMotionConstraintsPassed=False)
    analytic=analytic_time(trdict,q) if len(q) else False
    err=d.get('errorReport','');has_error=bool(err.strip()) if isinstance(err,str) else np.asarray(err).size>0
    core=bool(j.get('CorePhysicalPassed',j.get('PhysicalCompletePassed',False)));budget=bool(j.get('NativeBudgetOK',False));exception=bool(j.get('ExceptionPhase')) or has_error
    bounds=np.asarray(sc['bounds']);inside=lambda x:bool(len(x) and np.all((x[:,0]>=bounds[0])&(x[:,0]<=bounds[1])&(x[:,1]>=bounds[2])&(x[:,1]<=bounds[3])))
    bounds_ok=inside(q[:,:2]) if len(q) else False;track_bounds_ok=inside(act[:,1:3]) if len(act) else False;initial_heading=float(abs(wrap(q[0,2]-sc['qStart'][2]))) if len(q) else np.nan
    qualified=core and budget and motion['AllSavedMotionConstraintsPassed'] and analytic and pc['ThresholdCertified'] and tc['ThresholdCertified'] and bounds_ok and track_bounds_ok and initial_heading<=np.deg2rad(1) and not exception
    m=dict(ID=str(j['ID']),Map=mapdef['Map'],Width_m=float(j['Width_m']),Replicate=int(j.get('Replicate',j.get('AlgorithmSeed',1))),AlgorithmSeed=int(j['AlgorithmSeed']),Origin=origin,Executed=origin=='NEW_EXECUTION',FullPassed=origin=='NEW_EXECUTION' and qualified,AuditQualified=qualified,NativeBudgetOK=budget,ProgramException=exception,PlanAvailable=bool(len(q)),TrackAvailable=bool(len(act)),PlanClearanceLB_m=pc['LB'],PlanClearanceUB_m=pc['UB'],TrackClearanceLB_m=tc['LB'],TrackClearanceUB_m=tc['UB'],PlanStatus=pc['Status'],TrackStatus=tc['Status'],PlanPhysical015Certified=bool(pc['LB']>=.15),PlanReserve017Certified=pc['ThresholdCertified'],TrackPhysical015Certified=tc['ThresholdCertified'],PlanObservedCollision=pc['ObservedCollision'],TrackObservedCollision=tc['ObservedCollision'],PlanObservedBelow015=bool(pc['UB']<.15),TrackObservedBelow015=bool(tc['UB']<.15),PlanObservedBelow017=bool(pc['UB']<.17),PlanClearanceMinimumConverged=pc['Converged'],TrackClearanceMinimumConverged=tc['Converged'],AddedPlanLB_m=pa['LB'] if pa else np.nan,AddedPlanUB_m=pa['UB'] if pa else np.nan,AddedTrackLB_m=ta['LB'] if ta else np.nan,AddedTrackUB_m=ta['UB'] if ta else np.nan,ReferenceAnalyticLimitsPassed=analytic,PlanningTime_s=j.get('PlanningComputeTime_s',np.nan),NativeWallTime_s=j.get('NativeWallTime_s',np.nan),CorePublicEvaluationTime_s=j.get('PublicEvaluationTime_s',np.nan),OriginalReason=str(j.get('Reason','')),ExceptionPhase=str(j.get('ExceptionPhase','')),Reason='')
    m.update(motion)
    pt=j.get('PlanningComputeTime_s');known=isinstance(pt,(int,float,np.number)) and bool(np.isfinite(pt))
    m.update(NativeTimedOut=bool(known and pt>121),NativeBudgetUnknown=not known,ExceptionID=str(j.get('ExceptionID','')),ExceptionReport=err if isinstance(err,str) else '')
    m['NativeDiagnosticReasons']=json.dumps(native_diagnostics(d.get('r',{})),ensure_ascii=False)
    m.update(PlanBoundsOK=bounds_ok,TrackBoundsOK=track_bounds_ok,PlanInitialHeadingError_rad=initial_heading,PlanStageAccepted=bool(pc['ThresholdCertified'] and motion.get('PlanConstraintsPassed',False) and bounds_ok and initial_heading<=np.deg2rad(1)))
    if len(q):m.update(path_metrics(q))
    else:m.update(Length_m=np.nan,GearSwitches=np.nan)
    m['RMSLateral_m']=float(np.sqrt(np.mean((-np.sin(ar[:,3])*(act[:,1]-ar[:,1])+np.cos(ar[:,3])*(act[:,2]-ar[:,2]))**2))) if len(act) and len(ar)==len(act) else np.nan
    reasons=[]
    if not budget:reasons.append('native_budget_failed_or_unknown')
    if exception:reasons.append('program_exception')
    if not pc['ThresholdCertified']:reasons.append('plan_'+pc['Status'])
    if not tc['ThresholdCertified']:reasons.append('track_'+tc['Status'])
    if not motion['AllSavedMotionConstraintsPassed']:reasons.append('motion_or_endpoint_constraints_failed')
    if not analytic:reasons.append('reference_analytic_limits_unavailable_or_failed')
    if not core:reasons.append('core_pipeline_failed')
    if not bounds_ok or not track_bounds_ok:reasons.append('map_bounds_failed_or_unavailable')
    if initial_heading>np.deg2rad(1):reasons.append('initial_heading_failed')
    m['Reason']=';'.join(reasons)
    m.update(NativePlanningSuccess=bool(j.get('NativePlanningSuccess',False)),SpatialPassed=bool(j.get('SpatialPassed',False)),TimePassed=bool(j.get('TimePassed',False)),TrackingAttempted=bool(j.get('TrackingAttempted',False)),TrackingPassed=bool(j.get('TrackingPassed',False)),FrontendTime_s=j.get('FrontendTime_s',np.nan),BackendTime_s=j.get('BackendTime_s',np.nan),AccountingWallCompute_s=j.get('AccountingWallCompute_s',np.nan))
    m['PlanSampledClearance_m']=float(solid_distances(q[:,:3],obs,boxes).min()) if len(q) else np.nan
    m['TrackSampledClearance_m']=float(solid_distances(act[:,1:4],obs,boxes).min()) if len(act) else np.nan
    m['Duration_s']=float(tr[-1,0]-tr[0,0]) if len(tr) else np.nan
    for key in ['ExpandedNodes','ObjectiveEvaluations','FirstFeasibleTime_s']:m[key]=np.nan
    native=d.get('r',{})
    if isinstance(native,dict):
        if 'expandedNodes' in native:m['ExpandedNodes']=native['expandedNodes']
        elif isinstance(native.get('extra'),dict):
            extra=native['extra']
            for name in ['expandedNodes','searchNodeCount']:
                if name in extra and np.asarray(extra[name]).size==1:m['ExpandedNodes']=float(extra[name]);break
            for name in ['objectiveEvaluations','evaluations']:
                if name in extra and np.asarray(extra[name]).size==1:m['ObjectiveEvaluations']=float(extra[name]);break
    m['FirstFeasibleTimingStatus']='not instrumented in frozen native methods; unavailable rather than final planning time'
    if len(act) and len(ar)==len(act):
        lat=-np.sin(ar[:,3])*(act[:,1]-ar[:,1])+np.cos(ar[:,3])*(act[:,2]-ar[:,2]);heading=wrap(act[:,3]-ar[:,3])
        m.update(MaxLateral_m=float(abs(lat).max()),RMSHeading_rad=float(np.sqrt(np.mean(heading**2))),InitialLateral_m=float(lat[0]))
    else:m.update(MaxLateral_m=np.nan,RMSHeading_rad=np.nan,InitialLateral_m=np.nan)
    m['IndependentAuditTime_s']=time.perf_counter()-tic
    return m,dict(Plan=pc,Tracking=tc,AddedPlan=pa,AddedTracking=ta),dict(q=q,tr=tr,act=act,ar=ar,raw=arr(d.get('nativeRaw',[])),final=arr(d.get('nativeFinal',[])))
