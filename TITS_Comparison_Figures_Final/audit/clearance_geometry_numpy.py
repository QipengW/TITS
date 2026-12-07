"""Independent NumPy geometry/physics audit; reads saved CSV/MAT only.

Created after pilot freeze as independent verification, never on planner path.
Uses global polygon edges (not MATLAB clearance code or local slab routine).
"""
from pathlib import Path
import sys,json,csv,math
import numpy as np
from scipy.io import loadmat

def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]
def segment_distance(p,a,b):
    v=b-a;t=np.clip(np.sum((p-a)*v,axis=-1)/np.maximum(np.sum(v*v,axis=-1),1e-300),0,1)
    return np.linalg.norm(p-a-t[...,None]*v,axis=-1)
def clearances(poses,obstacles,vehicle):
    poses=np.atleast_2d(poses);c=np.cos(poses[:,2]);s=np.sin(poses[:,2]);front=vehicle['front'];rear=vehicle['rear'];half=vehicle['width']/2
    local=np.array([[front,half],[front,-half],[-rear,-half],[-rear,half]])
    points=np.stack([poses[:,0,None]+c[:,None]*local[:,0]-s[:,None]*local[:,1],poses[:,1,None]+s[:,None]*local[:,0]+c[:,None]*local[:,1]],axis=-1)
    a=points[:,:,None,:];b=np.roll(points,-1,axis=1)[:,:,None,:];o=obstacles[None,None,:,:2];p=obstacles[None,None,:,2:]
    distance=np.minimum(segment_distance(a,o,p),np.minimum(segment_distance(o,a,b),segment_distance(p,a,b)))
    u=b-a;v=p-o
    crossing=(cross(u,o-a)*cross(u,p-a)<=0)&(cross(v,a-o)*cross(v,b-o)<=0)
    crossing&=(np.maximum(np.minimum(a,b),np.minimum(o,p))<=np.minimum(np.maximum(a,b),np.maximum(o,p))+1e-14).all(axis=-1)
    distance[crossing]=0
    for endpoint in (obstacles[:,:2],obstacles[:,2:]):
        offset=endpoint[None,:,:]-poses[:,None,:2]
        xx=offset[:,:,0]*c[:,None]+offset[:,:,1]*s[:,None];yy=-offset[:,:,0]*s[:,None]+offset[:,:,1]*c[:,None]
        inside=(xx>=-rear)&(xx<=front)&(abs(yy)<=half)
        distance=np.where(inside[:,None,:],0,distance)
    return distance.min(axis=(1,2))

def certify(poses,obstacles,vehicle,threshold=.15,arc_interpolation=False):
    clr=clearances(poses,obstacles,vehicle);sampled=float(min(clr));rho=math.hypot(max(vehicle['front'],vehicle['rear']),vehicle['width']/2)
    first=poses[:-1].copy();last=poses[1:].copy();left=clr[:-1];right=clr[1:];depth=0;certified=True;bound=sampled
    while len(first):
        angle=np.arctan2(np.sin(last[:,2]-first[:,2]),np.cos(last[:,2]-first[:,2]));translation=np.linalg.norm(last[:,:2]-first[:,:2],axis=1)
        travel=translation.copy()
        if arc_interpolation:
            turning=abs(angle)>1e-8;travel[turning]*=abs(angle[turning])/(2*np.sin(abs(angle[turning])/2))
        lower=np.minimum(left,right)-.5*(travel+rho*abs(angle));okay=lower>=threshold
        if np.any(okay):bound=min(bound,float(min(lower[okay])))
        bad=~okay
        if not bad.any():break
        a=first[bad];b=last[bad];l=left[bad];r=right[bad];ang=angle[bad]
        mid=(a+b)/2;mid[:,2]=a[:,2]+ang/2
        if arc_interpolation:
            displacement=b[:,:2]-a[:,:2];mid[:,:2]+=.5*np.tan(ang/4)[:,None]*np.column_stack([displacement[:,1],-displacement[:,0]])
        cm=clearances(mid,obstacles,vehicle);sampled=min(sampled,float(min(cm)))
        if sampled<threshold:certified=False;bound=min(bound,float(min(lower[bad])));break
        if depth>=14 or np.all(translation[bad]+rho*abs(ang)<=1e-3):certified=False;bound=min(bound,float(min(lower[bad])));break
        first=np.concatenate([a,mid]);last=np.concatenate([mid,b]);left=np.concatenate([l,cm]);right=np.concatenate([cm,r]);depth+=1
    return sampled,bound,certified and bound>=threshold

def test_geometry():
    v={'front':2,'rear':1,'width':2};q=np.array([[0,0,0]])
    assert abs(clearances(q,np.array([[3,-3,3,3]]),v)[0]-1)<1e-12
    assert clearances(q,np.array([[0,-.5,0,.5]]),v)[0]==0
    assert clearances(q,np.array([[-3,0,3,0]]),v)[0]==0
    assert clearances(q,np.array([[-3,1,3,1]]),v)[0]==0
    assert abs(clearances(q,np.array([[3,3,3,3]]),v)[0]-math.sqrt(5))<1e-12

def main(batch):
    test_geometry();rows=[];errors=[]
    for f in sorted(batch.glob('B*/width_*/rep_*/record.json')):
        row=json.loads(f.read_text(encoding='utf-8'));folder=f.parent;mat=folder/'result.mat'
        z={k:row[k] for k in ('ID','Width_m','Replicate','FullPassed')}
        if not mat.exists():z['Audit']='no MAT/interruption';rows.append(z);continue
        d=loadmat(mat,simplify_cells=True);vehicle=d['validCfg']['vehicle'];limits=d['validCfg']['limits'];obstacles=np.atleast_2d(d['sc']['obstacles'])
        if (folder/'public_physical_path.csv').exists():
            p=np.loadtxt(folder/'public_physical_path.csv',delimiter=',',skiprows=1,ndmin=2)
            minimum,lower,safe=certify(p[:,:3],obstacles,vehicle);z.update(PathSampledClearance=minimum,PathCertifiedLowerBound=lower,PathCertified=safe)
            if row['SpatialPassed'] and not safe:errors.append(str(folder)+': independent path certificate failed')
            displacement=np.diff(p[:,:2],axis=0);length=np.linalg.norm(displacement,axis=1);moving=length>1e-9
            heading=np.arctan2(np.sin(np.diff(p[:,2])),np.cos(np.diff(p[:,2])));gear=np.sign(p[:-1,3]);gear[gear==0]=1
            geometric=2*np.sin(heading[moving]/2)/(gear[moving]*length[moving]);maxk=max(float(max(abs(p[:,4]))),float(max(abs(geometric))) if len(geometric) else 0)
            eta=float(max(abs(np.diff(p[:,4])[moving])/length[moving])) if moving.any() else 0
            goal=d['sc']['qGoal'];endpoint=float(np.linalg.norm(p[-1,:2]-goal[:2]));endpoint_heading=abs(float(np.arctan2(np.sin(p[-1,2]-goal[2]),np.cos(p[-1,2]-goal[2]))))
            z.update(PathMaxCurvature=maxk,PathMaxCurvatureRate=eta,PathEndpointError=endpoint,PathEndpointHeadingError=endpoint_heading)
            if row['SpatialPassed'] and not(maxk<=limits['maxCurvature']+1e-5 and eta<=limits['maxCurvatureRate']+1e-4 and endpoint<=.04 and endpoint_heading<=np.deg2rad(1)):
                errors.append(str(folder)+': independent path kinematic/endpoint bounds failed')
        if (folder/'public_tracking.csv').exists():
            a=np.loadtxt(folder/'public_tracking.csv',delimiter=',',skiprows=1,ndmin=2);ref=np.loadtxt(folder/'public_tracking_reference.csv',delimiter=',',skiprows=1,ndmin=2)
            dt=np.diff(a[:,0]);assert np.all(dt>0) and a.shape[0]==ref.shape[0]
            minimum,lower,safe=certify(a[:,1:4],obstacles,vehicle)
            arc_minimum,arc_lower,arc_safe=certify(a[:,1:4],obstacles,vehicle,arc_interpolation=True)
            error=a[:,1:3]-ref[:,1:3];lateral=-np.sin(ref[:,3])*error[:,0]+np.cos(ref[:,3])*error[:,1]
            z.update(ActualSampledClearance=minimum,ActualCertifiedLowerBound=lower,ActualCertified=safe,RMSLateralError=float(np.sqrt(np.mean(lateral*lateral))),MaxLateralError=float(max(abs(lateral))))
            z.update(ActualArcSampledClearance=arc_minimum,ActualArcCertifiedLowerBound=arc_lower,ActualArcCertified=arc_safe)
            maxspeed=float(max(abs(a[:,4])));maxaccel=float(max(abs(a[:,6])));maxjerk=float(max(abs(np.diff(a[:,6])/dt)));maxsteer=float(max(abs(a[:,5])));maxrate=float(max(abs(np.diff(a[:,5])/dt)))
            k=np.tan(a[:,5])/vehicle['wheelbase'];ds=np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1);active=ds>1e-9
            spatial=float(max(abs(np.diff(k)[active])/ds[active])) if active.any() else 0
            dxy=np.diff(a[:,1:3],axis=0);angle_change=np.arctan2(np.sin(np.diff(a[:,3])),np.cos(np.diff(a[:,3])));middle=a[:-1,3]+angle_change/2
            actual_gear=np.sign(np.sum(dxy*np.column_stack([np.cos(a[:-1,3]),np.sin(a[:-1,3])]),axis=1));actual_gear[actual_gear==0]=1
            predicted=actual_gear[:,None]*ds[:,None]*np.column_stack([np.cos(middle),np.sin(middle)])
            kinematic=float(max(np.linalg.norm(dxy[active]-predicted[active],axis=1)/ds[active])) if active.any() else 0
            geometric_k=2*np.sin(angle_change[active]/2)/(actual_gear[active]*ds[active])
            steering_k=np.tan((a[:-1,5]+a[1:,5])/2)/vehicle['wheelbase']
            steer_curvature_residual=float(max(abs(geometric_k-steering_k[active]))) if active.any() else 0
            # Absolute yaw residual remains numerically meaningful at a stop;
            # division by a near-zero displacement does not.
            yaw_steering_residual=float(max(abs(angle_change-(a[:-1,4]+a[1:,4])*dt*steering_k/2)))
            arc_distance=ds.copy();turn=np.abs(angle_change)>1e-8
            arc_distance[turn]*=abs(angle_change[turn])/(2*np.sin(abs(angle_change[turn])/2))
            distance_residual=float(max(abs(actual_gear*arc_distance-(a[:-1,4]+a[1:,4])*dt/2)))
            acceleration_residual=float(max(abs(np.diff(a[:,4])/dt-a[1:,6])))
            switches=np.flatnonzero(np.diff(a[:,11])!=0)+1;shift_speed=float(max(abs(a[switches,4]))) if len(switches) else 0
            bounds=np.asarray(d['sc']['bounds']);bounds_ok=bool(np.all(a[:,1]>=bounds[0]) and np.all(a[:,1]<=bounds[1]) and np.all(a[:,2]>=bounds[2]) and np.all(a[:,2]<=bounds[3]))
            qgoal=np.asarray(d['sc']['qGoal']);position=float(np.linalg.norm(a[-1,1:3]-qgoal[:2]));angle=float(abs(np.arctan2(np.sin(a[-1,3]-qgoal[2]),np.cos(a[-1,3]-qgoal[2]))))
            constraints=maxspeed<=limits['maxSpeed']+1e-8 and maxaccel<=limits['maxAccel']+1e-8 and maxjerk<=limits['maxJerk']+1e-8 and maxsteer<=vehicle['maxSteer']+1e-8 and maxrate<=limits['maxSteerRate']+1e-8 and spatial<=limits['maxCurvatureRate']+1e-4
            constraints=constraints and kinematic<=.03 and shift_speed<=.01+1e-8 and bounds_ok
            constraints=constraints and yaw_steering_residual<=1e-8 and distance_residual<=1e-6 and acceleration_residual<=1e-7
            z.update(SteeringCurvatureResidual=steer_curvature_residual,YawSteeringResidual_rad=yaw_steering_residual,ArcDistanceSpeedResidual_m=distance_residual,VelocityAccelerationResidual_m_s2=acceleration_residual)
            z.update(MaxSpeed=maxspeed,MaxAccel=maxaccel,MaxJerk=maxjerk,MaxSteer=maxsteer,MaxSteerRate=maxrate,MaxSpatialCurvatureRate=spatial,MaxKinematicResidual=kinematic,MaxShiftSpeed=shift_speed,MapBoundsOK=bounds_ok,ActuatorAndSpatialBounds=constraints,EndpointPositionError=position,EndpointHeadingError=angle)
            discrepancy=float(max(abs(lateral-a[:,7])));z['LateralErrorColumnDiscrepancy']=discrepancy
            if discrepancy>1e-8:errors.append(str(folder)+': recorded lateral error differs from recomputed')
            if row['FullPassed'] and not (safe and arc_safe and constraints and position<=.08 and angle<=np.deg2rad(2) and abs(a[-1,4])<.02):errors.append(str(folder)+': independent full-process rejection')
        rows.append(z)
    out=batch/'tables';out.mkdir(exist_ok=True);keys=list(dict.fromkeys(k for r in rows for k in r))
    with (out/'independent_physics.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
    result={'auditedRecords':len(rows),'errors':errors,'passed':not errors,'method':'Independent global polygon/segment NumPy geometry plus recursive Lipschitz continuous bound; CSV actuator/endpoint/error recomputation','scope':'Does not independently certify paper fidelity, native optimizer convergence or stochastic uncertainty probabilities.'}
    (out/'independent_physics_report.json').write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))
    if errors:raise SystemExit(1)
if __name__=='__main__':main(Path(sys.argv[1]).resolve())
