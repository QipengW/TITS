from common import *
def maximum(a):return float(np.max(a)) if len(a) else 0.
def physical_checks(q,tr,act,actref,sc):
    ds=np.linalg.norm(np.diff(q[:,:2],axis=0),axis=1);moving=ds>1e-9;angle=wrap(np.diff(q[:,2]));gear=q[:-1,3]
    kg=2*np.sin(angle[moving]/2)/(gear[moving]*ds[moving]);kmid=(q[:-1,4]+q[1:,4])/2
    expected=gear[:,None]*ds[:,None]*np.column_stack([np.cos(q[:-1,2]+angle/2),np.sin(q[:-1,2]+angle/2)])
    res=maximum(np.linalg.norm(np.diff(q[:,:2],axis=0)[moving]-expected[moving],axis=1)/ds[moving])
    m=dict(PlanMaxStoredCurvature=maximum(abs(q[:,4])),PlanMaxGeometricCurvature=maximum(abs(kg)),PlanMaxMovingCurvatureRate=maximum(abs(np.diff(q[:,4])[moving])/ds[moving]),PlanMaxSteer_rad=maximum(abs(np.arctan(2.5*q[:,4]))),PlanKinematicResidual=res,PlanCurvatureResidual=maximum(abs(kg-kmid[moving])),PlanStationaryHeadingJump=maximum(abs(angle[~moving])),StationarySteeringSegments=int(np.sum((~moving)&(abs(np.diff(q[:,4]))>1e-9))),InitialPositionError_m=float(np.linalg.norm(q[0,:2]-sc['qStart'][:2])),EndpointPositionError_m=float(np.linalg.norm(q[-1,:2]-sc['qGoal'][:2])),EndpointHeadingError_rad=float(abs(wrap(q[-1,2]-sc['qGoal'][2]))))
    plan=m['PlanMaxStoredCurvature']<=KMAX+1e-10 and m['PlanMaxGeometricCurvature']<=KMAX+1e-5 and m['PlanMaxMovingCurvatureRate']<=.8001 and m['PlanMaxSteer_rad']<=V['maxSteer']+1e-10 and res<=.03 and m['PlanCurvatureResidual']<=.03 and m['PlanStationaryHeadingJump']<1e-7 and m['InitialPositionError_m']<=.04 and m['EndpointPositionError_m']<=.04 and m['EndpointHeadingError_rad']<=np.deg2rad(1)
    reference=False;tracking=False
    if len(tr):
        dt=np.diff(tr[:,0]);assert np.all(dt>0);steer=np.arctan(2.5*tr[:,5]);ref_ds=np.linalg.norm(np.diff(tr[:,1:3],axis=0),axis=1);ref_mv=ref_ds>1e-9
        m.update(RefMaxSpeed=maximum(abs(tr[:,4])),RefMaxAccel=maximum(abs(tr[:,6])),RefMaxJerk=maximum(abs(tr[:,7])),RefMaxSteer_rad=maximum(abs(steer)),RefMaxSteerRate_rad_s=maximum(abs(np.diff(steer)/dt)),RefMaxMovingCurvatureRate=maximum(abs(np.diff(tr[:,5])[ref_mv])/ref_ds[ref_mv]))
        reference=m['RefMaxSpeed']<=1+1e-8 and m['RefMaxAccel']<=.6+1e-8 and m['RefMaxJerk']<=1+1e-8 and m['RefMaxSteer_rad']<=V['maxSteer']+1e-8 and m['RefMaxSteerRate_rad_s']<=.6+1e-8 and m['RefMaxMovingCurvatureRate']<=.8001
    if len(act):
        dt=np.diff(act[:,0]);assert np.all(dt>0);k=np.tan(act[:,5])/2.5;dxy=np.diff(act[:,1:3],axis=0);ds=np.linalg.norm(dxy,axis=1);mv=ds>1e-9;angle=wrap(np.diff(act[:,3]));km=np.tan((act[:-1,5]+act[1:,5])/2)/2.5
        arc=ds*np.divide(abs(angle),2*np.sin(abs(angle)/2),out=np.ones_like(angle),where=abs(angle)>1e-8)
        direction=np.sign(np.sum(dxy*np.column_stack([np.cos(act[:-1,3]),np.sin(act[:-1,3])]),axis=1));direction[direction==0]=1
        expected=direction[:,None]*ds[:,None]*np.column_stack([np.cos(act[:-1,3]+angle/2),np.sin(act[:-1,3]+angle/2)])
        shifts=np.flatnonzero(np.diff(act[:,11])!=0)+1
        m.update(TrackMaxSpeed=maximum(abs(act[:,4])),TrackMaxAccel=maximum(abs(act[:,6])),TrackMaxJerk=maximum(abs(np.diff(act[:,6])/dt)),TrackMaxSteer_rad=maximum(abs(act[:,5])),TrackMaxSteerRate_rad_s=maximum(abs(np.diff(act[:,5])/dt)),TrackMaxMovingCurvatureRate=maximum(abs(np.diff(k)[mv])/ds[mv]),TrackKinematicResidual=maximum(np.linalg.norm(dxy[mv]-expected[mv],axis=1)/ds[mv]),TrackYawSteeringResidual_rad=maximum(abs(angle-(act[:-1,4]+act[1:,4])*dt*km/2)),TrackArcSpeedResidual_m=maximum(abs(direction*arc-(act[:-1,4]+act[1:,4])*dt/2)),TrackAccelerationResidual=maximum(abs(np.diff(act[:,4])/dt-act[1:,6])),TrackShiftSpeed=maximum(abs(act[shifts,4])),TrackEndpointPositionError_m=float(np.linalg.norm(act[-1,1:3]-sc['qGoal'][:2])),TrackEndpointHeadingError_rad=float(abs(wrap(act[-1,3]-sc['qGoal'][2]))))
        tracking=m['TrackMaxSpeed']<=1+1e-8 and m['TrackMaxAccel']<=.6+1e-8 and m['TrackMaxJerk']<=1+1e-8 and m['TrackMaxSteer_rad']<=V['maxSteer']+1e-8 and m['TrackMaxSteerRate_rad_s']<=.6+1e-8 and m['TrackMaxMovingCurvatureRate']<=.8001 and m['TrackKinematicResidual']<=.03 and m['TrackYawSteeringResidual_rad']<=1e-8 and m['TrackArcSpeedResidual_m']<=1e-6 and m['TrackAccelerationResidual']<=1e-7 and m['TrackShiftSpeed']<=.01+1e-8 and m['TrackEndpointPositionError_m']<=.08 and m['TrackEndpointHeadingError_rad']<=np.deg2rad(2) and abs(act[-1,4])<.02
    m.update(PlanConstraintsPassed=bool(plan),ReferenceConstraintsPassed=bool(reference),TrackConstraintsPassed=bool(tracking),AllSavedMotionConstraintsPassed=bool(plan and reference and tracking))
    return m

def certified(q,obs,threshold):
    b=bracket(q,obs,V,tol=1e-5)
    if b['LB']<threshold<=b['UB']:b=bracket(q,obs,V,tol=1e-8)
    return b
