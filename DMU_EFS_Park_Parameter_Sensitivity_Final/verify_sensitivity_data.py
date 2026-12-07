from pathlib import Path
import sys,json,csv,hashlib,math
import numpy as np
from scipy.io import loadmat
R=Path(__file__).resolve().parent;sys.path.insert(0,str(R/'audit'))
from geometry_reference import clearances,certify,test_geometry
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def flat(x,p=''):
 if isinstance(x,dict):
  z={}
  for k,v in x.items():z.update(flat(v,p+'.'+k if p else k))
  return z
 if isinstance(x,np.ndarray):return {p:x.tolist()}
 if isinstance(x,np.generic):return {p:x.item()}
 return {p:x}
def same(a,b):return json.dumps(flat(a),sort_keys=True,default=str)==json.dumps(flat(b),sort_keys=True,default=str)
files=sorted((R/'runs').glob('*/*/record.json'));errors=[];rows=[];scalarChecks=0
test_geometry()
basefile=R/'runs/oat/default_1_w45_s01/result.mat';base=loadmat(basefile,simplify_cells=True)['cfg']
for f in files:
 row=json.loads(f.read_text());d=loadmat(f.parent/'result.mat',simplify_cells=True);audit=dict(RunID=row['RunID'],FullPassed=row['FullPassed']);matrow=d['row']
 for k,v in row.items():
  if isinstance(v,(int,float)):
   scalarChecks+=1
   if not np.isclose(v,matrow[k],rtol=1e-12,atol=1e-12):errors.append(row['RunID']+': MAT/JSON '+k)
  elif v is None and np.isscalar(matrow[k]) and isinstance(matrow[k],(int,float,np.number)) and np.isfinite(matrow[k]):errors.append(row['RunID']+': JSON missing value masks finite MAT value '+k)
 cfg=d['cfg'];b=flat(base);c=flat(cfg);diff=[k for k in b.keys()|c.keys() if b.get(k)!=c.get(k)]
 if cfg['seed']!=row['Seed']:errors.append(row['RunID']+': requested seed not applied')
 param=row['Parameter'];allowed=['seed']
 mapping={'particles':'pso.numParticles','iterations':'pso.maxIter','temperature':'efs.temperature','supervisor':'supervisor.gain','smooth':'param.default','highorder':'param.default','novelty':'efs.noveltyNew','density':'efs.covariance','utility':'efs.utilityWeight','rules':'efs.maxRules'}
 if param!='default':allowed.append(mapping[param])
 if any(k not in allowed for k in diff):errors.append(row['RunID']+': unintended cfg differences '+str(diff))
 if param in ['smooth','highorder']:
  # New vector override must retain every other policy default exactly.
  expected=np.array([2,90,350,2500,.18,.8,math.tan(math.radians(35))/2.5,1,.7]);index=2 if param=='smooth' else 3;expected[index]=row['Value']
  if not np.allclose(c['param.default'],expected,atol=1e-12,rtol=1e-12):errors.append(row['RunID']+': QP vector override differs outside selected component')
 elif param!='default' and c.get(mapping[param])!=row['Value']:errors.append(row['RunID']+': requested value not applied')
 if not np.allclose(d['sc']['qStart'],[-7.5,row['Width_m']/2,0]):errors.append(row['RunID']+': non-center start')
 if row['FullPassed']!=bool(row['Spatial'] and row['TimePassed'] and row['TrackingAttempted'] and row['TrackingPassed'] and row['BudgetOK']):errors.append(row['RunID']+': full-stage conjunction mismatch')
 # Verify exact unchanged EFS state is passed between consecutive tasks.
 if row['Design']=='stream' and row['Task']>1:
  prev=f.parent.parent/(row['RunID'].rsplit('_task',1)[0]+f"_task{row['Task']-1:03d}")/'result.mat'
  if not prev.exists() or not same(loadmat(prev,simplify_cells=True)['efs'],d['efsBefore']):errors.append(row['RunID']+': EFS continuity broken')
 if row['Design']=='stream' and row['Task']==1:
  default=R/'runs/stream/default_1_task001/result.mat'
  if default.exists() and not same(loadmat(default,simplify_cells=True)['efsBefore'],d['efsBefore']):errors.append(row['RunID']+': unequal initial EFS state')
 if row['EFSUpdated']:
  expectedGrowth=int(row['BestMembership']<cfg['efs']['membershipNew'] and row['Novelty']>cfg['efs']['noveltyNew'] and row['RulesBefore']<cfg['efs']['maxRules'])
  if expectedGrowth!=row['Created']:errors.append(row['RunID']+': rule growth condition/effect mismatch')
  if row['RulesBefore']+row['Created']-row['Merged']-row['Pruned']!=row['RulesAfter']:errors.append(row['RunID']+': rule count/event conservation fails')
  before=d['efsBefore']['rules'];before=[before] if isinstance(before,dict) else list(np.atleast_1d(before));pred=d['r']['efsInfo']['prediction'];utilities=np.array([q['utility'] for q in before]);beta=cfg['efs'].get('utilityWeight',.5)
  weights=np.atleast_1d(pred['membershipWeights'])*np.atleast_1d(pred['localDensity'])*np.exp(beta*np.clip(utilities,-2,2));weights/=max(sum(weights),np.finfo(float).tiny)
  if not np.allclose(weights,np.atleast_1d(pred['weights']),atol=1e-11,rtol=1e-10):errors.append(row['RunID']+': actual utility weighting mismatch')
 for name in ['pilot','replan']:
  t=d['r'].get(name,{}).get('terminal',{})
  if t.get('cacheHit',False):errors.append(row['RunID']+': unexpected terminal cache hit under cache-disabled protocol')
  if t.get('psoEvaluations',0)>0 and t.get('success',False):
   expected=1+(int(cfg['pso']['numParticles'])-1)*int(cfg['pso']['maxIter'])
   if t['psoEvaluations']!=expected:errors.append(row['RunID']+': PSO budget module evidence mismatch')
 if row['Executed']:
  for option in ['usePSO','useRisk','useTransport','useSupervisor','useQP','useTiming','runTracking','useDynamicCorridor','useCurvatureRate']:
   if not d['r'].get('options',{}).get(option,False):errors.append(row['RunID']+': core option unexpectedly disabled: '+option)
 vehicle=cfg['vehicle'];obstacles=np.atleast_2d(d['sc']['obstacles'])
 if (f.parent/'physical.csv').exists():
  p=np.loadtxt(f.parent/'physical.csv',delimiter=',',ndmin=2);sample,lower,safe=certify(p[:,:3],obstacles,vehicle)
  audit.update(PathSampled_m=sample,IndependentPlanLower_m=lower,IndependentPlanSafe=safe)
  if row['Spatial'] and not safe:errors.append(row['RunID']+': independent path certificate fails')
  length=np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1);active=length>1e-9
  if row['Spatial'] and not np.isclose(sum(length),row['Length_m'],atol=1e-8):errors.append(row['RunID']+': length mismatch')
  rate=max(abs(np.diff(p[:,4])[active])/length[active],default=0)
  if row['MaxRate_1pm2'] is not None and not np.isclose(rate,row['MaxRate_1pm2'],atol=1e-9):errors.append(row['RunID']+': rate mismatch')
  angle=np.arctan2(np.sin(np.diff(p[:,2])),np.cos(np.diff(p[:,2])));gear=np.sign(p[:-1,3]);geometric=2*np.sin(angle[active]/2)/(gear[active]*length[active]);limit=cfg['limits'];tol=cfg['validation'];goal=np.asarray(d['sc']['qGoal']);start=np.asarray(d['sc']['qStart']);bounds=np.asarray(d['sc']['bounds'])
  endpos=float(np.linalg.norm(p[-1,:2]-goal[:2]));endheading=abs(float(np.arctan2(np.sin(p[-1,2]-goal[2]),np.cos(p[-1,2]-goal[2]))));startpos=float(np.linalg.norm(p[0,:2]-start[:2]));startheading=abs(float(np.arctan2(np.sin(p[0,2]-start[2]),np.cos(p[0,2]-start[2]))))
  midpoint=p[:-1,2]+angle/2;predicted=gear[:,None]*length[:,None]*np.column_stack([np.cos(midpoint),np.sin(midpoint)]);residual=max(np.linalg.norm(np.diff(p[:,:2],axis=0)[active]-predicted[active],axis=1)/length[active],default=0)
  curvatureResidual=max(abs(geometric-(p[:-1,4]+p[1:,4])[active]/2),default=0);mapOK=bool(np.all(p[:,0]>=bounds[0]-1e-8) and np.all(p[:,0]<=bounds[1]+1e-8) and np.all(p[:,1]>=bounds[2]-1e-8) and np.all(p[:,1]<=bounds[3]+1e-8))
  pathOK=max(abs(p[:,4]))<=limit['maxCurvature']+1e-10 and max(abs(geometric),default=0)<=limit['maxCurvature']+1e-5 and rate<=limit['maxCurvatureRate']+1e-4 and residual<=tol['kinematicTol'] and curvatureResidual<=tol['kinematicTol'] and max(abs(angle[~active]),default=0)<1e-7 and startpos<=tol['positionTol'] and endpos<=tol['positionTol'] and startheading<=tol['headingTol'] and endheading<=tol['headingTol'] and mapOK
  audit.update(IndependentPathConstraints=bool(pathOK),PathEndpointPosition_m=endpos,PathEndpointHeading_rad=endheading,PathKinematicResidual=float(residual))
  if row['Spatial'] and not pathOK:errors.append(row['RunID']+': independent path constraints/endpoints fail')
 if (f.parent/'tracking.csv').exists():
  a=np.loadtxt(f.parent/'tracking.csv',delimiter=',',skiprows=1,ndmin=2);ref=np.loadtxt(f.parent/'tracking_reference.csv',delimiter=',',skiprows=1,ndmin=2)
  e=a[:,1:3]-ref[:,1:3];lat=-np.sin(ref[:,3])*e[:,0]+np.cos(ref[:,3])*e[:,1];rms=float(np.sqrt(np.mean(lat**2)))
  if not np.isclose(rms,row['RMSLateral_m'],rtol=1e-8,atol=1e-10) or max(abs(lat-a[:,7]))>1e-8:errors.append(row['RunID']+': lateral error mismatch')
  sample,lower,safe=certify(a[:,1:4],obstacles,vehicle);arc_sample,arc_lower,arc_safe=certify(a[:,1:4],obstacles,vehicle,arc_interpolation=True);audit.update(ActualSampled_m=sample,IndependentTrackLower_m=lower,IndependentTrackSafe=safe,ArcTrackLower_m=arc_lower,ArcTrackSafe=arc_safe)
  dt=np.diff(a[:,0]);limit=cfg['limits'];kappa=np.tan(a[:,5])/vehicle['wheelbase'];ds=np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1);moving=ds>1e-9
  bound=max(abs(a[:,4]))<=limit['maxSpeed']+1e-8 and max(abs(a[:,6]))<=limit['maxAccel']+1e-8 and max(abs(np.diff(a[:,6])/dt))<=limit['maxJerk']+1e-8 and max(abs(a[:,5]))<=vehicle['maxSteer']+1e-8 and max(abs(np.diff(a[:,5])/dt))<=limit['maxSteerRate']+1e-8 and max(abs(np.diff(kappa)[moving])/ds[moving],default=0)<=limit['maxCurvatureRate']+1e-4
  goal=np.asarray(d['sc']['qGoal']);position=float(np.linalg.norm(a[-1,1:3]-goal[:2]));heading=float(abs(np.arctan2(np.sin(a[-1,3]-goal[2]),np.cos(a[-1,3]-goal[2]))));shifts=np.flatnonzero(np.diff(a[:,11])!=0)+1;shiftSpeed=max(abs(a[shifts,4]),default=0)
  dxy=np.diff(a[:,1:3],axis=0);yaw=np.arctan2(np.sin(np.diff(a[:,3])),np.cos(np.diff(a[:,3])));actualGear=np.sign(np.sum(dxy*np.column_stack([np.cos(a[:-1,3]),np.sin(a[:-1,3])]),axis=1));actualGear[actualGear==0]=1
  arcDistance=ds.copy();turn=abs(yaw)>1e-8;arcDistance[turn]*=abs(yaw[turn])/(2*np.sin(abs(yaw[turn])/2));midK=np.tan((a[:-1,5]+a[1:,5])/2)/vehicle['wheelbase']
  yawResidual=float(max(abs(yaw-(a[:-1,4]+a[1:,4])*dt*midK/2)));distanceResidual=float(max(abs(actualGear*arcDistance-(a[:-1,4]+a[1:,4])*dt/2)));accelResidual=float(max(abs(np.diff(a[:,4])/dt-a[1:,6])))
  arcRate=float(max(abs(np.diff(kappa)[moving])/arcDistance[moving],default=0));endpointOK=position<=cfg['tracking'].get('positionTol',.08) and heading<=cfg['tracking'].get('headingTol',math.radians(2)) and abs(a[-1,4])<.02
  bound=bound and shiftSpeed<=cfg['tracking'].get('shiftSpeedTol',.01)+1e-8 and yawResidual<=1e-8 and distanceResidual<=1e-6 and accelResidual<=1e-7 and np.all(dt>0)
  audit.update(TrackEndpointPosition_m=position,TrackEndpointHeading_rad=heading,ActualArcSpatialRate=arcRate,MaxShiftSpeed=float(shiftSpeed),YawSteeringResidual=yawResidual,ArcDistanceSpeedResidual=distanceResidual,VelocityAccelerationResidual=accelResidual,IndependentActuatorsAndDynamics=bool(bound))
  if row['FullPassed'] and not(safe and arc_safe and bound and endpointOK):errors.append(row['RunID']+': independent full acceptance fails')
 rows.append(audit)
historical=json.loads((R/'audit/historical_baseline.json').read_text(encoding='utf8'));S=R.parent/'八模型_TITS可信实验平台_20261125'/'validated_platform'
changed=[e['file'] for e in historical if not (S/e['file']).is_file() or sha(S/e['file'])!=e['sha256']]
if changed:errors.append('Historical source/results changed: '+str(changed))
copied=[]
for p in (R/'main_model/+dmu').glob('*.m'):
 if sha(p)!=sha(S/'main_model/+dmu'/p.name):copied.append(p.name)
if copied:errors.append('Copied algorithm differs from original: '+str(copied))
if rows:
 cols=list(dict.fromkeys(k for r in rows for k in r))
 with (R/'audit/independent_physics.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=cols);w.writeheader();w.writerows(rows)
report=dict(records=len(files),scalarChecks=scalarChecks,historicalFilesChecked=len(historical),historicalChanged=changed,copiedAlgorithmChanges=copied,errors=errors,passed=not errors,scope='Every completed MAT/JSON, one-factor config, EFS state chain, PSO work evidence, independent global polygon geometry and saved-trajectory RMS/actuator checks; no paper-fidelity certification.')
(R/'audit/data_verification.json').write_text(json.dumps(report,indent=2),encoding='utf8');print(json.dumps(report));sys.exit(bool(errors))
