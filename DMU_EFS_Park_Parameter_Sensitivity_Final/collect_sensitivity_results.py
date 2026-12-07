"""Statistics from completed records only. Safe to rerun after resuming MATLAB."""
from pathlib import Path
import json,csv,math,statistics as st
import numpy as np
from scipy.io import loadmat,savemat
R=Path(__file__).resolve().parent;O=R/'statistics';O.mkdir(exist_ok=True)
scan=json.loads((R/'parameter_scan.json').read_text());params=scan['parameters']
def write(name,rows):
 if not rows:return
 with (O/name).open('w',newline='',encoding='utf-8-sig') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def finite(x):return isinstance(x,(int,float,np.number)) and math.isfinite(x)
def text_value(x):
 if isinstance(x,np.ndarray):return '' if x.size==0 else ' '.join(str(v) for v in x.ravel())
 return str(x)
records=[]
efs_details=[];qp_details=[]
for f in sorted((R/'runs').glob('*/*/record.json')):
 d=json.loads(f.read_text(encoding='utf8'));d['Source']=str(f.parent.relative_to(R)).replace('\\','/');records.append(d)
 raw=loadmat(f.parent/'result.mat',simplify_cells=True);native=raw['r'];detail={k:d[k] for k in ['Design','Parameter','Value','Width_m','Seed','Task','RunID','Source']}
 d['PilotSuccess']=bool(native.get('pilot',{}).get('success',False));d['ReplanSuccess']=bool(native.get('replan',{}).get('success',False));d['AdaptationFallback']=bool(native.get('adaptationFallback',False));d['PilotFailureReason']=text_value(native.get('pilot',{}).get('reason',''));d['ReplanFailureReason']=text_value(native.get('replan',{}).get('reason',''))
 qp=native.get('qp',{});d['QPAllSegmentsAccepted']=bool(qp.get('allSegmentsAccepted',qp.get('candidateAccepted',False)))
 for key in ['applicableSegments','solvedSegments','acceptedSegments']:d['QP_'+key]=qp.get(key)
 segments=qp.get('segmentResults',[])
 if isinstance(segments,dict):segments=[segments]
 else:segments=list(np.atleast_1d(segments))
 if not segments:segments=[qp]
 for index,part in enumerate(segments,1):
  if not isinstance(part,dict):continue
  detailQP=dict(RunID=d['RunID'],Design=d['Design'],Parameter=d['Parameter'],Value=d['Value'],Width_m=d['Width_m'],Seed=d['Seed'],Task=d['Task'],Segment=index)
  for key in ['applicable','solverSuccess','candidateAccepted','returnedRaw','trials','status']:
   v=part.get(key);detailQP[key]=text_value(v) if isinstance(v,np.ndarray) else v
  for key in ['objectiveBefore','objectiveAfter']:
   v=part.get(key);detailQP[key]=float(v) if finite(v) else None
  detailQP['exitFlags']=json.dumps([float(v) if finite(v) else None for v in np.atleast_1d(part.get('exitFlags',[]))]);detailQP['validationReasons']=text_value(part.get('validationReasons',''));qp_details.append(detailQP)
 nt=native.get('trajectory',{});nk=native.get('tracking',{});nm=nk.get('metrics',{})
 d['NativeTimeGenerated']='samples' in nt;d['NativeTrackingAttempted']='samples' in nk;d['NativeTrackingPassed']=bool(native.get('trackingSuccess',False)) if d['NativeTrackingAttempted'] else False
 d['NativeCandidateAvailable']=bool(np.asarray(native.get('finalPath',[])).size)
 d['NativeTimePassed']=bool(d['NativeTimeGenerated'] and nt.get('limitsOK',False) and nt.get('cuspStopOK',False) and nt.get('stationaryStopOK',False) and nt.get('distanceIntegrationError',math.inf)/max(nt.get('pathLength',0),1e-300)<.002)
 d['NativeAlgorithmReportedSuccess']=bool(native.get('success',False));d['NativeCompletePassed']=bool(d['NativePlanning'] and d['NativeSpatial'] and d['NativeTimePassed'] and d['NativeTrackingAttempted'] and d['NativeTrackingPassed'] and d['BudgetOK'])
 d['NativeDuration_s']=float(nt['duration']) if 'duration' in nt else None
 d['NativeRMSLateral_m']=float(nm['rmsLateralError']) if 'rmsLateralError' in nm else None
 d['NativeTrackLower_m']=float(nm['clearanceLowerBound']) if 'clearanceLowerBound' in nm else None
 actualMetrics=raw.get('tracking',{}).get('metrics',{});d['ActualSampledClearance_m']=float(actualMetrics['sampledMinClearance']) if 'sampledMinClearance' in actualMetrics else None
 if d['TrackingAttempted'] and not d['TrackingPassed']:
  publicMetrics=raw.get('tracking',{}).get('metrics',{})
  bad=[k for k in ['collisionFree','actuatorLimitsOK','gearStopOK','curvatureBoundOK','curvatureRateBoundOK','kinematicResidualOK'] if k in publicMetrics and not publicMetrics[k]]
  d['Reason']+='; explicit tracking rejections='+','.join(bad)+f"; endpoint position={publicMetrics.get('terminalPositionError')}, heading={publicMetrics.get('terminalHeadingError')}, speed={publicMetrics.get('finalSpeed')}"
 d['PipelineCompute_s']=d['PlanningTime_s']+d['PublicTime_s'] if finite(d.get('PlanningTime_s')) and finite(d.get('PublicTime_s')) else None
 d['ObjectiveEvaluations']=d['PSOEvaluations']+d['StrictPSOEvaluations'] if finite(d.get('PSOEvaluations')) and finite(d.get('StrictPSOEvaluations')) else None
 caps={'MaxRate_1pm2':.8,'MaxCurvature_1pm':math.tan(math.radians(35))/2.5,'TrackMaxRate_1pm2':.8,'TrackMaxCurvature_1pm':math.tan(math.radians(35))/2.5,'MaxSpeed_mps':1,'MaxAccel_mps2':.6,'MaxJerk_mps3':1,'MaxSteer_rad':math.radians(35),'MaxSteerRate_radps':.6}
 for key,cap in caps.items():d[key+'_RawExcess']=max(0,d[key]-cap) if finite(d.get(key)) else None
 d['RawNominalExcessTypes']=sum(d[k+'_RawExcess']>0 for k in caps if d[k+'_RawExcess'] is not None) if any(d[k+'_RawExcess'] is not None for k in caps) else None
 for k in ['wRisk','wRef','wSmooth','wJerk','bSafe','etaMax','kappaMax','vMax','bridgeRadius']:detail[k]=native.get('params',{}).get(k)
 for k in ['requestedCurvature','requestedRate']:detail[k]=native.get('boundProjection',{}).get(k)
 for k in ['normalized','polarized','transported']:
  val=native.get('transport',{}).get(k);detail['risk_'+k]=json.dumps(np.atleast_1d(val).tolist()) if val is not None else ''
 pred=native.get('efsInfo',{}).get('prediction',{})
 cfgEFS=raw['cfg']['efs'];d['RuleBudgetBlockedGrowth']=bool(d['EFSUpdated'] and finite(d.get('BestMembership')) and finite(d.get('Novelty')) and d['RulesBefore']>=cfgEFS['maxRules'] and d['BestMembership']<cfgEFS['membershipNew'] and d['Novelty']>cfgEFS['noveltyNew'])
 beforeRules=raw['efsBefore']['rules'];beforeRules=[beforeRules] if isinstance(beforeRules,dict) else list(np.atleast_1d(beforeRules));weights=np.atleast_1d(pred.get('weights',[]));active=np.flatnonzero(weights>1e-12)
 d['UtilityReweightingExposure']=bool(len(active)>1 and np.ptp([beforeRules[i]['utility'] for i in active])>1e-12 and np.max(np.ptp(np.array([beforeRules[i]['output'] for i in active]),axis=0))>1e-12) if len(weights)==len(beforeRules) else None
 for k in ['membership','localDensity','weights']:
  detail[k]=json.dumps(np.atleast_1d(pred[k]).tolist()) if k in pred else ''
 for stage in ['efsBefore','efs']:
  rules=raw[stage]['rules'];rules=[rules] if isinstance(rules,dict) else list(np.atleast_1d(rules))
  for k in ['utility','activationEMA','count','createdAt','lastUsed']:detail[stage+'_'+k]=json.dumps([float(rule[k]) for rule in rules])
  detail[stage+'_output']=json.dumps([np.atleast_1d(rule['output']).tolist() for rule in rules])
 efs_details.append(detail)
assert len({r['RunID'] for r in records})==len(records),'Duplicate independent run identifier'
write('All_Trials.csv',records)
write('EFS_Detailed_Outputs.csv',efs_details)
write('QP_Segment_Diagnostics.csv',qp_details)
metrics={
 'PlanningTime_s':('all','s'),'CompleteTime_s':('all','s'),'FrontendTime_s':('all','s'),'BackendTime_s':('all','s'),
 'PipelineCompute_s':('all','s'),'NativeDuration_s':('NativeTimePassed','s'),'NativeRMSLateral_m':('NativeTrackingAttempted','m'),'NativeTrackLower_m':('NativeTrackingAttempted','m'),
 'ExpandedNodes':('all','nodes'),'PSOEvaluations':('all','coarse fitness calls'),'StrictPSOEvaluations':('all','strict fitness calls'),'ObjectiveEvaluations':('all','PSO fitness calls, coarse + strict; excludes QP internal work'),
 'Length_m':('Spatial','m'),'Gears':('Spatial','count'),'SteeringStops':('Spatial','count'),
 'SampledClearance_m':('candidate','m'),'ActualSampledClearance_m':('TrackingAttempted','m'),'PlanLower_m':('candidate','m'),'TrackLower_m':('TrackingAttempted','m'),
 'MaxCurvature_1pm':('candidate','1/m'),'MaxRate_1pm2':('candidate','1/m2'),
 'Duration_s':('TimePassed','s'),'RMSLateral_m':('TrackingAttempted','m'),'MaxLateral_m':('TrackingAttempted','m'),
 'TerminalPosition_m':('TrackingAttempted','m'),'TerminalHeading_rad':('TrackingAttempted','rad'),
 'RulesBefore':('all','count'),'RulesAfter':('all','count'),'Created':('EFSUpdated','count'),'Merged':('EFSUpdated','count'),'Pruned':('EFSUpdated','count'),
 'BestMembership':('EFSUpdated','1'),'MeanDensity':('EFSUpdated','1'),'Novelty':('EFSUpdated','1'),
 'MeanUtilityBefore':('all','1'),'MeanUtilityAfter':('all','1'),'MeanActivationAfter':('all','1'),'ParameterChangeNorm':('all','1'),
 'TrackMaxCurvature_1pm':('TrackingAttempted','1/m'),'TrackMaxRate_1pm2':('TrackingAttempted','1/m2'),'PhysicalViolationCount':('candidate','criterion types')}
metrics.update({k+'_RawExcess':('TrackingAttempted',u) for k,u in [('TrackMaxRate_1pm2','1/m2'),('TrackMaxCurvature_1pm','1/m'),('MaxSpeed_mps','m/s'),('MaxAccel_mps2','m/s2'),('MaxJerk_mps3','m/s3'),('MaxSteer_rad','rad'),('MaxSteerRate_radps','rad/s')]})
metrics.update({k+'_RawExcess':('candidate',u) for k,u in [('MaxRate_1pm2','1/m2'),('MaxCurvature_1pm','1/m')]})
def eligible(r,m):
 pop=metrics[m][0]
 return pop=='all' or (pop=='candidate' and r.get('NativeCandidateAvailable',False)) or r.get(pop,False)
def values(rs,m):return [r[m] for r in rs if eligible(r,m) and finite(r.get(m))]
def stats(v):return dict(N=len(v),Mean=st.mean(v) if v else None,SD=st.stdev(v) if len(v)>1 else None,Median=st.median(v) if v else None,Min=min(v) if v else None,Max=max(v) if v else None)
def subset(design,param,value,width=None):
 return [r for r in records if r['Design']==design and r['Parameter']==param and r['Value']==value and (width is None or r['Width_m']==width)]
long=[];outcomes=[];compact=[];stream=[];paired=[]
for q in params:
 for v in q['values']:
  ref=v==q['default'];sourceParam='default' if ref else q['id'];sourceValue=1 if ref else v
  for width in [None]+(scan['widths'] if q['experiment']=='oat' else [4.5,5,5.5,6,6.5]):
   rs=subset(q['experiment'],sourceParam,sourceValue,width)
   bs=subset(q['experiment'],'default',1,width)
   info=dict(Design=q['experiment'],Parameter=q['id'],Value=v,NormalizedValue=v/q['default'],Default=q['default'],IsDefault=ref,Width_m='all' if width is None else width,Actual_N=len(rs),Expected_N=(9 if q['experiment']=='oat' else 30) if width is None else (3 if q['experiment']=='oat' else 6),FullPassed=sum(r['FullPassed'] for r in rs),FullFailed=sum(not r['FullPassed'] for r in rs),BaselineSourceShared=ref)
   outcomes.append(info|{k:sum(bool(r.get(k)) for r in rs) for k in ['Executed','NativePlanning','NativeSpatial','NativeTimePassed','NativeTrackingAttempted','NativeTrackingPassed','NativeCompletePassed','NativeAlgorithmReportedSuccess','RawStrict','Spatial','TimeGenerated','TimePassed','TrackingAttempted','TrackingSafety','TrackingConstraints','TrackingPassed','BudgetOK','QPSolved','QPAccepted','EFSUpdated','PilotSuccess','ReplanSuccess','AdaptationFallback']})
   c=info.copy()
   for m in metrics:
    a=stats(values(rs,m));b=stats(values(bs,m));delta=(a['Mean']/b['Mean']-1)*100 if a['Mean'] is not None and b['Mean'] not in [None,0] else None
    eligibleCount=sum(bool(eligible(r,m)) for r in rs)
    long.append(info|dict(Metric=m,Unit=metrics[m][1],Population=metrics[m][0],Eligible_N=eligibleCount,MissingEligible_N=eligibleCount-a['N'],**a,DeltaMeanPercent=delta,DefaultMean=b['Mean']))
    for k in ['N','Mean','SD','Min','Max']:c[m+'_'+k]=a[k]
   c['WorstCertifiedClearance_m']=min([r[m] for r in rs for m in ['PlanLower_m','TrackLower_m'] if finite(r.get(m))],default=None)
   c['SafetyViolationRuns']=sum(any(finite(r.get(m)) and r[m]<.15 for m in ['PlanLower_m','TrackLower_m']) for r in rs)
   c['SampledSafetyViolationRuns']=sum(any(finite(r.get(m)) and r[m]<.15 for m in ['SampledClearance_m','ActualSampledClearance_m']) for r in rs)
   c['ConstraintViolationRuns']=sum(finite(r.get('PhysicalViolationCount')) and r['PhysicalViolationCount']>0 for r in rs)
   c['RawNominalExcessRuns']=sum(finite(r.get('RawNominalExcessTypes')) and r['RawNominalExcessTypes']>0 for r in rs)
   c['EFSCreateTotal']=sum(r['Created'] for r in rs if finite(r.get('Created')));c['EFSMergeTotal']=sum(r['Merged'] for r in rs if finite(r.get('Merged')));c['EFSPruneTotal']=sum(r['Pruned'] for r in rs if finite(r.get('Pruned')))
   c['NoUpdateTasks']=sum(not r['EFSUpdated'] for r in rs)
   c['NativeCompletePassed']=sum(r['NativeCompletePassed'] for r in rs)
   c['AdaptationFallbackRuns']=sum(r['AdaptationFallback'] for r in rs)
   c['CapacityBlockedTasks']=sum(r['RuleBudgetBlockedGrowth'] for r in rs);c['UtilityExposureTasks']=sum(bool(r['UtilityReweightingExposure']) for r in rs)
   compact.append(c)
   if width is None and q['experiment']=='stream':stream.append(c)
   if width is not None:continue  # one CSV row per actual matched task/metric
   lookup={(r['Width_m'],r['Seed'],r['Task'],r['Scenario']):r for r in bs}
   for r in rs:
    b=lookup.get((r['Width_m'],r['Seed'],r['Task'],r['Scenario']))
    if not b:continue
    for m in ['PlanningTime_s','Length_m','RMSLateral_m']:
     if eligible(r,m) and eligible(b,m) and finite(r.get(m)) and finite(b.get(m)):
      paired.append(dict(Design=q['experiment'],Parameter=q['id'],Value=v,Width_m=r['Width_m'],Seed=r['Seed'],Task=r['Task'],Metric=m,RunID=r['RunID'],DefaultRunID=b['RunID'],Difference=r[m]-b[m],RelativePercent=100*(r[m]/b[m]-1) if b[m]!=0 else None,Scope='Descriptive paired task difference; not an independent stream replicate'))
write('Metric_Statistics.csv',long);write('Stage_Outcomes.csv',outcomes);write('Compact_Results.csv',compact);write('EFS_Stream_Results.csv',stream);write('Paired_Differences.csv',paired)
failureColumns=['Design','Parameter','Value','Width_m','Seed','Task','RunID','Reason','Source'];failed=[r for r in records if not r['FullPassed']]
write('Failures.csv',[{k:r[k] for k in failureColumns} for r in failed])
if not failed:
 with (O/'Failures.csv').open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerow(failureColumns)
failureStages={}
for r in failed:
 stage=next((label for key,label in [('Executed','native_exception'),('Spatial','spatial_or_no_candidate'),('TimePassed','timing'),('TrackingAttempted','tracking_not_attempted'),('TrackingSafety','tracking_safety'),('TrackingConstraints','tracking_constraints'),('TrackingPassed','tracking_endpoint_or_settle'),('BudgetOK','native_budget')] if not r[key]),'unknown')
 failureStages[stage]=failureStages.get(stage,0)+1
(O/'Failure_Reason_Counts.json').write_text(json.dumps(dict(total=len(failed),primaryFailureStage=failureStages,budgetExceededIncludingOtherFailures=sum(finite(r.get('PlanningTime_s')) and not r['BudgetOK'] for r in records),budgetStatusUnavailable=sum(not finite(r.get('PlanningTime_s')) for r in records),scope='Primary stage counts are exclusive; detailed reasons and all stage flags are retained. Zero failure rows means no failed observed trials, not removed failures.'),indent=2),encoding='utf8')
write('Data_Dictionary.csv',[dict(Field=m,Unit=u,EligiblePopulation=pop,Missing='Blank/NaN; never replaced by zero') for m,(pop,u) in metrics.items()])
summary=[]
for q in params:
 cs=[c for c in compact if c['Parameter']==q['id'] and c['Width_m']=='all'];default=next(c for c in cs if c['IsDefault'])
 row=dict(Parameter=q['id'],Symbol=q['symbol'],Design=q['experiment'],Range=f"{min(q['values'])}--{max(q['values'])}",NominalRunsPerSetting=9 if q['experiment']=='oat' else 30,MinCompletedPerSetting=min(c['Actual_N'] for c in cs),MaxCompletedPerSetting=max(c['Actual_N'] for c in cs))
 for m in ['PlanningTime_s','Length_m','RMSLateral_m','RulesAfter','NativeDuration_s','NativeRMSLateral_m']:
  b=default[m+'_Mean'];d=[100*(c[m+'_Mean']/b-1) for c in cs if c[m+'_Mean'] is not None and b not in [None,0]]
  row[m+'_ChangeMin_pct']=min(d,default=None);row[m+'_ChangeMax_pct']=max(d,default=None)
 base=default['FullPassed']/default['Actual_N'] if default['Actual_N'] else None
 changes=[100*(c['FullPassed']/c['Actual_N']-base) for c in cs if c['Actual_N'] and base is not None]
 row['SuccessChangeMin_pp']=min(changes,default=None);row['SuccessChangeMax_pp']=max(changes,default=None)
 nativeBase=default['NativeCompletePassed']/default['Actual_N'] if default['Actual_N'] else None
 nativeChanges=[100*(c['NativeCompletePassed']/c['Actual_N']-nativeBase) for c in cs if c['Actual_N'] and nativeBase is not None]
 row['NativeSuccessChangeMin_pp']=min(nativeChanges,default=None);row['NativeSuccessChangeMax_pp']=max(nativeChanges,default=None)
 # Counts across different settings; shared defaults counted once here only.
 row['SafetyViolationRuns']=sum(c['SafetyViolationRuns'] for c in cs);row['ConstraintViolationRuns']=sum(c['ConstraintViolationRuns'] for c in cs)
 row['SampledSafetyViolationRuns']=sum(c['SampledSafetyViolationRuns'] for c in cs)
 row['RawNominalExcessRuns']=sum(c['RawNominalExcessRuns'] for c in cs)
 row['Description']='Paired pilot only; no significance claim'
 if q['id']=='rules' and sum(c['CapacityBlockedTasks'] for c in cs)==0:row['Description']='Insufficient structural excitation: no observed novel low-membership growth proposal was blocked by a tested rule cap'
 if q['id']=='utility' and sum(c['UtilityExposureTasks'] for c in cs)==0:row['Description']='Insufficient structural excitation: no observed prediction had multiple active rules with distinct utilities and consequents'
 if 'Insufficient' in row['Description']:row['Classification']='Insufficient evidence of structural sensitivity'
 else:
  quality=[abs(row[m+'_Change'+k+'_pct'] or 0) for m in ['Length_m','RMSLateral_m'] for k in ['Min','Max']]
  structural=max(abs(row['RulesAfter_Change'+k+'_pct'] or 0) for k in ['Min','Max'])>=5
  nativeResponse=max(abs(row[m+'_Change'+k+'_pct'] or 0) for m in ['NativeDuration_s','NativeRMSLateral_m'] for k in ['Min','Max'])>=5 or any(abs(row[k] or 0)>0 for k in ['NativeSuccessChangeMin_pp','NativeSuccessChangeMax_pp'])
  if max(quality,default=0)>=5 or any(abs(row[k] or 0)>0 for k in ['SuccessChangeMin_pp','SuccessChangeMax_pp']):row['Classification']='Observed descriptive common quality/outcome sensitivity'
  elif structural:row['Classification']='Observed structural sensitivity; common quality assessed separately'
  elif nativeResponse:row['Classification']='Observed native reference/tracking response sensitivity'
  else:row['Classification']='Relatively stable responses in completed pilot; compute timing assessed separately'
 row['ClassificationRule']='Descriptive 5% conditional mean changes by common quality, native reference/tracking, or rule complexity, and any pass-rate change; compute timing excluded due execution noise. Not a significance test.'
 summary.append(row)
write('Parameter_Summary.csv',summary)
status=dict(completedIndependentRuns=len(records),oatCompleted=sum(r['Design']=='oat' for r in records),oatExpected=225,streamCompleted=sum(r['Design']=='stream' for r in records),streamExpected=510,fullPassed=sum(r['FullPassed'] for r in records),failures=sum(not r['FullPassed'] for r in records),unfinishedStarted=[str(p.parent.relative_to(R)) for p in (R/'runs').glob('*/*/started.json') if not (p.parent/'record.json').exists()],formal10or20Completed=False,streamsPerSetting=1,allPlannedCompleted=len(records)==735)
status['nativeCallsReturned']=sum(r['Executed'] for r in records);status['nativeCallExceptions']=sum(not r['Executed'] for r in records)
status['nativeCompletePassed']=sum(r['NativeCompletePassed'] for r in records);status['fullDefinition']='FullPassed is the common physical evaluation plus the native planning budget. NativeCompletePassed is separately derived from saved native planning, safety, time and tracking statuses.'
interrupted=[]
for marker in (R/'audit/interrupted_attempts').glob('*started.json'):
 entry=json.loads(marker.read_text(encoding='utf8'));interrupted.append(dict(RunID=entry['job']['RunID'],Status='Interrupted, no saved result; retried from previous persisted state',Source=str(marker.relative_to(R))))
status['interruptedAttemptsWithoutResults']=len(interrupted);status['completedTasksPlusInterruptedAttempts']=len(records)+len(interrupted)
write('Interrupted_Attempts.csv',interrupted)
(O/'completion.json').write_text(json.dumps(status,indent=2),encoding='utf8')
rawjson=dict(settings=params,summary=summary,outcomes=outcomes,compact=compact,stream=stream,trials=records)
(O/'workbook_input.json').write_text(json.dumps(rawjson,ensure_ascii=False,allow_nan=False),encoding='utf8')
def matlab_columns(rows):
 out={}
 if not rows:return out
 for key in rows[0]:
  vals=[r.get(key) for r in rows]
  if any(isinstance(v,str) for v in vals):out[key]=np.array(['' if v is None else str(v) for v in vals],dtype=object).reshape(-1,1)
  else:out[key]=np.array([np.nan if v is None else float(v) for v in vals]).reshape(-1,1)
 return out
savemat(O/'Statistics.mat',{'MetricStats':matlab_columns(long),'Trials':matlab_columns(records),'Outcomes':matlab_columns(outcomes),'ParameterSummary':matlab_columns(summary),'completion_json':json.dumps(status),'statistics_json':json.dumps(long),'records_json':json.dumps(records)},do_compression=True,long_field_names=True)
print(json.dumps(status))
