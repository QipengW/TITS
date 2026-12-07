"""Read saved experiments only. Never imports or executes a planner/controller."""
from pathlib import Path
import csv,json,math,hashlib,shutil,zipfile,runpy,statistics
import numpy as np
from scipy.io import loadmat,savemat
ROOT=Path(__file__).resolve().parent;WORK=ROOT.parent
SOURCE=WORK/'八模型_TITS可信实验平台_20261125/validated_platform'
BATCH=SOURCE/'runs/public_replay_20261126_191356_b2849cb4'
IDS=['B03','B04','B05','B07','B08','B13','B00']
NAMES=['PSRO','HA-NMPC','mCMA-ES-SF','I-RRT','CCDDE-IMCTAs','TT-HA*','DMU-EFS-Park']
WIDTHS=[4.5,5.,5.5,6.,6.5]
COLORS=np.array([[0,114,178],[230,115,25],[0,145,95],[139,75,169],[0,155,175],[150,110,20],[145,28,46]])/255
# key, label, units, eligibility, plotting conversion, category
SPECS=[
 ('PlanningComputeTime_s','Planning computation time','s','Executed',1,'Planning efficiency'),
 ('EndToEndCompute_s','Composite complete computation time','s','Executed',1,'Planning efficiency'),
 ('PublicEvaluationTime_s','Re-measured public evaluation time','s','EvaluationExecuted',1,'Planning efficiency'),
 ('Path_pathLength','Path length','m','SpatialPassed',1,'Path quality'),
 ('Path_sampledMinClearance','Minimum vehicle-body clearance','m','SpatialPassed',1,'Safety'),
 ('Path_clearanceLowerBound','Path continuous clearance lower bound','m','SpatialPassed',1,'Safety'),
 ('Tracking_clearanceLowerBound','Actual continuous clearance lower bound','m','TrackingAttempted',1,'Safety'),
 ('Path_maxCurvature','Maximum absolute curvature','m^{-1}','SpatialPassed',1,'Path quality'),
 ('Path_maxCurvatureRate','Maximum spatial curvature rate','m^{-2}','SpatialPassed',1,'Path quality'),
 ('Path_gearSwitches','Number of gear switches','count','SpatialPassed',1,'Trajectory execution'),
 ('Path_stationarySteeringEvents','Number of stationary steering events','count','SpatialPassed',1,'Trajectory execution'),
 ('Time_duration','Reference trajectory duration','s','TimePassed',1,'Trajectory execution'),
 ('Tracking_rmsLateralError','RMS lateral tracking error','mm','TrackingAttempted',1000,'Tracking'),
 ('Tracking_maxLateralError','Maximum lateral tracking error','mm','TrackingAttempted',1000,'Tracking'),
 ('Tracking_terminalPositionError','Terminal position error','mm','TrackingAttempted',1000,'Tracking'),
 ('Tracking_terminalHeadingError','Terminal heading error','deg','TrackingAttempted',180/math.pi,'Tracking'),
 ('Tracking_rmsHeadingError','RMS heading tracking error','deg','TrackingAttempted',180/math.pi,'Tracking'),
 ('Tracking_maxHeadingError','Maximum heading tracking error','deg','TrackingAttempted',180/math.pi,'Tracking'),
 ('Tracking_sampledMinClearance','Actual sampled minimum clearance','m','TrackingAttempted',1,'Safety'),
 ('FrontendTime_s','Frontend computation time','s','Executed',1,'Planning efficiency'),
 ('BackendTime_s','Backend computation time','s','Executed',1,'Planning efficiency'),
 ('AccountingWallCompute_s','Fresh complete wall time unavailable','s','Executed',1,'Planning efficiency')]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def write(p,rows,fields=None):
 p.parent.mkdir(parents=True,exist_ok=True)
 fields=fields or list(dict.fromkeys(k for r in rows for k in r))
 with p.open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
  w.writerows({k:('' if isinstance(v,(float,np.floating)) and not math.isfinite(v) else v) for k,v in r.items()} for r in rows)
def js(p,obj):p.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf-8')
def num(x):
 try:return float(x)
 except (TypeError,ValueError):return math.nan
def flag(x):return str(x).lower() in ['true','1','1.0']
def arr(obj,n):
 x=np.asarray(obj,dtype=float)
 return np.atleast_2d(x) if x.size else np.empty((0,n))
def main():
 audit=ROOT/'audit';audit.mkdir(exist_ok=True)
 available=[]
 for base in [WORK/'八模型_4.5至6.5m论文实验_20261125',SOURCE.parent]:
  for f in base.glob('**/runs/*/manifest.json'):
   m=json.loads(f.read_text(encoding='utf-8'));n=len(list(f.parent.glob('B*/width_*/rep_*/record.json')))
   available.append(dict(batch=str(f.parent.relative_to(WORK)),sourceHash=m.get('sourceHash'),phase=m.get('protocol',{}).get('phase'),expected=m.get('expectedRecords'),records=n,interrupted=(f.parent/'interruption.json').exists()))
 named=[]
 for name in ['八模型_TITS可信实验平台_20261125.zip','validated_platform.zip','八模型_TITS可信实验平台_20261125_实际完成范围.zip']:
  for parent in [WORK,WORK.parent]:
   p=parent/name;z=dict(path=str(p),exists=p.exists())
   if p.exists():
    with zipfile.ZipFile(p) as archive:z['batchManifestEntries']=[a for a in archive.namelist() if '/runs/' in a and a.endswith('/manifest.json')]
    z.update(bytes=p.stat().st_size,sha256=sha(p))
   named.append(z)
 manifest=json.loads((BATCH/'manifest.json').read_text(encoding='utf-8'))
 reports={}
 for name in ['postprocess_run.json','replay_lineage_report.json','independent_physics_report.json','integrity_report.json']:
  p=BATCH/'tables'/name
  if p.exists():reports[name]=json.loads(p.read_text(encoding='utf-8'))
 assert reports['replay_lineage_report.json']['passed'] and reports['independent_physics_report.json']['passed']
 originals=sorted(BATCH.rglob('*'));baseline=[dict(file=p.relative_to(BATCH).as_posix(),sha256=sha(p)) for p in originals if p.is_file()]
 js(audit/'source_file_baseline.json',baseline)
 js(audit/'batch_selection.json',dict(archives=named,candidates=available,selected=str(BATCH.relative_to(WORK)),manifest=manifest,reports=reports,reason='Complete corrected-common replay, verified 120 distinct frozen native inputs, independent geometry/integrity checks. Not selected by timestamp alone.',excludedB09='Excluded from seven-model presentation by user scope; no certified native candidate and bounded solver/budget limitations. No inference of source-paper global infeasibility.'))
 raw=read(BATCH/'tables/all_trials.csv');records=[r for ident in IDS for w in WIDTHS for r in raw if r['ID']==ident and num(r['Width_m'])==w]
 assert len(records)==105
 write(ROOT/'All_Selected_Trials.csv',records)
 outcomes=[];summary=[];means=np.full((7,5,len(SPECS)),np.nan);sd=means.copy();counts=np.zeros(means.shape,dtype=int);totals=np.zeros((7,5),int);passes=totals.copy()
 old={(r['ID'],num(r['Width_m']),r['Metric']):r for r in read(BATCH/'tables/metric_summary.csv')};differences=[]
 for i,ident in enumerate(IDS):
  for j,w in enumerate(WIDTHS):
   block=[r for r in records if r['ID']==ident and num(r['Width_m'])==w];totals[i,j]=len(block);passes[i,j]=sum(flag(r['FullPassed']) for r in block)
   outcomes.append(dict(ID=ident,Model=NAMES[i],Width_m=w,N=len(block),FullPassed=int(passes[i,j]),FullFailed=len(block)-int(passes[i,j]),Deterministic=flag(block[0]['Deterministic'])))
   for k,(key,label,unit,pop,factor,category) in enumerate(SPECS):
    eligible=[r for r in block if flag(r.get(pop))];vals=[num(r.get(key)) for r in eligible];vals=[v for v in vals if math.isfinite(v)]
    mean=statistics.mean(vals) if vals else math.nan;sdev=statistics.stdev(vals) if len(vals)>1 else math.nan;median=statistics.median(vals) if vals else math.nan
    means[i,j,k]=mean*factor;sd[i,j,k]=sdev*factor;counts[i,j,k]=len(vals)
    row=dict(ID=ident,Model=NAMES[i],Width_m=w,Metric=key,Label=label,Unit=unit,Category=category,Population=pop,Actual_N=len(block),Eligible_N=len(eligible),Valid_N=len(vals),MissingEligible_N=len(eligible)-len(vals),FullPassed=int(passes[i,j]),FullFailed=len(block)-int(passes[i,j]),Mean=mean*factor,SampleSD=sdev*factor,Median=median*factor,ConversionFromSavedSI=factor)
    summary.append(row)
    prior=old.get((ident,w,key))
    if prior:
     for col,value in [('Mean',mean),('SampleSD',sdev),('Median',median)]:
      a=num(prior[col])
      if not (math.isnan(a) and math.isnan(value)) and not math.isclose(a,value,rel_tol=1e-10,abs_tol=1e-12):differences.append(dict(ID=ident,Width=w,Metric=key,Field=col,Old=a,New=value))
     assert int(prior['Valid_N'])==len(vals)
 assert not differences,differences
 write(ROOT/'Comparison_Results_Summary.csv',summary);write(ROOT/'Complete_Process_Counts.csv',outcomes)
 geometry=runpy.run_path(str(SOURCE/'audit/independent_physics_audit.py'))['clearances']
 cases=[];source_rows=[];alignment=[]
 for w in WIDTHS:
  for ident in IDS:
   f=BATCH/ident/f'width_{w:.1f}m/rep_002';d=loadmat(f/'result.mat',simplify_cells=True);r=json.loads((f/'record.json').read_text(encoding='utf-8'));v=d['validCfg']['vehicle'];sc=d['sc'];tr=d.get('tr',{});tracking=d.get('tracking',{})
   c=dict(id=ident,name=NAMES[IDS.index(ident)],width=w,seed=2,reason=r['Reason'],full=bool(r['FullPassed']),spatial=bool(r['SpatialPassed']),timePassed=bool(r['TimePassed']),trackAttempted=bool(r['TrackingAttempted']),raw=arr(d.get('nativeRaw',[]),5),optimized=arr(d.get('nativeOptimized',[]),5),final=arr(d.get('nativeFinal',[]),5),physical=arr(d.get('physical',[]),5),reference=arr(tr.get('samples',[]),10),actual=arr(tracking.get('samples',[]),12),sync=arr(tracking.get('reference',[]),10),obstacles=np.atleast_2d(sc['obstacles']),start=sc['qStart'],goal=sc['qGoal'],vehicle=v,limits=d['validCfg']['limits'],clearanceThreshold=.15,sourceRecord=f.relative_to(BATCH).as_posix(),resultSHA256=sha(f/'result.mat'))
   # Sampled clearance only. Recompute saved poses, no planning/integration/control.
   c['referenceClearance']=geometry(c['reference'][:,1:4],c['obstacles'],v) if len(c['reference']) else np.empty(0)
   c['actualClearance']=geometry(c['actual'][:,1:4],c['obstacles'],v) if len(c['actual']) else np.empty(0)
   c['referenceSteering']=np.arctan(v['wheelbase']*c['reference'][:,5]) if len(c['reference']) else np.empty(0)
   if len(c['actual']):
    assert c['sync'].shape[0]==c['actual'].shape[0]
    assert np.max(abs(c['sync'][:,0]-c['actual'][:,0]))<1e-9
    delta=c['actual'][:,1:3]-c['sync'][:,1:3];angle=c['sync'][:,3]
    err=np.column_stack([-np.sin(angle)*delta[:,0]+np.cos(angle)*delta[:,1],np.arctan2(np.sin(c['actual'][:,3]-angle),np.cos(c['actual'][:,3]-angle)),np.linalg.norm(delta,axis=1)])
    discrepancy=float(np.max(abs(err-c['actual'][:,7:10])));assert discrepancy<1e-9
    alignment.append(dict(ID=ident,Width_m=w,Seed=2,Rows=len(err),SavedErrorMaxDifference=discrepancy,SyncTimesPassed=True))
   cases.append(c)
   source_rows.append(dict(ID=ident,Width_m=w,Seed=2,Record=c['sourceRecord'],ResultSHA256=c['resultSHA256'],Reason=r['Reason'],SpatialPassed=c['spatial'],FullPassed=c['full']))
 write(audit/'synchronized_error_check.csv',alignment)
 js(audit/'statistical_reconciliation.json',dict(selectedRecords=105,groups=35,repetitionsPerGroup=3,statistics=len(summary),differencesFromSourceSummary=differences,sampleSD=True,formal20Completed=False,passed=True))
 # Preserve B09 records separately; exclusion never deletes the source.
 excluded=ROOT/'Excluded_B09_Records';excluded.mkdir(exist_ok=True)
 for f in (BATCH/'B09').glob('width_*/rep_*'):
  target=excluded/f.parent.name/f.name;shutil.copytree(f,target,dirs_exist_ok=True)
 (excluded/'README.txt').write_text('B09 omitted from seven-model main figures by requested presentation scope. All 15 original records retained. No certified native candidate; custom bounded solver and budget limitations prevent interpreting this as global failure of the published method. These records are not pooled into the selected-model statistics.\n',encoding='utf-8')
 defs=[('Fig01_Comparison_Overview','overview',[0,3,12,4,9,11],None),('Fig02_Comparison_4p5m','bars',[0,3,12],4.5),('Fig03_Complete_Process_Outcomes','outcomes',[],None)]
 defs += [(f'Fig{4+j:02d}_Parking_Paths_{str(w).replace(".","p")}m','paths',[],w) for j,w in enumerate(WIDTHS)]
 defs += [('Fig09_All_Widths_Parking_Paths','allpaths',[],None),('Fig10_Planning_Time','summary',[0],None),('Fig11_Path_Length','summary',[3],None),('Fig12_Tracking_Error','summary',[12,13,14],None),('Fig13_Safety_Clearance','summary',[4,5,6],None),('Fig14_Curvature_Constraints','summary',[7,8],None),('Fig15_Maneuver_Efficiency','summary',[9,10,11],None)]
 families=[('Velocity_Acceleration','velocity'),('Curvature_Steering','steering'),('Tracking_Error_Profiles','errors'),('Clearance_Profiles','clearance'),('Reference_Actual_Tracking','tracking')]
 for wi,w in enumerate(WIDTHS):
  for k,(title,mode) in enumerate(families):defs.append((f'Fig{16+k:02d}_{title}_{str(w).replace(".","p")}m',mode,[],w))
 index=[];captions=[];caption_counts=[]
 for name,mode,keys,width in defs:
  parent=ROOT if width in (None,4.5) or mode=='paths' else ROOT/f'Additional_Width_{str(width).replace(".","p")}m'
  folder=parent/name;(folder/'data').mkdir(parents=True,exist_ok=True);(folder/'helpers').mkdir(exist_ok=True)
  selectedcases=[c for c in cases if width is None or c['width']==width] if mode not in ['overview','bars','outcomes','summary'] else []
  stats=[r for r in summary if r['Metric'] in [SPECS[k][0] for k in keys] and (width is None or r['Width_m']==width)]
  statdata=outcomes if mode=='outcomes' else stats
  D=dict(name=name,mode=mode,width=width if width else math.nan,ids=np.array(IDS,dtype=object),names=np.array(NAMES,dtype=object),widths=np.array(WIDTHS),colors=COLORS,markers=np.array(['o','s','d','^','v','p','h'],dtype=object),metricKeys=np.array([s[0] for s in SPECS],dtype=object),labels=np.array([s[1] for s in SPECS],dtype=object),units=np.array([s[2] for s in SPECS],dtype=object),means=means,sd=sd,counts=counts,totals=totals,passes=passes,selectedMetrics=np.array(keys,dtype=int)+1,cases=np.array(selectedcases,dtype=object),nativeBudget=120,threshold=.15,maxCurvature=cases[0]['limits']['maxCurvature'],maxCurvatureRate=.8)
  savemat(folder/'data/input_data.mat',{'D':D},long_field_names=True,do_compression=True)
  if statdata:write(folder/'data/statistics.csv',statdata);shutil.copy2(folder/'data/statistics.csv',folder/(name+'_data.csv'))
  else:
   points=[]
   for c in selectedcases:
    for field in ['raw','optimized','final','physical','reference','actual','sync']:
     a=c[field]
     if not len(a):continue
     fieldcols=['x_m','y_m','heading_rad','gear','curvature_per_m'] if field in ['raw','optimized','final','physical'] else (['t_s','x_m','y_m','heading_rad','v_m_s','steer_rad','a_m_s2','lateralError_m','headingError_rad','positionError_m','longitudinalError_m','referenceGear'] if field=='actual' else ['t_s','x_m','y_m','heading_rad','v_m_s','curvature_per_m','a_m_s2','jerk_m_s3','gear','arcLength_m'])
     table=[dict(ID=c['id'],Width_m=c['width'],Seed=2,Series=field,Sample=k+1,**dict(zip(fieldcols,row))) for k,row in enumerate(a)]
     write(folder/'data'/f'{c["id"]}_{c["width"]:.1f}_{field}.csv',table);points.extend(table)
    for field,times,values in [('referenceClearance',c['reference'][:,0],c['referenceClearance']),('actualClearance',c['actual'][:,0],c['actualClearance'])]:
     points.extend(dict(ID=c['id'],Width_m=c['width'],Seed=2,Series=field,Sample=k+1,t_s=t,sampledClearance_m=v) for k,(t,v) in enumerate(zip(times,values)))
   write(folder/(name+'_data.csv'),points)
  shutil.copy2(folder/(name+'_data.csv'),folder/'data/plot_data.csv')
  savemat(folder/(name+'_data.mat'),{'D':D},long_field_names=True,do_compression=True)
  shutil.copy2(ROOT/'templates/FP_render.m',folder/'helpers/FP_render.m')
  shutil.copy2(SOURCE/'main_model/+dmu/clearance.m',folder/'helpers/FP_clearance.m')
  p=folder/'helpers/FP_clearance.m';p.write_text(p.read_text(encoding='utf-8-sig').replace('function value=clearance(', 'function value=FP_clearance(',1),encoding='utf-8')
  func='plot_'+name
  (folder/(func+'.m')).write_text(f"function result = {func}()\n% Standalone saved-data plotting; no planner or controller.\nroot=fileparts(mfilename('fullpath'));\npreviousPath=path;cleanup=onCleanup(@()path(previousPath));\naddpath(fullfile(root,'helpers'));\nresult=FP_render(root);\nend\n",encoding='utf-8')
  sourceitems=source_rows if selectedcases and width is None else [r for r in source_rows if width is None or r['Width_m']==width]
  if statdata:sourceitems=[dict(ID=r['ID'],Width_m=num(r['Width_m']),Seed=int(r['AlgorithmSeed']),Replicate=int(r['Replicate']),Record=r['RecordDirectory'],resultMAT_SHA256=sha(BATCH/r['RecordDirectory']/'result.mat'),recordJSON_SHA256=sha(BATCH/r['RecordDirectory']/'record.json')) for r in records if width is None or num(r['Width_m'])==width]
  js(folder/'data_source.json',dict(batch=BATCH.name,nativeSourceHash=manifest['nativeSourceHash'],publicEvaluationSourceHash=manifest['sourceHash'],sourceRootRelativeToWorkspace=str(BATCH.relative_to(WORK)),models=IDS,modelNames=NAMES,widths=WIDTHS if width is None else [width],representativeSeed=2 if selectedcases else 'all saved seeds 1,2,3',sources=sourceitems,metrics=[dict(key=SPECS[k][0],unit=SPECS[k][2],population=SPECS[k][3],conversion=SPECS[k][4]) for k in keys],geometry='Rear-axle pose; front extent 3.44m, rear extent 1.015m, width 1.916m, wheelbase 2.5m. Source MAT includes exact parameters.',clearancePostprocessing='Exact saved-trajectory rectangle-to-obstacle-segment sampled clearance, independently computed with global-polygon geometry. helpers/FP_clearance.m preserves batch local-slab geometry for reproducibility; no control/planning rerun. Sampled profiles are not continuous certificates.',synchronization='Saved tracking.reference timestamps checked against actual tracking.samples. Saved errors independently recomputed with max discrepancy <1e-9. No unequal-row trajectory subtraction.',nativeTiming='Frozen native timing reused. Public stages re-measured. Composite complete cost is not a new whole-run wall measurement. Replay adds no independent planning trial.',limitations='Three nominal repeats, deterministic duplicates retained; no population probability or significance claim. Public pass is not native optimizer/controller completion.'))
  title=name.split('_',1)[1].replace('_',' ')
  detail=('Means and sample standard deviations are shown over the eligible saved nominal repetitions (at most three); valid sample counts are supplied in the accompanying data. Missing metrics remain unavailable.' if statdata and mode!='outcomes' else 'Cells show complete-process passes / recorded nominal repetitions, not population success probabilities.' if mode=='outcomes' else 'All methods use the same saved Seed 2 condition. Failed records are retained without replacement; unavailable trajectories are labelled. Vehicle outlines use the saved rear-axle geometry.')
  if mode=='clearance':detail+=' Profiles are sampled body clearances recomputed from saved trajectories and are not continuous certificates.'
  if mode=='steering':detail+=' Steering is the reference value computed as atan(wheelbase times reference curvature), not the actual steering response.'
  if mode=='errors':detail+=' Errors are saved actual tracking errors against the time-synchronized reference.'
  detail+=' The implementations are disclosed mechanism adaptations. Common evaluation does not establish native optimizer or controller completion.'
  rel=folder.relative_to(ROOT).as_posix();env='figure*';caption=f'\\begin{{{env}}}[!t]\n\\centering\n\\includegraphics[width=\\textwidth]{{{rel}/{name}.pdf}}\n\\caption{{{title}. {detail}}}\n\\label{{fig:{name.lower()}}}\n\\end{{{env}}}\n'
  (folder/'figure_caption.tex').write_text(caption,encoding='utf-8');captions.append(caption)
  (folder/'README.txt').write_text(f'{name}\nPurpose: {title}\nBatch: {BATCH.name}; native {manifest["nativeSourceHash"]}; public {manifest["sourceHash"]}.\nModel order: '+', '.join(NAMES)+f'\nWidth(s): {width or WIDTHS}. Representative seed: '+('2' if selectedcases else 'all three nominal repeats')+f'\nRun in MATLAB R2023b or newer: {func}\nThis folder is self-contained. No original model code, absolute source path, preloaded workspace, planner, or controller is required.\nStatistics: computation includes all executed trials; path metrics require SpatialPassed; reference duration requires TimePassed; tracking metrics include every attempted track with finite saved measurements. Error bars are sample SD; N<2 has no estimable SD. Zero SD for identical deterministic outputs is retained.\nThe metric-specific eligible/valid N, full-process failures and missing counts are in data/statistics.csv (summary figures) or the root summary; profile figures contain actual saved rows.\nAxes: Parking aisle width (m), physical units in labels; time sequences use original seconds without rescaling. Geometry axes are equal aspect and common ranges.\nData: data/input_data.mat is the immutable plotting input; *_data.mat and *_data.csv export the actual plotting data. Each CSV series is identified by model, width, seed and series name. data_source.json identifies original records and hashes.\n{detail}\n',encoding='utf-8')
  index.append(dict(Figure=name,Folder=rel,Metrics=';'.join(SPECS[k][0] for k in keys) or mode,Scenario='all widths' if width is None else f'{width:.1f} m',Batch=BATCH.name,Status='prepared_not_yet_executed',RecommendedMainText=mode in ['overview','bars','outcomes','paths'] and (width is None or width==4.5)))
 write(ROOT/'Figure_Index.csv',index);(ROOT/'Figure_Captions.tex').write_text('\n'.join(captions),encoding='utf-8')
 js(ROOT/'audit/figure_manifest.json',index);js(ROOT/'audit/workbook_input.json',dict(summary=summary,outcomes=outcomes))
 (ROOT/'audit/clearance_geometry_numpy.py').write_text((SOURCE/'audit/independent_physics_audit.py').read_text(encoding='utf-8'),encoding='utf-8')
 print(f'Prepared {len(defs)} standalone figure folders from {len(records)} selected records; no algorithm executed.')
if __name__=='__main__':main()
