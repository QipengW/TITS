from common import *
from audit_metrics import audit_data,hausdorff,solid_distances,certificate
from statistics_stage2 import infer
import argparse,time

def collect(phase):
    assert phase in ['pilot','formal'];batch=R/('Stage2_'+phase.title());maps=json.loads((R/'protocol/Active_Maps.json').read_text(encoding='utf8'));metrics=[];cases=[];errors=[];freeze=sha(R/'protocol/FREEZE.json')
    if not (batch/'manifest.json').exists():raise RuntimeError('No execution manifest; empty output directory is not an experiment.')
    manifest=json.loads((batch/'manifest.json').read_text(encoding='utf8'));assert manifest['origin']=='NEW_EXECUTION' and manifest['freezeSHA256']==freeze
    folders=sorted((batch/'runs').glob('*/*/width_*/rep_*'));recorded_count=0;audited_count=0
    planned=pd.read_csv(R/'protocol'/('Pilot_Matrix.csv' if phase=='pilot' else 'Formal_Matrix.csv'))
    for folder in folders:
        record=folder/'record.json'
        if not record.exists():
            if (folder/'started.json').exists():
                errors.append(dict(Folder=str(folder),Error='unresolved started attempt; no silent retry'))
                mapid,id,width,rep=folder.relative_to(batch/'runs').parts;w=float(width.removeprefix('width_').removesuffix('m'));rr=int(rep.removeprefix('rep_'));t=planned[(planned.Map==mapid)&(planned.ID==id)&(planned.Width_m==w)&(planned.Replicate==rr)].iloc[0]
                metrics.append(dict(Map=mapid,ID=id,Width_m=w,Replicate=rr,AlgorithmSeed=int(t.AlgorithmSeed),Origin='NEW_EXECUTION',Executed=True,FullPassed=False,AuditQualified=False,ProgramException=True,Reason='unresolved_started_attempt',PlanningTime_s=np.nan,NativeBudgetOK=False))
            continue
        j=json.loads(record.read_text(encoding='utf8'));recorded_count+=1;assert j['Origin']=='NEW_EXECUTION' and j['Phase']==phase
        mdef=dict(next(m for m in maps if m['Map']==j['Map'] and m['Width_m']==j['Width_m']))
        try:
            started=json.loads((folder/'started.json').read_text(encoding='utf8'));
            if started['freezeSHA256']!=freeze:
                adopted=json.loads((R/'protocol/Adopted_Records.json').read_text(encoding='utf8'));entry=next(x for x in adopted if x['Folder']==folder.relative_to(R).as_posix());assert started['freezeSHA256']==entry['OriginalFreezeSHA256'];assert all(sha(folder/x['File'])==x['SHA256'] for x in entry['Files'])
            task=planned[(planned.Map==j['Map'])&(planned.ID==j['ID'])&(planned.Width_m==j['Width_m'])&(planned.Replicate==j['Replicate'])];assert len(task)==1;t=task.iloc[0]
            mdef['qStart']=[t.StartX,t.StartY,t.StartTheta];mdef['qGoal']=[t.GoalX,t.GoalY,t.GoalTheta]
            d=loadmat(folder/'result.mat',simplify_cells=True);assert np.allclose(d['sc']['qStart'],mdef['qStart'],atol=1e-12,rtol=0) and np.allclose(d['sc']['qGoal'],mdef['qGoal'],atol=1e-12,rtol=0);assert np.array_equal(np.asarray(d['sc']['obstacles']),np.asarray(mdef['obstacles']))
            m,cert,arrays=audit_data(d,j,mdef)
            (folder/'audit.json').write_text(json.dumps(json_clean(dict(Metrics=m,Certificates=cert)),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
            audited_count+=1;m['RecordReuse']='adopted identical input' if started['freezeSHA256']!=freeze else 'new reduced-batch execution';m['Source']=str(folder.relative_to(batch));metrics.append(m);cases.append(dict(Map=m['Map'],ID=m['ID'],Width=m['Width_m'],Replicate=m['Replicate'],Origin='NEW_EXECUTION',Phase=phase,MapDef=mdef,Metrics=m,Certificates=cert,Raw=arrays['raw'],NativeFinal=arrays['final'],Accepted=arrays['q'],Actual=arrays['act'],PlanCurve=solid_distances(arrays['q'][:,:3],np.array(mdef['obstacles']),np.array(mdef['NewRectangles']).reshape(-1,4)) if len(arrays['q']) else np.array([]),TrackCurve=solid_distances(arrays['act'][:,1:4],np.array(mdef['obstacles']),np.array(mdef['NewRectangles']).reshape(-1,4)) if len(arrays['act']) else np.array([])))
        except Exception as e:
            errors.append(dict(Folder=str(folder),Error=repr(e)));metrics.append(dict(ID=j['ID'],Map=j['Map'],Width_m=j['Width_m'],Replicate=j['Replicate'],Origin='NEW_EXECUTION',Executed=True,FullPassed=False,AuditQualified=False,ProgramException=True,Reason='independent_audit_exception: '+repr(e),PlanningTime_s=j.get('PlanningComputeTime_s',np.nan)))
    if not metrics:raise RuntimeError('No completed records. Planned rows are not observed results.')
    df=pd.DataFrame(metrics)
    for metric in ['Length_m','GearSwitches','RMSLateral_m','PlanClearanceLB_m','TrackClearanceLB_m','HausdorffVsS0_est_m']:
        if metric not in df:df[metric]=np.nan
    responses=[]
    case_lookup={(c['Map'],c['ID'],c['Width'],c['Replicate']):c for c in cases}
    for index,row in df.iterrows():
        key=(row.Map,row.ID,row.Width_m,row.Replicate);bkey=('S0',row.ID,row.Width_m,row.Replicate);c=case_lookup.get(key);b=case_lookup.get(bkey)
        h=hausdorff(c['Accepted'],b['Accepted']) if c and b else hausdorff([],[])
        df.loc[index,'HausdorffVsS0_est_m']=h['Hausdorff_est_m'];df.loc[index,'HausdorffVsS0_LB_m']=h['Hausdorff_LB_m'];df.loc[index,'HausdorffVsS0_UB_m']=h['Hausdorff_UB_m']
        if row.Map=='S0':continue
        rr=dict(Map=row.Map,ID=row.ID,Width_m=row.Width_m,Replicate=row.Replicate,Phase=phase,PairedAvailable=bool(c and b and len(c['Accepted']) and len(b['Accepted'])),**h)
        if rr['PairedAvailable']:
            a,_=align(c['Accepted'],b['Accepted']);rr.update(a);rr['GearSwitchDelta']=path_metrics(c['Accepted'])['GearSwitches']-path_metrics(b['Accepted'])['GearSwitches']
            md=c['MapDef'];added=np.asarray(md['obstacles'])[6:];boxes=np.asarray(md['NewRectangles']).reshape(-1,4)
            cf=certificate(b['Accepted'],added,boxes,.15);new=certificate(c['Accepted'],added,boxes,.15)
            rr.update(CounterfactualAddedLB_m=cf['LB'],CounterfactualAddedUB_m=cf['UB'],CounterfactualStatus=cf['Status'],ActualAddedLB_m=new['LB'],ActualAddedUB_m=new['UB'],AddedClearanceRecovery_m=new['LB']-cf['LB'],SafetyRecovered=bool(cf['UB']<.15 and new['ThresholdCertified']),RecoveryStatus='recovered' if cf['UB']<.15 and new['ThresholdCertified'] else 'unrecovered' if cf['UB']<.15 else 'original_safe' if cf['ThresholdCertified'] else 'uncertain',RMSLateralDelta_m=c['Metrics']['RMSLateral_m']-b['Metrics']['RMSLateral_m'],PlanningTimeDelta_s=c['Metrics']['PlanningTime_s']-b['Metrics']['PlanningTime_s'])
        else:rr.update(CounterfactualStatus='missing',RecoveryStatus='missing',SafetyRecovered=False)
        responses.append(rr)
    df.to_csv(batch/'All_Results.csv',index=False,encoding='utf-8-sig');pd.DataFrame(responses).to_csv(batch/'Paired_Responses_vs_S0.csv',index=False,encoding='utf-8-sig')
    summaries=[];numeric=['PlanningTime_s','Length_m','GearSwitches','RMSLateral_m','PlanClearanceLB_m','TrackClearanceLB_m','AddedPlanLB_m','AddedTrackLB_m','HausdorffVsS0_est_m','FrontendTime_s','BackendTime_s','AccountingWallCompute_s','ExpandedNodes','ObjectiveEvaluations','FirstFeasibleTime_s','Duration_s','MaxLateral_m','RMSHeading_rad','PlanSampledClearance_m','TrackSampledClearance_m','PlanMaxStoredCurvature','PlanMaxMovingCurvatureRate','StationarySteeringSegments','TrackEndpointPositionError_m','TrackEndpointHeadingError_rad']
    for (mapid,id,w),g in df.groupby(['Map','ID','Width_m']):
        s=dict(Phase=phase,Map=mapid,ID=id,Width_m=w,Executed=len(g),FullPassed=int(g.FullPassed.sum()),FullProcessRate=float(g.FullPassed.mean()),Failed=int((~g.FullPassed).sum()),ProgramExceptions=int(g.ProgramException.sum()))
        for flag in ['PlanObservedCollision','TrackObservedCollision','PlanReserve017Certified','TrackPhysical015Certified','NativeBudgetOK']:
            s[flag+'_N']=int(g[flag].fillna(False).sum()) if flag in g else 0
        for flag in ['PlanAvailable','TrackAvailable','PlanObservedBelow015','TrackObservedBelow015','PlanObservedBelow017','NativeTimedOut','NativeBudgetUnknown']:
            s[flag+'_N']=int(g[flag].fillna(False).sum()) if flag in g else 0
        for k in numeric:
            eligible=g
            if k in ['Length_m','GearSwitches','PlanMaxStoredCurvature','PlanMaxMovingCurvatureRate','StationarySteeringSegments'] and 'PlanStageAccepted' in g:eligible=g[g.PlanStageAccepted.fillna(False)]
            if k=='Duration_s' and 'TimePassed' in g:eligible=g[g.TimePassed.fillna(False)]
            v=pd.to_numeric(eligible[k],errors='coerce').dropna() if k in g else pd.Series(dtype=float);s.update({k+'_N':len(v),k+'_Mean':v.mean(),k+'_SD':v.std(ddof=1),k+'_Median':v.median(),k+'_Min':v.min(),k+'_Max':v.max()})
        complete=g[g.FullPassed].Length_m.dropna();s.update(CompleteLength_m_N=len(complete),CompleteLength_m_Mean=complete.mean(),CompleteLength_m_SD=complete.std(ddof=1))
        summaries.append(s)
    pd.DataFrame(summaries).to_csv(batch/'Summary.csv',index=False,encoding='utf-8-sig');df[~df.FullPassed].to_csv(batch/'Failure_Ledger.csv',index=False,encoding='utf-8-sig')
    primary,secondary=infer(df,phase);pd.DataFrame(primary).to_csv(batch/'Paired_Success_Effects_Tests.csv',index=False,encoding='utf-8-sig');pd.DataFrame(secondary).to_csv(batch/'Paired_Continuous_Effects_Tests.csv',index=False,encoding='utf-8-sig')
    # Unresolved starts count in dispatched-task denominators, but block completion.
    completion=dict(completed=recorded_count,audited=audited_count,expected=189 if phase=='pilot' else 900,attemptedIncludingUnresolved=len(df),FullPassed=int(df.FullPassed.sum()),FullRateAmongAllDispatched=int(df.FullPassed.sum())/len(df),integrityPassed=not errors,freezeSHA256=freeze,phase=phase,errors=errors)
    (batch/'completion.json').write_text(json.dumps(completion,indent=2),encoding='utf8');savemat(batch/'plot_data.mat',dict(Cases=cases,Summary=summaries),long_field_names=True,do_compression=True)
    print(json.dumps(completion));return completion
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--phase',choices=['pilot','formal'],required=True);collect(p.parse_args().phase)
