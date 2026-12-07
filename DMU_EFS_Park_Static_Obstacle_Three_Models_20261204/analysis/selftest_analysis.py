from common import *
from audit_metrics import *
from statistics_stage2 import holm,paired_effect
import math

H=R.parent/'DMU_EFS_Park_Static_Stage2_Design_20261203';S=R.parent/'DMU_EFS_Park_Static_Obstacle_Experiments_Final'
def main():
    out=R/'selftest';out.mkdir(exist_ok=True);maps=json.loads((R/'protocol/Active_Maps.json').read_text(encoding='utf8'));tests=[]
    # Meaningful safety edge cases; these synthetic arrays are unit tests only.
    q=np.array([[0.,0.,0.]]);big=np.array([[-10,-10,10,10]]);obs=box_edges(big[0]);assert solid_distances(q,obs,big)[0]==0;tests.append('full vehicle inside solid rectangle detected')
    post=np.array([[-.2,-.2,.2,0]]);obs=box_edges(post[0]);plan=np.array([[-.5,1.148,0],[.5,1.148,0]]);track=plan.copy();track[:,1]-=.058
    assert certificate(plan,obs,post,.17)['ThresholdCertified'];assert not certificate(track,obs,post,.15)['ThresholdCertified'];tests.append('safe plan but below-threshold tracking detected without changing threshold')
    p=np.array([[-5.,0.,0.],[5.,0.,0.]]);post=np.array([[-.1,-.1,.1,.1]]);assert certificate(p,box_edges(post[0]),post,.15)['ObservedCollision'];tests.append('between-node complete-body collision detected')
    # A Hausdorff check with a known exact geometric answer.
    p=np.array([[0.,0.,0],[3.,0.,0]]);q=p.copy();q[:,1]+=.2;h=hausdorff(p,q);assert h['Hausdorff_LB_m']<=.2<=h['Hausdorff_UB_m'];assert abs(h['Hausdorff_est_m']-.2)<1e-10;tests.append('Hausdorff parallel-offset, symmetry, missing path')
    assert hausdorff(q,p)==h and np.isnan(hausdorff([],p)['Hausdorff_est_m'])
    assert np.allclose(holm([.01,.03,.04],3),[.03,.06,.06]);assert paired_effect([1,2,3],[1,2,3])['P']==1.;assert np.isnan(paired_effect([],[])['P']);tests.append('Holm and paired-effect zero/missing edge cases')
    selected=pd.read_csv(H/'witnesses/Selected_18_Validated_Witnesses.csv');spec=[]
    for prefix in ['N1','N2']:
        x=selected[(selected.Design.str.startswith(prefix))&(selected.Width_m==5.5)].iloc[0];spec.append((prefix,'positive',x.Source))
    spec.extend([('N1','negative','runs/narrow_perpendicular/B04/width_5.5m/rep_001/result.mat'),('N2','negative','runs/narrow_perpendicular/B00/width_5.5m/rep_001/result.mat'),('N2','timeout','runs/asymmetric_left/B04/width_6.5m/rep_001/result.mat')])
    cases=[];fixture=[];hashes={}
    for mapid,expect,source in spec:
        f=S/Path(source);hashes[str(f.relative_to(R.parent))]=sha(f);d=loadmat(f,simplify_cells=True);j=json.loads((f.parent/'record.json').read_text(encoding='utf8'));width=float(j['Width_m']);mdef=next(m for m in maps if m['Map']==mapid and m['Width_m']==width)
        m,c,a=audit_data(d,j,mdef,origin='HISTORICAL_FIXTURE_COUNTERFACTUAL');assert not m['Executed'] and not m['FullPassed']
        assert m['AuditQualified'] if expect=='positive' else not m['AuditQualified']
        if expect=='timeout':assert m['NativeTimedOut'] and not m['ProgramException']
        if expect=='positive':
            jj=dict(j);jj['ExceptionPhase']='unit_test_only';jj['ExceptionID']='SELFTEST_ADMIN_FAULT';mm,_,_=audit_data(d,jj,mdef,origin='UNIT_ADMIN_CLASSIFICATION');assert mm['ProgramException'] and not mm['FullPassed'];tests.append('synthetic administrative exception classified; never an experiment record')
        boxes=np.array(mdef['NewRectangles']).reshape(-1,4);obs=np.array(mdef['obstacles'])
        fixture.append(dict(Map=mapid,Expected=expect,Source=source,SHA256=sha(f),Metrics=m,Certificates=c));cases.append(dict(Map=mapid,ID=j['ID'],Width=width,Replicate=1,Origin='HISTORICAL_FIXTURE_COUNTERFACTUAL',Phase='SELFTEST',MapDef=mdef,Metrics=m,Certificates=c,Raw=a['raw'],NativeFinal=a['final'],Accepted=a['q'],Actual=a['act'],PlanCurve=solid_distances(a['q'][:,:3],obs,boxes),TrackCurve=solid_distances(a['act'][:,1:4],obs,boxes)))
    write_json('selftest/Fixture_Audits.json',fixture);write_json('selftest/Fixture_Input_Hashes.json',hashes);savemat(out/'plot_data.mat',dict(Cases=cases),long_field_names=True,do_compression=True)
    # Extend the historical response file; never edit the earlier Stage2 CSV.
    old=pd.read_csv(H/'Actual_Map_Response_Pairs.csv');old['Hausdorff_est_m']=np.nan;old['Hausdorff_LB_m']=np.nan;old['Hausdorff_UB_m']=np.nan;old['ActualAddedTrackLB_m']=np.nan;old['ActualAddedTrackUB_m']=np.nan;cache={}
    def data(file):
        if file not in cache:cache[file]=loadmat(S/Path(file),simplify_cells=True);hashes[str((S/Path(file)).relative_to(R.parent))]=sha(S/Path(file))
        return cache[file]
    for index,x in old.iterrows():
        d=data(x.SceneSource);b=data(x.S0Source);q=arr(d.get('physical',[]));z=arr(b.get('physical',[]));hh=hausdorff(q,z)
        for k,v in hh.items():old.loc[index,k]=v
        a=arr(d.get('tracking',{}).get('samples',[]));o=np.asarray(d['sc']['obstacles'])[6:]
        if len(a):c=certificate(a[:,1:4],o,np.empty((0,4)),.15);old.loc[index,'ActualAddedTrackLB_m']=c['LB'];old.loc[index,'ActualAddedTrackUB_m']=c['UB']
        old.loc[index,'PlanningReserve017Certified_AuditOnly']=bool(x.ScenePlanFullMapLB_m>=.17) if pd.notna(x.ScenePlanFullMapLB_m) else np.nan
        old.loc[index,'TrackingPhysical015Certified_AuditOnly']=bool(x.SceneTrackFullMapLB_m>=.15) if pd.notna(x.SceneTrackFullMapLB_m) else np.nan
        if index%60==0:print('HISTORICAL_METRIC_EXTENSION',index,flush=True)
    assert len(old)==252 and old.Hausdorff_est_m.notna().sum()==244
    old.to_csv(out/'Historical_Response_Extended_READONLY_DERIVATION.csv',index=False,encoding='utf-8-sig');write_json('selftest/Fixture_Input_Hashes.json',hashes)
    write_json('selftest/Python_Selftest_QA.json',dict(passed=True,PlannerCalls=0,UnitChecks=tests,HistoricalFixtures=len(fixture),HistoricalResponseRows=252,HausdorffValidPairs=244,NewPilotOrFormalSamples=0,Origin='All fixtures and derived historical rows are excluded from new experiments.'))
    print('PYTHON_SELFTEST_PASS planners=0 fixtures='+str(len(fixture))+' historical_pairs=244')
if __name__=='__main__':main()
