"""Inspect saved native module logs without dispatching any algorithm."""
from pathlib import Path
import sys,json,re
R=Path(__file__).resolve().parent.parent;sys.path.insert(0,str(R/'analysis'))
from common import *
ERRORS=['MATLAB:UndefinedFunction','MATLAB:nonExistentField','MATLAB:badsubscript','MATLAB:dimagree','MATLAB:subsassigndimmismatch','MATLAB:structRefFromNonStruct','MATLAB:TooManyInputs','MATLAB:TooManyOutputs','MATLAB:license:']
def walk(x,p='r'):
    if isinstance(x,dict):
        for k,v in x.items():yield from walk(v,p+'.'+k)
    elif isinstance(x,(list,tuple)) or isinstance(x,np.ndarray) and x.dtype==object:
        for i,v in enumerate(np.asarray(x,dtype=object).ravel()):yield from walk(v,f'{p}[{i}]')
    elif isinstance(x,str):yield p,x
def nitems(x):
    if isinstance(x,dict):return int(bool(x))
    if isinstance(x,np.ndarray) and x.dtype!=object:return int(x.size>0)
    if isinstance(x,(list,tuple)):return len(x)
    return int(np.asarray(x,dtype=object).size)
def number(x):
    try:return float(x) if np.asarray(x).size==1 else np.nan
    except (ValueError,TypeError):return np.nan
def inspect():
    rows=[];errors=[];work=[]
    def work_fields(x,where,meta):
        if isinstance(x,dict):
            for k,v in x.items():
                path=where+'.'+k
                if k.lower() in ['expandednodes','nodecount','iterations','evaluations','generations','collisionposequeries','rscandidateevaluations'] and np.asarray(v).size==1:
                    work.append(dict(meta,Field=path,Value=number(v),Definition='Logged component count; nested fields may duplicate work and must not be summed blindly'))
                if isinstance(v,dict):work_fields(v,path,meta)
                elif isinstance(v,(list,tuple)) or isinstance(v,np.ndarray) and v.dtype==object:
                    for i,a in enumerate(np.asarray(v,dtype=object).ravel()):
                        if isinstance(a,dict):work_fields(a,path+f'[{i}]',meta)
    for folder in sorted((R/'Stage2_Pilot').glob('runs/**/rep_*')):
        if not (folder/'record.json').exists():continue
        j=json.loads((folder/'record.json').read_text(encoding='utf8'));d=loadmat(folder/'result.mat',simplify_cells=True);r=d.get('r',{});e=r.get('extra',{});id=j['ID'];meta={k:j[k] for k in ['Map','ID','Width_m','Replicate']}
        row=dict(meta,NativePlanningSuccess=j['NativePlanningSuccess'],ProgramException=bool(j['ExceptionPhase']),PrimaryModuleReached=False,BackendReached=False,NativeTrackingAttempted=e.get('nativeTrackingAttempted',np.nan),NativeTrackingPassed=e.get('nativeTrackingPassed',np.nan))
        if id=='B00':row.update(PrimaryModuleReached='riskFeatureVector' in r,BackendReached=bool(r.get('qp',{}).get('applicable',False)),RiskVectorDimensions=np.asarray(r.get('riskFeatureVector',[])).size,RuleCount=r.get('efsInfo',{}).get('ruleCount',np.nan),QPStatus=r.get('qp',{}).get('status','not_reached'))
        if id=='B03':row.update(PrimaryModuleReached='seedSearch' in e,BackendReached=nitems(e.get('solverLogs',[]))>0,FeasiblePoolSize=nitems(e.get('feasibleNLPPool',[])),NLPTrials=nitems(e.get('solverLogs',[])))
        if id=='B04':row.update(PrimaryModuleReached=bool(nitems(e.get('nativeRawPath',[]))),BackendReached=bool(e.get('nonlinearSolverExecuted',False)))
        if id=='B05':row.update(PrimaryModuleReached=bool(nitems(e.get('nativeRawPath',[]))),BackendReached='evaluations' in e.get('evolution',{}),CovarianceSaved='covariance' in e.get('evolution',{}),EvolutionEvaluations=e.get('evolution',{}).get('evaluations',np.nan))
        if id=='B07':row.update(PrimaryModuleReached='search' in e,BackendReached='elapsedTime' in e.get('graph',{}))
        if id=='B08':row.update(PrimaryModuleReached=bool(nitems(e.get('nativeRawPath',[]))),BackendReached='evaluations' in e.get('evolution',{}),CTAWeightsSaved=np.asarray(e.get('evolution',{}).get('CTAResourceWeights',[])).size,UncertaintyOffsetsSaved=np.asarray(e.get('evolution',{}).get('uncertaintyOffsets',[])).size)
        if id=='B13':row.update(PrimaryModuleReached='targetTree' in e,BackendReached=nitems(e.get('candidateRecords',[]))>0,TargetTreeNodes=nitems(e.get('targetTree',[])),SelectedEnhanced=e.get('selectedEnhanced',np.nan))
        for field,text in walk(r):
            if any(token.lower() in text.lower() for token in ERRORS):errors.append(dict(meta,Field=field,Message=text))
        work_fields(r,'r',meta);rows.append(row)
    df=pd.DataFrame(rows);df.to_csv(R/'Stage2_Pilot/Pilot_Module_Execution.csv',index=False,encoding='utf-8-sig');pd.DataFrame(work).to_csv(R/'Stage2_Pilot/Logged_Search_Work_Components.csv',index=False,encoding='utf-8-sig')
    bymodel=[]
    for id,g in df.groupby('ID'):bymodel.append(dict(ID=id,Observed=len(g),PrimaryModuleReached=int(g.PrimaryModuleReached.sum()),BackendReached=int(g.BackendReached.sum())))
    from verify_publication_logic import verify
    publication_logic=verify()
    qa=dict(Passed=len(rows)==189 and not errors and not df.ProgramException.any() and publication_logic['Passed'],Observed=len(rows),CaughtImplementationErrors=errors,Modules=bymodel,PublicationLogicTests=publication_logic,Interpretation='Unreached backend after normal search failure is not an implementation failure. Observed mechanism logs do not certify full paper reproduction.')
    observed=pd.read_csv(R/'Stage2_Pilot/All_Results.csv');report=['# 189次预实验真实结果报告','', '独立完整流程通过数以FullPassed为准，不能用公共CorePhysicalPassed替代。正常算法失败和预算/安全失败全部保留；以下不是正式2100次结果。','', '|模型|实际次数|完整通过|预算失败|规划碰撞|跟踪碰撞|最差规划LB(m)|最差跟踪LB(m)|程序异常|','|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    def worst(x):
        a=pd.to_numeric(x,errors='coerce').dropna();return 'N/A' if not len(a) else f'{a.min():.7f} (N={len(a)})'
    for id in IDS:
        g=observed[observed.ID==id];report.append(f'|{id}|{len(g)}|{int(g.FullPassed.sum())}|{int(g.NativeTimedOut.sum())}|{int(g.PlanObservedCollision.sum())}|{int(g.TrackObservedCollision.sum())}|{worst(g.PlanClearanceLB_m)}|{worst(g.TrackClearanceLB_m)}|{int(g.ProgramException.sum())}|')
    report+=['','## 每次未通过原因','']
    for _,row in observed[~observed.FullPassed].iterrows():report.append(f'- {row.Map} / {row.ID} / {row.Width_m:g} m / Rep {int(row.Replicate)}: {row.Reason}; 原生阶段: {row.OriginalReason}')
    report+=['','全部逐次原始结果、内部日志和失败路径均保留。表内零碰撞不意味着零失败；低于预留、超预算或运动学/终点不通过仍判失败。','']
    (R/'Stage2_Pilot/Pilot_Results_Report.md').write_text('\n'.join(report),encoding='utf8')
    warnings=[];pending=[];log=R/'Stage2_Pilot/matlab_execution.log'
    if log.exists():
        for line in log.read_text(encoding='utf8',errors='replace').splitlines():
            line=line.replace('\x08','')
            if re.search(r'警告:|Warning:',line,re.I):pending.append(line)
            match=re.search(r'TASK_RECORDED (\S+) (B\d+) ([\d.]+) rep=(\d+)',line)
            if match:
                mapid,id,width,rep=match.groups();warnings.append(dict(Map=mapid,ID=id,Width_m=float(width),Replicate=int(rep),WarningEvents=len(pending),NumericalConditioningWarnings=sum(('RCOND' in x or '奇异' in x) for x in pending),SearchFallbackWarnings=sum('Hybrid A* failed' in x for x in pending),WarningMessages=' | '.join(pending)));pending=[]
        pd.DataFrame(warnings).to_csv(R/'Stage2_Pilot/Native_Warnings.csv',index=False,encoding='utf-8-sig')
    (R/'selftest/Pilot_Modules_QA.json').write_text(json.dumps(json_clean(qa),ensure_ascii=False,indent=2),encoding='utf8');print(json.dumps(json_clean(qa),ensure_ascii=False))
    assert qa['Passed'],'Pilot implementation log review failed; formal dispatch blocked.'
if __name__=='__main__':inspect()
