"""Publication exports from actual NEW_EXECUTION observations only.

No native planner is called. Representative repeat is fixed at 1. No successful
replacement is selected when repeat 1 failed. All saved candidates remain labeled.
"""
from pathlib import Path
import sys,json,shutil,hashlib
R=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(R/'analysis'))
from common import *
from audit_metrics import solid_distances,certificate
from statistics_stage2 import paired_effect,holm,binomtest

MAPS=['S0','S1','S2','N1','N2'];WIDTHS=[4.5,5.5,6.5]
LABELS=['PSRO','CCDDE-IMCTAs','DMU-EFS-Park']
NAMES=['Static_Obstacle_Maps','Main_Model_Parking_Paths','Three_Model_Paths_N1','Three_Model_Paths_N2','All_Scenario_Parking_Paths','Complete_Process_Outcomes','Planning_Performance','Obstacle_Induced_Path_Deviation','Continuous_Safety_Clearance','Actual_Obstacle_Clearance','Tracking_Performance','Tracking_Error_Profiles','Maneuver_Efficiency','Kinematic_Constraints','Risk_Distribution_Transformation','Directional_Risk_Supervision','Dynamic_Safety_Corridor','Counterfactual_Clearance_Recovery']
METRICS=['PlanningTime_s','FrontendTime_s','BackendTime_s','AccountingWallCompute_s','ComparableEndToEndCompute_s','ExpandedNodes','LoggedSearchWork','ObjectiveEvaluations','Length_m','GearSwitches','StationarySteeringSegments','Duration_s','PlanClearanceLB_m','TrackClearanceLB_m','PlanSampledClearance_m','TrackSampledClearance_m','AddedPlanLB_m','AddedTrackLB_m','RMSLateral_m','MaxLateral_m','RMSHeading_rad','TrackEndpointPositionError_m','TrackEndpointHeadingError_rad','PlanMaxStoredCurvature','PlanMaxMovingCurvatureRate']

def dumps(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(json_clean(x),ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
def cell(x):return np.array(list(x),dtype=object)
def truthvalue(x):return str(x).lower() in ['true','1','1.0']
def clean_mat(x):
    if x is None:return np.array([])
    if isinstance(x,dict):return {str(k):clean_mat(v) for k,v in x.items() if not str(k).startswith('__')}
    if isinstance(x,(list,tuple)):
        try:
            a=np.asarray(x)
            if a.dtype.kind in 'bifu':return a
        except (ValueError,TypeError):pass
        return cell(clean_mat(v) for v in x)
    return x
def plot_bounds(cases,maps):
    lo=np.array([-12.,-6.]);hi=np.array([12.,6.5]);body=np.array([[3.44,.958],[3.44,-.958],[-1.015,-.958],[-1.015,.958]])
    for c in cases:
        for stage in ['Raw','NativeFinal','Accepted','Actual']:
            a=c[stage]
            if not len(a):continue
            q=a[:,1:4] if stage=='Actual' else a[:,:3];q=q[np.isfinite(q).all(axis=1)]
            for x,y in body:
                xy=q[:,:2]+np.column_stack([x*np.cos(q[:,2])-y*np.sin(q[:,2]),x*np.sin(q[:,2])+y*np.cos(q[:,2])])
                if len(xy):lo=np.minimum(lo,xy.min(axis=0));hi=np.maximum(hi,xy.max(axis=0))
    limits=[lo[0]-.3,hi[0]+.3,lo[1]-.5,hi[1]+.7]
    for m in maps:m['PlotBounds']=limits
    for c in cases:c['MapDef']['PlotBounds']=limits
    return limits
def tex_escape(x):
    s=str(x)
    for a,b in [('\\',r'\textbackslash{}'),('_',r'\_'),('%',r'\%'),('&',r'\&'),('#',r'\#')]:s=s.replace(a,b)
    return s
def val(x):
    if pd.isna(x):return 'N/A'
    if isinstance(x,(int,np.integer)):return str(x)
    if isinstance(x,(float,np.floating)):return f'{x:.5g}'
    return tex_escape(x)
def latex_table(df,title):
    # Auto-generated longtable retains every observed row; no manual best values.
    cols='l'*len(df.columns)
    lines=[r'\begin{longtable}{'+cols+'}',r'\caption{'+tex_escape(title)+r'}\\',r'\toprule',' & '.join(tex_escape(c) for c in df.columns)+r' \\',r'\midrule',r'\endfirsthead',r'\toprule',' & '.join(tex_escape(c) for c in df.columns)+r' \\',r'\midrule',r'\endhead']
    lines += [' & '.join(val(v) for v in row)+r' \\' for row in df.itertuples(index=False,name=None)]
    return '\n'.join(lines+[r'\bottomrule',r'\end{longtable}','% N/A denotes missing, not zero. See CSV for full precision.'])+'\n'
def ieee_table(df,title,note=''):
    headers={'ID':'Method','Width_m':'W (m)','Passed':'Pass','Executed':'Runs','PlanningTime_s':'Planning (s)','Length_m':'Length (m)','RMSLateral_m':'RMS lat. (m)','Worst_PlanClearanceLB_m':'Worst plan LB (m)','Worst_TrackClearanceLB_m':'Worst track LB (m)','EligibleS0Baselines':'Base N','InvalidS0Candidates':'Invalid base','OriginalSafe':'Safe','OriginalBelow015':'Below 0.15','OriginalCollision':'Collision','Recovered':'Geom. rec.','CompleteProcessRecovered':'Full rec.','MeanOffset_m_Mean':'Offset (m)','Hausdorff_est_m_Mean':'Hausdorff (m)','LengthDelta_m_Mean':'Length change (m)','MeanOffset_m_N':'Path N'}
    columns=''.join(r'p{0.58\textwidth}' if c=='Geometry (m)' else 'l' for c in df.columns)
    return '\n'.join([r'\begin{table*}[t]',r'\centering',r'\caption{'+tex_escape(title)+'}',r'\scriptsize',r'\resizebox{\textwidth}{!}{%',r'\begin{tabular}{'+columns+'}',r'\toprule',' & '.join(tex_escape(headers.get(c,c)) for c in df.columns)+r' \\',r'\midrule']+[' & '.join(val(v) for v in row)+r' \\' for row in df.itertuples(index=False,name=None)]+[r'\bottomrule',r'\end{tabular}}',r'\par\smallskip\raggedright '+tex_escape(note),r'\end{table*}',''])
def compact_latex(tables,out):
    note='Mean +/- sample SD (valid N). Missing values are N/A. Complete-process counts use all executed tasks. No pooled independent-sample significance is asserted.'
    for name,table in tables.items():
        (out/(name+'_full_supplement.tex')).write_text(latex_table(table,name.replace('_',' ')),encoding='utf8')
        if name.startswith('Table01'):
            z=table[['Map','Width_m','Type']].copy();z['Geometry (m)']=[r.Rectangles_xyxy if r.Rectangles_xyxy!='[]' else r.AddedSegments if r.AddedSegments!='[]' else 'No added obstacles' for _,r in table.iterrows()]
            text=ieee_table(z,'Frozen static-obstacle settings','Added historical geometries are endpoint segments [x1,y1,x2,y2]; new solid rectangles are [xmin,ymin,xmax,ymax]. Original boundaries and the 2.5 x 6.0 m slot are common and shown in the map overview. Full precision and all coordinates are retained in the CSV and frozen map JSON.')
        elif name.startswith('Table02'):
            rows=[]
            for key,g in table.groupby(['Map','ID'],observed=True,sort=False):
                r=dict(zip(['Map','Model'],key))
                for w in WIDTHS:
                    z=g[g.Width_m==w];d=dict(zip(z.OutcomeClass,z.Count));r[f'W={w:g} m']=f"{int(d.get('complete',0))}/{int(z.Count.sum())}; search={int(d.get('no_planning_path',0))}, budget={int(d.get('budget_exceeded',0))}, collision={int(d.get('observed_collision',0))}, other={int(z.Count.sum()-d.get('complete',0)-d.get('no_planning_path',0)-d.get('budget_exceeded',0)-d.get('observed_collision',0))}"
                rows.append(r)
            text=ieee_table(pd.DataFrame(rows),'Complete-process outcomes by map, model and width','Cells: passed/executed and mutually exclusive primary failure categories. Collision and budget flags are also retained separately in the raw data.')
        elif name.startswith(('Table06','Table07')):
            keys=['Map','ID','Width_m'] if 'ID' in table else ['Map','Width_m']
            if name.startswith('Table06'):
                cols=keys+['EligibleS0Baselines','InvalidS0Candidates','OriginalSafe','OriginalBelow015','OriginalCollision','Recovered','CompleteProcessRecovered','MeanOffset_m_Mean','Hausdorff_est_m_Mean','LengthDelta_m_Mean','MeanOffset_m_N']
            else:cols=keys+['ObservedTasks','FrontPressure_Mean','RearPressure_Mean','LeftPressure_Mean','RightPressure_Mean','wRisk_before_Mean','wRisk_after_Mean','bSafe_before_Mean','bSafe_after_Mean','QP_candidateAccepted_Mean']
            cols=[c for c in cols if c in table]
            text=''
            for w in WIDTHS:
                z=table[table.Width_m==w][cols] if 'Width_m' in table else table[cols]
                if len(z):text+=ieee_table(z,name.replace('_',' ')+f', W={w:g} m',note+' Full SD, medians and field-specific N are provided in the companion CSV/Excel tables.')
        elif name.startswith('Table08'):
            text=''
            for metric in ['CompleteProcess','PlanningTime_s','Length_m','RMSLateral_m']:
                z=table[table.Metric==metric];rows=[]
                for key,g in z.groupby(['Map','Width_m'],observed=True,sort=False):
                    r=dict(zip(['Map','Width (m)'],key))
                    for id in IDS[:-1]:
                        x=g[g.Comparator==id]
                        if len(x):
                            x=x.iloc[0];effect=x.get('PairedSuccessRiskDifference',np.nan) if metric=='CompleteProcess' else x.get('MeanDifference',np.nan)
                            r[id]=f"d={val(effect)}, pH={val(x.P_Holm)}, N={int(x.N)}"
                        else:r[id]='N/A'
                    rows.append(r)
                text+=ieee_table(pd.DataFrame(rows),'Paired comparisons: '+metric,'d is B00 minus comparator (success risk difference or continuous mean difference). pH uses the frozen full-family Holm correction. All secondary effects and sensitivity tests are in the full supplement.')
        else:text=ieee_table(table,name.replace('_',' '),note)
        (out/(name+'.tex')).write_text(text,encoding='utf8')
def summarize(df,keys):
    rows=[]
    for key,g in df.groupby(keys,sort=False,dropna=False,observed=True):
        if not isinstance(key,tuple):key=(key,)
        z=dict(zip(keys,key));z.update(Executed=len(g),Passed=int(g.FullPassed.sum()),Failed=int((~g.FullPassed).sum()))
        for flag in ['ProgramException','NativeTimedOut','PlanObservedCollision','TrackObservedCollision','NativePlanningSuccess','SpatialPassed','TimePassed','TrackingAttempted','TrackingPassed','PlanReserve017Certified','TrackPhysical015Certified']:
            z[flag+'_N']=int(g[flag].fillna(False).sum()) if flag in g else 0
        for metric in METRICS:
            eligible=g
            if metric in ['Length_m','GearSwitches','StationarySteeringSegments','PlanMaxStoredCurvature','PlanMaxMovingCurvatureRate'] and 'PlanStageAccepted' in g:eligible=g[g.PlanStageAccepted.fillna(False)]
            if metric=='Duration_s' and 'TimePassed' in g:eligible=g[g.TimePassed.fillna(False)]
            a=pd.to_numeric(eligible.get(metric,pd.Series(dtype=float)),errors='coerce').dropna()
            z.update({metric+'_N':len(a),metric+'_Mean':a.mean(),metric+'_SD':a.std(ddof=1),metric+'_Median':a.median(),metric+'_Min':a.min(),metric+'_Max':a.max()})
        rows.append(z)
    return pd.DataFrame(rows)
def formatted_table(summary,groupcols,metrics):
    out=summary[groupcols+['Passed','Executed']].copy()
    for m in metrics:
        out[m]=[('N/A (N=0)' if r[m+'_N']==0 else f"{r[m+'_Mean']:.4g} +/- "+('N/A' if pd.isna(r[m+'_SD']) else f"{r[m+'_SD']:.3g}")+f" (N={int(r[m+'_N'])})") for _,r in summary.iterrows()]
    for m in ['PlanClearanceLB_m','TrackClearanceLB_m']:
        out['Worst_'+m]=summary[m+'_Min']
    return out
def mechanisms(d,key):
    r=d.get('r',{});sup=r.get('supervisor',{});tr=r.get('transport',{});q=r.get('qp',{});out=dict(key)
    for i,n in enumerate(['Front','Left','Right','Rear']):out[n+'Pressure']=float(np.asarray(sup.get('pressures',np.full(4,np.nan))).ravel()[i]) if len(np.asarray(sup.get('pressures',[])).ravel())==4 else np.nan
    for name in ['wRisk','bSafe','kappaMax','etaMax','vMax']:
        for stage in ['before','after']:out[name+'_'+stage]=sup.get(stage,{}).get(name,np.nan)
        out[name+'_effective']=r.get('params',{}).get(name,np.nan)
    for name in ['normalized','polarized','transported']:
        x=np.asarray(tr.get(name,[])).ravel()
        for i in range(8):out[name+'_'+str(i+1)]=float(x[i]) if len(x)==8 else np.nan
    for name in ['candidateAccepted','solverSuccess','fallbackUsed','applicable']:
        out['QP_'+name]=q.get(name,np.nan)
    out['QP_Status']=str(q.get('status','not reached'))
    e=r.get('efsInfo',{});out['RuleCount']=e.get('ruleCount',np.nan);out['RuleUtilization']=e.get('utilization',np.nan)
    pred=e.get('prediction',{});weights=np.asarray(pred.get('weights',[])).ravel();out['PredictionRuleCount']=pred.get('ruleCount',np.nan);out['RuleNovelty']=pred.get('novelty',np.nan);out['MaxPredictionWeight']=float(weights.max()) if len(weights) else np.nan;out['NonzeroPredictionWeights_N']=int((weights>0).sum()) if len(weights) else np.nan
    raw=np.asarray(r.get('riskFeatureVector',[])).ravel()
    for i in range(8):out['raw_feature_'+str(i+1)]=float(raw[i]) if len(raw)==8 else np.nan
    return out
def path_csv(cases,folder):
    """All plotted spatial/time samples, preserving stage identity and missingness."""
    frames=[]
    for c in cases:
        for stage in ['Raw','NativeOptimized','NativeFinal','Accepted','Reference','Actual','TrackReference']:
            a=c[stage]
            if not len(a):continue
            data=dict(Map=c['Map'],ID=c['ID'],Width_m=c['Width_m'],Replicate=c['Replicate'],Stage=stage,Row=np.arange(1,len(a)+1))
            if stage in ['Reference','TrackReference']:
                for i,key in enumerate(['t_s','x_m','y_m','theta_rad','v_m_s','kappa_1_m','a_m_s2','jerk_m_s3','gear','s_m']):data[key]=a[:,i]
            elif stage=='Actual':
                for i,key in enumerate(['t_s','x_m','y_m','theta_rad','v_m_s','steer_rad','a_m_s2','native_lateral_error_m','native_heading_error_rad','native_position_error_m','native_longitudinal_error_m','reference_gear']):data[key]=a[:,i]
                data['kappa_1_m']=np.tan(a[:,5])/2.5
                ref=c['TrackReference']
                if len(ref)==len(a):data['lateral_error_m']=-np.sin(ref[:,3])*(a[:,1]-ref[:,1])+np.cos(ref[:,3])*(a[:,2]-ref[:,2]);data['heading_error_rad']=wrap(a[:,3]-ref[:,3]);data['position_error_m']=np.linalg.norm(a[:,1:3]-ref[:,1:3],axis=1)
            else:
                for i,key in enumerate(['x_m','y_m','theta_rad','gear','kappa_1_m'][:a.shape[1]]):data[key]=a[:,i]
            frames.append(pd.DataFrame(data))
        def qp_nodes(q,part='root'):
            if not isinstance(q,dict):return
            yield part,q
            children=q.get('segmentResults',[])
            if isinstance(children,dict):children=[children]
            for i,child in enumerate(children):yield from qp_nodes(child,part+f'.segment_{i+1}')
        for part,q in qp_nodes(c['Native'].get('qp',{})):
            meta=dict(Map=c['Map'],ID=c['ID'],Width_m=c['Width_m'],Replicate=c['Replicate'],Part=part)
            envelope=q.get('observedEnvelope',{})
            if envelope:
                p=np.asarray(envelope['path']);b=np.asarray(envelope['b']).ravel();n=len(p)
                data=dict(meta,Stage='QP_last_logged_envelope',Row=np.arange(1,n+1),x_m=p[:,0],y_m=p[:,1],theta_rad=p[:,2],NormalHalfWidth_m=(b[:4*n:4]+b[1:4*n:4])/2,TangentHalfWidth_m=(b[2:4*n:4]+b[3:4*n:4])/2,EnvelopeTrial=q.get('trials',np.nan),shrink=envelope['shrink'])
                frames.append(pd.DataFrame(data))
            if 'observedCandidate' in q:
                p=np.asarray(q['observedCandidate']);flags=np.asarray(q.get('exitFlags',[])).ravel();ok=np.flatnonzero(flags>0);trial=int(ok[-1]+1) if len(ok) else np.nan
                frames.append(pd.DataFrame(dict(meta,Stage='QP_latest_successful_solver_candidate',Row=np.arange(1,len(p)+1),x_m=p[:,0],y_m=p[:,1],theta_rad=p[:,2],gear=p[:,3],kappa_1_m=p[:,4],CandidateTrial=trial,EnvelopeTrial=q.get('trials',np.nan),CandidateAccepted=q.get('candidateAccepted',False))))
    if frames:pd.concat(frames,ignore_index=True).to_csv(folder/'data/Representative_Paths.csv',index=False,encoding='utf-8-sig',na_rep='NaN')
def severity(r):
    if r.get('ProgramException',False):return 'program_exception'
    if r.get('PlanObservedCollision',False) or r.get('TrackObservedCollision',False):return 'observed_collision'
    if r.get('NativeTimedOut',False):return 'budget_exceeded'
    if r.get('FullPassed',False):return 'complete'
    if not r.get('PlanAvailable',False):return 'no_planning_path'
    if not r.get('SpatialPassed',False):return 'spatial_rejection'
    if not r.get('TimePassed',False):return 'time_scaling_rejection'
    if not r.get('TrackingPassed',False):return 'tracking_rejection'
    return 'independent_acceptance_rejection'
def logged_work(r,id):
    e=r.get('extra',{});value=np.nan;scope='not available as a complete method count'
    if id=='B00' and 'expandedNodes' in r:return float(r['expandedNodes']),'B00 total pilot and replan expanded nodes'
    front=e.get('front',{})
    if isinstance(front,dict) and 'expandedNodes' in front:
        value=float(front['expandedNodes'])
        if front.get('direction','')=='forward' and isinstance(front.get('reverseSearch'),dict):value+=float(front['reverseSearch'].get('expandedNodes',0))
        return value,'Reference initialization expanded nodes only; not total optimizer work'
    if id=='B04' and isinstance(e.get('analyticFallback'),dict) and 'expandedNodes' in e['analyticFallback']:return float(e['analyticFallback']['expandedNodes']),'Accepted analytic initialization expanded nodes; earlier failed initializations not fully logged'
    if id=='B03':
        seed=e.get('seedSearch',{});initial=seed.get('initialSearch',{})
        if 'expandedNodes' in initial:
            value=float(initial['expandedNodes']);h=np.asarray(seed.get('history',[]))
            if h.ndim==2 and h.shape[1]>=5:value+=float(h[:,4].sum())
            return value,'Logged anytime initialization and trust-region search components; earlier overwritten attempts unavailable'
    if id=='B07' and isinstance(e.get('search'),dict) and 'nodeCount' in e['search']:return float(e['search']['nodeCount']),'RRT tree nodes, not lattice expanded nodes'
    if id=='B13' and 'collisionPoseQueries' in e:return float(e['collisionPoseQueries']),'Enhanced target-tree collision-pose queries; not expanded-node count'
    return value,scope
def augment_counterfactuals(response,df,paths,certs,maps):
    """A baseline counterfactual exists even when replanning returned no path."""
    lookup={(str(r.Map),str(r.ID),float(r.Width_m),int(r.Replicate)):r for _,r in df.iterrows()}
    def available_certificate(q,obs,boxes,existing=None):
        if existing:
            lb=existing.get('LB');ub=existing.get('UB')
            if lb is not None and ub is not None and np.isfinite(lb) and np.isfinite(ub) and (lb>=.15 or ub<.15):
                return dict(existing,ThresholdCertified=lb>=.15,Status='collision' if ub==0 else 'below_threshold' if ub<.15 else 'certified')
        return certificate(q,obs,boxes,.15)
    for index,r in response.iterrows():
        key=(str(r.Map),str(r.ID),float(r.Width_m),int(r.Replicate));bk=('S0',key[1],key[2],key[3]);base=paths.get(bk,np.empty((0,0)));actual=paths.get(key,np.empty((0,0)))
        md=next(m for m in maps if m['Map']==key[0] and m['Width_m']==key[2]);obs=np.asarray(md['obstacles']);added=obs[6:];boxes=np.asarray(md['NewRectangles']).reshape(-1,4)
        cf=certificate(base,obs,boxes,.15);ca=certificate(base,added,boxes,.15)
        n=available_certificate(actual,obs,boxes,certs.get(key,{}).get('Plan'));a=available_certificate(actual,added,boxes,certs.get(key,{}).get('AddedPlan'))
        constrained=bool(np.isfinite(cf['UB']) and cf['UB']<.15);eligible=bool(len(base) and bk in lookup and truthvalue(lookup[bk].PlanStageAccepted));candidate_recovered=constrained and n['ThresholdCertified'];recovered=eligible and candidate_recovered
        response.loc[index,'CounterfactualAvailable']=bool(len(base));response.loc[index,'EligibleS0Baseline']=eligible;response.loc[index,'NewPathAvailable']=bool(len(actual));response.loc[index,'NewFullPassed']=bool(lookup[key].FullPassed)
        for name,value in dict(CounterfactualFullLB_m=cf['LB'],CounterfactualFullUB_m=cf['UB'],CounterfactualAddedLB_m=ca['LB'],CounterfactualAddedUB_m=ca['UB'],CounterfactualStatus=cf['Status'],CounterfactualAddedStatus=ca['Status'],ActualFullLB_m=n['LB'],ActualFullUB_m=n['UB'],ActualAddedLB_m=a['LB'],ActualAddedUB_m=a['UB'],ActualFullStatus=n['Status'],FullClearanceRecovery_m=n['LB']-cf['LB'],AddedClearanceRecovery_m=a['LB']-ca['LB'],CandidateClearanceRecovered=candidate_recovered,SafetyRecovered=recovered,PlanningRecovery=bool(recovered and truthvalue(lookup[key].PlanStageAccepted)),CompleteProcessRecovery=bool(recovered and truthvalue(lookup[key].FullPassed)),RecoveryStatus='missing_baseline' if not len(base) else 'invalid_S0_baseline' if not eligible else 'recovered' if recovered else 'unrecovered' if constrained and len(actual) else 'unrecovered_missing_new_path' if constrained else 'original_safe' if cf['ThresholdCertified'] else 'uncertain').items():response.loc[index,name]=value
        if key in lookup and bk in lookup:
            response.loc[index,'PlanningTimeDelta_s']=lookup[key].PlanningTime_s-lookup[bk].PlanningTime_s
            response.loc[index,'RMSLateralDelta_m']=lookup[key].RMSLateral_m-lookup[bk].RMSLateral_m
            response.loc[index,'ReferenceDurationDelta_s']=lookup[key].get('Duration_s',np.nan)-lookup[bk].get('Duration_s',np.nan)
            response.loc[index,'StationarySteeringDelta']=lookup[key].get('StationarySteeringSegments',np.nan)-lookup[bk].get('StationarySteeringSegments',np.nan)
    return response
def map_contrasts(df,phase):
    rows=[];metrics=['PlanningTime_s','Length_m','RMSLateral_m','PlanClearanceLB_m','TrackClearanceLB_m','GearSwitches','Duration_s']
    for id in IDS:
        for mapid in MAPS[1:]:
            for w in WIDTHS:
                a=df[(df.ID==id)&(df.Map==mapid)&(df.Width_m==w)];b=df[(df.ID==id)&(df.Map=='S0')&(df.Width_m==w)];p=a.merge(b,on='Replicate',suffixes=('_Map','_S0'),validate='one_to_one');n=len(p)
                wins=int((p.FullPassed_Map&~p.FullPassed_S0).sum()) if n else 0;losses=int((~p.FullPassed_Map&p.FullPassed_S0).sum()) if n else 0
                prob=float(binomtest(wins,wins+losses,.5).pvalue) if wins+losses else 1. if n else np.nan
                rows.append(dict(Phase=phase,ID=id,Map=mapid,Width_m=w,Metric='CompleteProcess',N=n,Effect=(wins-losses)/n if n else np.nan,P=prob,FamilySize=84,Family='Map paired binary',Sign='new map minus paired S0'))
                for metric in metrics:
                    q=p if metric=='PlanningTime_s' else p[p.FullPassed_Map&p.FullPassed_S0] if n else p
                    e=paired_effect(q[metric+'_Map'],q[metric+'_S0']) if n else paired_effect([],[])
                    rows.append(dict(Phase=phase,ID=id,Map=mapid,Width_m=w,Metric=metric,Effect=e['MeanDifference'],FamilySize=588,Family='Map paired continuous',Sign='new map minus paired S0',**e))
    for family in ['Map paired binary','Map paired continuous']:
        a=[r for r in rows if r['Family']==family];adj=holm([r['P'] for r in a],a[0]['FamilySize'])
        for r,p in zip(a,adj):r['P_Holm']=p;r['Interpretation']='pilot exploratory' if phase=='pilot' else 'prespecified map contrast; no pooling across reused perturbations'
        if family=='Map paired continuous':
            for r,p in zip(a,holm([r['WilcoxonSensitivityP'] for r in a],588)):r['WilcoxonSensitivityP_Holm']=p
    return pd.DataFrame(rows)

def build(phase):
    batch=R/('Stage2_'+phase.title());target=R/('DMU_EFS_Park_Static_Obstacle_Final_Figures' if phase=='formal' else 'Pilot_Publication')
    target.mkdir(exist_ok=True)
    maps=json.loads((R/'protocol/Active_Maps.json').read_text(encoding='utf8'))
    if not (batch/'All_Results.csv').exists():raise RuntimeError('No audited actual observations; no experiment plots generated.')
    df=pd.read_csv(batch/'All_Results.csv');assert (df.Origin=='NEW_EXECUTION').all()
    df['OutcomeClass']=df.apply(lambda r:severity(r.to_dict()),axis=1)
    df['ID']=pd.Categorical(df.ID,IDS,ordered=True);df['Map']=pd.Categorical(df.Map,MAPS,ordered=True);df=df.sort_values(['Map','Width_m','Replicate','ID'])
    summary=summarize(df,['Map','ID','Width_m']);overall=summarize(df,['ID'])
    response=pd.read_csv(batch/'Paired_Responses_vs_S0.csv')
    if len(response):
        response=response.merge(df[['Map','ID','Width_m','Replicate','PlanStageAccepted','TrackAvailable']],on=['Map','ID','Width_m','Replicate'],how='left',validate='one_to_one')
        baseline=df[df.Map=='S0'][['ID','Width_m','Replicate','PlanStageAccepted']].rename(columns={'PlanStageAccepted':'S0PlanStageAccepted'})
        response=response.merge(baseline,on=['ID','Width_m','Replicate'],how='left',validate='many_to_one')
        response['AcceptedPair']=response.PlanStageAccepted.fillna(False)&response.S0PlanStageAccepted.fillna(False)
    provenance=[];cases=[];mech=[];paths={};certs={}
    for index,r in df.iterrows():
        folder=batch/'runs'/str(r.Map)/str(r.ID)/f'width_{r.Width_m:.1f}m'/f'rep_{int(r.Replicate):03d}'
        if not (folder/'result.mat').exists():continue
        record=dict(Map=str(r.Map),ID=str(r.ID),Width_m=float(r.Width_m),Replicate=int(r.Replicate))
        d=loadmat(folder/'result.mat',simplify_cells=True);native=d.get('r',{});extra=native.get('extra',{})
        key=(str(r.Map),str(r.ID),float(r.Width_m),int(r.Replicate));paths[key]=arr(d.get('physical',[]))
        audit=json.loads((folder/'audit.json').read_text(encoding='utf8')) if (folder/'audit.json').exists() else {};certs[key]=audit.get('Certificates',{})
        value,scope=logged_work(native,str(r.ID));df.loc[index,'LoggedSearchWork']=value;df.loc[index,'SearchWorkScope']=scope
        if r.ID in ['B05','B08'] and 'evaluations' in extra.get('evolution',{}):df.loc[index,'ObjectiveEvaluations']=extra['evolution']['evaluations'];df.loc[index,'ObjectiveEvaluationScope']='evolution optimizer fitness calls only'
        df.loc[index,'ComparableEndToEndCompute_s']=r.PlanningTime_s+r.CorePublicEvaluationTime_s+r.IndependentAuditTime_s
        df.loc[index,'NativePlanningAndPublicFullPassed']=bool(truthvalue(r.NativePlanningSuccess) and truthvalue(r.FullPassed))
        df.loc[index,'NativeReportedSuccess']=native.get('success',np.nan)
        if r.ID=='B00':
            nt=native.get('tracking',{});nr=native.get('trajectory',{});attempted=isinstance(nt,dict) and len(arr(nt.get('samples',[])))>0
            df.loc[index,'NativeTrackingAttempted']=attempted;df.loc[index,'NativeTrackingReportedSuccess']=native.get('trackingSuccess',np.nan) if attempted else np.nan
            df.loc[index,'NativeTimingGenerated']=isinstance(nr,dict) and len(arr(nr.get('samples',[])))>0
            for field in ['limitsOK','cuspStopOK','stationaryStopOK']:df.loc[index,'NativeTime_'+field]=nr.get(field,np.nan) if isinstance(nr,dict) else np.nan
        else:
            for source,target_field in [('nativeTrackingAttempted','NativeTrackingAttempted'),('nativeTrackingPassed','NativeTrackingReportedSuccess'),('nativeTimingGenerated','NativeTimingGenerated'),('nativeTimingPassed','NativeTimingReportedPassed')]:df.loc[index,target_field]=extra.get(source,np.nan)
        provenance.append(dict(**record,File=(folder/'result.mat').relative_to(R).as_posix(),SHA256=sha(folder/'result.mat')))
        if r.ID=='B00' or r.Replicate==1:
            if r.ID=='B00':mech.append(mechanisms(d,record))
            if r.Replicate==1:
                md=dict(next(x for x in maps if x['Map']==r.Map and x['Width_m']==r.Width_m));md['qStart']=np.asarray(d['sc']['qStart']);md['qGoal']=np.asarray(d['sc']['qGoal'])
                case=dict(record,MapDef=md,Metrics=df.loc[index].to_dict(),Certificates=audit.get('Certificates',{}),Raw=arr(d.get('nativeRaw',[])),NativeOptimized=arr(d.get('nativeOptimized',[])),NativeFinal=arr(d.get('nativeFinal',[])),Accepted=arr(d.get('physical',[])),Reference=arr(d.get('tr',{}).get('samples',[])),Actual=arr(d.get('tracking',{}).get('samples',[])),TrackReference=arr(d.get('tracking',{}).get('reference',[])),Native=d.get('r',{}),ValidationCfg=d.get('validCfg',{}))
                cases.append(case)
    mf=pd.DataFrame(mech)
    shared_plot_bounds=plot_bounds(cases,maps)
    response=augment_counterfactuals(response,df,paths,certs,maps)
    response['ID']=pd.Categorical(response.ID,IDS,ordered=True);response['Map']=pd.Categorical(response.Map,MAPS,ordered=True);response=response.sort_values(['Map','ID','Width_m','Replicate'])
    if len(mf):mf['Map']=pd.Categorical(mf.Map,MAPS,ordered=True);mf=mf.sort_values(['Map','Width_m','Replicate'])
    summary=summarize(df,['Map','ID','Width_m']);overall=summarize(df,['ID'])
    tabledir=R/'tables'/phase;tabledir.mkdir(parents=True,exist_ok=True)
    if 'RecordReuse' in df:
        # Preserve timing provenance rather than hiding process/JIT chronology.
        timing_sources=df.groupby(['Map','ID','Width_m','RecordReuse'],observed=True,sort=False).PlanningTime_s.agg(N='count',Mean='mean',SD='std',Median='median',Min='min',Max='max').reset_index()
        timing_sources.to_csv(tabledir/'Timing_By_Record_Source.csv',index=False,encoding='utf-8-sig')
    native_stages=[]
    for key,g in df.groupby(['Map','ID','Width_m'],observed=True,sort=False):
        attempted=g.NativeTrackingAttempted.map(truthvalue) if 'NativeTrackingAttempted' in g else pd.Series(False,index=g.index)
        passed=g.NativeTrackingReportedSuccess.map(truthvalue) if 'NativeTrackingReportedSuccess' in g else pd.Series(False,index=g.index)
        native_stages.append(dict(zip(['Map','ID','Width_m'],key))|dict(Executed=len(g),NativePlanningPassed=int(g.NativePlanningSuccess.sum()),NativeControlAttempted=int(attempted.sum()),NativeControlPassedAmongAttempted=int((attempted&passed).sum()),NativeControlStatusAvailable=int(g.NativeTrackingAttempted.notna().sum()),CommonTrackingAttempted=int(g.TrackingAttempted.sum()),CommonTrackingPassed=int(g.TrackingPassed.sum()),CommonFullPassed=int(g.FullPassed.sum())))
    pd.DataFrame(native_stages).to_csv(tabledir/'Native_And_Common_Stage_Summary.csv',index=False,encoding='utf-8-sig')
    settings=[]
    for m in maps:
        settings.append(dict(Map=m['Map'],Width_m=m['Width_m'],Type='standard' if m['Map']=='S0' else 'historical segments' if m['Map'] in ['S1','S2'] else 'solid rectangle',AddedSegments=json.dumps(m['HistoricalAdded']),Rectangles_xyxy=json.dumps(m['NewRectangles']),SlotWidth_m=2.5,SlotLength_m=6))
    outcomes=df.groupby(['Map','ID','Width_m','OutcomeClass'],observed=True).size().rename('Count').reset_index()
    perf=['PlanningTime_s','Length_m','RMSLateral_m']
    rs=[]
    for key,g in response.groupby(['Map','ID','Width_m'],observed=True):
        valid=g[g.EligibleS0Baseline.fillna(False).astype(bool)]
        z=dict(zip(['Map','ID','Width_m'],key));z.update(PairedAvailable=int(g.PairedAvailable.fillna(False).sum()),CounterfactualAvailable=int(g.CounterfactualAvailable.fillna(False).sum()),EligibleS0Baselines=len(valid),InvalidS0Candidates=int((g.RecoveryStatus=='invalid_S0_baseline').sum()),OriginalSafe=int((valid.CounterfactualStatus=='certified').sum()),OriginalBelow015=int((valid.CounterfactualStatus=='below_threshold').sum()),OriginalCollision=int((valid.CounterfactualStatus=='collision').sum()),Recovered=int(valid.SafetyRecovered.fillna(False).sum()),PlanningRecovered=int(valid.PlanningRecovery.fillna(False).sum()),CompleteProcessRecovered=int(valid.CompleteProcessRecovery.fillna(False).sum()),Unrecovered=int(valid.RecoveryStatus.str.startswith('unrecovered').sum()),Missing=int(g.RecoveryStatus.str.startswith('missing').sum()),NewPathMissing=int((~g.NewPathAvailable.fillna(False).astype(bool)).sum()))
        for name in ['MeanOffset_m','MaxOffset_m','Hausdorff_est_m','LengthDelta_m','GearSwitchDelta','RMSLateralDelta_m','PlanningTimeDelta_s']:
            eligible=g[g.AcceptedPair] if name!='PlanningTimeDelta_s' else g
            v=pd.to_numeric(eligible.get(name,pd.Series(dtype=float)),errors='coerce').dropna();z.update({name+'_N':len(v),name+'_Mean':v.mean(),name+'_SD':v.std(ddof=1),name+'_Median':v.median()})
        rs.append(z)
    mechanism_summary=[]
    if len(mf):
        for key,g in mf.groupby(['Map','Width_m'],observed=True):
            z=dict(zip(['Map','Width_m'],key));z['ObservedTasks']=len(g)
            for name in mf.columns:
                if name in ['Map','ID','Width_m','Replicate','QP_Status']:continue
                v=pd.to_numeric(g[name],errors='coerce').dropna();z.update({name+'_N':len(v),name+'_Mean':v.mean(),name+'_SD':v.std(ddof=1),name+'_Median':v.median(),name+'_Min':v.min(),name+'_Max':v.max()})
            mechanism_summary.append(z)
    primary=pd.read_csv(batch/'Paired_Success_Effects_Tests.csv');primary['Metric']='CompleteProcess';primary['Family']='primary exact McNemar'
    secondary=pd.read_csv(batch/'Paired_Continuous_Effects_Tests.csv');secondary['Family']='secondary paired continuous'
    maptests=map_contrasts(df,phase);maptests.to_csv(tabledir/'Map_Paired_Comparisons.csv',index=False,encoding='utf-8-sig');(tabledir/'Map_Paired_Comparisons.tex').write_text(latex_table(maptests,'Within-model paired new-map versus S0 comparisons'),encoding='utf8')
    tables={
        'Table01_Static_Obstacle_Settings':pd.DataFrame(settings),
        'Table02_Complete_Process_Outcomes':outcomes,
        'Table03_Overall_Performance':formatted_table(overall,['ID'],perf),
        'Table04_N1_Comparison':formatted_table(summary[summary.Map=='N1'],['ID','Width_m'],perf),
        'Table05_N2_Comparison':formatted_table(summary[summary.Map=='N2'],['ID','Width_m'],perf),
        'Table06_Obstacle_Path_Response':pd.DataFrame(rs),
        'Table07_Risk_Adaptation':pd.DataFrame(mechanism_summary),
        'Table08_Statistical_Comparison':pd.concat([primary,secondary],ignore_index=True)}
    for name,table in tables.items():
        table.to_csv(tabledir/(name+'.csv'),index=False,encoding='utf-8-sig');(tabledir/(name+'.tex')).write_text(latex_table(table,name.replace('_',' ')),encoding='utf8')
    compact_latex(tables,tabledir)
    summary.to_csv(tabledir/'Full_Metric_Summary.csv',index=False,encoding='utf-8-sig');df.to_csv(tabledir/'All_Observed_Results.csv',index=False,encoding='utf-8-sig');mf.to_csv(tabledir/'Internal_Mechanisms.csv',index=False,encoding='utf-8-sig')
    response.to_csv(tabledir/'All_Paired_Path_Responses.csv',index=False,encoding='utf-8-sig')
    for filename in ['Paired_Continuous_Effects_Tests.csv','Paired_Success_Effects_Tests.csv']:shutil.copy2(batch/filename,tabledir/filename)
    # Explicitly account for every unexecuted matrix row; never include as failure.
    matrix=pd.read_csv(R/'protocol'/('Pilot_Matrix.csv' if phase=='pilot' else 'Formal_Matrix.csv'))
    for m in maps:
        initial=matrix[(matrix.Map==m['Map'])&(matrix.Width_m==m['Width_m'])&(matrix.Replicate==1)]
        if len(initial):
            t=initial.iloc[0];m['qStart']=[t.StartX,t.StartY,t.StartTheta];m['qGoal']=[t.GoalX,t.GoalY,t.GoalTheta]
    seen=set(zip(df.Map.astype(str),df.ID.astype(str),df.Width_m,df.Replicate));missing=matrix[[tuple(x) not in seen for x in matrix[['Map','ID','Width_m','Replicate']].itertuples(index=False,name=None)]]
    missing.to_csv(tabledir/'Unexecuted_Tasks.csv',index=False,encoding='utf-8-sig')
    continuous=pd.read_csv(batch/'Paired_Continuous_Effects_Tests.csv');dumps(tabledir/'workbook_payload.json',{**{name:json_clean(t.to_dict(orient='records')) for name,t in tables.items()},'Map_Paired_Comparisons':json_clean(maptests.to_dict(orient='records'))})
    omissions=[];availability=[]
    for num,name in enumerate(NAMES,1):
        fullname=f'Fig{num:02d}_'+name;folder=target/fullname;folder.mkdir(exist_ok=True);(folder/'helpers').mkdir(exist_ok=True);(folder/'data').mkdir(exist_ok=True)
        selected=cases
        if num in [3,4,12,17]:selected=[c for c in cases if c['Map'] in (['N1'] if num==3 else ['N2'] if num==4 else ['N1','N2'])]
        if num in [2,15,16,17]:selected=[c for c in selected if c['ID']=='B00']
        if num==15:selected=[c for c in selected if c['Map'] in ['S0','N1','N2']]
        if num in [15,16,17]:selected=[c for c in selected if c['Width_m']==5.5]
        if num not in [2,3,4,5,12,15,16,17]:selected=[]
        if num in [15,16] and not any('transport' in c['Native'] for c in selected):
            omissions.append(dict(Figure=fullname,Reason='No actual representative task reached the risk/transport/supervisor stage'))
            (folder/'README.txt').write_text('NOT GENERATED: no actual representative task reached the required internal mechanism. No substitute trial selected.\n',encoding='utf8');continue
        if num==17 and not any('observedEnvelope' in str(c['Native'].get('qp',{})) for c in selected):
            omissions.append(dict(Figure=fullname,Reason='No actual representative task saved a QP proposal envelope'))
            (folder/'README.txt').write_text('NOT GENERATED: no logged QP proposal envelope for representative repeat 1.\n',encoding='utf8');continue
        # Do not reserialize unused baseline backend/solver objects. The complete
        # original native structures remain in each result.mat. Standalone plots
        # need numeric stage arrays and only the actually drawn B00 telemetry.
        plotted=[]
        for c in selected:
            item={k:v for k,v in c.items() if k not in ['Native','ValidationCfg']}
            item['Native']={k:c['Native'][k] for k in ['riskFeatureVector','transport','supervisor','params','efsInfo','qp'] if k in c['Native']} if num in [15,16,17] else {}
            plotted.append(clean_mat(item))
        payload=dict(Cases=cell(plotted),Maps=cell(clean_mat(m) for m in maps),Models=cell(IDS),Labels=cell(LABELS),Vehicle=clean_mat(dict(V,length=4.455)),PlotBounds=shared_plot_bounds,FigureNumber=num,FigureName=fullname,Phase=phase,RepresentativeRepeat=1,ExpectedTasks=len(matrix),ExecutedTasks=len(df),CompleteBatch=len(missing)==0)
        savemat(folder/(fullname+'_data.mat'),payload,do_compression=True,long_field_names=True)
        df.to_csv(folder/(fullname+'_data.csv'),index=False,encoding='utf-8-sig');response.to_csv(folder/'data/Responses.csv',index=False,encoding='utf-8-sig');mf.to_csv(folder/'data/Mechanisms.csv',index=False,encoding='utf-8-sig');summary.to_csv(folder/'data/Summary.csv',index=False,encoding='utf-8-sig')
        path_csv(selected,folder)
        shutil.copy2(R/'publication/render_final_figure.m',folder/'helpers/render_final_figure.m')
        (folder/('plot_'+fullname+'.m')).write_text("function plot_"+fullname+"\nroot=fileparts(mfilename('fullpath'));addpath(fullfile(root,'helpers'));render_final_figure(root);\nend\n",encoding='utf8')
        caption=name.replace('_',' ')+'. '+('Formal experiments' if phase=='formal' else 'Pilot experiments reported separately')+f'; {len(df)}/{len(matrix)} tasks executed. Representative paired repeat 1 is fixed across methods; failed tasks are retained. Continuous body clearance is evaluated independently from QP proposal envelopes.'
        if num in [3,4,5,6,7,8,9,10,11,12,13,14,18]:caption+=' Model order is B03 (PSRO), B08 (CCDDE-IMCTAs), and B00 (DMU-EFS-Park).'
        if num==7:caption+=' Search-work counters retain method-specific scopes and are not interchangeable total-work measures; definitions and valid N are included in the data.'
        if num==9:caption+=' Within each model, left/center/right offsets and circle/square/upright-triangle markers identify 4.5/5.5/6.5 m. Black inverted triangles show configuration-wise worst lower bounds. Dashed lines denote 0.15 m; dotted planning lines denote 0.17 m.'
        if num==13:caption+=' Execution times refer to the common frozen time scaler; native supervised timing remains separately saved and is not conflated with common replay.'
        if num==18:caption+=' Primary recovery contrasts require a planning-accepted S0 baseline. Invalid or missing S0 baselines remain in the data and counts. New-map failures with valid baselines are retained; an x marks an available counterfactual with no new path.'
        (folder/'figure_caption.tex').write_text(r'\begin{figure*}[t]'+'\n'+r'\centering'+'\n'+r'\includegraphics[width=\textwidth]{'+fullname+'/'+fullname+'.pdf}'+'\n'+r'\caption{'+tex_escape(caption)+'}'+'\n'+r'\label{fig:'+fullname+'}\n'+r'\end{figure*}'+'\n',encoding='utf8')
        (folder/'README.txt').write_text('Run plot_'+fullname+'.m from any working directory. All required data and helpers are local.\n'+caption+'\nMissing values remain NaN; no best-repeat substitution. The MAT file stores actual native and public stages. Source IDs and hashes are in data_source.json.\n',encoding='utf8')
        if num==17:
            with (folder/'README.txt').open('a',encoding='utf8') as f:f.write('QP snapshots are per segment: latest logged envelope and latest successful-solver candidate. Their trial indices are recorded separately; failed later solver trials may leave an earlier candidate. No assumption of matching trial or continuous safety is made. Accepted candidates necessarily belong to their final accepted trial.\n')
        if num==15:dumps(folder/'data/Risk_Feature_Definitions.json',dict(Order=['d_min','mu_d','kappa_max_abs','kappa_s_max_abs','N_g','e_b','W','N_e'],Meanings=['minimum sampled complete-body clearance on pilot path (m)','mean sampled complete-body clearance on pilot path (m)','maximum absolute stored curvature (1/m)','maximum moving curvature spatial rate (1/m^2)','gear changes','bridge error (m)','aisle width (m)','expanded search nodes'],NativeSource='runtime/main_model/+dmu/riskFeatures.m',Normalization='Native logged bounded normalization; node feature uses log1p before normalization',NoInventedFeatures=True))
        dumps(folder/'data_source.json',dict(Origin='NEW_EXECUTION',Phase=phase,FreezeSHA256=sha(R/'protocol/FREEZE.json'),Observed=len(df),Planned=len(matrix),RepresentativeRepeat=1,Sources=provenance,CSVSourceSHA256=sha(batch/'All_Results.csv')))
        availability.append(fullname)
    dumps(target/'Figure_Availability.json',dict(GeneratedInputs=availability,NotGenerated=omissions,Phase=phase,Executed=len(df),Expected=len(matrix)))
    dumps(tabledir/'Export_QA.json',dict(Observed=len(df),Expected=len(matrix),Unexecuted=len(missing),AllOriginNew=True,AllFailuresRetained=True,MechanismRecords=len(mf),RepresentativeRepeat=1,NoHistoricalPooling=True))
    paper(tabledir,df,response,phase,len(matrix))
    from verify_statistics_independent import verify
    verify(phase)
    print(json.dumps(dict(phase=phase,observed=len(df),planned=len(matrix),figureInputs=len(availability),omitted=omissions)))
def paper(out,df,response,phase,expected):
    counts=df.groupby('ID',observed=True).FullPassed.agg(['sum','count']);parts=[]
    for id in IDS:
        if id in counts.index:parts.append(f'{LABELS[IDS.index(id)]}: {int(counts.loc[id,"sum"])}/{int(counts.loc[id,"count"])}')
    recovered=int(response.SafetyRecovered.fillna(False).sum()) if 'SafetyRecovered' in response else 0
    s=r'''\subsection{Parking Performance in Static-Obstacle Environments}
\label{sec:static_obstacles}
The frozen scenarios comprise the standard environment (S0), the historical
selective-interference maps (S1 and S2), and the solid rectangular entry-turning
and lateral-maneuver obstacles (N1 and N2). The slot is $2.5\times6.0$ m and
the aisle widths are $4.5$, $5.5$, and $6.5$ m. Obstacle coordinates were fixed
before the new outcomes. S3/S4 remain historical and N3 is excluded.
The two frozen baseline programs are disclosed mechanism adaptations with
retained reproduction limitations. Results refer to these implementations
and are not claimed to reproduce all original-paper algorithms exactly.
The vehicle length, width and wheelbase are $4.455$, $1.916$, and $2.5$ m.
The physical safety clearance is $0.15$ m; planning requires a certified
lower bound of $0.17$ m, including the $0.02$ m reserve. The nominal native
planning budget is $120$ s with the frozen $1$ s accounting grace.
Filled-body/filled-rectangle collisions include containment. Line-obstacle
regressions were checked independently before new planning.

Paired initial offsets were generated before evaluation within $\pm0.2$ m,
$\pm0.1$ m, and $\pm2$ degrees. Models and maps share the same perturbation
for each paired index. The deterministic comparator B03 is evaluated as different initial
conditions rather than identical deterministic repetitions. Pilot and formal
observations are kept separate. All attempted tasks, including budget and
safety failures, enter the complete-process denominator. Continuous metrics
use their actual stage-specific valid sample sizes, and unavailable values
are not replaced with zero. Native planning, native control and common
physical adaptation/replay remain distinct stages.

'''
    s+=f'This {phase} export contains {len(df)} actual tasks out of {expected} planned tasks. '
    s+='The two comparators were selected by full-process success in the separate 189-case seven-model pilot (B08 27/27; B03 26/27), not by formal rankings. Completed identical-input records from the superseded scope were retained without rerunning; their original timings and per-record provenance remain available. Only the execution population changed; native mechanisms, hyperparameters, maps and safety checks did not. Conservative original multiplicity families (90/630 and 84/588) remain in force despite fewer reported contrasts. '
    s+='Observed complete-process counts are '+tex_escape('; '.join(parts))+'.\n\n'
    s+=f'Paired S0 counterfactual analysis identifies {recovered} observed clearance-recovery tasks. '
    s+=r'''These comparisons use the complete vehicle body against the added geometry.
Normalized-arc path offsets and bidirectional Hausdorff distances measure
geometric response, not lateral tracking error. A safe original trajectory
may remain geometrically unchanged. Path changes with stable tracking error
also constitute valid responses. Candidate paths from failed tasks are
labeled as candidates and do not enter accepted-path quality averages.

Safety assessment reports both sampled distances and conservative continuous
lower bounds for planned and actual tracked poses. The worst observed lower
bound is reported alongside means. Uncertified intervals are distinguished
from observed collisions. Reference time scaling and the shared closed-loop
replay do not establish native-controller success for all baselines.

Paired binary comparisons use exact McNemar tests. Prespecified continuous
comparisons use exact sign tests, paired differences, effect sizes and Holm
correction, with separately corrected Wilcoxon sensitivity results. Quality
comparisons use both-complete paired observations. Reused perturbations
across maps or widths are not pooled as independent inferential samples.
The internal risk transport, directional supervision and QP outputs are
reported only where actual logs exist. Parameter changes do not alone
establish module benefit. QP proposal envelopes are not continuous safety
certificates. These are static-obstacle simulation results and do not
constitute dynamic-obstacle or real-vehicle safety evidence.
'''
    s=s.replace('Candidate paths from failed tasks are\nlabeled as candidates and do not enter accepted-path quality averages.','Paths rejected by planning safety or kinematics are labeled as candidates and do not enter accepted-path quality averages. A budget-failed task can still contribute to a spatially accepted-path summary with its stated valid N; paired quality tests require both complete processes.')
    s+='\n'+r'\paragraph{Observed interference and replanning.}'+'\n'
    if len(response):
        eligible=response[response.EligibleS0Baseline.fillna(False).astype(bool)];valid=len(eligible);collisions=int((eligible.CounterfactualStatus=='collision').sum());insufficient=int((eligible.CounterfactualStatus=='below_threshold').sum());safe=int((eligible.CounterfactualStatus=='certified').sum())
        s+=f'Among {valid} counterfactuals with a planning-accepted S0 baseline, {collisions} intersected a solid obstacle or boundary, {insufficient} had clearance below 0.15 m without a detected intersection, and {safe} remained certified safe. '
        s+='A new-map planning failure does not remove its available S0 counterfactual from this classification.\n'
        for id in IDS:
            g=eligible[eligible.ID==id];constrained=g[g.CounterfactualStatus.isin(['collision','below_threshold'])]
            s+=tex_escape(LABELS[IDS.index(id)])+f' encountered {len(constrained)} constrained baseline paths, recovered the 0.15 m geometric clearance in {int(constrained.SafetyRecovered.fillna(False).sum())}, passed planning acceptance in {int(constrained.PlanningRecovery.fillna(False).sum())}, and completed the entire common evaluation process in {int(constrained.CompleteProcessRecovery.fillna(False).sum())}. '
        s+='\n'
        for w in WIDTHS:
            g=eligible[(eligible.ID=='B00')&(eligible.Map=='N2')&(eligible.Width_m==w)];constrained=g[g.CounterfactualStatus.isin(['collision','below_threshold'])];a=pd.to_numeric(g.loc[g.AcceptedPair,'MeanOffset_m'],errors='coerce').dropna()
            offset='unavailable' if not len(a) else f'{a.mean():.4g} m over {len(a)} accepted path pairs'
            s+=f'For DMU-EFS-Park in N2 at {w:g} m, {len(constrained)} paired baseline paths were constrained and {int(constrained.CompleteProcessRecovery.fillna(False).sum())} corresponding tasks completed the entire process. The mean geometric path response was {offset}. '
    s+='\n'+r'\paragraph{Safety and tracking.}'+'\n'
    def summary_value(a,scale=1):
        a=pd.to_numeric(a,errors='coerce').dropna()*scale
        return 'unavailable (N=0)' if not len(a) else f'mean {a.mean():.4g}, median {a.median():.4g}, valid N={len(a)}'
    for id in IDS:
        g=df[df.ID==id];p=pd.to_numeric(g.PlanClearanceLB_m,errors='coerce').dropna();t=pd.to_numeric(g.TrackClearanceLB_m,errors='coerce').dropna()
        pl='N/A' if not len(p) else f'{p.min():.6g}';tl='N/A' if not len(t) else f'{t.min():.6g}'
        s+=tex_escape(LABELS[IDS.index(id)])+f' had worst available planned and tracked continuous lower bounds of {pl} m (N={len(p)}) and {tl} m (N={len(t)}), respectively. Its RMS lateral error in millimeters was '+summary_value(g.RMSLateral_m,1000)+'. '
    eligible=df[['MaxLateral_m','InitialLateral_m']].apply(pd.to_numeric,errors='coerce').dropna();dom=int((eligible.MaxLateral_m-eligible.InitialLateral_m.abs()<=1e-8).sum())
    s+=f'In {dom}/{len(eligible)} available trajectories the maximum absolute lateral error was no larger than the initial lateral disturbance within numerical tolerance. Thus maxima can be dominated by the common initial perturbation; RMS and terminal errors provide complementary evidence. '
    s+='\n'+r'\paragraph{Paired efficiency and quality tradeoffs.}'+'\n'
    secondary=pd.read_csv(out/'Paired_Continuous_Effects_Tests.csv')
    for metric in ['PlanningTime_s','Length_m','RMSLateral_m','GearSwitches']:
        g=secondary[(secondary.Metric==metric)&(secondary.N>0)];negative=int((g.MeanDifference<0).sum());positive=int((g.MeanDifference>0).sum());significant=int((g.P_Holm<.05).sum())
        s+=tex_escape(metric)+f' yielded {negative} negative and {positive} positive B00-minus-comparator mean differences among {len(g)} available paired configuration contrasts; {significant} contrasts met the prespecified Holm-adjusted 0.05 criterion. '
    s+='These directional tallies are descriptive and are not additional tests treating repeated perturbations as independent. Search-work counters have different logged scopes and are not interpreted as interchangeable total-work measurements.\n'
    s+=r'\paragraph{Observed internal mechanisms.}'+'\n'
    m=pd.read_csv(out/'Internal_Mechanisms.csv')
    if len(m):
        pressure=pd.to_numeric(m.FrontPressure,errors='coerce').notna();q=pd.to_numeric(m.QP_candidateAccepted,errors='coerce');tested=q.notna();accepted=int((q==1).sum())
        s+=f'Directional-supervision arrays were available for {int(pressure.sum())} main-method tasks. QP candidate-acceptance flags were available for {int(tested.sum())} tasks and were positive in {accepted}. '
        s+='Figures report the actual raw, normalized, polarized and transported features and the actual supervisor inputs and outputs. Effective parameters after feasibility projection remain separately logged. Native time scaling may use supervised speed parameters; the common evaluation uses its uniform frozen time scaler, so the common execution duration is not attributed directly to native speed supervision. Every task uses a cold EFS initialization, so this design does not establish cumulative learning across different tasks. Rejected QP candidates and retained raw trajectories are reported as such. These observations establish internal responses, not causal ablation gains.\n'
    if len(df)!=expected:s+='This export is incomplete. Unexecuted tasks are listed separately and no completed-experiment claim is made.\n'
    (out/'Static_Obstacle_Experimental_Analysis.tex').write_text(s,encoding='utf8')
    if phase=='formal':shutil.copy2(out/'Static_Obstacle_Experimental_Analysis.tex',R/'Static_Obstacle_Experimental_Analysis.tex')
if __name__=='__main__':
    import argparse
    a=argparse.ArgumentParser();a.add_argument('--phase',choices=['pilot','formal'],required=True);build(a.parse_args().phase)
