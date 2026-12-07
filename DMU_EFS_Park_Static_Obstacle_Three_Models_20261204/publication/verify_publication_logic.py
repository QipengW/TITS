"""Tiny in-memory numerical fixtures; never saved as experiment observations."""
import numpy as np,pandas as pd
from build_publication import augment_counterfactuals,clean_mat,formatted_table
def verify():
    boundary=np.array([[-20,-20,20,-20],[-20,-21,20,-21],[-20,-22,20,-22],[-20,-23,20,-23],[-20,-24,20,-24],[-20,-25,20,-25]],float)
    edges=np.array([[2.9,-.3,3.1,-.3],[3.1,-.3,3.1,.3],[3.1,.3,2.9,.3],[2.9,.3,2.9,-.3]])
    md=dict(Map='N1',Width_m=5.5,obstacles=np.vstack([boundary,edges]).tolist(),NewRectangles=[[2.9,-.3,3.1,.3]])
    q=np.array([[0,0,0,1,0],[1,0,0,1,0]],float);new=q.copy();new[:,1]=3
    rows=[dict(Map='S0',ID='B00',Width_m=5.5,Replicate=1,PlanStageAccepted=True,FullPassed=True,PlanningTime_s=2.,RMSLateral_m=.003),dict(Map='N1',ID='B00',Width_m=5.5,Replicate=1,PlanStageAccepted=False,FullPassed=False,PlanningTime_s=5.,RMSLateral_m=np.nan)]
    response=pd.DataFrame([dict(Map='N1',ID='B00',Width_m=5.5,Replicate=1,PairedAvailable=False,AcceptedPair=False)])
    paths={('S0','B00',5.5,1):q}
    out=augment_counterfactuals(response.copy(),pd.DataFrame(rows),paths,{},[md]).iloc[0]
    assert out.CounterfactualAvailable and out.CounterfactualStatus=='collision' and out.RecoveryStatus=='unrecovered_missing_new_path'
    assert np.isnan(out.ActualFullLB_m) and out.PlanningTimeDelta_s==3 and not out.SafetyRecovered
    paths[('N1','B00',5.5,1)]=new;rows[1]['PlanStageAccepted']=True
    out=augment_counterfactuals(response.copy(),pd.DataFrame(rows),paths,{},[md]).iloc[0]
    assert out.SafetyRecovered and out.PlanningRecovery and not out.CompleteProcessRecovery and out.ActualFullLB_m>=.15
    rows[1]['FullPassed']=True
    out=augment_counterfactuals(response.copy(),pd.DataFrame(rows),paths,{},[md]).iloc[0];assert out.CompleteProcessRecovery
    rows[0]['PlanStageAccepted']=False
    out=augment_counterfactuals(response.copy(),pd.DataFrame(rows),paths,{},[md]).iloc[0];assert out.CandidateClearanceRecovered and not out.SafetyRecovered and out.RecoveryStatus=='invalid_S0_baseline'
    assert isinstance(clean_mat({'OriginalBoundary':boundary.tolist()})['OriginalBoundary'],np.ndarray)
    summary=pd.DataFrame([dict(ID='B00',Passed=1,Executed=1,Length_m_N=1,Length_m_Mean=1.,Length_m_SD=np.nan,PlanClearanceLB_m_Min=.2,TrackClearanceLB_m_Min=.19)])
    assert '+/- N/A (N=1)' in formatted_table(summary,['ID'],['Length_m']).iloc[0].Length_m
    return dict(Passed=True,FixtureOrigin='SYNTHETIC_IN_MEMORY_UNIT_TEST_ONLY',Checks=['S0 counterfactual retained despite missing new path','Missing actual clearance remains NaN','Failed planning time included in paired delta','Geometric/planning/full-process recovery separated','Invalid S0 candidates not promoted to valid recovery baselines','Numeric map geometry stays numeric in MAT exports','Single-sample SD stays unavailable'],NewExperimentObservations=0)
if __name__=='__main__':print(verify())
