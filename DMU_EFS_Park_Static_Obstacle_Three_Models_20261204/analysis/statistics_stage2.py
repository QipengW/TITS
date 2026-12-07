from common import *
from scipy.stats import binomtest,wilcoxon,rankdata

SECONDARY=['PlanningTime_s','Length_m','RMSLateral_m','PlanClearanceLB_m','TrackClearanceLB_m','HausdorffVsS0_est_m','GearSwitches']
def holm(values,family_size):
    x=np.asarray(values,dtype=float);out=np.full(len(x),np.nan);ix=np.flatnonzero(np.isfinite(x));ix=ix[np.argsort(x[ix])];floor=0.
    for rank,i in enumerate(ix):floor=max(floor,(family_size-rank)*x[i]);out[i]=min(1.,floor)
    return out
def paired_effect(a,b):
    a=np.asarray(a,float);b=np.asarray(b,float);d=a-b;d=d[np.isfinite(d)];n=len(d)
    if n==0:return dict(N=0,NonzeroPairs=0,MeanDifference=np.nan,MedianDifference=np.nan,SampleSD=np.nan,PairedDz=np.nan,RankBiserial=np.nan,P=np.nan,WilcoxonSensitivityP=np.nan,Test='unavailable')
    sd=float(np.std(d,ddof=1)) if n>1 else np.nan;nz=d[d!=0]
    if len(nz):
        ranks=rankdata(abs(nz));rb=float(np.sum(ranks*np.sign(nz))/np.sum(ranks));wp=float(wilcoxon(d,zero_method='wilcox',method='auto').pvalue);p=float(binomtest(int((nz>0).sum()),len(nz),.5).pvalue);test='exact paired sign test; zeros retained in N and excluded from sign-test denominator'
    else:rb=0.;p=1.;wp=1.;test='all differences zero'
    return dict(N=n,NonzeroPairs=len(nz),MeanDifference=float(d.mean()),MedianDifference=float(np.median(d)),SampleSD=sd,PairedDz=float(d.mean()/sd) if np.isfinite(sd) and sd>0 else np.nan,RankBiserial=rb,P=p,WilcoxonSensitivityP=wp,Test=test)

def infer(df,phase):
    primary=[];secondary=[]
    for mapid in ['S0','S1','S2','N1','N2']:
        for w in [4.5,5.5,6.5]:
            base=df[(df.Map==mapid)&(df.Width_m==w)&(df.ID=='B00')]
            for id in IDS[:-1]:
                other=df[(df.Map==mapid)&(df.Width_m==w)&(df.ID==id)];pair=base.merge(other,on='Replicate',suffixes=('_B00','_Other'),validate='one_to_one')
                n=len(pair);x=int(((pair.FullPassed_B00)&(~pair.FullPassed_Other)).sum()) if n else 0;y=int(((~pair.FullPassed_B00)&pair.FullPassed_Other).sum()) if n else 0
                p=float(binomtest(x,x+y,.5).pvalue) if x+y else 1. if n else np.nan
                primary.append(dict(Phase=phase,Map=mapid,Width_m=w,Comparator=id,N=n,B00OnlySuccess=x,ComparatorOnlySuccess=y,PairedSuccessRiskDifference=(x-y)/n if n else np.nan,P=p,Test='exact paired McNemar/binomial',FamilySize=90))
                for metric in SECONDARY:
                    v=pair if metric=='PlanningTime_s' else pair[pair.FullPassed_B00&pair.FullPassed_Other] if n else pair
                    e=paired_effect(v[metric+'_B00'],v[metric+'_Other']) if n else paired_effect([],[])
                    secondary.append(dict(Phase=phase,Map=mapid,Width_m=w,Comparator=id,Metric=metric,Sign='B00 minus comparator',FamilySize=630,Eligibility='all executed finite pairs' if metric=='PlanningTime_s' else 'both complete with finite metric',**e))
    for rows,size in [(primary,90),(secondary,630)]:
        adj=holm([r['P'] for r in rows],size)
        for r,p in zip(rows,adj):r['P_Holm']=p;r['Interpretation']='pilot exploratory, not confirmatory' if phase=='pilot' else 'prespecified paired comparison'
    for r,p in zip(secondary,holm([r['WilcoxonSensitivityP'] for r in secondary],630)):r['WilcoxonSensitivityP_Holm']=p
    return primary,secondary
