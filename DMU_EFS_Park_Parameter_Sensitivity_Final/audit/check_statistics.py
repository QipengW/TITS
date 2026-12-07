from pathlib import Path
import csv,json,math
import numpy as np
R=Path(__file__).resolve().parents[1]
with (R/'statistics/All_Trials.csv').open(encoding='utf-8-sig') as f:trials=list(csv.DictReader(f))
with (R/'statistics/Metric_Statistics.csv').open(encoding='utf-8-sig') as f:stats=list(csv.DictReader(f))
errors=[];comparisons=0
def num(v):
 try:return float(v)
 except:return np.nan
for s in stats:
 param='default' if s['IsDefault']=='True' else s['Parameter'];v=1 if param=='default' else num(s['Value']);width=s['Width_m'];m=s['Metric'];pop=s['Population']
 rows=[r for r in trials if r['Design']==s['Design'] and r['Parameter']==param and num(r['Value'])==v and (width=='all' or num(r['Width_m'])==num(width))]
 a=np.array([num(r[m]) for r in rows if pop=='all' or pop=='candidate' and r['NativeCandidateAvailable']=='True' or pop not in ['all','candidate'] and r[pop]=='True']);a=a[np.isfinite(a)]
 expected=dict(N=len(a),Mean=np.mean(a) if len(a) else np.nan,SD=np.std(a,ddof=1) if len(a)>1 else np.nan,Median=np.median(a) if len(a) else np.nan,Min=np.min(a) if len(a) else np.nan,Max=np.max(a) if len(a) else np.nan)
 for k,value in expected.items():
  comparisons+=1
  if not np.isclose(num(s[k]),value,rtol=1e-10,atol=1e-12,equal_nan=True):errors.append(dict(Parameter=s['Parameter'],Value=s['Value'],Width=width,Metric=m,Statistic=k))
report=dict(rows=len(stats),comparisons=comparisons,errors=errors,passed=not errors,method='Independent NumPy recomputation from All_Trials CSV, including per-metric eligibility and sample SD ddof=1')
(R/'audit/statistics_verification.json').write_text(json.dumps(report,indent=2));print(json.dumps(report));raise SystemExit(bool(errors))
