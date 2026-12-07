from pathlib import Path
import json,numpy as np
from scipy.io import loadmat
R=Path(__file__).resolve().parents[1]
old=R.parent/'八模型_TITS可信实验平台_20261125/validated_platform/runs/public_replay_20261126_191356_b2849cb4/B00/width_4.5m/rep_001/result.mat'
new=R/'runs/oat/default_1_w45_s01/result.mat'
a=loadmat(old,simplify_cells=True);b=loadmat(new,simplify_cells=True)
def flat(d,p=''):
 out={}
 for k,v in d.items():
  path=p+'.'+k if p else k
  if isinstance(v,dict):out.update(flat(v,path))
  else:out[path]=np.asarray(v).tolist()
 return out
x=flat(a['validCfg']);y=flat(b['cfg']);diff=[dict(field=k,old=x.get(k),new=y.get(k)) for k in x.keys()|y.keys() if x.get(k)!=y.get(k)]
scDiff=[k for k in ['qStart','qGoal','obstacles','bounds'] if not np.array_equal(a['sc'][k],b['sc'][k])]
paths={}
for name in ['rawPath','finalPath']:
 aa=np.atleast_2d(a['r'][name]);bb=np.atleast_2d(b['r'][name]);paths[name]=dict(oldShape=list(aa.shape),newShape=list(bb.shape),maxAbsDifference=float(np.max(abs(aa-bb))) if aa.shape==bb.shape else None)
report=dict(configDifferences=diff,scenarioDifferences=scDiff,paths=paths,passed=not scDiff and all(d['field']=='outputDir' for d in diff),scope='Direct baseline config/map comparison with the previously executed B00 4.5m Seed1; path differences are recorded, not edited or selected away.')
(R/'audit/historical_protocol_comparison.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8');print(json.dumps(report));raise SystemExit(not report['passed'])
