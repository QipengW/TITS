"""Export existing native MAT trajectories; no planner or controller runs."""
from pathlib import Path
import json,csv,shutil
import numpy as np
from scipy.io import loadmat
R=Path(__file__).resolve().parent;count=0
for f in sorted((R/'runs').glob('*/*/record.json')):
 d=loadmat(f.parent/'result.mat',simplify_cells=True);r=d['r'];q=r.get('qp',{})
 if q.get('candidateAccepted',False) and (f.parent/'native_final.csv').exists():shutil.copy2(f.parent/'native_final.csv',f.parent/'native_optimized.csv');count+=1
 for name,field in [('native_reference','trajectory'),('native_tracking','tracking')]:
  obj=r.get(field,{})
  if 'samples' not in obj:continue
  cols=list(np.atleast_1d(obj['columns']));np.savetxt(f.parent/(name+'.csv'),np.atleast_2d(obj['samples']),delimiter=',',header=','.join(str(c) for c in cols),comments='',fmt='%.17g');count+=1
  if field=='tracking' and 'reference' in obj:
   cols=list(np.atleast_1d(r['trajectory']['columns']));np.savetxt(f.parent/'native_tracking_reference.csv',np.atleast_2d(obj['reference']),delimiter=',',header=','.join(str(c) for c in cols),comments='',fmt='%.17g');count+=1
report=dict(exportedFiles=count,scope='Exports only saved genuine MAT native arrays; native_optimized exists only when candidateAccepted. Does not create new planning/tracking experiments.')
(R/'audit/native_csv_export.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
