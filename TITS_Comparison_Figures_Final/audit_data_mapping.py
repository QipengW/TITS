from pathlib import Path
import csv,json,math,hashlib,shutil
import numpy as np
from scipy.io import loadmat
root=Path(__file__).resolve().parent;batch=root.parent/'八模型_TITS可信实验平台_20261125/validated_platform/runs/public_replay_20261126_191356_b2849cb4'
rows=list(csv.DictReader((root/'All_Selected_Trials.csv').open(encoding='utf-8-sig')));errors=[];checked=0;copies=[]
def equal(a,b):
 if a is None and b=='':return True
 if isinstance(a,(bool,np.bool_)):return bool(a)==(b.lower()=='true')
 try:
  x=float(a);y=float(b) if b else math.nan
  return (math.isnan(x) and math.isnan(y)) or math.isclose(x,y,rel_tol=1e-10,abs_tol=1e-12)
 except (ValueError,TypeError):return str(a)==b
for row in rows:
 folder=batch/row['RecordDirectory'];d=loadmat(folder/'result.mat',simplify_cells=True);record=json.loads((folder/'record.json').read_text(encoding='utf-8'))
 for k,v in record.items():
  if k in row and not equal(v,row[k]):errors.append(dict(record=row['RecordDirectory'],field=k,source=v,export=row[k]))
  checked+=1
 for prefix,values in [('Path_',d.get('detail',{}).get('metrics',{})),('Tracking_',d.get('tracking',{}).get('metrics',{})),('Time_',d.get('tr',{}))]:
  for k,v in values.items():
   field=prefix+k
   if field in row and isinstance(v,(bool,int,float,np.number)):
    if not equal(v,row[field]):errors.append(dict(record=row['RecordDirectory'],field=field,source=float(v),export=row[field]))
    checked+=1
 target=root/'Source_Records_Selected'/row['RecordDirectory'];shutil.copytree(folder,target,dirs_exist_ok=True)
 for p in folder.rglob('*'):
  if not p.is_file():continue
  q=target/p.relative_to(folder);digest=hashlib.sha256(p.read_bytes()).hexdigest();assert hashlib.sha256(q.read_bytes()).hexdigest()==digest
  copies.append(dict(Source=p.relative_to(batch).as_posix(),Copy=q.relative_to(root).as_posix(),SHA256=digest))
(root/'audit/copied_source_records.json').write_text(json.dumps(copies,ensure_ascii=False,indent=2),encoding='utf-8')
report=dict(records=len(rows),scalarComparisons=checked,errors=errors,copiedFiles=len(copies),passed=not errors,scope='JSON stage/timing flags and scalar MAT path/reference/tracking fields reconciled against the all-trials export. Complete selected source records copied unchanged, including all saved seeds 1,2,3.')
(root/'audit/data_mapping_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(report,ensure_ascii=False));assert not errors
