from pathlib import Path
import os,csv,json,zipfile,hashlib
root=Path(__file__).resolve().parent
def files():
 for parent,dirs,names in os.walk(root):
  dirs[:]=[d for d in dirs if d not in ['node_modules','__pycache__']]
  for n in names:
   p=Path(parent)/n
   if p.name!='SHA256.csv':yield p
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
rows=[dict(File=p.relative_to(root).as_posix(),Bytes=p.stat().st_size,SHA256=sha(p)) for p in sorted(files())]
with (root/'SHA256.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=['File','Bytes','SHA256']);w.writeheader();w.writerows(rows)
target=root.parent/(root.name+'.zip')
with zipfile.ZipFile(target,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for p in files():z.write(p,root.name+'/'+p.relative_to(root).as_posix())
 z.write(root/'SHA256.csv',root.name+'/SHA256.csv')
with zipfile.ZipFile(target) as z:
 bad=z.testzip();assert bad is None
 mismatches=[r['File'] for r in rows if hashlib.sha256(z.read(root.name+'/'+r['File'])).hexdigest()!=r['SHA256']];assert not mismatches
report=dict(zip=str(target),bytes=target.stat().st_size,sha256=sha(target),filesHashed=len(rows),CRCError=bad,hashMismatches=mismatches,passed=True)
(root.parent/(root.name+'_ZIP_QA.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(report,ensure_ascii=False))
