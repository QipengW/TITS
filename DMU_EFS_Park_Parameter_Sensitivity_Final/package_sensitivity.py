from pathlib import Path
import os,csv,json,hashlib,zipfile
R=Path(__file__).resolve().parent
def files():
 for parent,dirs,names in os.walk(R):
  dirs[:]=[d for d in dirs if d not in ['node_modules','__pycache__']]
  for n in names:
   p=Path(parent)/n
   if p.name!='SHA256.csv':yield p
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(4*1024*1024),b''):h.update(block)
 return h.hexdigest()
rows=[dict(File=p.relative_to(R).as_posix(),Bytes=p.stat().st_size,SHA256=sha(p)) for p in sorted(files())]
with (R/'SHA256.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
dest=R.parent/(R.name+'.zip')
with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for p in files():z.write(p,R.name+'/'+p.relative_to(R).as_posix())
 z.write(R/'SHA256.csv',R.name+'/SHA256.csv')
with zipfile.ZipFile(dest) as z:
 bad=z.testzip();assert bad is None
 mismatches=[r['File'] for r in rows if hashlib.sha256(z.read(R.name+'/'+r['File'])).hexdigest()!=r['SHA256']];assert not mismatches
qa=dict(zip=str(dest),bytes=dest.stat().st_size,sha256=sha(dest),filesHashed=len(rows),CRCError=bad,hashMismatches=mismatches,passed=True)
(R.parent/(R.name+'_ZIP_QA.json')).write_text(json.dumps(qa,indent=2),encoding='utf8');print(json.dumps(qa))
