from pathlib import Path
import json,sys
from PIL import Image
from pypdf import PdfReader
R=Path(__file__).resolve().parent;index=json.loads((R/'Figure_Index.json').read_text(encoding='utf8'));matlab=json.loads((R/'audit/matlab_figure_QA.json').read_text(encoding='utf8'));errors=[];rows=[]
if isinstance(matlab,dict):matlab=[matlab]
for entry,q in zip(index,matlab):
 folder=R/entry['Folder'];name=entry['Figure'];row=dict(Figure=name)
 for suffix in ['.fig','.pdf','.png','_data.mat','_data.csv']:
  if not (folder/(name+suffix)).is_file():errors.append(name+': missing '+suffix)
 im=Image.open(folder/(name+'.png'));row['dpi']=im.info.get('dpi');row['pixels']=im.size
 if not row['dpi'] or min(row['dpi'])<599:errors.append(name+': PNG DPI')
 pdf=PdfReader(folder/(name+'.pdf'));row['PDFPages']=len(pdf.pages);row['RasterImages']=sum(len(p.images) for p in pdf.pages)
 if row['RasterImages']!=0:errors.append(name+': raster PDF elements')
 row.update(q)
 if not(q.get('standalone') and q.get('openfig') and q.get('propertyEditVerified') and q.get('allFontsTimes') and sum(q.get(k,0) for k in ['lines','stairs','patches'])>0):errors.append(name+': native editable/standalone/font evidence')
 rows.append(row)
report=dict(figures=rows,errors=errors,passed=not errors,scope='Actual MATLAB generation, openfig and copied-folder execution; DPI and vector-content checks. Visual review recorded separately.')
(R/'audit/figure_verification.json').write_text(json.dumps(report,indent=2));print(json.dumps(dict(figures=len(rows),errors=errors,passed=not errors)));sys.exit(bool(errors))
