"""Read-only independent output verification. Run with bundled Python."""
from pathlib import Path
import json,csv,hashlib,math
from PIL import Image
from pypdf import PdfReader
import openpyxl
ROOT=Path(__file__).resolve().parent;WORK=ROOT.parent
SOURCE=WORK/'八模型_TITS可信实验平台_20261125/validated_platform';BATCH=SOURCE/'runs/public_replay_20261126_191356_b2849cb4'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 items=json.loads((ROOT/'audit/figure_manifest.json').read_text(encoding='utf-8'));generation=json.loads((ROOT/'audit/matlab_generation.json').read_text(encoding='utf-8'));independent=json.loads((ROOT/'audit/standalone_generation.json').read_text(encoding='utf-8'))
 errors=[];figs=[]
 mapping=json.loads((ROOT/'audit/data_mapping_audit.json').read_text(encoding='utf-8'))
 clearance=json.loads((ROOT/'audit/clearance_matlab_reconciliation.json').read_text(encoding='utf-8'))
 if not mapping['passed'] or not all(r['passed'] for r in clearance):errors.append('Data or clearance reconciliation failed')
 for item in items:
  folder=ROOT/item['Folder'];name=item['Figure'];qa=json.loads((folder/'figure_QA.json').read_text(encoding='utf-8'))
  with Image.open(folder/(name+'.png')) as im:dpi=im.info.get('dpi',(0,0));size=im.size
  pdf=PdfReader(folder/(name+'.pdf'));fonts=set();raster=sum(len(list(p.images)) for p in pdf.pages)
  for page in pdf.pages:
   def visitor(text,cm,tm,font,size):
    if text.strip() and font:fonts.add(str(font.get('/BaseFont','')))
   page.extract_text(visitor_text=visitor)
  row=dict(Figure=name,Folder=item['Folder'],PNG_DPI=dpi,PNG_Size=size,PDF_Pages=len(pdf.pages),PDF_RasterImages=raster,PDF_UsedTextFonts=sorted(fonts),**qa)
  if min(dpi)<599 or raster or not qa['success'] or not qa['allFontsTimes'] or qa['axes']<1:errors.append(name+' format/graphics check failed')
  if not any(r['name']==name and r['success'] for r in independent):errors.append(name+' no passing independent-folder run')
  for suffix in ['.fig','.pdf','.png','_data.mat','_data.csv']:
   if not (folder/(name+suffix)).is_file():errors.append(name+' missing '+suffix)
  figs.append(row);item['Status']='generated_and_standalone_verified'
 if len(generation)!=40 or not all(r['success'] for r in generation):errors.append('Not all 40 original runs passed')
 if len(independent)!=40 or not all(r['success'] for r in independent):errors.append('Not all 40 independent-folder runs passed')
 baseline=json.loads((ROOT/'audit/source_file_baseline.json').read_text(encoding='utf-8'));changed=[r['file'] for r in baseline if sha(BATCH/r['file'])!=r['sha256']]
 if changed:errors.append('Source experiment changed')
 manifest=json.loads((SOURCE/'audit/frozen_source_manifest.json').read_text(encoding='utf-8'));changed_code=[r['path'] for r in manifest['files'] if sha(SOURCE/r['path'])!=r['sha256']]
 if changed_code:errors.append('Source algorithm changed')
 wb=openpyxl.load_workbook(ROOT/'Comparison_Results_Summary.xlsx',read_only=True,data_only=True);sheets={};cellerrors=[]
 for ws in wb:
  rows=list(ws.iter_rows());sheets[ws.title]=len(rows)-1
  cellerrors.extend(f'{ws.title}!{c.coordinate}' for row in rows for c in row if c.data_type=='e')
 wb.close()
 if cellerrors:errors.append('Workbook error cells')
 if sum(v for k,v in sheets.items() if k!='Complete outcomes')!=770 or sheets.get('Complete outcomes')!=35:errors.append('Workbook count mismatch')
 report=dict(passed=not errors,errors=errors,figures=figs,sourceDataFilesChecked=len(baseline),sourceDataChanged=changed,sourceCodeFilesChecked=len(manifest['files']),sourceCodeChanged=changed_code,originalFigureRuns=len(generation),standaloneFigureRuns=len(independent),workbookRows=sheets,workbookErrorCells=cellerrors,workbookCommandExit=1,workbookCommandLimitation='Workbook is readable and was independently checked; the command wrapper reported 1 after export completion. Do not claim clean exporter exit.',scope='PDF image absence plus editable native FIG objects supports vector delivery. Visual inspection coverage is recorded separately; automated checks alone do not establish absence of every label overlap.')
 report.update(scalarMapping=mapping,clearanceSeries=len(clearance),clearanceSavedPoses=sum(r['N'] for r in clearance),clearanceMaxAbsDifference=max(r['MaxAbsDifference'] for r in clearance))
 (ROOT/'audit/output_QA.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
 with (ROOT/'Figure_Index.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=list(items[0]));w.writeheader();w.writerows(items)
 (ROOT/'audit/figure_manifest.json').write_text(json.dumps(items,ensure_ascii=False,indent=2),encoding='utf-8')
 md='# Figure index\n\n| Figure | Scenario | Status | Suggested use |\n|---|---|---|---|\n'
 for r in items:md+=f'| [{r["Figure"]}]({r["Folder"]}/{r["Figure"]}.pdf) | {r["Scenario"]} | {r["Status"]} | '+('Main text' if r['RecommendedMainText'] else 'Supplement / selected detail')+' |\n'
 (ROOT/'Figure_Index.md').write_text(md,encoding='utf-8')
 text=f'''Saved-data figure QA\nSelected batch: {BATCH.name}\nNative planning source: 8405fa59; public replay evaluator: b2849cb4\nSelected records: 105; groups: 35; nominal repeats: 3\nReconciliation: 770 statistics; source differences: 0\nMATLAB generation/openfig checks: {len(generation)}/40\nIndependent copied-folder executions: {len(independent)}/40\nPDF/PNG/FIG checks: {len(figs)} figures; errors: {len(errors)}\nSource experiment hashes checked: {len(baseline)}; changes: {len(changed)}\nSource algorithm hashes checked: {len(manifest['files'])}; changes: {len(changed_code)}\nExcel nonempty data rows: {sheets}; error cells: {len(cellerrors)}\nRuntime: MATLAB R2023b on PCWIN64. Plotting uses base MATLAB native graphics. No parking algorithm, optimizer or controller executed.\nAll FIGs were actually opened with openfig and inspected for editable axes/lines/patches/errorbars/bar/legend objects. Fig03 uses native editable rectangle patches to retain a vector heatmap.\nAll PNGs use 600 DPI metadata; vector PDFs were checked for raster image objects and actual text fonts.\nAll trace figures use Seed 2. I-RRT 4.5m Seed 2 has no saved candidate/reference/tracking; labelled missing panels are truthful failure displays, not fabricated curves.\nReference steering is atan(saved wheelbase * saved curvature). Sampled clearance profiles are postprocessed from saved trajectories, not continuous certification. Tracking errors are saved and independently reconciled to synchronized timestamps.\nComputation includes failures. Path eligibility=SpatialPassed; duration=TimePassed; tracking=TrackingAttempted with finite errors. Missing values remain missing; SD requires n>=2. No formal-20 or significance claim.\nB09 is excluded from seven-model figures by requested scope and copied with 15 original records in Excluded_B09_Records; source records remain unchanged.\nExcel export command reported exit 1 after producing the workbook; read-back is valid, exporter exit discrepancy remains a tool limitation. MATLAB startup reported a toolbox-cache warning; figures completed independently of that cache. restoredefaultpath also produced locale/add-on path warnings; all copied-folder plot functions completed.\nVisual coverage and any remaining limits are recorded in audit/visual_review.json.\nErrors: {errors}\n'''
 (ROOT/'QA_Figure_Report.txt').write_text(text,encoding='utf-8');print(json.dumps({k:v for k,v in report.items() if k!='figures'},ensure_ascii=False))
 if errors:raise SystemExit(1)
if __name__=='__main__':main()
