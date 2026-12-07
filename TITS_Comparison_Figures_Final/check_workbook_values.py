from pathlib import Path
import csv,json,math,hashlib
import openpyxl
root=Path(__file__).resolve().parent
rows=list(csv.DictReader((root/'Comparison_Results_Summary.csv').open(encoding='utf-8-sig')));outcomes=list(csv.DictReader((root/'Complete_Process_Counts.csv').open(encoding='utf-8-sig')))
wb=openpyxl.load_workbook(root/'Comparison_Results_Summary.xlsx',read_only=True,data_only=True);errors=[];checks=0
for ws in wb:
 actual=list(ws.values);header=actual[0];expected=outcomes if ws.title=='Complete outcomes' else [r for r in rows if r['Category']==ws.title]
 assert len(expected)==len(actual)-1
 for i,(source,values) in enumerate(zip(expected,actual[1:]),2):
  for col,value in zip(header,values):
   a=source[col];same=False
   if a=='':same=value is None
   elif isinstance(value,bool):same=str(value).lower()==a.lower()
   else:
    try:same=math.isclose(float(a),float(value),rel_tol=1e-12,abs_tol=1e-12)
    except (ValueError,TypeError):same=a==value
   if not same:errors.append(dict(sheet=ws.title,row=i,column=col,expected=a,actual=value))
   checks+=1
wb.close();result=dict(comparedCells=checks,errors=errors,passed=not errors)
(root/'audit/workbook_value_reconciliation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result));assert not errors
