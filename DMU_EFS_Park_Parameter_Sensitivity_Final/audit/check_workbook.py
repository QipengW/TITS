from pathlib import Path
import json,math
import openpyxl
R=Path(__file__).resolve().parents[1];data=json.loads((R/'statistics/workbook_input.json').read_text());cols=['Parameter','Value','IsDefault','Actual_N','FullPassed','FullFailed','PlanningTime_s_Mean','PlanningTime_s_SD','Length_m_Mean','Length_m_SD','WorstCertifiedClearance_m','RMSLateral_m_Mean','RMSLateral_m_SD','Length_m_N','Duration_s_N','RMSLateral_m_N','SafetyViolationRuns','ConstraintViolationRuns']
scols=cols+['RulesAfter_Mean','RulesAfter_SD','RulesAfter_Max','EFSCreateTotal','EFSMergeTotal','EFSPruneTotal','MeanUtilityAfter_Mean']
settings=[p|{'values':', '.join(str(v).removesuffix('.0') for v in p['values'])} for p in data['settings']]
tables=[('Sensitivity summary',data['summary']),('OAT results',[{c:r[c] for c in cols} for r in data['compact'] if r['Design']=='oat' and r['Width_m']=='all']),('EFS stream results',[{c:r[c] for c in scols} for r in data['stream']]),('Settings',settings),('Stage outcomes',data['outcomes']),('All trials',data['trials'])]
wb=openpyxl.load_workbook(R/'Parameter_Sensitivity_Summary.xlsx',data_only=True,read_only=True);errors=[];checks=0
for name,rows in tables:
 if not rows:continue
 ws=wb[name];header=list(rows[0]);actual=list(ws.iter_rows(values_only=True));expected=[header]+[[r.get(c) for c in header] for r in rows]
 if any(any(v is not None for v in row) for row in actual[len(expected):]):errors.append(name+': unexpected extra populated rows')
 for i,values in enumerate(expected):
  for j,v in enumerate(values):
   a=actual[i][j];checks+=1
   good=math.isclose(v,a,rel_tol=1e-10,abs_tol=1e-12) if isinstance(v,(float,int)) and not isinstance(v,bool) and isinstance(a,(float,int)) else a==v or a is None and v==''
   if not good:errors.append(f'{name}!R{i+1}C{j+1}: {a!r} vs {v!r}')
report=dict(sheets=wb.sheetnames,cellsCompared=checks,errors=errors,passed=not errors,method='Read-only openpyxl readback against independently collected JSON/CSV source; workbook authored with artifact-tool, not openpyxl')
(R/'audit/workbook_verification.json').write_text(json.dumps(report,indent=2),encoding='utf8');print(json.dumps(dict(cells=checks,errors=errors[:10],errorCount=len(errors),passed=not errors)));raise SystemExit(bool(errors))
