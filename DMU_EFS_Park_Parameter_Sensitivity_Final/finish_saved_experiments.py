"""Foreground continuation: wait for this study, then rebuild/check outputs."""
from pathlib import Path
import subprocess,time,json,sys
R=Path(__file__).resolve().parent
PY='D:/python/anaconda/python.exe'
BP='C:/Users/15702/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
NODE='C:/Users/15702/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe'
MAT='D:/MATLAB2023b/bin/matlab.exe'
log=R/'logs/postprocessing.log';events=[]
def run(args,allow=False):
 print('RUN',args[-1],flush=True)
 with log.open('a',encoding='utf8') as f:
  p=subprocess.run(args,cwd=R,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
 events.append(dict(command=args,exit=p.returncode));(R/'audit/postprocessing_commands.json').write_text(json.dumps(events,indent=2))
 if p.returncode and not allow:raise SystemExit(p.returncode)
while True:
 n=len(list((R/'runs').glob('*/*/record.json')))
 text=(R/'logs/matlab_experiments.log').read_text(encoding='utf8',errors='replace')
 if n==735 and 'ALL_EXPERIMENTS_COMPLETED' in text:break
 time.sleep(5)
time.sleep(10)
for script in ['export_native_saved_data.py','collect_sensitivity_results.py','verify_sensitivity_data.py','audit/check_statistics.py','write_sensitivity_report.py','build_sensitivity_figures.py','prepare_latex_preview.py']:run([PY,script])
run([MAT,'-batch','audit_parameter_effects; plot_parameter_sensitivity'])
run([PY,'audit/build_parameter_inventory.py'])
run([BP,'check_sensitivity_figures.py'])
run([NODE,'export_sensitivity_workbook.mjs'],allow=True)
run([BP,'audit/check_workbook.py'])
print('POSTPROCESSING_COMPLETE_VISUAL_REVIEW_STILL_REQUIRED',flush=True)
