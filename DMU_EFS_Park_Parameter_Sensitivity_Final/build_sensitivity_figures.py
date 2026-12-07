from pathlib import Path
import json,csv,shutil
import numpy as np
from scipy.io import savemat
R=Path(__file__).resolve().parent
scan=json.loads((R/'parameter_scan.json').read_text());params=scan['parameters']
def read(name):
 with (R/'statistics'/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
compact=read('Compact_Results.csv');trials=read('All_Trials.csv')
def struct(rows):
 out={}
 for k in rows[0]:
  if k in ['Design','Parameter','Width_m','Scenario','RunID','Source','Reason','Description','PilotFailureReason','ReplanFailureReason']:
   out[k]=np.array([r[k] for r in rows],dtype=object).reshape(-1,1)
  else:
   def num(v):
    if v=='True':return 1.
    if v=='False':return 0.
    try:return float(v) if v!='' else np.nan
    except ValueError:return np.nan
   out[k]=np.array([num(r[k]) for r in rows]).reshape(-1,1)
 return out
P={k:np.array([p[k] for p in params],dtype=float if k=='default' else object).reshape(-1,1) for k in ['id','meaning','default','experiment']}
figures=[('Fig01_Planning_Time','oat','PlanningTime_s','Planning time (s)'),('Fig02_Path_Length','oat','Length_m','Accepted path length (m)'),('Fig03_Tracking_Error','oat','RMSLateral_m','RMS lateral error (m)'),('Fig04_Worst_Clearance','oat','WorstCertifiedClearance_m','Worst certified clearance (m)'),('Fig05_Complete_Outcomes','outcomes','',''),('Fig06_EFS_Rule_Evolution','stream','RulesAfter','Rules after task'),('Fig07_EFS_Utility_Evolution','stream','MeanUtilityAfter','Mean historical rule utility')]
figures += [('Fig08_EFS_Planning_Time','stream_summary','PlanningTime_s','Planning time (s)'),('Fig09_EFS_Path_Length','stream_summary','Length_m','Accepted path length (m)'),('Fig10_EFS_Tracking_Error','stream_summary','RMSLateral_m','RMS lateral error (m)'),('Fig11_EFS_Worst_Clearance','stream_summary','WorstCertifiedClearance_m','Worst certified clearance (m)')]
index=[]
for name,mode,metric,label in figures:
 folder=R/'figures'/name;(folder/'data').mkdir(parents=True,exist_ok=True);(folder/'helpers').mkdir(exist_ok=True)
 rows=trials if mode=='stream' else compact
 D=struct(rows)
 if metric=='WorstCertifiedClearance_m':
  # Compatibility with generic renderer; no error bars on a minimum statistic.
  D[metric+'_Mean']=D[metric];D[metric+'_SD']=np.full_like(D[metric],np.nan);D[metric+'_N']=D['Actual_N']
 savemat(folder/'data/input.mat',dict(D=D,P=P,mode=mode,metric=metric,label=label),do_compression=True,long_field_names=True)
 source='All_Trials.csv' if mode=='stream' else 'Compact_Results.csv';shutil.copy2(R/'statistics'/source,folder/'data/plot_data.csv')
 shutil.copy2(R/'plot_templates/SA_plot.m',folder/'helpers/SA_plot.m')
 (folder/f'plot_{name}.m').write_text(f"function info=plot_{name}()\nroot=fileparts(mfilename('fullpath'));old=path;clean=onCleanup(@()path(old));addpath(fullfile(root,'helpers'),'-begin');info=SA_plot(root);\nend\n",encoding='utf8')
 caption=(f"Paired one-at-a-time sensitivity of DMU-EFS-Park: {label.lower()}. Each width uses three seeds; error bars denote sample standard deviation when at least two eligible values exist. The vertical line marks the default. " if mode=='oat' else 'Complete-process passes / actual completed tasks for the paired single-task OAT pilot; grey denotes unavailable settings. ' if mode=='outcomes' else f"Continuous-task EFS sensitivity: {label.lower()}. Every setting uses the same initial EFS state, 30-task scene sequence and paired seeds; the default curve is shared. One stream per setting; task samples are not independent stream replicates. ")
 if mode=='stream_summary':caption=f"Persistent-state EFS parameter sensitivity: {label.lower()}. Each setting follows the same 30-task stream from an identical initial EFS state. Error bars are sample SD across eligible tasks within one stream, not uncertainty across independent stream replications. The vertical line marks the shared default. Conditional quality populations and counts are supplied in the CSV. "
 if mode=='stream':caption+='Index 0 is the genuinely saved pre-task-1 state and is not an additional executed task. Coincident curves are retained without offsets. '
 if metric=='WorstCertifiedClearance_m':caption+='The minimum covers all available planning and tracking certificates, including failed attempts; it is not a sample mean. The horizontal line is 0.15 m. '
 (folder/'caption.tex').write_text('\\begin{figure*}[t]\n\\centering\n\\includegraphics[width=\\textwidth]{'+name+'.pdf}\n\\caption{'+caption+'}\\label{fig:sensitivity_'+name.lower()+'}\n\\end{figure*}\n',encoding='utf8')
 (folder/'README.md').write_text(f"Copy this entire folder anywhere, open MATLAB R2023b, then run plot_{name}. No original planner or workspace is required. Input MAT and CSV contain genuine completed records only. Empty entries remain NaN; no simulated/interpolated observations. Native FIG, vector PDF and 600 DPI PNG are exported.\n\n"+caption,encoding='utf8')
 (folder/'data_source.json').write_text(json.dumps(dict(statisticsSource='statistics/'+source,runSources='Source field identifies each original runs/<design>/<RunID>',scope=caption,metric=metric,defaultReuse='Shared actual default records, not extra independent trials'),indent=2),encoding='utf8')
 index.append(dict(Figure=name,Folder='figures/'+name,Mode=mode,Metric=metric))
(R/'Figure_Index.json').write_text(json.dumps(index,indent=2),encoding='utf8')
(R/'Figure_Captions.tex').write_text('\n'.join((R/i['Folder']/'caption.tex').read_text() for i in index),encoding='utf8')
print('FIGURE_INPUTS',len(index))
