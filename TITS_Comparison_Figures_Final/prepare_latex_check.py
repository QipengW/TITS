from pathlib import Path
import csv
root=Path(__file__).resolve().parent;audit=root/'audit'
rows=list(csv.DictReader((root/'Comparison_Results_Summary.csv').open(encoding='utf-8-sig')))
def m(ident,w,key):return float(next(r['Mean'] for r in rows if r['ID']==ident and float(r['Width_m'])==w and r['Metric']==key))
text=(root/'Experimental_Results_Analysis.tex').read_text(encoding='utf-8')
para=f'For DMU-EFS-Park, mean planning time changes from {m("B00",4.5,"PlanningComputeTime_s"):.3g} s at 4.5 m to {m("B00",5.,"PlanningComputeTime_s"):.3g} s at 5.0 m and {m("B00",6.5,"PlanningComputeTime_s"):.3g} s at 6.5 m. Its mean gear-switch count changes from {m("B00",4.5,"Path_gearSwitches"):.3g} to {m("B00",6.5,"Path_gearSwitches"):.3g} over the two endpoint widths. At 5.5 m, HA-NMPC has a smaller mean RMS lateral error ({m("B04",5.5,"Tracking_rmsLateralError"):.3g} mm) than DMU-EFS-Park ({m("B00",5.5,"Tracking_rmsLateralError"):.3g} mm). These are descriptive differences within the saved conditions, not causal or significance claims.\n\n'
text=text.replace('\\subsection{Safety, Tracking and Implementation Limits}',para+'\\subsection{Safety, Tracking and Implementation Limits}',1)
(root/'Experimental_Results_Analysis.tex').write_text(text,encoding='utf-8')
tables=(root/'Comparison_Results_Tables.tex').read_text(encoding='utf-8').replace('\\end{table*}','\\end{table*}\n\\clearpage')
(audit/'Tables_compile_body.tex').write_text(tables,encoding='utf-8')
(audit/'LaTeX_Compilation_Check.tex').write_text('\\documentclass[journal]{IEEEtran}\n\\usepackage{amsmath,amssymb,booktabs,graphicx}\n\\begin{document}\n\\input{../Experimental_Results_Analysis.tex}\n\\clearpage\n\\input{Tables_compile_body.tex}\n\\end{document}\n',encoding='utf-8')
print('Data-derived width trends and LaTeX compilation input prepared')
