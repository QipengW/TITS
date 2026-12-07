from pathlib import Path
import csv,json,math
ROOT=Path(__file__).resolve().parent
def read(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
rows=read(ROOT/'Comparison_Results_Summary.csv');outcomes=read(ROOT/'Complete_Process_Counts.csv');index=json.loads((ROOT/'audit/figure_manifest.json').read_text(encoding='utf-8'))
ids=['B03','B04','B05','B07','B08','B13','B00'];names=['PSRO','HA-NMPC','mCMA-ES-SF','I-RRT','CCDDE-IMCTAs','TT-HA*','DMU-EFS-Park'];widths=[4.5,5,5.5,6,6.5]
def select(ident,w,key):return next(r for r in rows if r['ID']==ident and float(r['Width_m'])==w and r['Metric']==key)
def val(r):
 if not r['Mean']:return '--'
 n=int(r['Valid_N']);s=r['SampleSD'];return f'{float(r["Mean"]):.3g}'+(f' $\\pm$ {float(s):.2g}' if s else '')+f' ({n})'
lines=['% Requires booktabs; all uncertainty is sample SD, not confidence intervals.','\\begin{table*}[!t]','\\centering','\\caption{Complete-process passes / recorded nominal repetitions. Counts describe the saved common-evaluation replay, not population success probabilities or native optimizer/controller completion.}','\\label{tab:seven_complete_counts}','\\begin{tabular}{lccccc}','\\toprule','Method & 4.5 m & 5.0 m & 5.5 m & 6.0 m & 6.5 m \\\\','\\midrule']
for ident,name in zip(ids,names):
 group=[next(r for r in outcomes if r['ID']==ident and float(r['Width_m'])==w) for w in widths];lines.append(name+' & '+' & '.join(r['FullPassed']+'/'+r['N'] for r in group)+' \\\\')
lines+=['\\bottomrule','\\end{tabular}','\\end{table*}','']
keys=['PlanningComputeTime_s','Path_pathLength','Tracking_rmsLateralError']
lines+=['\\begin{table*}[!t]','\\centering','\\caption{4.5 m descriptive comparison: mean $\\pm$ sample SD (valid $n$). Planning time includes failures; path length requires spatial acceptance; lateral error includes all attempted tracks with finite errors.}','\\label{tab:seven_4p5_metrics}','\\begin{tabular}{lccc}','\\toprule','Method & Planning time (s) & Path length (m) & RMS lateral error (mm) \\\\','\\midrule']
for ident,name in zip(ids,names):lines.append(name+' & '+' & '.join(val(select(ident,4.5,k)) for k in keys)+' \\\\')
lines+=['\\bottomrule','\\end{tabular}','\\end{table*}','']
for key in dict.fromkeys(r['Metric'] for r in rows):
 group=[r for r in rows if r['Metric']==key]
 if not any(r['Mean'] for r in group):continue
 label=group[0]['Label'];unit=group[0]['Unit'].replace('m^{-1}','$m^{-1}$').replace('m^{-2}','$m^{-2}$')
 lines+=['\\begin{table*}[!t]','\\centering',f'\\caption{{{label} ({unit}): mean $\\pm$ sample SD (valid $n$), by parking aisle width. Eligibility: '+group[0]['Population'].replace('_','\\_')+'. Missing metrics remain unavailable.}',f'\\label{{tab:seven_{key.lower()}}}','\\begin{tabular}{lccccc}','\\toprule','Method & 4.5 m & 5.0 m & 5.5 m & 6.0 m & 6.5 m \\\\','\\midrule']
 for ident,name in zip(ids,names):lines.append(name+' & '+' & '.join(val(select(ident,w,key)) for w in widths)+' \\\\')
 lines+=['\\bottomrule','\\end{tabular}','\\end{table*}','']
(ROOT/'Comparison_Results_Tables.tex').write_text('\n'.join(lines),encoding='utf-8')
main=select('B00',4.5,'PlanningComputeTime_s');b05=select('B05',4.5,'Path_pathLength');dmuPath=select('B00',4.5,'Path_pathLength');b08=select('B08',4.5,'PlanningComputeTime_s');rms=select('B00',4.5,'Tracking_rmsLateralError')
lower=min(float(select('B00',w,'Tracking_clearanceLowerBound')['Mean']) for w in widths)
analysis=r'''\section{Descriptive Comparison of Saved Parking Experiments}
\label{sec:saved_seven_results}
\subsection{Scope and Statistical Interpretation}
The comparison uses seven disclosed mechanism-adapted implementations in the fixed order PSRO, HA-NMPC, mCMA-ES-SF, I-RRT, CCDDE-IMCTAs, TT-HA*, and the proposed DMU-EFS-Park. Five parking aisle widths, 4.5--6.5 m at 0.5 m increments, each have three saved nominal repetitions. The figures use the complete corrected-common-evaluation replay of frozen native planning outputs. This replay adds no independent planning repetitions. Native computation times were retained; public adaptation, time parameterization and tracking were re-measured. Their composite is not a freshly measured whole-run wall time.

Means, sample standard deviations, medians and metric-specific valid counts are reported. Computation includes failed trials. Path-quality statistics require spatial acceptance, reference duration requires successful time parameterization, and tracking errors include every attempted track with finite saved errors, even when subsequent acceptance fails. Missing values are not replaced by zeros. Deterministic repeats are preserved, including zero dispersion; the study does not claim 20 or 30 independent trials, population success probabilities, confidence intervals, or statistical significance.

\subsection{Complete-Process Outcomes and Tradeoffs}
The corrected common process passed all 15 saved conditions for PSRO, HA-NMPC, mCMA-ES-SF, CCDDE-IMCTAs, TT-HA*, and DMU-EFS-Park. I-RRT passed 14/15, with its 4.5 m Seed 2 record lacking a certified candidate. The corresponding path and profile panels retain that failure without substituting a successful seed. These counts describe public evaluation and must not be interpreted as all native optimization or native receding-horizon control stages having completed.

'''
analysis+=f'At 4.5 m, DMU-EFS-Park had a mean planning computation time of {float(main["Mean"]):.3g} s and mean RMS lateral error of {float(rms["Mean"]):.3g} mm. CCDDE-IMCTAs had mean planning time {float(b08["Mean"]):.3g} s. The mean accepted path length was {float(dmuPath["Mean"]):.3g} m for DMU-EFS-Park and {float(b05["Mean"]):.3g} m for mCMA-ES-SF. Thus the proposed method does not dominate every computation or maneuver-quality metric. The figures present these tradeoffs without suppressing competing methods that perform better.\n\n'
analysis+=r'''Increasing parking aisle width changes the feasible geometry and may alter maneuver count, duration and computation. Trends are shown only at the five actually tested widths; connecting lines do not represent additional experiments or a guarantee of monotonic performance. The full-width tables expose the individual means, dispersions and valid counts instead of extrapolating a general width-dependent ranking.

\subsection{Safety, Tracking and Implementation Limits}
Sampled minimum body clearance, planning-path continuous certification lower bounds and actual tracking continuous certification lower bounds are presented as different quantities. Saved-pose clearance profiles are postprocessed geometric distances, not continuous certificates. Curvature-rate summaries retain the source evaluator's moving-segment definition, which handles stationary steering separately rather than dividing by zero path displacement. Tracking profiles use saved time-synchronized references and saved errors; they are not formed by subtracting unsynchronized trajectories.

The proposed model is evaluated with independently cold-started EFS state in this batch, which does not establish long-term rule evolution. Baseline implementations retain documented solver and mechanism adaptations: common-process passes do not prove full source-paper equivalence, native optimizer improvement, or complete native NMPC execution. B09 was excluded from the seven-model presentation by scope, with its original records and bounded-solver limitations retained separately. No conclusion of global infeasibility of that published method is drawn. These data support a transparent descriptive pilot; broader superiority claims require the unperformed paired perturbed-scene study and resolution of the disclosed reproduction limitations.
'''
(ROOT/'Experimental_Results_Analysis.tex').write_text(analysis,encoding='utf-8')
(ROOT/'README.md').write_text('''# Seven-model saved-results plotting package

This package contains 40 independent MATLAB figure folders: Fig01--Fig20 for the primary comparison, plus five profile/tracking figures for each of 5.0, 5.5, 6.0 and 6.5 m. Each folder has its own plotting function, helper functions, immutable data/input_data.mat, point or statistics CSV, editable FIG, vector PDF, 600 DPI PNG, caption and source manifest.

Run `run_all_figures` from MATLAB R2023b or newer. Alternatively copy any single figure folder to another directory and run its `plot_Fig...` function. No original parking program, planner, controller or optimization toolbox is needed for plotting. `test_standalone_figures` copies every folder to a new temporary directory, restores the default MATLAB path and executes it independently.

Models and every comparison table use PSRO, HA-NMPC, mCMA-ES-SF, I-RRT, CCDDE-IMCTAs, TT-HA*, DMU-EFS-Park. Widths use 4.5, 5.0, 5.5, 6.0, 6.5 m. All representative paths/profiles use Seed 2. I-RRT 4.5 m Seed 2 failed with no saved candidate, and is displayed accordingly. No replacement seed is chosen. B09's 15 original records are copied in Excluded_B09_Records, with the reason for exclusion.

The selected batch is public_replay_20261126_191356_b2849cb4 (native source 8405fa59; corrected evaluator b2849cb4). Selection used complete manifest/lineage/independent-physics evidence, not filename dates alone; see audit/batch_selection.json. It contains three nominal repetitions only. Replay is not independent replanning. Native times were retained and public-stage times re-measured; composite full cost is not a fresh whole-run wall time.

Statistics include all executed computation, spatially accepted path quality, successfully parameterized reference duration and all actually attempted tracking with finite errors. Missing metrics stay NaN/blank. Error bars are sample SD and are omitted for n<2. Counts/denominators and missing data are explicit. Source evaluator curvature-rate metrics are retained; stationary steering is not treated as motion over zero distance. Per-sample clearance is computed geometrically from saved trajectories without rerunning a control or planning algorithm and is not a continuous certificate.

Comparison_Results_Summary.csv/xlsx and Comparison_Results_Tables.tex contain all widths. Figure_Captions.tex contains uniquely labelled figure* environments; include graphicx and booktabs as needed. The 35-panel Fig09 is a large supplementary figure. Experimental_Results_Analysis.tex is descriptive and does not claim statistical significance, full source-paper reproduction or completed formal 20-pair testing. Source experiment results remain unchanged.

Actual generation, FIG-object/openfig, independent-folder tests, PDF/PNG and source-preservation results are recorded in QA_Figure_Report.txt and audit/*.json. SHA256.csv covers final deliverables except itself. ZIP checksum is supplied alongside the archive.
''',encoding='utf-8')
print('Paper tables, captions and data-grounded analysis written')
