from pathlib import Path
import json,csv,math
R=Path(__file__).resolve().parent;S=R/'statistics';scan=json.loads((R/'parameter_scan.json').read_text());status=json.loads((S/'completion.json').read_text())
def read(n):
 with (S/n).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
C=read('Compact_Results.csv');summary=read('Parameter_Summary.csv');trials=read('All_Trials.csv')
def number(s,d=3):
 try:v=float(s)
 except (ValueError,TypeError):return '--'
 if not math.isfinite(v):return '--'
 if d>=4 and 0<abs(v)<10**(-d):
  mantissa,exponent=f'{v:.2e}'.split('e');return '$'+mantissa+'\\times10^{'+str(int(exponent))+'}$'
 return f'{v:.{d}f}'
def pm(c,m,d=2):return number(c[m+'_Mean'],d)+(' $\\pm$ '+number(c[m+'_SD'],d) if c[m+'_SD'] else '')
def esc(s):return str(s).replace('_','\\_').replace('%','\\%').replace('&','\\&')
def table(file,caption,label,cols,headers,body,note):
 text='\\begin{table*}[t]\n\\centering\n\\caption{'+caption+'}\\label{'+label+'}\n\\small\n\\setlength{\\tabcolsep}{3pt}\n\\begin{tabular}{'+cols+'}\n\\toprule\n'+' & '.join(headers)+' \\\\\n\\midrule\n'+'\n'.join(body)+'\n\\bottomrule\n\\end{tabular}\n\\par\\vspace{2pt}\\begin{minipage}{0.98\\textwidth}\\footnotesize '+note+'\\end{minipage}\n\\end{table*}\n'
 (R/file).write_text(text,encoding='utf8')
body=[]
for p in scan['parameters']:
 var=p['variable']
 symbol={'nu_new':r'\nu_{\mathrm{new}}','sigma_0^2':r'\sigma_0^2','beta_U':r'\beta_U','L_max':r'L_{\max}'}.get(p['symbol'],p['symbol'])
 body.append('$'+symbol+'$ & '+esc(p['meaning'])+' & \\texttt{'+esc(var)+'} & '+number(p['default'],3)+' & '+', '.join(f'{x:g}' for x in p['values'])+' \\\\')
table('Parameter_Sensitivity_Settings.tex','Executed-code hyperparameters and prespecified sensitivity settings.','tab:sensitivity_settings','lp{3.3cm}p{3.7cm}rp{4.5cm}',['Symbol','Meaning','MATLAB configuration field','Default','Five test settings'],body,'The first six parameters use cold-start paired OAT tasks. The final four use separate persistent-state EFS streams. For QP weights, only the indicated component of the nine-element initial policy vector is changed. Symbols name the executable implementation; they do not assert agreement with superseded manuscript equations.')
def resultrows(cs):
 body=[]
 for c in cs:
  val=f"{float(c['Value']):g}";val='\\textbf{'+val+'}' if c['IsDefault']=='True' else val
  body.append(esc(c['Parameter'])+' & '+val+' & '+c['FullPassed']+'/'+c['Actual_N']+' & '+pm(c,'PlanningTime_s')+' & '+pm(c,'Length_m')+' & '+number(c['WorstCertifiedClearance_m'],4)+' & '+number(c['MaxRate_1pm2_Max'],3)+' & '+pm(c,'Duration_s',1)+' & '+pm(c,'RMSLateral_m',5)+' & '+c['Length_m_N']+'/'+c['Duration_s_N']+'/'+c['RMSLateral_m_N']+' \\\\')
 return body
note='Times include every completed execution, including failures. Path length uses spatially accepted paths; duration uses physically accepted references; tracking errors use every attempted valid tracking record. Sample SD is omitted for fewer than two eligible observations. $n_L/n_T/n_E$ are path/reference/error counts. $d_{\\rm worst}$ is the minimum over all available planning and tracking certificate lower bounds, including failed attempts. Missing values are unavailable, not zero. Bold marks the prespecified default only. A shared default is not a new independent run.'
table('Parameter_Sensitivity_Results.tex','Single-task OAT pilot pooled over 4.5, 5.5 and 6.5 m parking aisles.','tab:sensitivity_results','lrcrrrrrrc',['Parameter','Value','Pass/N','$t_p$ (s)','$L$ (m)','$d_{\\rm worst}$ (m)','$|\\kappa^\\prime|_{\\max}$','$T$ (s)','$e_{y,\\rm RMS}$ (m)','$n_L/n_T/n_E$'],resultrows([c for c in C if c['Design']=='oat' and c['Width_m']=='all']),note+' Each setting has at most nine tasks (three seeds per width). Width-pooled SD also includes width heterogeneity; width-specific tables are provided separately.')
for width in [4.5,5.5,6.5]:
 table('paper/Appendix_Sensitivity_'+str(width).replace('.','p')+'m.tex',f'Width-specific OAT pilot at {width:.1f} m parking aisle width.','tab:sensitivity_width_'+str(width).replace('.','p'),'lrcrrrrrrc',['Parameter','Value','Pass/N','$t_p$ (s)','$L$ (m)','$d_{\\rm worst}$ (m)','$|\\kappa^\\prime|_{\\max}$','$T$ (s)','$e_{y,\\rm RMS}$ (m)','$n_L/n_T/n_E$'],resultrows([c for c in C if c['Design']=='oat' and c['Width_m']==str(width)]),note+' Three paired seeds per setting; no independent-repeat significance claim for deterministic outputs.')
body=[]
for s in summary:
 def span(m):return '['+number(s[m+'_ChangeMin_pct'],1)+', '+number(s[m+'_ChangeMax_pct'],1)+']'
 body.append(esc(s['Parameter'])+' & '+esc(s['Range'])+' & '+span('PlanningTime_s')+' & '+span('Length_m')+' & '+span('RMSLateral_m')+' & ['+number(s['SuccessChangeMin_pp'],1)+', '+number(s['SuccessChangeMax_pp'],1)+'] & '+s['SafetyViolationRuns']+'/'+s['ConstraintViolationRuns']+'/'+s['RawNominalExcessRuns']+' \\\\')
table('Parameter_Sensitivity_Summary.tex','Descriptive sensitivity relative to the prespecified default.','tab:sensitivity_summary','llrrrrc',['Parameter','Range','$\\Delta t_p$ (\\%)','$\\Delta L$ (\\%)','$\\Delta e_y$ (\\%)','$\\Delta$ pass (pp)','Runs S/C/R'],body,'Changes use $100(\\bar m_v/\\bar m_0-1)$ on each metric\'s stated eligible population. These are conditional descriptive comparisons; the paired-difference CSV restricts quality comparisons to matching valid task pairs. Pass changes are percentage points. S/C/R count runs with safety certificate failure / any physical acceptance-criterion violation / any raw nominal actuator or spatial-rate excess before numerical tolerance. The original evaluator retains its fixed numerical tolerances (e.g., $10^{-4}$ for moving spatial curvature rate); no clearance tolerance is relaxed. These are run counts, not event counts. All stream tasks within one setting are correlated. Missing or zero baselines give unavailable relative changes.')
body=[]
for c in C:
 if c['Design']!='stream' or c['Width_m']!='all':continue
 val=f"{float(c['Value']):g}";val='\\textbf{'+val+'}' if c['IsDefault']=='True' else val
 body.append(esc(c['Parameter'])+' & '+val+' & '+pm(c,'RulesAfter',2)+'/'+number(c['RulesAfter_Max'],0)+' & '+c['EFSCreateTotal']+'/'+c['EFSMergeTotal']+'/'+c['EFSPruneTotal']+' & '+c['FullPassed']+'/'+c['Actual_N']+' & '+pm(c,'PlanningTime_s')+' & '+pm(c,'Length_m')+' & '+pm(c,'RMSLateral_m',5)+' & '+c['Length_m_N']+'/'+c['RMSLateral_m_N']+' \\\\')
table('EFS_Parameter_Sensitivity.tex','Persistent-state EFS sensitivity in one prespecified 30-task stream per setting.','tab:efs_sensitivity','lrlcrrrrc',['Parameter','Value','Rules mean $\\pm$ SD/max','Grow/merge/prune','Pass/N','$t_p$ (s)','$L$ (m)','$e_{y,\\rm RMS}$ (m)','$n_L/n_E$'],body,'Each setting starts with the same EFS state and follows the same scenes and seeds. SD across tasks is descriptive task variation, not variability across independent streams. One default stream is shared by the four parameter scans. Untriggered growth-budget, merging or pruning mechanisms provide no evidence of their performance benefit. Full per-task rule activation, density, novelty, historical utility and output vectors are preserved.')
complete=status['allPlannedCompleted'];N=status['completedIndependentRuns'];F=status['fullPassed']
text=r'''\subsection{Parameter Sensitivity Analysis}
\label{sec:parameter_sensitivity}
We evaluated ten hyperparameters that are read by the executable
DMU-EFS-Park implementation (Table~\ref{tab:sensitivity_settings}).
Six parameters were examined using one-at-a-time (OAT) cold-start tasks at
parking aisle widths of 4.5, 5.5 and 6.5 m, with paired PSO seeds 1--3.
Only one configuration field, or one component of the initial QP policy
vector, changed at a time. The physical vehicle, centerline initial pose,
target, map, 0.15 m clearance threshold, additional 0.02 m planning reserve,
48 s per-search termination budget, 120 s native planning allowance
(1 s accounting grace), 0.05 s timing/tracking step and independent
acceptance conditions were retained from the width comparison protocol.
The original algorithm files and historical experiment records were not
modified. A setting that exceeds the allowance remains a recorded failure.

Risk-transport temperature, policy weights and directional supervision
can influence the current task. In contrast, rule growth, utility
reweighting and the rule budget require persistent history. Four EFS
parameters were therefore studied in a separate, paired 30-task stream
for every setting. The first 25 tasks cover all combinations of five
aisle widths (4.5--6.5 m in 0.5 m steps) and five existing static-obstacle
maps; the final five repeat the base map across widths. Task $j$ uses
seed $1000+j$. The post-task EFS state is passed to the next task, and
all settings begin with exactly the same baseline one-rule state,
including the initial covariance. Thus, the density-scale study changes
ongoing density/novelty and future rule initialization, while holding the
initial learned state fixed. One actual default run set is reused within
each design; cold-start and stream baselines are distinct.

Table~\ref{tab:sensitivity_results} and
Table~\ref{tab:sensitivity_summary} report completed trials only.
Planning and complete measured computation include failures. Spatial
quality uses accepted paths; reference duration uses physically accepted time
trajectories; tracking error includes every attempted tracking record.
Means, sample standard deviations, medians, extrema, eligibility counts
and missingness are exported. Safety reporting additionally uses the
worst available continuous clearance lower bound and actual violated
criterion counts, rather than inferring safety from an average.
The certificate applies to the evaluator's specified piecewise pose
interpolation and does not include perception uncertainty.

For metric $m$, the descriptive relative change is
\begin{equation}
 \Delta_m(v)=100[\bar m(v)/\bar m(v_0)-1],
\end{equation}
when the default mean is nonzero and both means exist. Population counts
are reported beside conditional metrics; matched valid task-pair
differences are supplied separately to expose survivorship effects.
This OAT study is not a Sobol global analysis and does not identify
parameter interactions. Figures~\ref{fig:sensitivity_fig01_planning_time}
through~\ref{fig:sensitivity_fig05_complete_outcomes} show the actual
tested levels, with sample SD where estimable, default reference lines
and the unchanged safety threshold. No artificial observations or
smoothed performance curves are added.

Table~\ref{tab:efs_sensitivity} and
Figures~\ref{fig:sensitivity_fig06_efs_rule_evolution} and
\ref{fig:sensitivity_fig07_efs_utility_evolution} distinguish rule
complexity from single-task adaptation. A rule cap that is never reached,
a merge/prune condition that never triggers, or normalized utility
weights acting on a single rule cannot substantiate a corresponding
benefit. There is one paired stream per setting; its 30 correlated tasks
are not 30 independent stream replications. No statistical significance
is claimed from deterministic duplicates or dependent stream tasks.
The prespecified defaults were not retuned using these outcomes.
'''
text+=f'\nThe delivered snapshot contains {N} completed independent task executions, of which {F} passed the complete process. '+('All 225 cold-start tasks and 510 stream tasks were executed. ' if complete else f"The planned design comprises 225 cold-start and 510 stream tasks; only {status['oatCompleted']} and {status['streamCompleted']}, respectively, are complete in this snapshot. Unexecuted settings are not experimental results. ")+'This is a three-seed pilot and one-stream study, not a completed 10- or 20-repeat formal sensitivity evaluation. Measured timing includes MATLAB execution and initialization effects; the initial baseline and the first execution in a new MATLAB process may incur JIT warm-up. Timing differences are descriptive, and controlled repeated timing is needed before attributing small differences to a parameter.\n'
for s in summary:
 text+=f"\nFor \\texttt{{{esc(s['Parameter'])}}}, the observed planning-time change range is [{number(s['PlanningTime_s_ChangeMin_pct'],1)}, {number(s['PlanningTime_s_ChangeMax_pct'],1)}]\\%, and the path-length change range is [{number(s['Length_m_ChangeMin_pct'],1)}, {number(s['Length_m_ChangeMax_pct'],1)}]\\%. "
 text+=f"The conditional RMS-error change range is [{number(s['RMSLateral_m_ChangeMin_pct'],1)}, {number(s['RMSLateral_m_ChangeMax_pct'],1)}]\\%, and the complete-process rate change is [{number(s['SuccessChangeMin_pp'],1)}, {number(s['SuccessChangeMax_pp'],1)}] percentage points. "
 text+=esc(s['Classification'])+'. '
 if 'Insufficient' in s['Description']:text+=esc(s['Description'])+'. '
text+='\n\nThe descriptive classification distinguishes common quality, native reference/tracking response and rule complexity using a 5\\% conditional relative-mean threshold or an observed pass-rate change. It is not a statistical test; measured compute timing is assessed separately. Because eligible quality populations can differ, conditional means should be read alongside matched-valid-pair results, failure counts and the width-specific appendix. Tracking RMS uses all recorded uniform-time samples, including the common initial error and stationary/settling intervals; different execution horizons can affect this average. Mean rule utility is an internal diagnostic whose population changes with rule count, not a direct measure of comparative parking quality.\n'
def nums(key):
 out=[]
 for r in trials:
  try:v=float(r[key])
  except (ValueError,KeyError):continue
  if math.isfinite(v):out.append(v)
 return out
lower=nums('PlanLower_m')+nums('TrackLower_m');excess=nums('TrackMaxRate_1pm2_RawExcess')
text+=f"\nAcross unique completed executions, the worst available saved certificate lower bound was {min(lower) if lower else float('nan'):.8f} m. The largest raw moving spatial-curvature-rate excess above the nominal 0.8 limit was {max(excess) if excess else float('nan'):.3g} m$^{{-2}}$; acceptance retains the original $10^{{-4}}$ numerical tolerance. This numerical tolerance is reported separately from the unchanged 0.15 m clearance threshold. "
qp=sum(r['QPSolved']=='True' for r in trials);accepted=sum(r['QPAccepted']=='True' for r in trials)
text+=f"QP solver success and a strictly accepted optimization candidate occurred in {qp} and {accepted} unique executions, respectively. Raw-path retention is therefore explicitly distinguished from successful validated smoothing.\n"
fallbacks=sum(r['AdaptationFallback']=='True' for r in trials)
text+=f"Adaptive replanning fell back to the demonstrated pilot path in {fallbacks} unique executions. A complete-process pass in these cases is not evidence that adaptive replanning itself succeeded; pilot, replanning and fallback flags are exported separately.\n"
sampleUnsafe=sum(any(r.get(m) and float(r[m])<.15 for m in ['SampledClearance_m','ActualSampledClearance_m']) for r in trials)
text+=f"Observed sampled-clearance violations occurred in {sampleUnsafe} unique executions. Certificate rejection is recorded separately and does not by itself prove a sampled collision or clearance violation. Missing candidate/trajectory data are not counted as observed safety and remain failures or unavailable observations.\n"
for parameter in ['novelty','density','utility','rules']:
 cs=[c for c in C if c['Design']=='stream' and c['Parameter']==parameter and c['Width_m']=='all']
 if not any(int(c['Actual_N']) for c in cs):continue
 maxima=[float(c['RulesAfter_Max']) for c in cs if c['RulesAfter_Max']]
 text+=f"\nFor the \\texttt{{{parameter}}} stream scan, the maximum observed rule count across its completed settings was {max(maxima) if maxima else 0:g}. "
 if all(int(float(c['EFSMergeTotal']))==0 for c in cs):text+='No rule merging was observed in these completed tasks. '
 if all(int(float(c['EFSPruneTotal']))==0 for c in cs):text+='No rule pruning was observed in these completed tasks. '
 text+='Untriggered mechanisms remain unvalidated by this stream, irrespective of parking success. '
text+='\n\nThe native adapted reference and tracking metrics are exported separately from common-evaluator metrics. Common timing uses common physical limits, so equal common durations do not imply identical native speed adaptation. The complete measured wall time includes native execution and its public re-evaluation; a separate planning-plus-public-stage cost avoids double-counting native tracking when comparing the common pipeline. No six-baseline reruns were performed.\n'
text+=f"The saved native-stage conjunction passed in {status['nativeCompletePassed']} unique tasks, compared with {status['fullPassed']} common-evaluator full-process passes. The table and heatmap pass counts use the common-evaluator definition; native counts remain separate. Neither definition requires every QP segment to be optimized successfully, and validated raw-path fallback is not presented as optimizer success.\n"
text+=f"There were additionally {status.get('interruptedAttemptsWithoutResults',0)} interrupted attempts without a saved result. Their start records are retained separately; retries restore the preceding persisted EFS state and are not treated as independent repetitions. Unknown interrupted timing and quality are not imputed as zero.\n"
text+='\nFigures~\\ref{fig:sensitivity_fig08_efs_planning_time}--\\ref{fig:sensitivity_fig11_efs_worst_clearance} separately summarize EFS stream performance by parameter value. Any SD in these plots measures within-stream task heterogeneity, not independent-stream uncertainty; the clearance plot uses an extreme lower bound without SD.\n'
(R/'Parameter_Sensitivity_Analysis.tex').write_text(text,encoding='utf8')
print('PAPER_TABLES_AND_ANALYSIS',N)
