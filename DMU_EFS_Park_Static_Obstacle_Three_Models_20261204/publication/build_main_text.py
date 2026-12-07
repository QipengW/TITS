"""Five-map IEEE main-text exports; no planner calls, no historical pooling.

--prepare writes frozen map/settings material only. Numeric performance exports
require all 900 formal observations and their independent audit to be complete.
"""
from pathlib import Path
from collections import defaultdict
import argparse, csv, hashlib, json, math, shutil, statistics

ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'Paper_Main_Text'
MAPS=['S0','S1','S2','N1','N2']
IDS=['B03','B08','B00']
LABELS=['PSRO','CCDDE-IMCTAs','DMU-EFS-Park']
WIDTHS=[4.5,5.5,6.5]
SPECS=[
 ('MainFig01_Five_Maps','Fig01_Static_Obstacle_Maps',1,'Frozen parking scenarios'),
 ('MainFig02_Main_Method_Parking','Fig02_Main_Model_Parking_Paths',2,'DMU-EFS-Park: planned and tracked parking maneuvers'),
 ('MainFig03_Three_Method_Paths','Fig05_All_Scenario_Parking_Paths',19,'Three-method path comparison (W=5.5 m)'),
 ('MainFig04_Process_Success','Fig06_Complete_Process_Outcomes',6,'Complete-process outcomes'),
 ('MainFig05_Time_And_Length','Fig07_Planning_Performance',20,'Planning time and spatially accepted path length'),
 ('MainFig06_Continuous_Clearance','Fig09_Continuous_Safety_Clearance',9,'Planned and tracked continuous body clearance'),
 ('MainFig07_Tracking_Accuracy','Fig11_Tracking_Performance',11,'Closed-loop tracking accuracy'),
]

def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def truth(x):return str(x).lower() in ['true','1','1.0']
def num(x):
    try:
        v=float(x);return v if math.isfinite(v) else None
    except (ValueError,TypeError):return None
def dump(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
def writecsv(p,rows):
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fields);writer.writeheader();writer.writerows(rows)
def esc(x):
    return str(x).replace('_',r'\_').replace('%',r'\%').replace('&',r'\&').replace('#',r'\#')
def tex_table(p,headers,rows,caption,label,note):
    text=[r'\begin{table*}[t]',r'\centering',r'\caption{'+caption+'}',r'\label{'+label+'}',r'\scriptsize',r'\setlength{\tabcolsep}{3pt}',r'\resizebox{\textwidth}{!}{%',r'\begin{tabular}{'+'l'*len(headers)+'}',r'\toprule',' & '.join(headers)+r' \\',r'\midrule']
    text += [' & '.join(str(v) for v in row)+r' \\' for row in rows]
    text += [r'\bottomrule',r'\end{tabular}}',r'\par\smallskip\raggedright '+note,r'\end{table*}','']
    p.write_text('\n'.join(text),encoding='utf8')
def stats(rows,key):
    a=[v for r in rows if (v:=num(r.get(key))) is not None]
    return dict(N=len(a),Mean=statistics.mean(a) if a else None,SD=statistics.stdev(a) if len(a)>1 else None,Median=statistics.median(a) if a else None,Min=min(a) if a else None,Max=max(a) if a else None)
def display(z,scale=1):
    if not z['N']:return 'N/A'
    if z['SD'] is None:return f"{z['Mean']*scale:.3g} (SD N/A)"
    return f"${z['Mean']*scale:.3g}\\pm{z['SD']*scale:.2g}$"

def prepare():
    tables=OUT/'tables';tables.mkdir(parents=True,exist_ok=True)
    maps=json.loads((ROOT/'protocol/Active_Maps.json').read_text(encoding='utf8'))
    descriptions={'S0':'Standard baseline','S1':'Selective irregular-segment interference','S2':'Selective segment interference','N1':'Solid rectangular entry-turn interference','N2':'Solid rectangular lateral-maneuver interference'}
    geometry={
      'S0':r'No added obstacle',
      'S1':r'$(-5.2,0.20)\rightarrow(-4.4,0.32)$; $(7.2,3.5)\rightarrow(8.0,3.9)$',
      'S2':r'$(-3.0,0.10)\rightarrow(-2.0,0.10)$; $(6.8,0.25)\rightarrow(7.6,0.45)$',
      'N1':r'$x\in[-2.25,-1.95],\ y\in[0,0.90]$',
      'N2':r'$x\in[5.50,5.90],\ y\in[W-1.20,W]$'}
    rows=[]
    for mapid in MAPS:
        for w in WIDTHS:
            m=next(x for x in maps if x['Map']==mapid and x['Width_m']==w)
            rows.append(dict(Map=mapid,Width_m=w,Role=descriptions[mapid],HistoricalAddedSegments=json.dumps(m['HistoricalAdded']),SolidRectangles_xyxy=json.dumps(m['NewRectangles'])))
    writecsv(tables/'MainTable01_Frozen_Maps.csv',rows)
    tex_table(tables/'MainTable01_Frozen_Maps.tex',['Map','Role','Added geometry (m)'],[[m,descriptions[m],geometry[m]] for m in MAPS],'Frozen static-obstacle scenarios.','tab:static_map_settings',r'$W\in\{4.5,5.5,6.5\}$ m. All maps share the original boundaries and the $2.5\times6.0$ m slot. Historical obstacles are segments; N1/N2 are filled rectangles, including their boundaries. Coordinates were frozen before formal outcomes.')
    protocol=json.loads((ROOT/'protocol/Final_Protocol.json').read_text(encoding='utf8'))
    assert protocol['mandatoryMaps']==MAPS and protocol['mandatoryFormalRuns']==900
    dump(OUT/'Requested_Paper_Scope.json',dict(Maps=MAPS,Models=IDS,Widths=WIDTHS,PairedConditionsPerConfiguration=20,FormalTasks=900,PilotTasks=189,PilotMaps=['S0','N1','N2'],NoHistoricalPooling=True,NoRetuning=True,NativeFreezeSHA256=sha(ROOT/'protocol/FREEZE.json')))
    (OUT/'README.md').write_text('''# 五地图论文正文图表

正式范围：S0、S1、S2、N1、N2；宽度4.5、5.5、6.5 m；三模型顺序固定，B00最后。
每配置20组配对初始条件，共900项。确定性方法不是20次相同输出的随机重复。
S1/S2保留选择性干扰定位；N1/N2补充入口转向、侧向机动实体矩形干扰。

当前地图与协议表来自冻结输入，可用于实验设置。正式性能图表只有在900项
真实记录完成且独立审计通过后才生成，不用历史315项或189次预实验补齐。
缺失指标不填0，失败保留。成功率分母为全部20项；计时包括实际失败耗时。

正文图依次为：五地图概览、主模型五地图三宽度泊车过程、三模型5.5 m路径
叠图、全流程通过情况、计算时间及路径长度、规划及跟踪连续净空、跟踪精度。
各图独立文件夹含plot_*.m、本地helpers、真实MAT/CSV、FIG、600 DPI PNG、
矢量PDF、图注及原始来源哈希。示例固定Repeat 1，不因失败换成较优样本。

表1：五地图设置；表2：三方法×五地图×三宽度通过数/20；表3：5.5 m下
效率与完整流程成功样本的质量，注明N。完整三宽度均值、样本SD、中位数、
N和极值另存CSV/MAT。配对检验继续使用冻结的90/630及84/588校正族。

正文质量表限定完整流程通过样本，避免失败样本被当成成功路径比较。
图中的空间路径长度使用通过规划验收的样本；其N可与正文质量表不同。
原生算法输出与公共适配/跟踪评价分开解释，基线均保留机制适配复现限制。

正式阶段结束后，publication/verify_publication.py将自动调用本正文导出器。
不能把本目录中的方案或未完成状态当成已经得到的正式实验结论。
''',encoding='utf8')
    return rows

def build():
    maprows=prepare()
    completion=json.loads((ROOT/'Stage2_Formal/completion.json').read_text(encoding='utf8'))
    assert completion['completed']==completion['audited']==completion['expected']==900 and completion['integrityPassed']
    table=ROOT/'tables/formal';df=read(table/'All_Observed_Results.csv')
    assert len(df)==900 and all(r['Origin']=='NEW_EXECUTION' for r in df)
    observed={(r['Map'],r['ID'],float(r['Width_m']),int(float(r['Replicate']))) for r in df}
    expected={(m,i,w,r) for m in MAPS for i in IDS for w in WIDTHS for r in range(1,21)}
    assert observed==expected
    independent=json.loads((table/'Independent_Statistics_QA.json').read_text(encoding='utf8'));assert independent['Passed']
    outtable=OUT/'tables';groups=defaultdict(list)
    for r in df:groups[(r['Map'],r['ID'],float(r['Width_m']))].append(r)
    success=[];texrows=[]
    for id,label in zip(IDS,LABELS):
        row=dict(ID=id,Method=label);cells=[esc(label)]
        for m in MAPS:
            for w in WIDTHS:
                g=groups[(m,id,w)];n=sum(truth(x['FullPassed']) for x in g)
                row[f'{m}_W{int(w*10)}_Passed']=n;row[f'{m}_W{int(w*10)}_Executed']=len(g);cells.append(f'{n}/{len(g)}')
        success.append(row);texrows.append(cells)
    writecsv(outtable/'MainTable02_Complete_Process.csv',success)
    tex_table(outtable/'MainTable02_Complete_Process.tex',['Method']+[f'{m}, {w:g} m' for m in MAPS for w in WIDTHS],texrows,'Complete-process success counts under the five frozen scenarios.','tab:static_complete_process','Each denominator includes all 20 paired initial-condition tests, including search, timeout and safety failures. Pilot observations are excluded. Columns within every map are ordered 4.5, 5.5 and 6.5 m.')
    allstats=[];body=[]
    for m in MAPS:
        for w in WIDTHS:
            for id,label in zip(IDS,LABELS):
                g=groups[(m,id,w)];good=[r for r in g if truth(r['FullPassed'])]
                z=dict(Map=m,ID=id,Method=label,Width_m=w,Executed=len(g),CompleteN=len(good))
                for key in ['PlanningTime_s','Length_m','GearSwitches','RMSLateral_m','MaxLateral_m','PlanClearanceLB_m','TrackClearanceLB_m']:
                    value=stats(g if key=='PlanningTime_s' else good,key)
                    for suffix,v in value.items():z[key+'_'+suffix]=v
                allstats.append(z)
                if w==5.5:
                    body.append([m,esc(label),str(len(good)),display(stats(g,'PlanningTime_s')),display(stats(good,'Length_m')),display(stats(good,'GearSwitches')),display(stats(good,'RMSLateral_m'),1000)])
    writecsv(outtable/'MainTable03_Performance_All_Widths.csv',allstats)
    writecsv(outtable/'MainTable03_Performance_W55.csv',[r for r in allstats if r['Width_m']==5.5])
    tex_table(outtable/'MainTable03_Performance_W55.tex',['Map','Method',r'$N_{\mathrm{full}}$','Planning time (s)','Length (m)','Gear changes','RMS lateral (mm)'],body,'Efficiency and completed-maneuver quality at a 5.5 m aisle width.','tab:static_efficiency_quality',r'Mean $\pm$ sample standard deviation. Planning time uses all 20 finite executed timings. Quality metrics use only complete-process successes, with the displayed $N_{\mathrm{full}}$; N/A denotes unavailable data. Empty success subsets are retained, not zero-filled. Conditional means can represent different success subsets; paired quality tests require both processes to pass. The three-width CSV/MAT supplement includes medians, ranges and field-specific N.')
    dump(outtable/'workbook_payload.json',{'MainTable01_Frozen_Maps':maprows,'MainTable02_Complete_Process':success,'MainTable03_Performance_All_Widths':allstats})
    from scipy.io import loadmat,savemat
    import numpy as np
    from build_publication import clean_mat
    savemat(outtable/'Main_Text_Statistics.mat',clean_mat(dict(CompleteProcess=success,Performance=allstats,Maps=maprows)),long_field_names=True,do_compression=True)
    figures=ROOT/'DMU_EFS_Park_Static_Obstacle_Final_Figures';generated=[]
    captions={
      1:'Five frozen parking scenarios at a representative aisle width of 5.5 m. S0 is the baseline; S1/S2 retain historical segment obstacles and N1/N2 use filled rectangular obstacles. Original boundaries and added geometry are drawn separately.',
      2:'DMU-EFS-Park maneuvers in all five scenarios and all three aisle widths. Raw, final planning and actual closed-loop trajectories, vehicle rectangles, start/goal poses and minimum-clearance witnesses are retained where available. The fixed paired repeat 1 is shown; an unsuccessful repeat is not replaced.',
      19:'Three-method path comparison in S0, S1, S2, N1 and N2 at W=5.5 m using fixed paired repeat 1. Solid curves denote complete-process successes; dashed curves are available public-adapted candidate paths from incomplete processes. Missing paths are explicitly listed. These examples do not substitute for the 20-condition success statistics.',
      6:'Complete-process passed/executed counts across five maps, three methods and three widths. Search, budget, collision and other primary failure categories are shown separately. Every executed task enters its denominator.',
      20:'Planning time and spatially accepted path length across the five maps. Markers distinguish aisle widths; bars show sample standard deviations where N exceeds one. Planning time includes finite failed-task timings, whereas length uses planning-accepted paths; valid sample sizes are retained in the local data.',
      9:'Continuous complete-body clearance lower bounds of planning and actual tracking across five maps. The physical threshold is 0.15 m and the planning requirement is 0.17 m. Black inverted triangles mark configuration-wise worst lower bounds, not confidence intervals. Available failed trajectories are retained.',
      11:'RMS lateral tracking error, maximum lateral tracking error and terminal goal position error in all five maps. Values are in millimeters; widths are distinguished by markers. Tracking errors use actual closed-loop records and their own valid N, including available records from incomplete tasks. Terminal goal error is distinct from reference tracking error.'}
    for name,original,number,title in SPECS:
        source=figures/original;dest=OUT/'figures'/name
        assert (source/'MATLAB_Figure_QA.json').exists(),'Source figures must actually have rendered first.'
        dest.mkdir(parents=True,exist_ok=True)
        for directory in ['data']:
            shutil.copytree(source/directory,dest/directory,dirs_exist_ok=True)
        (dest/'helpers').mkdir(exist_ok=True)
        shutil.copy2(ROOT/'publication/render_final_figure.m',dest/'helpers/render_final_figure.m')
        data=loadmat(source/(original+'_data.mat'),simplify_cells=True)
        data={k:v for k,v in data.items() if not k.startswith('__')}
        data.update(FigureName=name,FigureNumber=number,PaperTitle=title)
        savemat(dest/(name+'_data.mat'),clean_mat(data),do_compression=True,long_field_names=True)
        shutil.copy2(source/(original+'_data.csv'),dest/(name+'_data.csv'))
        provenance=json.loads((source/'data_source.json').read_text(encoding='utf8'))
        provenance.update(PaperSourceFigure=original,PaperFigure=name,PaperMaps=MAPS)
        dump(dest/'data_source.json',provenance)
        (dest/('plot_'+name+'.m')).write_text('function plot_'+name+"\nroot=fileparts(mfilename('fullpath'));addpath(fullfile(root,'helpers'));render_final_figure(root);\nend\n",encoding='utf8')
        caption=captions[number]+' Method order: PSRO, CCDDE-IMCTAs, and DMU-EFS-Park. Baseline implementation limitations are disclosed in the protocol.'
        (dest/'figure_caption.tex').write_text('\n'.join([r'\begin{figure*}[t]',r'\centering',r'\includegraphics[width=\textwidth,height=.84\textheight,keepaspectratio]{figures/'+name+'/'+name+'.pdf}',r'\caption{'+esc(caption)+'}',r'\label{fig:'+name+'}',r'\end{figure*}','']),encoding='utf8')
        (dest/'README.txt').write_text('Run plot_'+name+'.m independently from any working directory. All required drawing data and helper code are local. FIG, vector PDF and 600 DPI PNG are generated by actual MATLAB execution.\n'+caption+'\n',encoding='utf8')
        generated.append(name)
    manuscript=(table/'Static_Obstacle_Experimental_Analysis.tex').read_text(encoding='utf8')
    binary_tests=read(table/'Paired_Success_Effects_Tests.csv')
    adjusted=[p for row in binary_tests if (p:=num(row['P_Holm'])) is not None]
    overview=[]
    for model,label in zip(IDS,LABELS):
        trials=[row for row in df if row['ID']==model]
        passed=[row for row in trials if truth(row['FullPassed'])]
        time=stats(trials,'PlanningTime_s')
        length=stats(passed,'Length_m')
        overview.append(f'{esc(label)}: {len(passed)}/{len(trials)} complete-process successes, '
                        f'mean planning time {time["Mean"]:.2f} s ($N={time["N"]}$), and '
                        f'mean successful-path length {length["Mean"]:.2f} m ($N={length["N"]}$).')
    overview_text=r'\paragraph{Overall outcomes.}'+'\n'+' '.join(overview)
    overview_text+=f' In the paired success-rate analysis, {sum(p < .05 for p in adjusted)} of {len(adjusted)} contrasts reached the Holm-adjusted 0.05 criterion. The aggregate means describe the tested configuration mix. The paired comparisons account for the shared initial conditions.\n\n'
    marker=r'\paragraph{Observed interference and replanning.}'
    assert marker in manuscript
    (OUT/'Static_Obstacle_Experimental_Analysis.tex').write_text(manuscript.replace(marker,overview_text+marker,1),encoding='utf8')
    inputs=[r'% Required packages: graphicx, booktabs. Load the IEEEtran journal class in the parent manuscript.',r'\input{Static_Obstacle_Experimental_Analysis.tex}']
    inputs += [r'\input{tables/'+name+'.tex}' for name in ['MainTable01_Frozen_Maps','MainTable02_Complete_Process','MainTable03_Performance_W55']]
    inputs += [r'\input{figures/'+name+'/figure_caption.tex}' for name in generated]
    (OUT/'paper_figures_and_tables.tex').write_text('\n'.join(inputs)+'\n',encoding='utf8')
    dump(OUT/'Figure_Availability.json',dict(GeneratedInputs=generated,NotGenerated=[],Phase='formal',Executed=900,Expected=900))
    dump(OUT/'Main_Text_Data_QA.json',dict(Passed=True,ActualFormalTasks=900,ConfigurationGroups=len(groups),ConditionsPerGroup=20,NoPilotPooling=True,NoHistoricalPooling=True,FiguresRendered=False,VisualReviewPending=True,FullResultsSHA256=sha(table/'All_Observed_Results.csv'),NativeFreezeSHA256=sha(ROOT/'protocol/FREEZE.json')))
    print('MAIN_TEXT_DATA_READY',len(generated),'actualFormalTasks=900')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--prepare',action='store_true');args=parser.parse_args()
    if args.prepare:prepare();print('FROZEN_MAP_TABLE_READY; formal performance exports remain gated on 900 audited observations')
    else:build()
