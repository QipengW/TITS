"""One-time independent scope migration. Never edits native algorithms/raw data."""
from pathlib import Path
import csv, hashlib, json, shutil, ast, subprocess, sys

R=Path(__file__).resolve().parent
OLD=R.parent/'DMU_EFS_Park_Static_Obstacle_Final_Experiments'
IDS=['B03','B08','B00']
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def dump(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,ensure_ascii=False,indent=2),encoding='utf8')
def edit(relative,changes):
    p=R/relative;s=p.read_text(encoding='utf8')
    for old,new in changes:
        assert old in s,(relative,old)
        s=s.replace(old,new)
    p.write_text(s,encoding='utf8')
def main():
    assert not list((R/'Stage2_Formal').glob('runs/**/started.json')) and not list((R/'Stage2_Pilot').glob('runs/**/started.json')),'Never rebuild after imported or new raw observations exist.'
    original_freeze=json.loads((OLD/'protocol/FREEZE.json').read_text(encoding='utf8'))
    assert all(sha(OLD/x['File'])==x['SHA256'] for x in original_freeze['Files'])
    for directory in ['runtime','analysis','publication','protocol','selftest']:
        shutil.copytree(OLD/directory,R/directory,dirs_exist_ok=True,ignore=shutil.ignore_patterns('node_modules','__pycache__'))
    for p in OLD.iterdir():
        if p.is_file() and p.suffix in ['.m','.py','.md','.json','.txt'] and p.name not in ['PIPELINE_STATE.json','execution_approval.json']:
            shutil.copy2(p,R/p.name)
    # Original proofs/source freeze stay inspectable; new inputs get a new freeze.
    for f in ['FREEZE.json','Formal_Matrix.csv','Final_Protocol.json']:
        shutil.copy2(OLD/'protocol'/f,R/'provenance'/('Original_'+f))
    fields=None;tasks=[]
    with (OLD/'protocol/Formal_Matrix.csv').open(encoding='utf-8-sig',newline='') as stream:
        reader=csv.DictReader(stream);fields=reader.fieldnames
        for row in reader:
            if row['ID'] in IDS:
                row['Status']='PLANNED_THREE_MODELS_USER_CONFIRMED'
                tasks.append(row)
    assert len(tasks)==900
    with (R/'protocol/Formal_Matrix.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fields);writer.writeheader();writer.writerows(tasks)
    p=json.loads((R/'protocol/Final_Protocol.json').read_text(encoding='utf8'))
    p.update(status='USER_AUTHORIZED_THREE_MODEL_SCOPE',models=IDS,pilotModels=['B03','B04','B05','B07','B08','B13','B00'],mandatoryFormalRuns=900,
             deterministicModels=['B03'],stochasticModels=['B08','B00'],
             formalGate='Inherited 189-case all-model pilot validated; native source and frozen inputs byte-identical; adopted cases independently verified. Explicit user authorization for 900-case continuation.',
             schema='Static-Obstacle-Three-Models-20261204',
             selectionBasis='Completed independent pilot full-process counts: B08 27/27, B03 26/27. Formal rankings were not used.',
             originalRegisteredComparators=['B03','B04','B05','B07','B08','B13'],
             formalReportedModelComparisons=30,formalReportedContinuousComparisons=210,
             correctionPolicy='Retain original conservative 90/630 model-comparison and 84/588 map-comparison Holm families after reducing execution scope; no post-selection loosening of multiplicity thresholds.')
    p['statistics']['primaryTest']='Exact paired McNemar; 30 reported contrasts, original 90-contrast Holm family retained conservatively'
    p['statistics']['secondaryTest']='Exact paired sign test; 210 reported contrasts with original 630-contrast Holm family; Wilcoxon sensitivity separately corrected'
    dump(R/'protocol/Final_Protocol.json',p)
    adoption=[];interrupted=[]
    for folder in sorted((OLD/'Stage2_Formal/runs').glob('*/*/width_*/rep_*')):
        if not (folder/'record.json').exists():
            if (folder/'started.json').exists():interrupted.append(dict(Folder=str(folder.relative_to(OLD)),Reason='User-authorized scope change, not algorithm failure',SourceFiles=[dict(File=q.name,SHA256=sha(q),Bytes=q.stat().st_size) for q in folder.iterdir() if q.is_file()]))
            continue
        j=json.loads((folder/'record.json').read_text(encoding='utf8'))
        if j['ID'] not in IDS:continue
        task=next(t for t in tasks if t['Map']==j['Map'] and t['ID']==j['ID'] and float(t['Width_m'])==j['Width_m'] and int(t['Replicate'])==j['Replicate'])
        with (OLD/'protocol/Formal_Matrix.csv').open(encoding='utf-8-sig',newline='') as f:
            original=next(t for t in csv.DictReader(f) if t['Map']==task['Map'] and t['ID']==task['ID'] and t['Width_m']==task['Width_m'] and t['Replicate']==task['Replicate'])
        assert all(task[k]==original[k] for k in task if k not in ['Status','Executed'])
        adoption.append(dict(Folder=folder.relative_to(OLD).as_posix(),OriginalBatch=OLD.name,OriginalFreezeSHA256=sha(OLD/'protocol/FREEZE.json'),TaskIdentity={k:task[k] for k in task if k not in ['Status','Executed']},Files=[dict(File=q.name,SHA256=sha(q),Bytes=q.stat().st_size) for q in sorted(folder.iterdir()) if q.is_file()]))
    assert len(adoption)==46,('Inspect changed original run count before adoption',len(adoption))
    dump(R/'protocol/Adopted_Records.json',adoption)
    dump(R/'provenance/Interrupted_Original_Attempts.json',interrupted)
    selected=json.loads((OLD/'provenance/Pilot_Protocol_Validity.json').read_text(encoding='utf8'))
    assert selected['Passed'] and selected['Completed']==selected['Audited']==189
    dump(R/'protocol/Selection_Pilot_QA.json',dict(Passed=True,Completed=189,Audited=189,SourceBatch=OLD.name,SourceFreezeSHA256=sha(OLD/'protocol/FREEZE.json'),Selected=IDS,SelectionMetric='Independent pilot complete-process count',PilotCounts={'B08':'27/27','B03':'26/27'},PilotMaps=['S0','N1','N2'],FormalMaps=['S0','S1','S2','N1','N2'],NoFormalRankingUsed=True,NativeSourceByteIdentical=True))
    # Formal set restriction and explicit inherited pilot gate, never a pilot rerun.
    edit('stage2_preflight.m',[("expected=2100","expected=900"),('assert(all(ismember(tasks.ID,["B03","B04","B05","B07","B08","B13","B00"])));','assert(all(ismember(tasks.ID,["B03","B04","B05","B07","B08","B13","B00"])));if strcmp(phase,\'formal\'),assert(all(ismember(tasks.ID,["B03","B08","B00"])));end;')])
    path=R/'run_stage2_batch.m';s=path.read_text(encoding='utf8');a=s.index("if strcmp(phase,'formal')");b=s.index('stage2_preflight(phase);label=',a)
    s=s[:a]+"""assert(strcmp(phase,'formal'),'Stage2:InheritedPilot','The complete 189-case selection pilot is inherited and must not be rerun.');
q=jsondecode(fileread(fullfile(root,'protocol','Selection_Pilot_QA.json')));assert(q.Passed&&q.Completed==189&&q.Audited==189);
q=jsondecode(fileread(fullfile(root,'selftest','Adopted_Inputs_MATLAB_QA.json')));assert(q.Passed,'Stage2:AdoptionNotValidated');
"""+s[b:]
    # A stop request is honored only between complete raw record writes.
    s=s.replace(' task=tasks(k,:);folder='," if isfile(fullfile(root,'STOP_AFTER_CURRENT_TASK')),fprintf('USER_STOP_BETWEEN_TASKS\\n');break;end\n task=tasks(k,:);folder=")
    path.write_text(s,encoding='utf8')
    edit('analysis/common.py',[("IDS=['B03','B04','B05','B07','B08','B13','B00']","IDS=['B03','B08','B00']")])
    edit('analysis/collect_stage2.py',[("else 2100","else 900"),
        ("assert started['freezeSHA256']==freeze","\n            if started['freezeSHA256']!=freeze:\n                adopted=json.loads((R/'protocol/Adopted_Records.json').read_text(encoding='utf8'));entry=next(x for x in adopted if x['Folder']==folder.relative_to(R).as_posix());assert started['freezeSHA256']==entry['OriginalFreezeSHA256'];assert all(sha(folder/x['File'])==x['SHA256'] for x in entry['Files'])"),
        ("audited_count+=1;m['Source']=str(folder.relative_to(batch));", "audited_count+=1;m['RecordReuse']='adopted identical input' if started['freezeSHA256']!=freeze else 'new reduced-batch execution';m['Source']=str(folder.relative_to(batch));")])
    # Reporting model count becomes dynamic; conservatively retain the old Holm families.
    edit('publication/build_publication.py',[("LABELS=['PSRO','HA-NMPC','mCMA-ES-SF','I-RRT','CCDDE-IMCTAs','TT-HA*','DMU-EFS-Park']","LABELS=['PSRO','CCDDE-IMCTAs','DMU-EFS-Park']"),('Seven_Model_Paths','Three_Model_Paths'),('The six frozen baseline programs','The two frozen baseline programs'),('B03 (PSRO), B04 (HA-NMPC), B05 (mCMA-ES-SF), B07 (I-RRT), B08 (CCDDE-IMCTAs), B13 (TT-HA*), and B00 (DMU-EFS-Park).','B03 (PSRO), B08 (CCDDE-IMCTAs), and B00 (DMU-EFS-Park).')])
    # Source selection is disclosed in the generated manuscript, including timing provenance.
    edit('publication/build_publication.py',[("s+='Observed complete-process counts are '","s+='The two comparators were selected by full-process success in the separate 189-case seven-model pilot (B08 27/27; B03 26/27), not by formal rankings. Completed identical-input records from the superseded scope were retained without rerunning; their original timings and per-record provenance remain available. Only the execution population changed; native mechanisms, hyperparameters, maps and safety checks did not. Conservative original multiplicity families (90/630 and 84/588) remain in force despite fewer reported contrasts. '\n    s+='Observed complete-process counts are '")])
    edit('publication/render_final_figure.m',[
        ('colors=[0,.447,.741;.85,.325,.098;.929,.694,.125;.494,.184,.556;.466,.674,.188;.301,.745,.933;.635,.078,.184];','colors=[0,.447,.741;.466,.674,.188;.635,.078,.184];'),
        ('1:7','1:numel(ids)'),('gobjects(7,1)','gobjects(numel(ids),1)'),('7.5','numel(ids)+.5'),
        ('tiledlayout(5,7,','tiledlayout(5,numel(ids),'),('tiledlayout(2,4,','tiledlayout(2,2,'),
        ('j==7','j==numel(ids)'),("[14.32,12]","[7.16,9.1]")])
    edit('publication/build_main_text.py',[
        ("IDS=['B03','B04','B05','B07','B08','B13','B00']","IDS=['B03','B08','B00']"),
        ("LABELS=['PSRO','HA-NMPC','mCMA-ES-SF','I-RRT','CCDDE-IMCTAs','TT-HA*','DMU-EFS-Park']","LABELS=['PSRO','CCDDE-IMCTAs','DMU-EFS-Park']"),
        ('2100','900'),('七模型','三模型'),('七方法','三方法'),('Seven_Method','Three_Method'),('Seven-method','Three-method')])
    # Generic literal replacements for human-readable labels (not source algorithms).
    path=R/'publication/build_main_text.py';s=path.read_text(encoding='utf8').replace('七方法','三方法').replace('七模型','三模型').replace('seven methods','three methods').replace('Seven-method','Three-method').replace('PSRO, HA-NMPC, mCMA-ES-SF, I-RRT, CCDDE-IMCTAs, TT-HA*, and DMU-EFS-Park.','PSRO, CCDDE-IMCTAs, and DMU-EFS-Park.');path.write_text(s,encoding='utf8')
    edit('publication/verify_statistics_independent.py',[
        ('else 2100','else 900'),('len(primary) == 90 and len(secondary) == 630','len(primary) == 30 and len(secondary) == 210'),
        ('len(maptests) == 672','len(maptests) == 288'),('ExactBinaryContrasts=90, ExactContinuousContrasts=630','ExactBinaryContrasts=30, ExactContinuousContrasts=210'),('MapBinaryContrasts=84, MapContinuousContrasts=588','MapBinaryContrasts=36, MapContinuousContrasts=252')])
    edit('publication/finish_main_text.py',[('2100','900')])
    edit('publication/execution_pipeline.py',[('2100','900')])
    # Disable the superseded orchestration route; retain publication/package utilities.
    path=R/'publication/execution_pipeline.py';s=path.read_text(encoding='utf8');a=s.index('def main():')
    s=s[:a]+'''def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--publication-only',choices=['formal']);parser.add_argument('--package-only',action='store_true');a=parser.parse_args()
    if a.package_only:integrity_and_package()
    elif a.publication_only:publication('formal')
    else:raise RuntimeError('Use publication/execute_three_model_batch.py. The inherited 189-case selection pilot must not be rerun.')
if __name__=='__main__':main()
''';path.write_text(s,encoding='utf8')
    edit('freeze_protocol.py',[('formalTasks=2100','formalTasks=900'),("Status='FROZEN_INPUTS_EXECUTION_NOT_APPROVED'","Status='FROZEN_USER_AUTHORIZED_THREE_MODEL_SCOPE'")])
    (R/'launch_stage2.py').write_text('''"""Read-only by default; canonical three-model executor on explicit --execute."""
from pathlib import Path
import argparse,subprocess,sys
R=Path(__file__).resolve().parent
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true');a=p.parse_args()
    command=[sys.executable,str(R/'publication/execute_three_model_batch.py')] if a.execute else ['D:/MATLAB2023b/bin/matlab.exe','-batch',"cd('"+R.as_posix().replace("'","''")+"');stage2_preflight('formal');"]
    raise SystemExit(subprocess.run(command,cwd=R).returncode)
''',encoding='utf8')
    (R/'README.md').write_text('''# 三模型静态障碍专项正式实验

用户确认：仅运行B03（PSRO）、B08（CCDDE-IMCTAs）、B00（DMU-EFS-Park），
按此顺序。S0/S1/S2/N1/N2五图，4.5/5.5/6.5 m，20组配对初始条件，共900项。
筛选依据是已完成的189项七模型独立预实验完整流程通过数（B08 27/27、B03
26/27），不使用尚未完成的正式排名。全部189项筛选数据保留在Stage2_Pilot，
只作筛选/探索依据；不与900项正式观测混算。旧七模型部分正式数据和中断
记录保存在Superseded_Partial_Formal，未纳入本轮的模型不再新增任务。

原生runtime算法、参数模板、地图坐标、种子/初始位姿和物理验收原样保留。
保留完整源码依赖不等于派发其他模型。预算120秒及1秒原统计宽限不变；
规划连续净空要求0.17 m、实际跟踪0.15 m不变。B03采用20个不同初始条件，
不称为20次相同确定性输出的随机重复。基线仍是已披露限制的机制适配实现。

已完成的相同输入B03/B08/B00记录逐文件验证后复用，不修改原MAT或时间。
adoption来源见protocol/Adopted_Records.json，MATLAB核对实际保存cfg、场景、
种子和新入口还原配置。仅输出目录允许变化。保留JIT/调度变更说明及原始
timings；不声称CPU完全隔离，不因超时或失败重跑。新控制流程串行执行。

入口：D:/python/anaconda/python.exe -X utf8 publication/execute_three_model_batch.py
默认只读输入检查：launch_stage2.py（不带--execute）。不要调用旧预实验入口。
正常断点续跑跳过record.json；仅有started.json的未完成任务会停止等待审查，
不会静默重试。需要停止时建立STOP_AFTER_CURRENT_TASK空文件，在当前完整
记录保存后停止；再次运行前须明确移除该停止请求，不会自动删除。

统计：完整流程分母为每配置全部20项；缺失不填0；每指标报告N、均值、样本
SD、中位数，质量比较条件明确。实际模型比较30项、连续210项，保守保留原
90/630的Holm族；地图比较36/252项，保留原84/588族，未放宽阈值。
主文图表均按三模型自动生成；每图独立MATLAB源码/数据/FIG/矢量PDF/600DPI
PNG。全部900项验收及图表核查完成前不输出完整实验结论或最终ZIP。
''',encoding='utf8')
    # Pilot is inherited verbatim. Formal pilot/geometry validation proofs bind the old scope.
    dump(R/'provenance/Scope_Change.json',dict(UserAuthorization='按照你的建议，调整静态障碍物实验',OldModels=['B03','B04','B05','B07','B08','B13','B00'],NewModels=IDS,OldFormalTasks=2100,NewFormalTasks=900,Maps=p['mandatoryMaps'],Widths=p['widths'],Conditions=20,AdoptedCompleted=len(adoption),OldCompletedTotal=len(list((OLD/'Stage2_Formal/runs').glob('**/record.json'))),OriginalSourceFreezeSHA256=sha(OLD/'protocol/FREEZE.json'),NoNativeAlgorithmChanges=True,NoMapOrParameterChanges=True,NoRawRecordEdits=True,ConservativeOriginalHolmFamiliesRetained=True))
    for path in list((R/'analysis').glob('*.py'))+list((R/'publication').glob('*.py'))+list(R.glob('*.py')):
        ast.parse(path.read_text(encoding='utf8'),filename=str(path))
    dump(R/'PIPELINE_STATE.json',dict(phase='scope_migration',status='PREPARING_NEW_FREEZE',expected=900,adopted=46))
    print('SCOPE_ADAPTERS_PREPARED',len(adoption),'adoptable records; native source unchanged. Freeze only after custom validators/controllers are ready.')

if __name__=='__main__':main()
