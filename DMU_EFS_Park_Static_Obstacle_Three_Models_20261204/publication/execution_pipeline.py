"""Authorized sequential continuation. Never invents an unfinished observation.

This entry resumes completed native records, audits the pilot, and dispatches
formal planning only after protocol-validity gates. It does not retune methods.
"""
from pathlib import Path
import sys,json,subprocess,time,hashlib,zipfile,csv,concurrent.futures
R=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(R/'analysis'))
from common import sha,pd,np
from collect_safe import collect
from scipy.io import loadmat
MATLAB=Path('D:/MATLAB2023b/bin/matlab.exe')
PYTHON=Path('D:/python/anaconda/python.exe')
BUNDLED=Path('C:/Users/15702/.cache/codex-runtimes/codex-primary-runtime/dependencies')
NODE=BUNDLED/'node/bin/node.exe'
SKILL=Path('C:/Users/15702/.codex/plugins/cache/openai-primary-runtime/spreadsheets/26.1130.10127/skills/spreadsheets')
def state(phase,status,**kw):
    x=dict(phase=phase,status=status,**kw);p=R/'PIPELINE_STATE.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(x,indent=2,ensure_ascii=False),encoding='utf8');tmp.replace(p);print(json.dumps(x,ensure_ascii=False),flush=True)
def run(command,log):
    log.parent.mkdir(exist_ok=True,parents=True)
    with log.open('ab') as out:
        out.write(('\nCOMMAND '+repr([str(x) for x in command])+'\n').encode('utf8'));out.flush()
        result=subprocess.run([str(x) for x in command],cwd=R,stdout=out,stderr=subprocess.STDOUT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    if result.returncode:raise RuntimeError(f'Command failed ({result.returncode}); see {log.relative_to(R)}')
def matlab(statement,log):
    root=str(R).replace('\\','/').replace("'","''")
    run([MATLAB,'-batch',f"cd('{root}');{statement}"],R/'logs'/log)
def frozen():
    for x in json.loads((R/'protocol/FREEZE.json').read_text(encoding='utf8'))['Files']:assert sha(R/x['File'])==x['SHA256'],x['File']
def pilot_gate():
    q=json.loads((R/'Stage2_Pilot/completion.json').read_text(encoding='utf8'))
    assert q['completed']==q['audited']==q['expected']==189 and q['integrityPassed']
    d=pd.read_csv(R/'Stage2_Pilot/All_Results.csv');assert len(d)==189 and not d.ProgramException.any(),'Implementation exceptions require review; normal algorithm, budget and safety failures are allowed.'
    g=json.loads((R/'selftest/Execution_Geometry_QA.json').read_text(encoding='utf8'));assert g['Passed'] and g['HistoricalSegmentRegressionChecks']==1080
    assert json.loads((R/'selftest/Costmap_Geometry_QA.json').read_text(encoding='utf8'))['Passed']
    assert json.loads((R/'selftest/Pilot_Modules_QA.json').read_text(encoding='utf8'))['Passed']
    frozen();p=R/'provenance/Pilot_Protocol_Validity.json'
    p.write_text(json.dumps(dict(Passed=True,Completed=189,Audited=189,ProgramExceptions=0,FullPassed=int(d.FullPassed.sum()),NormalFailuresRetained=int((~d.FullPassed).sum()),NormalFailuresDoNotInvalidateProtocol=True,PlanningCollisionCount=int(d.PlanObservedCollision.sum()),TrackingCollisionCount=int(d.TrackObservedCollision.sum()),FreezeSHA256=sha(R/'protocol/FREEZE.json')),indent=2),encoding='utf8')
    # New postprocessing sources are separately frozen before formal outcomes.
    sources=[p for p in (R/'publication').iterdir() if p.is_file() and p.suffix in ['.py','.m','.mjs','.json']]
    (R/'provenance/Publication_Source_Freeze.json').write_text(json.dumps([dict(File=p.relative_to(R).as_posix(),SHA256=sha(p)) for p in sources],indent=2),encoding='utf8')
    approval=json.loads((R/'execution_approval.json').read_text(encoding='utf8'));approval['formalApproved']=True;approval['formalApprovalBasis']='Explicit user prompt1204 and follow-up clarification; pilot protocol validity gate passed, no extra confirmation required.';approval['protocolSHA256']=sha(R/'protocol/FREEZE.json');(R/'execution_approval.json').write_text(json.dumps(approval,ensure_ascii=False,indent=2),encoding='utf8')
def publication(phase):
    run([PYTHON,'-X','utf8',R/'publication/build_publication.py','--phase',phase],R/'logs'/f'{phase}_publication_inputs.log')
    directory='DMU_EFS_Park_Static_Obstacle_Final_Figures' if phase=='formal' else 'Pilot_Publication'
    publication_path=str(R/'publication').replace('\\','/').replace("'","''")
    figure_path=str(R/directory).replace('\\','/').replace("'","''")
    try:
        matlab(f"addpath('{publication_path}');render_publication_batch('{figure_path}');",f'{phase}_all_publication_figures.log')
        try:
            run([NODE,R/'publication/build_workbook.mjs',phase],R/'logs'/f'{phase}_workbook.log')
        except RuntimeError as export_error:
            # Windows can abort while native renderer workers shut down AFTER
            # successful durable XLSX export. Accept only an independently
            # verified complete export; never accept an absent/partial workbook.
            import xml.etree.ElementTree as ET
            table_dir=R/'tables'/phase
            export_qa=json.loads((table_dir/'Workbook_Export_QA.json').read_text(encoding='utf8'))
            assert export_qa['passed'] and export_qa['phase']==phase and len(export_qa['Sheets'])==9
            assert export_qa['SourceBytes']==(table_dir/'workbook_payload.json').stat().st_size
            with zipfile.ZipFile(table_dir/'Static_Obstacle_Tables.xlsx') as z:
                assert z.testzip() is None
                xml=ET.fromstring(z.read('xl/workbook.xml'))
                assert len(xml.findall('{*}sheets/{*}sheet'))==9
                for q in export_qa['Sheets']:
                    assert (table_dir/'previews'/(q['Sheet'].replace(' ','_')+'.png')).stat().st_size>0
            (table_dir/'Workbook_Worker_Exit_Warning.json').write_text(json.dumps(dict(Error=repr(export_error),CompleteZIPVerified=True,Worksheets=9,Action='Continue mandatory independent workbook formula and style checks; native experiment data unchanged'),indent=2),encoding='utf8')
        workbook=R/'tables'/phase/'Static_Obstacle_Tables.xlsx'
        run([BUNDLED/'python/python.exe',R/'publication/run_workbook_formatter.py',SKILL/'container_tools/set_default_font.py',workbook,'--middle'],R/'logs'/f'{phase}_workbook_style.log')
        run([BUNDLED/'python/python.exe',SKILL/'container_tools/check_formulas.py',workbook],R/'logs'/f'{phase}_workbook_formulas.log')
        run([BUNDLED/'python/python.exe',SKILL/'container_tools/check_style.py',workbook,'--middle'],R/'logs'/f'{phase}_workbook_style_check.log')
        run([BUNDLED/'python/python.exe',R/'publication/verify_publication.py',phase],R/'logs'/f'{phase}_publication_verification.log')
    except Exception as e:
        if phase!='pilot':raise
        # Pilot numerical/native validity gates already passed. Optional pilot
        # figure/Excel export failures do not justify discarding or rerunning data.
        (R/'provenance/Pilot_Export_Review_Required.json').write_text(json.dumps(dict(Error=repr(e),NativeProtocolStillValidated=True,Action='Preserve real pilot data; repair output formatting separately; continue authorized formal experiment'),indent=2),encoding='utf8')
def integrity_and_package():
    frozen()
    # Packaging is a final delivery step, not an assertion that a running or
    # unreviewed experiment is complete.
    figure_dir=R/'DMU_EFS_Park_Static_Obstacle_Final_Figures'
    file_qa=json.loads((figure_dir/'Publication_File_QA.json').read_text(encoding='utf8'))
    visual=json.loads((figure_dir/'Manual_Visual_QA.json').read_text(encoding='utf8'))
    assert file_qa['Passed'] and file_qa['ActualRecords']==900
    assert file_qa['GeneratedFigureClasses']==18 and not file_qa['MissingFigureClasses']
    assert file_qa['WorkbookValuesVerified'] and file_qa['WorkbookFormulasVerified'] and file_qa['WorkbookStylesVerified']
    assert visual['Passed'] and visual['Phase']=='formal'
    assert set(visual['ReviewedFigures'])=={x['Figure'] for x in file_qa['ImageChecks']}
    paper=R/'Paper_Main_Text'
    paperqa=json.loads((paper/'Publication_File_QA.json').read_text(encoding='utf8'))
    papervisual=json.loads((paper/'Manual_Visual_QA.json').read_text(encoding='utf8'))
    assert paperqa['Passed'] and paperqa['ActualRecords']==900 and paperqa['GeneratedFigureClasses']==7
    assert papervisual['Passed'] and papervisual['Phase']=='formal'
    assert set(papervisual['ReviewedFigures'])=={x['Figure'] for x in paperqa['ImageChecks']}
    assert json.loads((paper/'Frozen_Map_Figure/MATLAB_Geometry_QA.json').read_text(encoding='utf8'))['Passed']
    assert all((R/'logs'/f'formal_workbook_{suffix}.log').exists() for suffix in ['formulas','style_check'])
    historical=[]
    preserved=json.loads((R/'provenance/Preserved_Original_Results_SHA256.json').read_text(encoding='utf8'))
    original=R.parent/'DMU_EFS_Park_Static_Obstacle_Final_Experiments'
    for item in preserved:
        historical.append((original/item['OriginalFile'],item['SHA256']))
        historical.append((R/item['ArchivedIn'],item['SHA256']))
    names=['DMU_EFS_Park_Static_Obstacle_Experiments_Final','DMU_EFS_Park_Obstacle_Map_Audit_20261203','DMU_EFS_Park_Static_Stage2_Design_20261203','DMU_EFS_Park_Stage2_PreRun_20261204','DMU_EFS_Park_Parameter_Sensitivity_Final']
    for name in names:
        source=R.parent/name;manifest=source/'SHA256.csv'
        if not manifest.exists():continue
        rows=list(csv.DictReader(manifest.open(encoding='utf-8-sig')))
        if not all('File' in x and 'SHA256' in x for x in rows):continue
        historical += [(source/x['File'],x['SHA256']) for x in rows]
        archive=source.with_suffix('.zip');qfile=R.parent/(name+'_ZIP_QA.json')
        if archive.exists() and qfile.exists():
            q=json.loads(qfile.read_text(encoding='utf8'));assert sha(archive)==q.get('SHA256',q.get('sha256')),str(archive)
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        mismatches=[str(p) for p,expected,got in pool.map(lambda x:(x[0],x[1],sha(x[0])),historical) if expected!=got]
    assert not mismatches,mismatches
    for phase,expected in [('pilot',189),('formal',900)]:
        q=json.loads((R/('Stage2_'+phase.title())/'completion.json').read_text(encoding='utf8'));assert q['completed']==q['audited']==q['expected']==expected and q['integrityPassed']
        independent=json.loads((R/'tables'/phase/'Independent_Statistics_QA.json').read_text(encoding='utf8'));assert independent['Passed'] and independent['ActualRecords']==expected
        workbook=json.loads((R/'tables'/phase/'Workbook_Value_QA.json').read_text(encoding='utf8'));assert workbook['Passed'] and workbook['Sheets']==9
    qa=dict(Passed=True,ActualPilot=189,ActualFormal=900,HistoricalFilesChecked=len(historical),PreservedOriginalRecordsChecked=len(preserved),HistoricalChanges=mismatches,NativeFreezeSHA256=sha(R/'protocol/FREEZE.json'),N3Executed=False,NoHistoricalPooling=True,FigureVisualReviewPending=False)
    # Visual review is performed by the operator before final delivery; archive
    # generation alone never substitutes for that review.
    (R/'FINAL_EXECUTION_QA.json').write_text(json.dumps(qa,indent=2),encoding='utf8')
    files=sorted(p for p in R.rglob('*') if p.is_file() and not any(x in p.parts for x in ['node_modules','__pycache__']) and p.name!='SHA256.csv')
    rows=[dict(File=p.relative_to(R).as_posix(),Bytes=p.stat().st_size,SHA256=sha(p)) for p in files]
    with (R/'SHA256.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,['File','Bytes','SHA256']);w.writeheader();w.writerows(rows)
    target=R.with_suffix('.zip');assert not target.exists(),'Never overwrite an earlier archive.'
    partial=target.with_suffix('.zip.partial');assert not partial.exists(),'Preserve any interrupted archive for investigation.'
    with zipfile.ZipFile(partial,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for p in files+[R/'SHA256.csv']:z.write(p,R.name+'/'+p.relative_to(R).as_posix())
    with zipfile.ZipFile(partial) as z:
        assert z.testzip() is None
        for row in rows:
            with z.open(R.name+'/'+row['File']) as f:assert hashlib.file_digest(f,'sha256').hexdigest()==row['SHA256']
    partial.replace(target)
    zip_qa=R.parent/(R.name+'_ZIP_QA.json')
    archive_hash=sha(target)
    zip_qa.write_text(json.dumps(dict(Passed=True,SHA256=archive_hash,Files=len(rows)+1,Bytes=target.stat().st_size),indent=2),encoding='utf8')
    state('all','PACKAGED_AND_VERIFIED',pilot=189,formal=900,archive=str(target),archiveSHA256=archive_hash)
def main():
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--publication-only',choices=['formal']);parser.add_argument('--package-only',action='store_true');a=parser.parse_args()
    if a.package_only:integrity_and_package()
    elif a.publication_only:publication('formal')
    else:raise RuntimeError('Use publication/execute_three_model_batch.py. The inherited 189-case selection pilot must not be rerun.')
if __name__=='__main__':main()
