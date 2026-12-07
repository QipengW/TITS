"""Freeze the new scope, then adopt unmodified compatible raw records once."""
from pathlib import Path
import csv,hashlib,json,shutil,subprocess,sys,ast
R=Path(__file__).resolve().parent;OLD=R.parent/'DMU_EFS_Park_Static_Obstacle_Final_Experiments'
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def dump(p,value):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(value,indent=2,ensure_ascii=False),encoding='utf8')

def main():
    assert not list((R/'Stage2_Formal').glob('runs/**/started.json')),'Do not re-adopt or re-freeze live records.'
    runtime=json.loads((R/'protocol/Runtime_Source_Freeze.json').read_text(encoding='utf8'))
    for item in runtime:assert sha(R/item['File'])==sha(OLD/item['File'])==item['SHA256']
    for name in ['Frozen_Configurations.json','Active_Maps.json','Paired_Initial_Poses.csv']:
        if (R/'protocol'/name).exists():assert sha(R/'protocol'/name)==sha(OLD/'protocol'/name)
    for name in ['audit_metrics.py','geometry.py','physical_checks.py','statistics_stage2.py']:
        assert sha(R/'analysis'/name)==sha(OLD/'analysis'/name),'Only model-set/lineage adapters may differ.'
    for filename in ['Execution_Source_Changes.json','Historical_Algorithm_Reproduction_Limits.csv','Execution_Environment.json','Python_Dependency_Versions.json']:
        if (OLD/'provenance'/filename).exists():shutil.copy2(OLD/'provenance'/filename,R/'provenance'/filename)
    for p in (R/'publication').glob('*.py'):ast.parse(p.read_text(encoding='utf8'),filename=str(p))
    (R/'Stage2_Formal').mkdir(exist_ok=True)
    subprocess.run([sys.executable,str(R/'freeze_protocol.py')],check=True,cwd=R)
    frozen=sha(R/'protocol/FREEZE.json')
    adoption=json.loads((R/'protocol/Adopted_Records.json').read_text(encoding='utf8'))
    for entry in adoption:
        source=OLD/entry['Folder'];target=R/entry['Folder'];assert not target.exists()
        shutil.copytree(source,target)
        assert all(sha(target/item['File'])==item['SHA256'] for item in entry['Files'])
    # Complete seven-model screening pilot and superseded formal data are separate.
    shutil.copytree(OLD/'Stage2_Pilot',R/'Stage2_Pilot')
    shutil.copytree(OLD/'tables/pilot',R/'tables/pilot')
    shutil.copytree(OLD/'Stage2_Formal',R/'Superseded_Partial_Formal')
    if (OLD/'Paper_Main_Text/Frozen_Map_Figure').exists():shutil.copytree(OLD/'Paper_Main_Text/Frozen_Map_Figure',R/'Paper_Main_Text/Frozen_Map_Figure')
    originals=[]
    for source,target in [(OLD/'Stage2_Pilot',R/'Stage2_Pilot'),(OLD/'Stage2_Formal',R/'Superseded_Partial_Formal')]:
        for file in source.rglob('*'):
            if file.is_file():
                expected=sha(file);assert sha(target/file.relative_to(source))==expected
                originals.append(dict(OriginalFile=file.relative_to(OLD).as_posix(),SHA256=expected,ArchivedIn=(target/file.relative_to(source)).relative_to(R).as_posix()))
    dump(R/'provenance/Preserved_Original_Results_SHA256.json',originals)
    dump(R/'Stage2_Formal/manifest.json',dict(phase='formal',freezeSHA256=frozen,expected=900,origin='NEW_EXECUTION',AdoptedCompleted=len(adoption),OriginalBatch=OLD.name,SourceNativeInputsUnchanged=True))
    dump(R/'execution_approval.json',dict(pilotApproved=False,formalApproved=True,protocolSHA256=frozen,formalApprovalBasis='User explicitly authorized three-model static-obstacle adjustment; 189-case validated pilot inherited, adoption requires MATLAB input verification.'))
    dump(R/'provenance/Reduced_Input_Preservation_QA.json',dict(Passed=True,RuntimeFilesUnchanged=len(runtime),FrozenConfigurationsIdentical=True,MapsAndPairedStartsUnchanged=True,IndependentPhysicalAuditAndStatisticsFunctionsUnchanged=True,AdoptedCompleted=len(adoption),PreservedOriginalFiles=len(originals),NewFreezeSHA256=frozen,NativePlannerCalls=0))
    dump(R/'PIPELINE_STATE.json',dict(phase='scope_migration',status='INPUTS_FROZEN_WAITING_MATLAB_ADOPTION_VALIDATION',expected=900,adopted=len(adoption)))
    print('FROZEN_AND_ADOPTED',len(adoption),'native source files unchanged',len(runtime))

if __name__=='__main__':main()
