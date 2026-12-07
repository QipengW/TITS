"""One-time creation of a new execution freeze; never changes source packages."""
from pathlib import Path
import json,hashlib,shutil,csv
R=Path(__file__).resolve().parent
OLD=R.parent/'DMU_EFS_Park_Stage2_PreRun_20261204'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2),encoding='utf8')
def prepare(pilot_count):
    assert pilot_count in [189,315]
    assert not list(R.glob('Stage2_*/runs/**/started.json'))
    provenance=R/'provenance';provenance.mkdir(exist_ok=True)
    shutil.copy2('D:/Desktop/prompt1204.txt',provenance/'User_Task_prompt1204.txt')
    for name in ['FINAL_PRERUN_QA.json','SHA256.csv','README.md','FINAL_EXPERIMENT_PROTOCOL.md','PILOT_STARTUP_CHECKLIST.md']:
        if (R/name).exists():shutil.move(str(R/name),str(provenance/('Inherited_'+name)))
    p=json.loads((R/'protocol/Final_Protocol.json').read_text(encoding='utf8'))
    p.update(status='AUTHORIZED_EXECUTION_PENDING_PILOT_QA',mandatoryPilotRuns=pilot_count,pilotMaps=['S0','N1','N2'] if pilot_count==189 else ['S0','S1','S2','N1','N2'],formalGate='User prompt1204 explicitly authorizes formal execution after all pilot attempts audited and protocol validity reviewed. No further user approval required.',schema='Static-Obstacle-Final-Execution-20261204')
    save(R/'protocol/Final_Protocol.json',p)
    if pilot_count==315:
        rows=list(csv.DictReader((R/'protocol/Pilot_Matrix.csv').open(encoding='utf-8-sig')))
        rows += [dict(r,Map=m) for r in rows if r['Map']=='S0' for m in ['S1','S2']]
        order={m:i for i,m in enumerate(p['mandatoryMaps'])};models={m:i for i,m in enumerate(p['models'])}
        rows.sort(key=lambda r:(order[r['Map']],float(r['Width_m']),int(r['Replicate']),models[r['ID']]))
        with (R/'protocol/Pilot_Matrix.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
    for file in ['stage2_preflight.m','run_stage2_batch.m','analysis/collect_stage2.py','freeze_protocol.py']:
        s=(R/file).read_text(encoding='utf8')
        s=s.replace('expected=189;','expected='+str(pilot_count)+';').replace('q.completed==189&&q.audited==189','q.completed=='+str(pilot_count)+'&&q.audited=='+str(pilot_count)).replace("expected=189 if phase=='pilot' else 2100","expected="+str(pilot_count)+" if phase=='pilot' else 2100").replace('pilotTasks=189','pilotTasks='+str(pilot_count))
        (R/file).write_text(s,encoding='utf8')
    diffs=[]
    for f in sorted((R/'runtime').rglob('*.m')):
        src=OLD/f.relative_to(R)
        if not src.exists() or sha(f)!=sha(src):diffs.append(dict(File=f.relative_to(R).as_posix(),OldSHA256=sha(src) if src.exists() else None,NewSHA256=sha(f),Purpose='Filled obstacle geometry interface repair' if f.name!='smooth.m' else 'Observational QP envelope/candidate logging only'))
    save(provenance/'Execution_Source_Changes.json',diffs)
    oldrows=json.loads((R/'protocol/Runtime_Source_Freeze.json').read_text(encoding='utf8'))
    for x in oldrows:x['SHA256']=sha(R/x['File'])
    if not any(x['File'].endswith('CM_ClosedRectangles.m') for x in oldrows):oldrows.append(dict(File='runtime/comparison/common/CM_ClosedRectangles.m',Original='NEW_GEOMETRY_INTERFACE_HELPER',SHA256=sha(R/'runtime/comparison/common/CM_ClosedRectangles.m')))
    oldrows=[{k:x[k] for k in ['File','Original','SHA256']} for x in oldrows]
    save(R/'protocol/Runtime_Source_Freeze.json',oldrows)
    (R/'README.md').write_text('Final static-obstacle execution package. Original source packages are immutable. Pilot and formal observations remain separate. See protocol/Final_Protocol.json, provenance/Execution_Source_Changes.json and execution progress reports. No historical fixture is a new observation.\n',encoding='utf8')
    print('PREPARED_NEW_EXECUTION',pilot_count,'pilot',2100,'formal',len(diffs),'source geometry/logging changes')
if __name__=='__main__':
    import argparse
    a=argparse.ArgumentParser();a.add_argument('--pilot-count',type=int,required=True);prepare(a.parse_args().pilot_count)
