from pathlib import Path
import hashlib,json
R=Path(__file__).resolve().parent
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def main():
    assert not list((R/'Stage2_Pilot').glob('runs/**/started.json')) and not list((R/'Stage2_Formal').glob('runs/**/started.json')),'Do not refreeze after execution starts; fork an independent batch/version.'
    files=sorted(list((R/'runtime').rglob('*.m'))+list((R/'analysis').glob('*.py'))+list(R.glob('*.m'))+list(R.glob('*.py'))+[p for p in (R/'protocol').iterdir() if p.is_file() and p.name!='FREEZE.json'])
    rows=[dict(File=p.relative_to(R).as_posix(),SHA256=sha(p)) for p in files]
    value=dict(schema='Stage2-Final-Prerun-20261204',Status='FROZEN_USER_AUTHORIZED_THREE_MODEL_SCOPE',Files=rows,activeMaps=['S0','S1','S2','N1','N2'],pilotTasks=189,formalTasks=900,N3Enabled=False)
    (R/'protocol/FREEZE.json').write_text(json.dumps(value,indent=2),encoding='utf8');print('FROZEN',len(rows),'files; digest',sha(R/'protocol/FREEZE.json'))
if __name__=='__main__':main()
