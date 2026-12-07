"""Read-only by default; canonical three-model executor on explicit --execute."""
from pathlib import Path
import argparse,subprocess,sys
R=Path(__file__).resolve().parent
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true');a=p.parse_args()
    command=[sys.executable,str(R/'publication/execute_three_model_batch.py')] if a.execute else ['D:/MATLAB2023b/bin/matlab.exe','-batch',"cd('"+R.as_posix().replace("'","''")+"');stage2_preflight('formal');"]
    raise SystemExit(subprocess.run(command,cwd=R).returncode)
