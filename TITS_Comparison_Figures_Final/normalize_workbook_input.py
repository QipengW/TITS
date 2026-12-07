from pathlib import Path
import json,math
p=Path(__file__).resolve().parent/'audit/workbook_input.json'
def normalize(x):
 if isinstance(x,dict):return {k:normalize(v) for k,v in x.items()}
 if isinstance(x,list):return [normalize(v) for v in x]
 if isinstance(x,float) and not math.isfinite(x):return None
 return x
p.write_text(json.dumps(normalize(json.loads(p.read_text(encoding='utf-8'))),ensure_ascii=False,allow_nan=False),encoding='utf-8')
