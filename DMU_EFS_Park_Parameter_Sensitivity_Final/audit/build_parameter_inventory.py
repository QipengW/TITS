from pathlib import Path
import json,re,csv
R=Path(__file__).resolve().parents[1]
d=json.loads((R/'audit/effective_configuration.json').read_text(encoding='utf8'));files={p.name:p.read_text(encoding='utf-8-sig') for p in (R/'main_model/+dmu').glob('*.m')}
def flatten(v,p=''):
 for k,x in v.items():
  key=p+'.'+k if p else k
  if isinstance(x,dict):yield from flatten(x,key)
  else:yield key,x
selected=json.loads((R/'parameter_scan.json').read_text(encoding='utf8'))['parameters'];lookup={p['variable']:p for p in selected}
rows=[]
for section,values in [('cfg',d['cfg']),('efsOptions',d['efsOptions']),('qpSolver',d['qpSolver'])]:
 for field,value in flatten(values):
  pattern=re.escape('cfg.'+field if section=='cfg' else 'o.'+field)
  calls=[]
  for name,text in files.items():
   for n,line in enumerate(text.splitlines(),1):
    # Ignore a line that only defines this field. Dynamic cfg.efs overrides
    # are resolved through efsOptions and listed separately below.
    if re.search(pattern+r'\b',line):calls.append(f'{name}:{n}')
  if section=='qpSolver':calls=[f'{name}:{n}' for name,text in files.items() for n,line in enumerate(text.splitlines(),1) if "optimoptions('quadprog'" in line or '=quadprog(' in line]
  q=lookup.get(field);note='Fixed; not varied in this design'
  if section=='cfg' and field.startswith('efs.'):note='Resolved through efsOptions dynamic override; inspect effective option consumer'
  if field in ['pso.bounds','qp.minWidth','qp.maxWidth','qp.maxPoints','pso.sampleStep','tracking.lookahead']:note='Defined legacy/configuration field; no effective use established in full path, do not treat as validated sensitivity target'
  if q:note=q['mechanism']
  leaf=field.rsplit('.',1)[-1]
  constraints={'temperature':'Positive finite scalar (asserted)','maxRules':'Integer >=1 (asserted)','riskDistance':'Positive finite scalar (asserted)','directionGain':'Finite >=0 (asserted); supervisor.gain takes precedence','directionProbe':'Positive (asserted)','membershipNew':'Intended membership threshold [0,1]; not separately asserted','noveltyNew':'Intended novelty threshold [0,1]; not separately asserted','covariance':'Positive density scale and covariance initialization; not separately asserted','covarianceFloor':'Positive-definite regularization; not separately asserted','utilityWeight':'Finite utility exponent coefficient; no explicit source bound','mergeDistance':'Nonnegative center-distance threshold; not separately asserted','mergeOutputDistance':'Nonnegative normalized-output-distance threshold; not separately asserted','pruneActivation':'Activation threshold [0,1] by definition; not separately asserted','pruneUtility':'Utility score threshold, scores clipped [-2,2]; not separately asserted','preserveUtility':'Utility score threshold, scores clipped [-2,2]; not separately asserted','minPruneAge':'Nonnegative age in updates; no explicit assertion','learningRate':'Convex update intended in [0,1]; not separately asserted','utilityRate':'Convex update intended in [0,1]; not separately asserted','activationDecay':'EMA factor intended in [0,1]; not separately asserted','logitClip':'Mathematically 0<clip<0.5 for finite logit; not separately asserted','numParticles':'Rounded and max(1,...); tested integers >=6','maxIter':'Rounded and max(1,...); tested integers >=4'}
  domain=constraints.get(leaf,'Fixed by comparison protocol or no explicit range assertion; not scanned here')
  rows.append(dict(Section=section,Variable=field,EffectiveDefault=json.dumps(value),DefinitionDomain=domain,CodeOccurrences='; '.join(calls),Selected=q['id'] if q else '',TestValues=json.dumps(q['values']) if q else '',UseBoundary=note))
with (R/'Parameter_Inventory_All.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
print('PARAMETER_INVENTORY',len(rows))
cross=[]
for p in selected:
 q=p.copy();q['SourceVariable']={'smooth':'params.wSmooth','highorder':'params.wJerk'}.get(p['id'],'cfg.'+p['variable']);q['OverrideVariable']='cfg.'+p['variable'];cross.append(q)
with (R/'Parameter_Formula_Crosswalk.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=cross[0]);w.writeheader();w.writerows(cross)
