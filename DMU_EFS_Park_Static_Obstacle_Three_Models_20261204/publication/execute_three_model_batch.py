"""Canonical serial 900-case executor. Completed identical records are reused."""
import json
from execution_pipeline import R,sha,frozen,state,matlab,publication
from collect_safe import collect

def main():
    frozen()
    protocol=json.loads((R/'protocol/Final_Protocol.json').read_text(encoding='utf8'))
    assert protocol['models']==['B03','B08','B00'] and protocol['mandatoryFormalRuns']==900
    assert json.loads((R/'selftest/Adopted_Inputs_MATLAB_QA.json').read_text(encoding='utf8'))['Passed']
    assert not (R/'STOP_AFTER_CURRENT_TASK').exists(),'An explicit stop request remains; no automatic resume.'
    started=len(list((R/'Stage2_Formal/runs').glob('**/record.json')))
    try:
        state('formal','RUNNING',expected=900,alreadyRecorded=started,models=protocol['models'])
        matlab("run_stage2_batch('formal','execute');",'three_model_formal_native.log')
        state('formal','INDEPENDENT_AUDIT',expected=900)
        completion=collect('formal')
        if completion['completed']!=900:
            state('formal','STOPPED_BETWEEN_TASKS',completed=completion['completed'],audited=completion['audited'],expected=900)
            return
        assert completion['audited']==900 and completion['integrityPassed'],completion
        state('formal','PUBLICATION_EXPORT',expected=900)
        publication('formal')
        state('all','RAW_EXPERIMENTS_AND_EXPORTS_FINISHED_VISUAL_QA_REQUIRED',pilot=189,formal=900,models=protocol['models'])
    except Exception as error:
        state('pipeline','NEEDS_IMPLEMENTATION_REVIEW',error=repr(error),NoResultsFabricated=True)
        raise

if __name__=='__main__':main()
