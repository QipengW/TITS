"""MAT export compatibility adapter; no change to frozen scientific metrics.

The original collector has optional None fields (e.g. absent native stage
timings and non-applicable added-obstacle certificates). scipy.io.savemat
does not accept None. Missing scalars export as NaN, never zero. Numeric
arrays, all CSV values, audit logic, task identities and raw MAT files are
unchanged. The frozen collector itself remains byte-identical.
"""
import numpy as np
import collect_stage2 as original
def mat_value(x):
    if x is None:return np.nan
    if isinstance(x,dict):return {k:mat_value(v) for k,v in x.items()}
    if isinstance(x,list):return [mat_value(v) for v in x]
    if isinstance(x,tuple):return tuple(mat_value(v) for v in x)
    if isinstance(x,np.ndarray) and x.dtype==object:
        out=np.empty(x.shape,dtype=object)
        for index in np.ndindex(x.shape):out[index]=mat_value(x[index])
        return out
    return x
def collect(phase):
    writer=original.savemat
    def save(file,data,**kwargs):return writer(file,mat_value(data),**kwargs)
    original.savemat=save
    try:return original.collect(phase)
    finally:original.savemat=writer
