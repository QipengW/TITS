"""Renderer regression using the 47 real audited records, never final statistics."""
from pathlib import Path
import json,shutil
import numpy as np
from scipy.io import loadmat,savemat
from build_publication import clean_mat,plot_bounds

R=Path(__file__).resolve().parent.parent
out=R/'selftest/Three_Model_Render_Check'
def main():
    q=json.loads((R/'Stage2_Formal/completion.json').read_text(encoding='utf8'))
    assert q['completed']==q['audited']==47 and q['integrityPassed']
    data=loadmat(R/'Stage2_Formal/plot_data.mat',simplify_cells=True)
    cases=[]
    for item in data['Cases']:
        if item['Replicate']!=1:continue
        c=dict(item);c['Width_m']=c.pop('Width');cases.append(c)
    assert len(cases)==45
    maps=json.loads((R/'protocol/Active_Maps.json').read_text(encoding='utf8'))
    for m in maps:
        c=next(c for c in cases if c['Map']==m['Map'] and c['Width_m']==m['Width_m']);m['qStart']=c['MapDef']['qStart'];m['qGoal']=c['MapDef']['qGoal']
    bounds=plot_bounds(cases,maps)
    for name,num in [('Fig01_Overlay_Three_Models',19),('Fig02_Path_Grid_Three_Models',5),('Fig03_Three_Model_Performance_Layout',20)]:
        folder=out/name;(folder/'data').mkdir(parents=True,exist_ok=True);(folder/'helpers').mkdir(exist_ok=True)
        payload=dict(Cases=clean_mat(cases),Maps=clean_mat(maps),Models=np.array(['B03','B08','B00'],dtype=object),Labels=np.array(['PSRO','CCDDE-IMCTAs','DMU-EFS-Park'],dtype=object),PlotBounds=bounds,FigureNumber=num,FigureName=name,Phase='SELFTEST_ACTUAL_PARTIAL_FORMAL',RepresentativeRepeat=1,ExpectedTasks=900,ExecutedTasks=47,CompleteBatch=False)
        savemat(folder/(name+'_data.mat'),payload,long_field_names=True,do_compression=True)
        shutil.copy2(R/'Stage2_Formal/All_Results.csv',folder/(name+'_data.csv'))
        shutil.copy2(R/'Stage2_Formal/Paired_Responses_vs_S0.csv',folder/'data/Responses.csv')
        shutil.copy2(R/'publication/render_final_figure.m',folder/'helpers/render_final_figure.m')
        (folder/('plot_'+name+'.m')).write_text('function plot_'+name+"\nroot=fileparts(mfilename('fullpath'));addpath(fullfile(root,'helpers'));render_final_figure(root);\nend\n",encoding='utf8')
    (out/'README.txt').write_text('Renderer regression only, based on 47 actual incomplete formal observations. NOT the final 900-case statistical result. No planner calls. No new observed sample was synthesized. Formal publication remains gated until all 900 actual records are audited.\n',encoding='utf8')
    print('THREE_MODEL_RENDER_INPUTS_READY actual=47 final=900 planner_calls=0')

if __name__=='__main__':main()
