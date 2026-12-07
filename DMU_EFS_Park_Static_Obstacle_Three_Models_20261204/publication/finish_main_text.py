"""Finalize requested five-map main-text outputs after native timing has ended."""
from pathlib import Path
import json
from execution_pipeline import R,run,matlab,PYTHON,BUNDLED,NODE,SKILL

def main():
    phase=json.loads((R/'PIPELINE_STATE.json').read_text(encoding='utf8'))
    assert phase['status']!='RUNNING','No publication rendering during native timing.'
    run([PYTHON,'-X','utf8',R/'publication/build_main_text.py'],R/'logs/main_text_data.log')
    figures=(R/'Paper_Main_Text/figures').as_posix().replace("'","''")
    publication=(R/'publication').as_posix().replace("'","''")
    mapdir=(R/'Paper_Main_Text/Frozen_Map_Figure').as_posix().replace("'","''")
    matlab(f"addpath('{publication}');addpath('{mapdir}','-begin');plot_frozen_five_maps;render_publication_batch('{figures}');",'main_text_matlab_figures.log')
    run([NODE,R/'publication/build_workbook.mjs','formal','--main-text'],R/'logs/main_text_workbook.log')
    workbook=R/'Paper_Main_Text/tables/Static_Obstacle_Tables.xlsx'
    for name,arguments,log in [
        ('set_default_font.py',['--middle'],'main_text_workbook_style.log'),
        ('check_formulas.py',[],'main_text_workbook_formulas.log'),
        ('check_style.py',['--middle'],'main_text_workbook_style_check.log')]:
        script=SKILL/'container_tools'/name
        adapter=[R/'publication/run_workbook_formatter.py'] if name=='set_default_font.py' else []
        run([BUNDLED/'python/python.exe',*adapter,script,workbook,*arguments],R/'logs'/log)
    run([BUNDLED/'python/python.exe',R/'publication/verify_publication.py','formal','--main-text'],R/'logs/main_text_verification.log')
    (R/'Paper_Main_Text/Export_Status.json').write_text(json.dumps(dict(ActualFormalTasks=900,FigureClasses=7,FullDataAndMATLABExportCompleted=True,VisualReviewPending=True,FinalZIPCreated=False),indent=2),encoding='utf8')

if __name__=='__main__':main()
