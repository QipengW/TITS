"""Numerical/file QA; visual review remains a separate explicit step."""
from pathlib import Path
import sys,csv,json,hashlib
from PIL import Image,ImageDraw
from pypdf import PdfReader
R=Path(__file__).resolve().parent.parent
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def records(p):return list(csv.DictReader(p.open(encoding='utf-8-sig')))
def verify(phase,main_text=False,build_main_text=True):
    metadata=R/'Paper_Main_Text' if main_text else R/('DMU_EFS_Park_Static_Obstacle_Final_Figures' if phase=='formal' else 'Pilot_Publication')
    out=metadata/'figures' if main_text else metadata
    tablepath=metadata/'tables' if main_text else R/'tables'/phase
    workbook=json.loads((tablepath/'Workbook_Value_QA.json').read_text(encoding='utf8'))
    assert workbook['Passed'] and workbook['Phase']==phase and workbook['Sheets']==(3 if main_text else 9)
    prefix='main_text' if main_text else phase
    formula_log=R/'logs'/f'{prefix}_workbook_formulas.log'
    style_log=R/'logs'/f'{prefix}_workbook_style_check.log'
    assert 'Formula checks passed' in formula_log.read_text(encoding='utf8',errors='replace')
    style_text=style_log.read_text(encoding='utf8',errors='replace')
    style_result=json.loads(style_text[style_text.rfind('\n{')+1:])
    assert style_result['pass']
    rows=records(R/('Stage2_'+phase.title())/'All_Results.csv');keys={(x['Map'],x['ID'],x['Width_m'],x['Replicate']) for x in rows};availability=json.loads((metadata/'Figure_Availability.json').read_text(encoding='utf8'));cache={};checks=[];thumbs=[]
    assert len(keys)==len(rows)
    for name in availability['GeneratedInputs']:
        folder=out/name;source=json.loads((folder/'data_source.json').read_text(encoding='utf8'));assert source['Origin']=='NEW_EXECUTION' and source['Phase']==phase and source['Observed']==len(rows)
        assert source['CSVSourceSHA256']==sha(R/('Stage2_'+phase.title())/'All_Results.csv') and source['FreezeSHA256']==sha(R/'protocol/FREEZE.json')
        actual=records(folder/(name+'_data.csv'));assert {(x['Map'],x['ID'],x['Width_m'],x['Replicate']) for x in actual}==keys
        for item in source['Sources']:
            p=(R/item['File']).resolve();assert R.resolve() in p.parents
            if p not in cache:cache[p]=sha(p)
            assert cache[p]==item['SHA256'],str(p)
        qa=json.loads((folder/'MATLAB_Figure_QA.json').read_text(encoding='utf8'));qa=[qa] if isinstance(qa,dict) else qa
        for q in qa:
            assert q['Reopened'] and q['EditableObjects']>0 and q['Axes']>0 and q['RepresentativeRepeat']==1 and q['RasterImages']==0
            stem=q['Figure'];im=Image.open(folder/(stem+'.png'));dpi=im.info.get('dpi',(0,0));assert min(dpi)>=599
            reader=PdfReader(folder/(stem+'.pdf'));images=sum(len(page.images) for page in reader.pages);assert images==0
            checks.append(dict(Figure=stem,PNGSize=list(im.size),DPI=list(dpi),PDFRasterImages=images,EditableObjects=q['EditableObjects']))
        im=Image.open(folder/(name+'.png')).convert('RGB');im.thumbnail((1000,650));thumbs.append((name,im))
    contact=Image.new('RGB',(2100,720*((len(thumbs)+1)//2)),'white');draw=ImageDraw.Draw(contact)
    for i,(name,im) in enumerate(thumbs):x=(i%2)*1050;y=(i//2)*720;draw.text((x+10,y+4),name,fill='black');contact.paste(im,(x+10,y+30))
    contact.save(metadata/'Figure_Review_Contact.png')
    qa=dict(Passed=True,Phase=phase,ActualRecords=len(rows),GeneratedFigureClasses=len(availability['GeneratedInputs']),RenderedVersions=len(checks),VerifiedRawMATFiles=len(cache),MissingFigureClasses=availability['NotGenerated'],ImageChecks=checks,WorkbookValuesVerified=True,WorkbookFormulasVerified=True,WorkbookStylesVerified=True,WorkbookCheckLogHashes={'Formulas':sha(formula_log),'Styles':sha(style_log)},VisualReviewPending=True)
    (metadata/'Publication_File_QA.json').write_text(json.dumps(qa,indent=2),encoding='utf8');print(json.dumps(qa))
    if phase=='formal' and not main_text and build_main_text:
        import subprocess
        subprocess.run(['D:/python/anaconda/python.exe','-X','utf8',str(R/'publication/finish_main_text.py')],check=True)
if __name__=='__main__':verify(sys.argv[1] if len(sys.argv)>1 else 'formal',main_text='--main-text' in sys.argv,build_main_text='--verify-only' not in sys.argv)
