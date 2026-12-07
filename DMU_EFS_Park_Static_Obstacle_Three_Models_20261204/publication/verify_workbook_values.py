"""Independently compare every exported XLSX table cell with actual payload.

Standard-library XML/ZIP only; does not author the workbook or alter inputs.
"""
from pathlib import Path
import csv, hashlib, json, math, posixpath, sys
from zipfile import ZipFile
from xml.etree import ElementTree as ET
ROOT=Path(__file__).resolve().parent.parent
NS='{http://schemas.openxmlformats.org/spreadsheetml/2006/main}'
REL='{http://schemas.openxmlformats.org/officeDocument/2006/relationships}'

def col(index):
    out=''
    while index:index,remainder=divmod(index-1,26);out=chr(65+remainder)+out
    return out

def check(phase,main_text=False):
    folder=ROOT/'Paper_Main_Text/tables' if main_text else ROOT/'tables'/phase
    payload=folder/'workbook_payload.json'
    data=json.loads(payload.read_text(encoding='utf8'))
    count=0
    with ZipFile(folder/'Static_Obstacle_Tables.xlsx') as z:
        assert z.testzip() is None
        strings=[]
        if 'xl/sharedStrings.xml' in z.namelist():
            strings=[''.join(t.text or '' for t in item.iter(NS+'t')) for item in ET.fromstring(z.read('xl/sharedStrings.xml'))]
        book=ET.fromstring(z.read('xl/workbook.xml'))
        relations={r.get('Id'):r.get('Target') for r in ET.fromstring(z.read('xl/_rels/workbook.xml.rels'))}
        sheets=book.find(NS+'sheets')
        assert len(sheets)==len(data)==(3 if main_text else 9)
        for sheet,(title,rows) in zip(sheets,data.items()):
            target=relations[sheet.get(REL+'id')]
            target=target.lstrip('/') if target.startswith('/') else posixpath.normpath('xl/'+target)
            xml=ET.fromstring(z.read(target));values={}
            for cell in xml.iter(NS+'c'):
                v=cell.find(NS+'v');value=v.text if v is not None else None
                if cell.get('t')=='s':value=strings[int(value)]
                elif cell.get('t')=='inlineStr':value=''.join(t.text or '' for t in cell.iter(NS+'t'))
                elif cell.get('t')=='b':value=value=='1'
                values[cell.get('r')]=value
            columns=list(dict.fromkeys(k for row in rows for k in row))
            for c,header in enumerate(columns,2):
                assert values.get(col(c)+'7')==header
            for r,row in enumerate(rows,8):
                for c,header in enumerate(columns,2):
                    expected=row.get(header)
                    if expected is None:expected='N/A'
                    elif isinstance(expected,(list,dict)):expected=json.dumps(expected,separators=(',',':'),ensure_ascii=False)
                    actual=values.get(col(c)+str(r))
                    if isinstance(expected,bool):assert actual==expected
                    elif isinstance(expected,(int,float)):
                        assert actual is not None and math.isclose(float(actual),expected,rel_tol=2e-12,abs_tol=1e-14),(sheet.get('name'),r,header,actual,expected)
                    else:assert (actual if actual is not None else '')==str(expected),(sheet.get('name'),r,header,actual,expected)
                    count+=1
    report=dict(Passed=True,Phase=phase,Sheets=len(data),Scope='paper main text' if main_text else 'full statistics',ComparedTableCells=count,SourceSHA256=hashlib.sha256(payload.read_bytes()).hexdigest(),PlannerCalls=0,RawDataModified=False)
    (folder/'Workbook_Value_QA.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report))

if __name__=='__main__':
    assert sys.argv[1] in ['pilot','formal']
    check(sys.argv[1],main_text='--main-text' in sys.argv)
