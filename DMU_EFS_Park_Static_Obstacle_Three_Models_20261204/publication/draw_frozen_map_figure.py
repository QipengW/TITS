"""Draw the five frozen input maps; contains no measured outcome or planner call."""
from pathlib import Path
import ctypes, hashlib, json, math, shutil, subprocess, time
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from pypdf import PdfReader

ROOT=Path(__file__).resolve().parent.parent
OUT=ROOT/'Paper_Main_Text/Frozen_Map_Figure'

def main():
    began=time.time();idle=False
    try:
        kernel=ctypes.windll.kernel32;kernel.GetCurrentProcess.restype=ctypes.c_void_p
        kernel.SetPriorityClass.argtypes=[ctypes.c_void_p,ctypes.c_uint32]
        idle=bool(kernel.SetPriorityClass(kernel.GetCurrentProcess(),0x40))
    except (AttributeError,OSError):pass
    OUT.mkdir(parents=True,exist_ok=True)
    source=ROOT/'protocol/Active_Maps.json'
    maps=json.loads(source.read_text(encoding='utf8'))
    shutil.copy2(source,OUT/'frozen_maps.json')
    pdfmetrics.registerFont(TTFont('TNR','C:/Windows/Fonts/times.ttf'))
    pdfmetrics.registerFont(TTFont('TNRBold','C:/Windows/Fonts/timesbd.ttf'))
    pdf=OUT/'Frozen_Five_Maps.pdf';c=Canvas(str(pdf),pagesize=(515.52,278))
    c.setTitle('Frozen S0, S1, S2, N1 and N2 parking scenarios')
    color_boundary=(.18,.18,.18);color_historical=(.7,.3,.06);color_new=(1,.78,.42)
    def text(x,y,s,size=7,bold=False):
        c.setFont('TNRBold' if bold else 'TNR',size);c.setFillColorRGB(.05,.05,.05);c.drawString(x,y,s)
    def line(a,b,color,width=.65,dash=None):
        c.setStrokeColorRGB(*color);c.setLineWidth(width);c.setDash(dash or []);c.line(*a,*b);c.setDash([])
    def polygon(vertices,color,fill=False,width=.65,dash=None):
        c.setStrokeColorRGB(*color);c.setFillColorRGB(*color);c.setLineWidth(width);c.setDash(dash or [])
        p=c.beginPath();p.moveTo(*vertices[0])
        for v in vertices[1:]:p.lineTo(*v)
        p.close();c.drawPath(p,stroke=1,fill=int(fill));c.setDash([])
    for index,mapid in enumerate(['S0','S1','S2','N1','N2']):
        col=index%3;row=index//3;left=14+col*170;bottom=146-row*127
        text(left+5,bottom+107,f'({chr(97+index)}) {mapid}',8.5,True)
        width=140;scale=width/25.6;x0=left+20;y0=bottom+21
        def xy(x,y):return x0+(x+12.8)*scale,y0+(y+6.5)*scale
        m=next(v for v in maps if v['Map']==mapid and v['Width_m']==5.5)
        for tick in [-10,0,10]:
            a=xy(tick,-6.5);line(a,(a[0],a[1]-2),(.4,.4,.4),.4);text(a[0]-5,a[1]-9,str(tick),6)
        for tick in [-5,0,5]:
            a=xy(-12.8,tick);line(a,(a[0]-2,a[1]),(.4,.4,.4),.4);text(a[0]-14,a[1]-2,str(tick),6)
        line(xy(-12.8,-6.5),xy(12.8,-6.5),(.55,.55,.55),.4)
        line(xy(-12.8,-6.5),xy(-12.8,6.2),(.55,.55,.55),.4)
        text(x0+63,y0-19,'x (m)',6.5)
        c.saveState();c.translate(left+1,y0+33);c.rotate(90);c.setFont('TNR',6.5);c.setFillColorRGB(.05,.05,.05);c.drawCentredString(0,0,'y (m)');c.restoreState()
        for a,b,d,e in m['OriginalBoundary']:line(xy(a,b),xy(d,e),color_boundary,.8)
        for a,b,d,e in m['HistoricalAdded']:line(xy(a,b),xy(d,e),color_historical,1.25)
        for a,b,d,e in m['NewRectangles']:
            polygon([xy(a,b),xy(d,b),xy(d,e),xy(a,e)],color_new,True)
            polygon([xy(a,b),xy(d,b),xy(d,e),xy(a,e)],color_historical,False,.7)
        for pose,target in [(m['qStart'],False),(m['qGoal'],True)]:
            x,y,theta=pose;ct=math.cos(theta);st=math.sin(theta)
            vertices=[xy(x+u*ct-v*st,y+u*st+v*ct) for u,v in [(3.44,.958),(3.44,-.958),(-1.015,-.958),(-1.015,.958)]]
            polygon(vertices,(.18,.32,.56) if target else (.32,.38,.42),False,.7,[2,1] if target else None)
            point=xy(x,y);c.setFillColorRGB(*((.18,.32,.56) if target else (.32,.38,.42)));c.circle(*point,1.15,stroke=0,fill=1)
            line(point,xy(x+1.3*ct,y+1.3*st),(.18,.32,.56) if target else (.32,.38,.42),.6)
    x=359;y=126;text(x,y,'Geometry and nominal poses',8,True)
    line((x,y-15),(x+22,y-15),color_boundary,.8);text(x+28,y-17,'Original boundaries',7)
    line((x,y-31),(x+22,y-31),color_historical,1.25);text(x+28,y-33,'Historical segments',7)
    polygon([(x,y-49),(x+22,y-49),(x+22,y-42),(x,y-42)],color_new,True);text(x+28,y-48,'New solid rectangles',7)
    text(x,y-65,'W = 5.5 m; slot = 2.5 x 6.0 m',7)
    text(x,y-79,'Solid vehicle: nominal initial pose',7)
    text(x,y-93,'Dashed vehicle: target pose',7)
    c.showPage();c.save()
    reader=PdfReader(pdf);assert len(reader.pages)==1 and len(reader.pages[0].images)==0
    renderer=shutil.which('pdftoppm')
    assert renderer,'Poppler pdftoppm is required for actual PDF rendering.'
    subprocess.run([renderer,'-png','-singlefile','-r','600',str(pdf),str(OUT/'Frozen_Five_Maps')],check=True)
    from PIL import Image
    im=Image.open(OUT/'Frozen_Five_Maps.png');im.save(OUT/'Frozen_Five_Maps.png',dpi=(600,600));im.thumbnail((1500,810));im.save(OUT/'Review_Preview.png')
    shutil.copy2(ROOT/'publication/plot_frozen_five_maps.m',OUT/'plot_frozen_five_maps.m')
    qa=dict(InputGeometryOnly=True,ActualPlanningCalls=0,IdlePriorityRequested=idle,StartedUnix=began,FinishedUnix=time.time(),NativeTimingConcurrent=True,PDFVectorImages=0,Maps=['S0','S1','S2','N1','N2'],RepresentativeWidth_m=5.5,MapSourceSHA256=hashlib.sha256(source.read_bytes()).hexdigest(),MATLABFigureGenerated=False,VisualReviewPending=True)
    if (OUT/'Geometry_Figure_QA.json').exists():
        previous=json.loads((OUT/'Geometry_Figure_QA.json').read_text(encoding='utf8'))
        (OUT/'Render_Events.json').write_text(json.dumps([previous,qa],indent=2),encoding='utf8')
    (OUT/'Geometry_Figure_QA.json').write_text(json.dumps(qa,indent=2),encoding='utf8')
    (OUT/'README.txt').write_text('Frozen input geometry figure, not an experiment result. PDF is vector; PNG is 600 DPI. Original source coordinates and nominal start/goal poses are in frozen_maps.json. plot_frozen_five_maps.m regenerates the figure and creates editable FIG with MATLAB. MATLAB regeneration is deferred until formal planning timing ends; it has NOT yet been executed. No algorithm or obstacle coordinate changed.\n',encoding='utf8')
    print(json.dumps(qa))

if __name__=='__main__':main()
