from pathlib import Path
import json,math
from PIL import Image,ImageOps,ImageDraw
root=Path(__file__).resolve().parent;items=json.loads((root/'audit/figure_manifest.json').read_text(encoding='utf-8'));out=root/'audit/visual_contacts';out.mkdir(exist_ok=True)
for block in range(math.ceil(len(items)/4)):
 canvas=Image.new('RGB',(3000,2100),'#dddddd');draw=ImageDraw.Draw(canvas)
 for i,item in enumerate(items[block*4:block*4+4]):
  png=root/item['Folder']/(item['Figure']+'.png');im=Image.open(png).convert('RGB');im.thumbnail((1480,1000))
  x=(i%2)*1500+(1500-im.width)//2;y=(i//2)*1050+35+(1000-im.height)//2;canvas.paste(im,(x,y));draw.text(((i%2)*1500+10,(i//2)*1050+8),item['Figure'],fill='black')
 canvas.save(out/f'contact_{block+1:02d}.png')
print('10 visual inspection contact sheets generated')
