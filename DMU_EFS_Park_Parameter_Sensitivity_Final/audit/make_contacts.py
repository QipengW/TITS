from pathlib import Path
import json
from PIL import Image,ImageOps,ImageDraw
R=Path(__file__).resolve().parents[1];index=json.loads((R/'Figure_Index.json').read_text(encoding='utf8'))
for start in range(0,len(index),4):
 sheet=Image.new('RGB',(1800,2100),'white');draw=ImageDraw.Draw(sheet)
 for k,e in enumerate(index[start:start+4]):
  p=R/e['Folder']/(e['Figure']+'.png');im=Image.open(p).convert('RGB');im.thumbnail((880,1000));x=(k%2)*900;y=(k//2)*1050;sheet.paste(im,(x,y+25));draw.text((x+10,y+5),e['Figure'],fill='black')
 sheet.save(R/'audit'/f'contact_{start//4+1}.png')
