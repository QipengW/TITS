from pathlib import Path
import json,re
root=Path(__file__).resolve().parent;items=json.loads((root/'audit/figure_manifest.json').read_text(encoding='utf-8'));captions=[]
titles={1:'Seven-model performance across the five tested parking aisle widths',2:'Quantitative comparison at a parking aisle width of 4.5 m',3:'Observed complete-process outcomes at the five tested parking aisle widths',9:'Saved Seed 2 parking paths for all model--width pairs',10:'Native planning computation time by parking aisle width',11:'Accepted physical path length by parking aisle width',12:'Tracking-error summary by parking aisle width',13:'Sampled and continuously certified safety-clearance summaries',14:'Moving-path curvature and spatial curvature-rate constraints',15:'Maneuver and reference-duration summaries'}
families={16:'Reference velocity and acceleration',17:'Reference curvature and steering angle',18:'Time-synchronized lateral, heading and position tracking errors',19:'Saved-trajectory sampled vehicle-body clearance profiles',20:'Reference and actual closed-loop tracking trajectories'}
for item in items:
 folder=root/item['Folder'];name=item['Figure'];num=int(name[3:5]);m=re.search(r'(\d)p(\d)m$',name);width=f'{m[1]}.{m[2]}' if m else None
 title=titles.get(num)
 if 4<=num<=8:title=f'Saved Seed 2 parking paths at a parking aisle width of {width} m'
 elif num>=16:title=f'{families[num]} at a parking aisle width of {width} m'
 path=folder/'figure_caption.tex';text=path.read_text(encoding='utf-8');old=name.split('_',1)[1].replace('_',' ');text=text.replace(old+'.',title+'.',1)
 if num in [1,2,11,12,13,14,15]:text=text.replace('Missing metrics remain unavailable.','Missing metrics remain unavailable. At 4.5 m, I-RRT has two valid path/tracking records; planning computation includes all three records.',1)
 path.write_text(text,encoding='utf-8');captions.append(text)
(root/'Figure_Captions.tex').write_text('\n'.join(captions),encoding='utf-8')
print('English captions refined without changing data')
